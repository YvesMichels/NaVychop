# -*- coding: utf-8 -*-
"""
Pseudo-estimation absolue de l'orientation par chaînage multi-références (images clés).

  python etude_absolu.py DOSSIER [--debut 34] [--png sortie.png] [--anim]
  python etude_absolu.py --simu [--images 400] [--amplitude 0.3]

Principe (causal, transposable à bord : une banque de signatures de points en PSRAM) :
  * chaque image clé mémorise ses 266 + 204 points (≈ 2 Ko) et son orientation estimée avec une variance ;
  * à chaque image : estimation indépendante vs l'image précédente (algorithme d'origine, avec grille),
    et vs quelques images clés choisies a priori dans le champ de vue prédit (descentes initialisées,
    meilleure hypothèse d'initialisation choisie par un coût à l'échelle réduite) ;
  * fusion : consensus pondéré par l'inverse de la variance (variance de la référence + bruit de mesure),
    les estimations incompatibles avec le groupe dominant sont rejetées ;
  * nouvelle image clé quand le recouvrement avec les images clés récentes baisse.
L'orientation est exprimée dans le repère de la première image : c'est la « pseudo-absolue ».

Le tableau de bord montre dans le temps : les angles accumulés (chaînage 1 image, références fixes
1+5+10+50, images clés), des points d'ancrage OpenCV vers la première image quand elle est revue,
le chaînage lui-même (quelle référence sert à quelle image), l'incertitude et la profondeur de chaînage,
les erreurs sur fermetures.
"""

import argparse
import os
import pickle
import sys
import time

import numpy as np
import cv2

import vision_core as vc
import vision_diag as vd
import etude_multiref as em
from etude_vision import list_images, load_gray

SEUIL_FILTRE = dict(n_valid=80, cost=0.35)


# ---------------------------------------------------------------------------------------------
# Suivi par images clés
# ---------------------------------------------------------------------------------------------
class KeyFrame:
    __slots__ = ("idx", "frame", "R", "var", "hops", "score")

    def __init__(self, idx, frame, R, var, hops, score):
        self.idx, self.frame, self.R, self.var, self.hops, self.score = idx, frame, R, var, hops, score


def texture_score(frame):
    """Texture exploitable : moyenne du gradient (6 bits) des points pleine résolution."""
    return float((np.asarray(frame.pts, np.uint32) & 0x3F).mean())


def overlap(frame_ref, R_rel, f):
    """Part des points de la référence qui retombent dans l'image courante si la rotation vaut R_rel."""
    init = em.params_from_rot(R_rel, f)
    m = vd.algo_matrix(init)
    q = vd.apply_matrix(m, vd.points_raw(frame_ref.pts))
    ok = (q[:, 0] > 16) & (q[:, 0] < 304) & (q[:, 1] > 16) & (q[:, 1] < 224)
    return float(ok.mean()), init


def init_cost(ref, cur, init):
    """Coût (échelle réduite) d'une hypothèse d'initialisation : choisit la meilleure avant la descente."""
    p = vc.Params(vc.VP_RED, init.tx >> 3, init.ty >> 3, init.theta, init.div)
    return vc.huber_cost_q16(ref.pts_red, cur.conv_red, p)


def estimate_uniq(ref, cur):
    """Comme em.estimate sans initialisation (grille), avec l'unicité de la grille en plus."""
    p = vc.Params(vc.VP_RED)
    _, uniq, _, _, _ = vc.exhaustive_init_ex(ref.pts_red, cur.conv_red, p)
    evals = 125 * 102
    traj, _ = vc.optim_gn_diag_q16(cur.conv_red, ref.pts_red, p, 30, 4, quality=False)
    evals += (len(traj) + 1) * vc.MAX_POINTS_R
    p.tx, p.ty, p.vp_x, p.vp_y = p.tx << 3, p.ty << 3, vc.VP_FULL[0], vc.VP_FULL[1]
    traj, q = vc.optim_gn_diag_q16(cur.conv, ref.pts, p, 30, 7)
    evals += (len(traj) + 2) * vc.MAX_POINTS
    return p, q, uniq / 256.0, evals


class AbsoluteTracker:
    def __init__(self, f=281.0, nmax=50, ncand=4, s0=0.25, gate=1.0, min_overlap=0.35,
                 kf_overlap=0.55, kf_every=40, cost_max=0.35, corr=1.5,
                 reloc=True, reloc_cost=0.006, reloc_nvalid=150, reloc_tol=2.0):
        self.f, self.nmax, self.ncand, self.s0, self.gate = f, nmax, ncand, s0, gate
        self.min_overlap, self.kf_overlap, self.kf_every = min_overlap, kf_overlap, kf_every
        self.cost_max, self.corr = cost_max, corr
        self.reloc, self.reloc_cost, self.reloc_nvalid, self.reloc_tol = reloc, reloc_cost, reloc_nvalid, reloc_tol
        self.pending, self.reloc_ptr = {}, 0
        self.bank = []
        self.R, self.var, self.hops, self.good, self.log = [], [], [], [], []
        self.frames = []
        self.evals = 0
        self.last_kf = 0
        self.scores = []
        self.pos_of = {}

    # -- initialisation sur la première image
    def start(self, idx, frame):
        self.R.append(np.eye(3)); self.var.append(0.0); self.hops.append(0); self.good.append(True)
        self.frames.append(frame)
        self.pos_of[idx] = 0
        self.scores.append(texture_score(frame))
        self.bank.append(KeyFrame(idx, frame, np.eye(3), 0.0, 0, self.scores[-1]))
        self.log.append(dict(idx=idx, cands=[], new_kf=True, sigma=0.0, hops=0))

    def _sigma_meas(self, cr, R_rel):
        return self.s0 * (1.0 + 20.0 * cr) + 0.02 * em.angle_deg(R_rel, np.eye(3))

    def _usable(self, q):
        return q["n_valid"] >= SEUIL_FILTRE["n_valid"] and em.cost_ratio(q) <= self.cost_max

    def step(self, idx, frame):
        f = self.f
        k = len(self.R)
        prev = self.frames[k - 1]
        Rp = self.R[k - 1]
        step_v = self.R[k - 1] @ self.R[k - 2].T if k >= 2 else np.eye(3)
        cands = []                                                   # dict par candidat

        # 1. estimation vs image précédente (algorithme d'origine : grille + descentes)
        p, q, e = em.estimate(prev, frame)
        self.evals += e
        R1 = em.rot_from_params(p, f)
        ok1 = self._usable(q)
        cr1 = em.cost_ratio(q)
        cands.append(dict(ref=self.log[k - 1]["idx"], pos=k - 1, Rrel=R1, kind="prev", R=R1 @ Rp, ok=ok1, cr=cr1,
                          sig=self._sigma_meas(cr1, R1), var_ref=self.var[k - 1], hops_ref=self.hops[k - 1]))

        # 2. images clés visibles a priori (hypothèses de pose : statique, vitesse, estimation précédente)
        hyps = [Rp, step_v @ Rp] + ([R1 @ Rp] if ok1 else [])
        ranked = []
        for kf in self.bank:
            if kf.idx == self.log[k - 1]["idx"]:
                continue
            best = None
            for H in hyps:
                ov, init = overlap(kf.frame, H @ kf.R.T, f)
                if best is None or ov > best[0]:
                    best = (ov, init, H)
            if best[0] >= self.min_overlap:
                ranked.append((kf.var + 4.0 * (1.0 - best[0]) ** 2, kf, best[2]))
        ranked.sort(key=lambda t: t[0])
        for _, kf, _H in ranked[:self.ncand - 1]:
            best_init, best_c = None, None
            for H in hyps:
                ov, init = overlap(kf.frame, H @ kf.R.T, f)
                if ov < self.min_overlap or max(abs(init.tx), abs(init.ty)) > 110 << 16 or abs(init.theta) > 30000:
                    continue
                c = init_cost(kf.frame, frame, init)
                if best_c is None or c < best_c:
                    best_init, best_c = init, c
            if best_init is None:
                continue
            p, q, e = em.estimate(kf.frame, frame, best_init)
            self.evals += e
            Rrel = em.rot_from_params(p, f)
            cr = em.cost_ratio(q)
            cands.append(dict(ref=kf.idx, pos=self.pos_of[kf.idx], Rrel=Rrel, kind="kf", R=Rrel @ kf.R, ok=self._usable(q), cr=cr,
                              sig=self._sigma_meas(cr, Rrel), var_ref=kf.var, hops_ref=kf.hops))

        # 2b. relocalisation : retour sur une image clé, indépendamment de la pose prédite
        #     (grille autour de « pas de mouvement » ; confirmée par deux détections cohérentes avec le chaînage local)
        if self.reloc:
            tested = {c["ref"] for c in cands}
            targets = [self.bank[0]]
            others = [kf for kf in self.bank[1:] if kf.idx not in tested and kf.idx != self.log[k - 1]["idx"]]
            if others:
                targets.append(others[self.reloc_ptr % len(others)])
                self.reloc_ptr += 1
            for kf in targets:
                if kf.idx in tested:
                    continue
                p, q, uq, e = estimate_uniq(kf.frame, frame)
                self.evals += e
                Rrel = em.rot_from_params(p, f)
                cr = em.cost_ratio(q)
                probe = self._usable(q) and cr <= self.reloc_cost and q["n_valid"] >= self.reloc_nvalid
                Rabs = Rrel @ kf.R
                confirmed = False
                if probe:
                    pend = self.pending.get(kf.idx)
                    if pend is not None and k - pend[0] <= 6:
                        local = R1 @ Rp @ self.R[pend[0]].T          # chaînage local entre les deux détections
                        confirmed = em.angle_deg(Rabs @ pend[1].T, local) <= self.reloc_tol
                    self.pending[kf.idx] = (k, Rabs)
                cands.append(dict(ref=kf.idx, pos=self.pos_of[kf.idx], Rrel=Rrel, kind="reloc", R=Rabs, ok=confirmed,
                                  cr=cr, sig=self._sigma_meas(cr, Rrel), var_ref=kf.var, hops_ref=kf.hops,
                                  probe=probe, uniq=uq))

        # 3. consensus pondéré
        for c in cands:
            c["var"] = c["var_ref"] + c["sig"] ** 2
            c["w"] = 1.0 / c["var"]
            c["used"] = False
        valid = [c for c in cands if c["ok"]]
        if valid:
            best, best_w = None, -1.0
            for a in valid:
                grp = [b for b in valid
                       if em.angle_deg(a["R"], b["R"]) <= max(self.gate, 2.5 * np.sqrt(
                           a["sig"] ** 2 + b["sig"] ** 2 + abs(a["var_ref"] - b["var_ref"])))]
                w = sum(b["w"] for b in grp)
                if w > best_w:
                    best, best_w = grp, w
            base = best[0]["R"]
            vecs = np.array([em.rotvec(b["R"] @ base.T) for b in best])
            ws = np.array([b["w"] for b in best])
            R = em.ortho(em.rodrigues((ws[:, None] * vecs).sum(0) / ws.sum()) @ base)
            var = self.corr / ws.sum()
            hops = float((ws * np.array([b["hops_ref"] + 1 for b in best])).sum() / ws.sum())
            for b in best:
                b["used"] = True
            good = True
        else:                                                         # aucune mesure : vitesse précédente
            R = em.ortho(step_v @ Rp)
            var = self.var[k - 1] + (2 * self.s0) ** 2
            hops = self.hops[k - 1] + 1
            good = False
        for c in cands:
            c["dev"] = em.angle_deg(c["R"], R)
        self.R.append(R); self.var.append(var); self.hops.append(hops); self.good.append(good)
        self.frames.append(frame)
        self.pos_of[idx] = k
        self.scores.append(texture_score(frame))

        # 4. nouvelle image clé ?
        new_kf = False
        last = self.bank[-1]
        ov, _ = overlap(last.frame, R @ last.R.T, f)
        since = k - self.last_kf
        recent = np.median(self.scores[-20:])
        if good and (ov < self.kf_overlap or since >= self.kf_every) and self.scores[-1] >= 0.7 * recent:
            self.bank.append(KeyFrame(idx, frame, R, var, hops, self.scores[-1]))
            if len(self.bank) > self.nmax:
                del self.bank[1]                                      # on garde l'origine, on retire la plus ancienne
            self.last_kf = k
            new_kf = True
        self.log.append(dict(idx=idx, cands=cands, new_kf=new_kf, sigma=float(np.sqrt(var)), hops=hops,
                             overlap_last=ov, n_bank=len(self.bank)))


def smooth_graph(tr, prior_deg=20.0, f_scale=100.0, reloc_boost=30.0, loss="soft_l1"):
    """Lissage rétrospectif : graphe de poses en rotation avec toutes les mesures relatives exploitables
    (moindres carrés robustes, Huber). Hors ligne ; sur la carte : version à fenêtre glissante."""
    from scipy.optimize import least_squares
    from scipy.sparse import lil_matrix
    from scipy.spatial.transform import Rotation as Rot
    n = len(tr.R)
    R0 = Rot.from_matrix(np.array(tr.R))
    ej, ek, Rm, sg = [], [], [], []
    for k, lg in enumerate(tr.log):
        for c in lg["cands"]:
            if c["ok"]:
                ej.append(c["pos"]); ek.append(k); Rm.append(c["Rrel"])
                sg.append(np.radians(c["sig"]) / (reloc_boost if c["kind"] == "reloc" else 1.0))
    for k in range(1, n):                                  # a priori faible : pas de grand mouvement
        ej.append(k - 1); ek.append(k); Rm.append(np.eye(3)); sg.append(np.radians(prior_deg))
    ej, ek, sg = np.array(ej), np.array(ek), np.array(sg)
    Rminv = Rot.from_matrix(np.array(Rm)).inv()
    ne = len(ej)

    def res(x):
        R = Rot.from_rotvec(x.reshape(n, 3)) * R0
        r = (R[ek] * R[ej].inv() * Rminv).as_rotvec() / sg[:, None]
        return np.r_[r.ravel(), 1e3 * x[:3]]

    S = lil_matrix((3 * ne + 3, 3 * n), dtype=int)
    for e in range(ne):
        for a in range(3):
            for b in range(3):
                S[3 * e + a, 3 * ej[e] + b] = 1
                S[3 * e + a, 3 * ek[e] + b] = 1
    for b in range(3):
        S[3 * ne + b, b] = 1
    sol = least_squares(res, np.zeros(3 * n), jac_sparsity=S, loss=loss, f_scale=f_scale, max_nfev=60)
    R = Rot.from_rotvec(sol.x.reshape(n, 3)) * R0
    return [m for m in R.as_matrix()]


def run_keyframes(images, idxs, cache, f, **kw):
    tr = AbsoluteTracker(f, **kw)
    tr.start(idxs[0], cache[0])
    for n in range(1, len(images)):
        tr.step(idxs[n], cache[n])
    return tr


# ---------------------------------------------------------------------------------------------
# Vérités : fermetures et ancrage OpenCV vers la première image
# ---------------------------------------------------------------------------------------------
def find_closures(images, cache, f, step=3, min_lag=15, cost_max=0.35, verbose=True):
    cl = []
    for k in range(min_lag + 5, len(images), step):
        for j in range(0, k - min_lag, step):
            r = vd.reference_motion(images[j], images[k])
            if not r["ok"] or r["n_inliers"] < 40:
                continue
            tx, ty, th, _ = r["params"]
            if max(abs(tx), abs(ty)) > 60 or abs(th) > 0.35:
                continue
            init = vc.Params(vc.VP_FULL, int(tx * 65536), int(ty * 65536), int(th * 65536), 0)
            p, q, _ = em.estimate(cache[j], cache[k], init)
            m, _ = vd.field_error(vd.algo_matrix(p), r["m"], vd.points_raw(cache[j].pts))
            if em.cost_ratio(q) < cost_max and q["n_valid"] >= 80 and m < 2.0:
                cl.append((j, k, em.rot_from_params(p, f)))
        if verbose and (k % 30 == 0):
            print(f"  fermetures : image {k}/{len(images)} -> {len(cl)} trouvées", flush=True)
    return cl


def anchors_to_origin(images, cache, f):
    """Orientation directe image k / première image (OpenCV + algo), quand la scène est revue."""
    out = {}
    for k in range(1, len(images)):
        r = vd.reference_motion(images[0], images[k])
        if not r["ok"] or r["n_inliers"] < 40:
            continue
        tx, ty, th, _ = r["params"]
        if max(abs(tx), abs(ty)) > 60 or abs(th) > 0.35:
            continue
        init = vc.Params(vc.VP_FULL, int(tx * 65536), int(ty * 65536), int(th * 65536), 0)
        p, q, _ = em.estimate(cache[0], cache[k], init)
        m, _ = vd.field_error(vd.algo_matrix(p), r["m"], vd.points_raw(cache[0].pts))
        if em.cost_ratio(q) < 0.35 and q["n_valid"] >= 80 and m < 2.0:
            out[k] = em.rot_from_params(p, f)
    return out


# ---------------------------------------------------------------------------------------------
# Tableau de bord
# ---------------------------------------------------------------------------------------------
COL = {"chain": "#8a8a8a", "fixed": "#3b7dd8", "kf": "#d6451f", "sm": "#8e44ad", "truth": "black"}


def comps(Rs):
    """Vecteurs rotation (°), rendus continus (pas de saut de 2π près de 180°)."""
    out, prev = [], None
    for R in Rs:
        v = em.rotvec(R)
        th = np.linalg.norm(v)
        if prev is not None and th > 1e-9:
            u = v / th
            alt = u * (th - 2 * np.pi)
            if np.linalg.norm(alt - prev) < np.linalg.norm(v - prev):
                v = alt
        out.append(v)
        prev = v
    return np.degrees(out)


class Dashboard:
    def __init__(self, idxs, imgs, tr, chain, fixed, smooth, closures, anchors, title=""):
        import matplotlib.pyplot as plt
        from matplotlib.gridspec import GridSpec
        self.plt = plt
        self.idxs, self.imgs, self.tr = np.array(idxs), imgs, tr
        self.n = len(idxs)
        self.cur = self.n - 1
        self.V = {"chain": comps(chain), "fixed": comps(fixed), "kf": comps(tr.R), "sm": comps(smooth)}
        self.anc_k = np.array(sorted(anchors))
        self.anc_v = comps([anchors[k] for k in self.anc_k]) if len(self.anc_k) else np.zeros((0, 3))
        self.closures = closures
        self.err = {}
        for name, R in (("chain", chain), ("fixed", fixed), ("kf", tr.R), ("sm", smooth)):
            self.err[name] = np.array([em.angle_deg(R[k] @ R[j].T, Rc) for j, k, Rc in closures])
        self.cl_k = np.array([k for _, k, _ in closures])
        self.cl_lag = np.array([k - j for j, k, _ in closures])

        self.fig = plt.figure(figsize=(15, 10.5))
        gs = GridSpec(6, 4, figure=self.fig, height_ratios=[1, 1, 1, 1.5, 1, 1],
                      hspace=0.45, wspace=0.28, left=0.055, right=0.985, top=0.94, bottom=0.05)
        self.ax = [self.fig.add_subplot(gs[i, :3]) for i in range(3)]
        for a, nm in zip(self.ax, ("tangage (x) °", "lacet (y) °", "roulis (z) °")):
            a.set_ylabel(nm)
            a.grid(alpha=0.3)
        self.axg = self.fig.add_subplot(gs[3, :3], sharex=self.ax[0])
        self.axs = self.fig.add_subplot(gs[4, :3], sharex=self.ax[0])
        self.axe = self.fig.add_subplot(gs[5, :3], sharex=self.ax[0])
        self.axi = [self.fig.add_subplot(gs[0, 3]), self.fig.add_subplot(gs[1, 3]), self.fig.add_subplot(gs[2, 3])]
        self.axt = self.fig.add_subplot(gs[3:, 3])
        self.axt.axis("off")
        for a in self.axi:
            a.set_xticks([]); a.set_yticks([])
        self.fig.suptitle(title or "Chaînage multi-références : pseudo-estimation absolue", fontsize=12)

        names = {"chain": "chaînage 1 image", "fixed": "références fixes 1+5+10+50", "kf": "images clés (causal)",
                 "sm": "lissage global (rétrospectif)"}
        self.lines = {}
        for ai, a in enumerate(self.ax):
            for key in ("chain", "fixed", "kf", "sm"):
                (ln,) = a.plot([], [], color=COL[key], lw=1.2 if key not in ("kf", "sm") else 1.8, ls="-" if key != "sm" else "--",
                               label=names[key] if ai == 0 else None)
                self.lines[(key, ai)] = ln
            (sc,) = a.plot([], [], "D", color=COL["truth"], ms=4, ls="none",
                           label="ancrage OpenCV vers la 1ʳᵉ image" if ai == 0 else None)
            self.lines[("anc", ai)] = sc
        self.ax[0].legend(loc="upper left", ncol=5, fontsize=7.5)
        for a in self.ax:
            a.set_xlim(self.idxs[0], self.idxs[-1])
        vals = np.vstack([self.V["chain"], self.V["fixed"], self.V["kf"], self.V["sm"]] + ([self.anc_v] if len(self.anc_v) else []))
        for ai, a in enumerate(self.ax):
            lo, hi = vals[:, ai].min(), vals[:, ai].max()
            pad = 0.08 * (hi - lo + 1)
            a.set_ylim(lo - pad, hi + pad)

        # chaînage (qui sert de référence à qui)
        self.axg.set_ylabel("image de référence")
        self.axg.set_xlabel("")
        self.axg.grid(alpha=0.25)
        self.axg.set_xlim(self.idxs[0], self.idxs[-1])
        self.axg.set_ylim(self.idxs[0] - 2, self.idxs[-1] + 2)
        rows = {"used_prev": [], "used_kf": [], "used_reloc": [], "rej": [], "bad": [], "kf": []}
        for n, lg in enumerate(tr.log):
            for c in lg["cands"]:
                pt = (lg["idx"], c["ref"], c["w"])
                if not c["ok"]:
                    rows["bad"].append(pt)
                elif c["used"]:
                    rows[{"prev": "used_prev", "kf": "used_kf", "reloc": "used_reloc"}[c["kind"]]].append(pt)
                else:
                    rows["rej"].append(pt)
            if lg["new_kf"]:
                rows["kf"].append((lg["idx"], lg["idx"], 1))
        self.rows = {k: np.array(v) if v else np.zeros((0, 3)) for k, v in rows.items()}
        wmax = max([r[:, 2].max() for r in self.rows.values() if len(r)] + [1.0])
        self.wmax = wmax
        self.sc = {}
        self.sc["bad"] = self.axg.scatter([], [], s=10, c="#b0b0b0", marker=".", label="non exploitable")
        self.sc["rej"] = self.axg.scatter([], [], s=22, c="#c0392b", marker="x", label="rejeté (incompatible)")
        self.sc["used_prev"] = self.axg.scatter([], [], s=6, c="#3b7dd8", marker=".", label="retenu : image précédente")
        self.sc["used_kf"] = self.axg.scatter([], [], s=14, c="#1e9e5a", marker="s", label="retenu : image clé")
        self.sc["used_reloc"] = self.axg.scatter([], [], s=40, c="#8e44ad", marker="D", label="retenu : relocalisation")
        self.sc["kf"] = self.axg.scatter([], [], s=60, c="k", marker="^", label="nouvelle image clé")
        self.axg.legend(loc="upper left", ncol=6, fontsize=7, markerscale=0.9)
        (self.cursor_g,) = self.axg.plot([], [], color="k", lw=0.8, alpha=0.6)

        # incertitude et profondeur de chaînage
        self.axs.set_ylabel("σ indicatif (°)")
        self.axs.grid(alpha=0.3)
        self.sig = np.array([lg["sigma"] for lg in tr.log])
        self.hops = np.array([lg["hops"] for lg in tr.log])
        s0 = tr.s0
        self.sig_chain = s0 * np.sqrt(np.arange(self.n))
        (self.l_sig,) = self.axs.plot([], [], color=COL["kf"], lw=1.6, label="σ images clés")
        (self.l_sigc,) = self.axs.plot([], [], color=COL["chain"], lw=1.2, ls="--", label=f"σ chaînage ({s0:g}°·√n)")
        self.axs2 = self.axs.twinx()
        self.axs2.set_ylabel("sauts de référence")
        (self.l_hops,) = self.axs2.plot([], [], color="#1e9e5a", lw=1.2, label="sauts (images clés)")
        (self.l_hopsc,) = self.axs2.plot([], [], color=COL["chain"], lw=0.8, ls=":", label="sauts (chaînage)")
        self.axs.set_ylim(0, max(self.sig.max(), self.sig_chain.max()) * 1.05 + 0.1)
        self.axs2.set_yscale("log")
        self.axs2.set_ylim(0.8, max(self.hops.max(), self.n) * 1.5)
        h1, l1 = self.axs.get_legend_handles_labels()
        h2, l2 = self.axs2.get_legend_handles_labels()
        self.axs.legend(h1 + h2, l1 + l2, loc="upper left", ncol=4, fontsize=7.5)

        # erreurs sur fermetures
        self.axe.set_ylabel("erreur fermeture (°)")
        self.axe.set_xlabel("image")
        self.axe.set_yscale("log")
        self.axe.grid(alpha=0.3, which="both")
        self.se = {}
        for key, mk in (("chain", "o"), ("fixed", "s"), ("kf", "D"), ("sm", "P")):
            self.se[key] = self.axe.scatter([], [], s=14, c=COL[key], marker=mk, alpha=0.8, label=names[key])
        self.axe.legend(loc="upper left", ncol=4, fontsize=7.5)
        allerr = np.concatenate([e for e in self.err.values() if len(e)] or [np.array([1.0])])
        self.axe.set_ylim(max(allerr.min() * 0.5, 0.01), allerr.max() * 2)
        (self.cursor_e,) = self.axe.plot([], [], color="k", lw=0.8, alpha=0.6)
        self.txt = self.axt.text(0, 1, "", va="top", ha="left", fontsize=8.5, family="monospace",
                                 transform=self.axt.transAxes)
        self.draw(self.n - 1)

    def draw(self, k):
        self.cur = k
        x = self.idxs[:k + 1]
        for ai in range(3):
            for key in ("chain", "fixed", "kf", "sm"):
                self.lines[(key, ai)].set_data(x, self.V[key][:k + 1, ai])
            m = self.anc_k <= k
            self.lines[("anc", ai)].set_data(self.idxs[self.anc_k[m]] if len(self.anc_k) else [],
                                             self.anc_v[m, ai] if len(self.anc_k) else [])
        cur_idx = self.idxs[k]
        for key, sc in self.sc.items():
            r = self.rows[key]
            m = r[:, 0] <= cur_idx if len(r) else np.zeros(0, bool)
            sc.set_offsets(r[m][:, :2] if len(r) else np.zeros((0, 2)))
        self.cursor_g.set_data([cur_idx, cur_idx], [self.idxs[0] - 2, self.idxs[-1] + 2])
        self.l_sig.set_data(x, self.sig[:k + 1])
        self.l_sigc.set_data(x, self.sig_chain[:k + 1])
        self.l_hops.set_data(x, np.maximum(self.hops[:k + 1], 0.8))
        self.l_hopsc.set_data(x, np.maximum(np.arange(k + 1), 0.8))
        for key, sc in self.se.items():
            m = self.cl_k <= k
            sc.set_offsets(np.c_[self.idxs[self.cl_k[m]], self.err[key][m]] if m.any() else np.zeros((0, 2)))
        lo, hi = self.axe.get_ylim()
        self.cursor_e.set_data([cur_idx, cur_idx], [lo, hi])
        self._thumbs(k)
        self._text(k)
        self.fig.canvas.draw_idle()

    def _thumbs(self, k):
        lg = self.tr.log[k]
        used = sorted([c for c in lg["cands"] if c["used"]], key=lambda c: -c["w"])
        refs = [c for c in used if c["kind"] != "prev"][:1] + [c for c in used if c["kind"] == "prev"][:1]
        for a in self.axi:
            a.clear(); a.set_xticks([]); a.set_yticks([])
        self.axi[0].imshow(self.imgs[k], cmap="gray", vmin=0, vmax=255)
        self.axi[0].set_title(f"image {self.idxs[k]} (courante)", fontsize=8)
        pos = {int(i): n for n, i in enumerate(self.idxs)}
        for a, c in zip(self.axi[1:], refs):
            a.imshow(self.imgs[pos[c["ref"]]], cmap="gray", vmin=0, vmax=255)
            a.set_title(f"réf. {dict(kf='clé', prev='préc.', reloc='RELOC')[c['kind']]} {c['ref']} (poids {c['w']:.2f})", fontsize=8)
        for a in self.axi[1 + len(refs):]:
            a.set_title("(aucune référence retenue)", fontsize=8)

    def _text(self, k):
        lg = self.tr.log[k]
        lines = [f"image {self.idxs[k]}", f"banque : {lg.get('n_bank', 1)} images clés",
                 f"σ ≈ {lg['sigma']:.2f}°   sauts ≈ {lg['hops']:.1f}",
                 f"rot. depuis l'origine : {np.degrees(np.linalg.norm(em.rotvec(self.tr.R[k]))):.1f}°", ""]
        for c in lg["cands"]:
            tag = "ok " if c["ok"] and c["used"] else ("REJ" if c["ok"] else "n/a")
            lines.append(f"{c['kind']:<4}{c['ref']:>4} {tag} c={c['cr']:.3f} σ={c['sig']:.2f} Δ={c.get('dev', 0):.1f}°")
        if lg["new_kf"]:
            lines.append("→ nouvelle image clé")
        self.txt.set_text("\n".join(lines))


# ---------------------------------------------------------------------------------------------
# Programme principal
# ---------------------------------------------------------------------------------------------
def report(names, errs, cl, evals):
    lag = np.array([k - j for j, k, _ in cl])
    print(f"\n{len(cl)} fermetures ; erreur d'orientation relative (°)")
    print(f"{'méthode':<28}{'RMS':>8}{'méd.':>8}{'max':>8}   lag15-40   lag40-100   lag>100   évals/image")
    for key, label in names:
        e = errs[key]
        if not len(e):
            continue
        cols = []
        for a, b in ((15, 40), (40, 100), (100, 10 ** 6)):
            m = (lag >= a) & (lag < b)
            cols.append(f"{np.sqrt(np.mean(e[m] ** 2)):9.1f}" if m.any() else f"{'-':>9}")
        print(f"{label:<28}{np.sqrt(np.mean(e ** 2)):8.2f}{np.median(e):8.2f}{e.max():8.1f}   "
              + "   ".join(cols) + f"   {evals.get(key, 0):9.0f}")


def load_sequence(a):
    files = list_images(a.dossier)
    if a.debut is not None:
        files = [(i, p) for i, p in files if i >= a.debut]
    if a.fin is not None:
        files = [(i, p) for i, p in files if i <= a.fin]
    idxs = [i for i, _ in files]
    return idxs, [load_gray(p) for _, p in files]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dossier", nargs="?")
    ap.add_argument("--simu", action="store_true")
    ap.add_argument("--images", type=int, default=300)
    ap.add_argument("--amplitude", type=float, default=0.3)
    ap.add_argument("--graine", type=int, default=0)
    ap.add_argument("--debut", type=int, default=None)
    ap.add_argument("--fin", type=int, default=None)
    ap.add_argument("--focale", type=float, default=281.0)
    ap.add_argument("--gn4", action="store_true")
    ap.add_argument("--png", default=None, help="enregistre le tableau de bord")
    ap.add_argument("--anim", action="store_true", help="rejoue le chaînage image par image (fenêtre)")
    ap.add_argument("--pas-fermetures", type=int, default=3)
    ap.add_argument("--cache", default=None, help="fichier de cache des fermetures (.pkl)")
    ap.add_argument("--nmax", type=int, default=50, help="images clés mémorisées")
    ap.add_argument("--ncand", type=int, default=4, help="références testées par image (1 précédente + clés)")
    ap.add_argument("--sigma0", type=float, default=0.25, help="bruit d'une estimation (°)")
    ap.add_argument("--mode", choices=("embarque", "libre"), default="embarque",
                    help="embarque : contraintes de la carte (≤ --max-desc descentes, âge borné, a priori) ; libre : sans contrainte")
    ap.add_argument("--age-max", type=int, default=100, help="[embarque] âge maximal d'une image clé (images) : 50 ou 100")
    ap.add_argument("--max-desc", type=int, default=4, help="[embarque] descentes de gradient complètes sur images clés par image")
    ap.add_argument("--no-prior-grid", action="store_true", help="[embarque] grille initiale non centrée sur les a priori")
    ap.add_argument("--no-div-prior", action="store_true", help="[embarque] pas de zoom initial prédit par les zooms passés")
    ap.add_argument("--rapide", type=float, default=-1.0, metavar="SEUIL",
                    help="[embarque] estimation 1 image : mini-grille a priori seule si coût normalisé ≤ SEUIL (ex. 0.02) ; -1 = désactivé")
    ap.add_argument("--adaptatif", action="store_true", help="[embarque] 1 seule image clé testée quand l'incertitude est < 1,5°")
    ap.add_argument("--vol", action="store_true", help="vol simulé avec avance continue (zoom), vérité connue")
    ap.add_argument("--zoom", type=float, default=0.003, help="[--vol] zoom par image (avance / distance)")
    ap.add_argument("--derive", type=float, default=0.0, help="[--vol] dérive de lacet (°/image)")
    a = ap.parse_args()
    vc.GN_FULL = a.gn4

    zt = None
    if a.vol:
        import tracker_embarque as te
        imgs, truth, zt = te.simulate_flight(a.graine, a.images, a.focale, a.amplitude, a.zoom, a.derive)
        idxs = list(range(len(imgs)))
    elif a.simu:
        imgs, truth = em.simulate(a.graine, a.images, a.focale, a.amplitude)
        idxs = list(range(len(imgs)))
    elif a.dossier and os.path.isdir(a.dossier):
        idxs, imgs = load_sequence(a)
        truth = None
    else:
        ap.error("donner un dossier d'images ou --simu")
    print(f"{len(imgs)} images (indices {idxs[0]} à {idxs[-1]})")
    cache = [em.Frame(i) for i in imgs]

    t = time.time()
    chain, _, st1 = em.track(imgs, (1,), a.focale, cache=cache)
    fixed, _, st4 = em.track(imgs, (1, 5, 10, 50), a.focale, cache=cache)
    if a.mode == "embarque":
        import tracker_embarque as te
        tr = te.run_embedded(imgs, idxs, cache, a.focale, nmax=min(max(a.nmax, 20), 50), age_max=a.age_max,
                             max_desc=a.max_desc, prior_grid=not a.no_prior_grid, div_prior=not a.no_div_prior,
                             fast_cr=a.rapide, adaptive=a.adaptatif, s0=a.sigma0)
    else:
        tr = run_keyframes(imgs, idxs, cache, a.focale, nmax=a.nmax, ncand=a.ncand, s0=a.sigma0)
    print(f"suivi terminé en {time.time() - t:.0f} s ; images clés créées : {sum(l['new_kf'] for l in tr.log)}")
    t = time.time()
    smooth = smooth_graph(tr)
    print(f"lissage global en {time.time() - t:.0f} s")
    evals = {"chain": st1["evals"], "fixed": st4["evals"], "kf": tr.evals / (len(imgs) - 1), "sm": tr.evals / (len(imgs) - 1)}

    if truth is not None:
        errs = {k: np.array([em.angle_deg(x, y) for x, y in zip(R, truth)])
                for k, R in (("chain", chain), ("fixed", fixed), ("kf", tr.R), ("sm", smooth))}
        print("\nerreur absolue vs vérité simulée (°)")
        for k, lab in (("chain", "chaînage 1 image"), ("fixed", "références fixes"), ("kf", "images clés"), ("sm", "lissage global")):
            e = errs[k]
            print(f"{lab:<24} RMS {np.sqrt(np.mean(e ** 2)):7.2f}  finale {e[-1]:7.2f}  max {e.max():7.2f}")
        closures = [(j, k, truth[k] @ truth[j].T) for k in range(50, len(imgs), 5) for j in range(0, k - 40, 20)]
        anchors = {k: truth[k] for k in range(5, len(imgs), 10)}
    else:
        if a.cache and os.path.exists(a.cache):
            closures = pickle.load(open(a.cache, "rb"))
        else:
            print("recherche des fermetures (OpenCV, quelques minutes)…")
            closures = find_closures(imgs, cache, a.focale, step=a.pas_fermetures)
            if a.cache:
                pickle.dump(closures, open(a.cache, "wb"))
        anchors = anchors_to_origin(imgs, cache, a.focale)
        print(f"{len(anchors)} images recalées directement sur la première")

    names = [("chain", "chaînage 1 image"), ("fixed", "références fixes 1+5+10+50"), ("kf", "images clés (consensus)"),
             ("sm", "+ lissage global (graphe)")]
    errs = {}
    for key, R in (("chain", chain), ("fixed", fixed), ("kf", tr.R), ("sm", smooth)):
        errs[key] = np.array([em.angle_deg(R[k] @ R[j].T, Rc) for j, k, Rc in closures])
    report(names, errs, closures, evals)
    if anchors:
        ks = np.array(sorted(anchors))
        print("\nancrage vers la première image : erreur d'orientation absolue (°) aux images ancrées")
        for key, R in (("chain", chain), ("fixed", fixed), ("kf", tr.R), ("sm", smooth)):
            e = np.array([em.angle_deg(R[k], anchors[k]) for k in ks])
            print(f"{dict(names)[key]:<28} RMS {np.sqrt(np.mean(e ** 2)):7.2f}  max {e.max():7.1f}  ({len(ks)} images)")

    import matplotlib
    if a.png and not a.anim:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    if a.mode == "embarque":
        import tracker_embarque as te
        te.print_budget(tr, evals["chain"], a.max_desc)
        bf = te.budget_figure(tr, evals["chain"], a.max_desc, a.age_max, zt)
        if a.png:
            bf.savefig(os.path.splitext(a.png)[0] + "_budget.png", dpi=110)
            print("enregistré :", os.path.splitext(a.png)[0] + "_budget.png")
    dash = Dashboard(idxs, imgs, tr, chain, fixed, smooth, closures, anchors)
    if a.png:
        dash.draw(len(imgs) - 1)
        dash.fig.savefig(a.png, dpi=110)
        print("enregistré :", a.png)
    if a.anim:
        from matplotlib.animation import FuncAnimation
        state = {"k": 1, "pause": False}

        def upd(_):
            if not state["pause"]:
                state["k"] = min(state["k"] + 1, len(imgs) - 1)
                dash.draw(state["k"])

        def key(ev):
            if ev.key == " ":
                state["pause"] = not state["pause"]
            elif ev.key == "right":
                state["k"] = min(state["k"] + 1, len(imgs) - 1); dash.draw(state["k"])
            elif ev.key == "left":
                state["k"] = max(state["k"] - 1, 1); dash.draw(state["k"])
            elif ev.key == "q":
                plt.close("all")

        dash.fig.canvas.mpl_connect("key_press_event", key)
        dash.draw(1)
        _ = FuncAnimation(dash.fig, upd, interval=120, cache_frame_data=False)
        print("espace : pause, ← → : image par image, q : quitter")
        plt.show()
    elif not a.png:
        plt.show()


if __name__ == "__main__":
    main()
