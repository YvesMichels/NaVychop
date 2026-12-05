# -*- coding: utf-8 -*-
"""
Banc d'étude de l'estimateur de mouvement Navychop sur des séries img_XXXXX.png (320x240).

  python etude_vision.py DOSSIER                      interface animée
  python etude_vision.py DOSSIER --batch              toutes les paires -> CSV + synthèse
  python etude_vision.py DOSSIER --batch --pires 20   + tableaux de bord des 20 pires paires

Touches (interface) :
  espace pause / reprise      . une itération (en pause)
  flèche droite ou n : paire suivante          flèche gauche ou p : précédente
  r rejouer      a enchaînement automatique    + / - vitesse
  e enregistrer la vue en PNG                  q quitter
"""

import argparse
import csv
import os
import re
import sys
import time

import numpy as np
import matplotlib

import vision_core as vc
import vision_diag as vd

NAME_RE = re.compile(r"^img_(\d+)\.png$", re.IGNORECASE)


# ---------------------------------------------------------------------------
# Données
# ---------------------------------------------------------------------------
def list_images(folder):
    """-> [(indice, chemin)] trié par indice."""
    out = []
    for name in os.listdir(folder):
        m = NAME_RE.match(name)
        if m:
            out.append((int(m.group(1)), os.path.join(folder, name)))
    out.sort()
    return out


def load_gray(path):
    import cv2
    data = np.fromfile(path, np.uint8)                # accepte les chemins accentués
    img = cv2.imdecode(data, cv2.IMREAD_UNCHANGED)
    if img is None:
        raise ValueError(f"image illisible : {path}")
    if img.ndim == 3:
        bgr = img[:, :, :3]
        if np.array_equal(bgr[:, :, 0], bgr[:, :, 1]) and np.array_equal(bgr[:, :, 1], bgr[:, :, 2]):
            img = bgr[:, :, 0]
        else:
            print(f"ATTENTION {os.path.basename(path)} : image couleur convertie (non bit exact)")
            img = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    if img.dtype != np.uint8 or img.shape != (vc.IDIM, vc.JDIM):
        raise ValueError(f"{path} : attendu 8 bits {vc.JDIM}x{vc.IDIM}, reçu {img.dtype} {img.shape}")
    return np.ascontiguousarray(img)


class Sequence:
    def __init__(self, folder, use_gn=True, skip_gaps=False):
        self.files = list_images(folder)
        if len(self.files) < 2:
            sys.exit(f"Moins de deux images img_XXXXX.png dans {folder}")
        self.use_gn = use_gn
        self.pairs = [k for k in range(1, len(self.files))
                      if not (skip_gaps and self.files[k][0] - self.files[k - 1][0] > 1)]
        if not self.pairs:
            sys.exit("Aucune paire d'indices consécutifs.")
        self._cache = {}

    def image(self, k):
        if k not in self._cache:
            img = load_gray(self.files[k][1])
            self._cache[k] = (img, vd.image_stats(img))
            for old in list(self._cache):
                if abs(old - k) > 3:
                    del self._cache[old]
        return self._cache[k]

    def compute(self, n):
        """Paire n : référence = image précédente disponible, comme dans loop()."""
        k = self.pairs[n]
        prev, s0 = self.image(k - 1)
        cur, s1 = self.image(k)
        mod = vc.VisionModule(self.use_gn)
        conv = vc.gaussian_blur_9x9(prev)
        mod.points_ref = vc.extract_points(vc.norme_gradient_L1(conv), conv)
        mod.points_ref_red = vc.extract_points_red(vc.gaussian_blur_7x7(vc.red_image(prev)))
        mod.has_ref = True
        mod.frame_id = self.files[k][0]
        res = mod.process(cur)
        d = vd.analyse_pair(prev, cur, res, s0, s1)
        return {"n": n, "i0": self.files[k - 1][0], "i1": self.files[k][0],
                "saut": self.files[k][0] - self.files[k - 1][0] - 1,
                "prev": prev, "cur": cur, "s0": s0, "s1": s1, "res": res, "d": d}


# ---------------------------------------------------------------------------
# Ligne de résultats
# ---------------------------------------------------------------------------
def row_of(r):
    res, d, s1 = r["res"], r["d"], r["s1"]
    tx, ty, th, dv = res["p_full"].as_float()
    gtx, gty, gth, _ = res["p_grid"].as_float()
    rtx, rty, rth, _ = res["p_red"].as_float()
    ref, ph, q = d["ref"], d["photo"], res["q"]
    rp = ref["params"] if ref["ok"] else (np.nan,) * 4
    nr = ref.get("non_rigide") if ref["ok"] else None
    g = lambda dic, key: dic.get(key, np.nan) if dic else np.nan
    row = {
        "img_prec": r["i0"], "img": r["i1"], "indices_manquants": r["saut"],
        "diagnostic": d["diagnostic"], "drapeaux": ", ".join(d["drapeaux"]),
        "tx_px": tx, "ty_px": ty, "theta_rad": th, "div": dv,
        "ref_tx_px": rp[0], "ref_ty_px": rp[1], "ref_theta_rad": rp[2], "ref_div": rp[3],
        "ecart_rms_px": d["err_rms"], "ecart_max_px": d["err_max"],
        "ecart_apres_grille_px": d["err_grille"], "ecart_apres_reduit_px": d["err_reduit"],
        "ecart_depart_ref_px": d["err_depuis_ref"],
        "cout_final": d["cout_final"], "cout_depart_ref": d["cout_depuis_ref"],
        "grille_tx_x8": 8 * gtx, "grille_ty_x8": 8 * gty, "grille_theta": gth,
        "reduit_tx_x8": 8 * rtx, "reduit_ty_x8": 8 * rty, "reduit_theta": rth,
        "unicite_grille": res["uniq_q8"] / 256.0,
        "iter_reduit": len(res["traj_red"]) - 1, "iter_plein": len(res["traj_full"]) - 1,
        "converge": q["converged"] if q else np.nan,
        "points_valides": q["n_valid"] if q else res["traj_full"][-1]["n"],
        "cout_norm": min(q["cost_norm_q8"], 65535) / float(1 << vc.COST_NORM_BITS) if q else np.nan,
        "h_tx": q["h_tx"] if q else np.nan, "h_ty": q["h_ty"] if q else np.nan,
        "gain_algo": q["gain_q8"] / 256.0 if q else np.nan,
        "offset_algo": q["offset_q4"] / 16.0 if q else np.nan,
        "residus_satures_pct": d["outliers_pct"], "points_gradient_faible_pct": d["points_faibles_pct"],
        "gain_image": g(ph, "a"), "offset_image": g(ph, "b"),
        "residu_recalage": g(ph, "residu_mad"), "non_linearite_tonale": g(ph, "non_linearite"),
        "bandes_pct": g(ph, "bandes_pct"), "bandes_periode_lignes": g(ph, "bandes_periode"),
        "bandes_snr": g(ph, "bandes_snr"),
        "moyenne": s1["moyenne"], "ecart_type": s1["ecart_type"],
        "sat_bas_pct": s1["sat_bas_pct"], "sat_haut_pct": s1["sat_haut_pct"],
        "niveaux_absents": s1["niveaux_absents"],
        "nettete": s1["nettete_lap"], "ratio_nettete": d["ratio_nettete"],
        "flou_x": s1["flou_x"], "flou_y": s1["flou_y"],
        "anisotropie": s1["anisotropie"], "angle_flou_deg": s1["angle_flou_deg"],
        "ref_coins": ref["n_coins"], "ref_inliers": ref["n_inliers"],
        "residu_similitude_px": g(nr, "res_sim"), "residu_affine_px": g(nr, "res_aff"),
        "residu_ligne_px": g(nr, "res_ligne"), "deformation_px": g(nr, "deformation_px"),
        "cisaillement_px": g(nr, "cisaillement_px"), "etirement_vert_px": g(nr, "etirement_vert_px"),
        "debordements_int32": res["overflows"],
    }
    if res["q"] is not None and "cost_norm_q8" in res["q"]:
        for key, val in vc.frame_v2_fields(res).items():
            row["trame_" + key] = val
    return row


def fmt(v, dec):
    if isinstance(v, (float, np.floating)):
        if not np.isfinite(v):
            return ""
        return f"{v:.5g}".replace(".", dec)
    return v


def write_csv(path, rows, point):
    sep, dec = (",", ".") if point else (";", ",")
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f, delimiter=sep)
        w.writerow(rows[0].keys())
        for r in rows:
            w.writerow([fmt(v, dec) for v in r.values()])


# ---------------------------------------------------------------------------
# Tableau de bord
# ---------------------------------------------------------------------------
class Dashboard:
    def __init__(self, plt):
        self.plt = plt
        self.fig = plt.figure(figsize=(18, 10))
        self.artists = []
        self.bg = None
        self.history = {}
        self.fig.canvas.mpl_connect("draw_event", self._on_draw)

    # ---- animation par « blitting » : seul ce qui bouge est redessiné
    def _on_draw(self, _evt):
        if self.artists and self.artists[0].get_animated():
            self.bg = self.fig.canvas.copy_from_bbox(self.fig.bbox)
            for a in self.artists:
                self.fig.draw_artist(a)

    def blit(self):
        c = self.fig.canvas
        if self.bg is None:
            c.draw()
        else:
            c.restore_region(self.bg)
            for a in self.artists:
                self.fig.draw_artist(a)
            c.blit(self.fig.bbox)
        c.flush_events()

    def build(self, r, animate):
        fig = self.fig
        fig.clear()
        self.artists, self.bg = [], None
        self.r = r
        res, d = r["res"], r["d"]
        ref, ph = d["ref"], d["photo"]
        gs = fig.add_gridspec(3, 20, left=0.035, right=0.97, top=0.93, bottom=0.05, hspace=0.35, wspace=1.6)
        title = (f"paire {r['i0']:05d} → {r['i1']:05d}"
                 + (f"   ({r['saut']} indice(s) manquant(s))" if r["saut"] else "")
                 + f"   |   {d['diagnostic']}"
                 + (f"   |   {', '.join(d['drapeaux'])}" if d["drapeaux"] else ""))
        color = "darkgreen" if d["diagnostic"] == "OK" else ("darkred" if d["diagnostic"].startswith("échec") else "black")
        fig.suptitle(title, fontsize=11, color=color)

        pts = vd.points_raw(res["points_ref"])
        self.pts = pts

        # ---- images
        ax = fig.add_subplot(gs[0, 0:5])
        ax.imshow(r["prev"], cmap="gray", vmin=0, vmax=255)
        _, _, _, grad = vc.unpack_points(res["points_ref"])
        ax.scatter(pts[:, 0], pts[:, 1], c=np.where(grad > 5, "lime", "orange"), s=5)
        ax.set_title("référence : points (orange = gradient ≤ 5)", fontsize=9)
        ax.axis("off")

        ax = fig.add_subplot(gs[0, 5:10])
        ax.imshow(r["cur"], cmap="gray", vmin=0, vmax=255)
        if ref["ok"]:
            q = vd.apply_matrix(ref["m"], pts)
            ax.plot(q[:, 0], q[:, 1], "+", color="cyan", ms=4, mew=0.7)
        resid = np.zeros(len(pts))
        resid[d["idx_valides"]] = np.abs(d["residus"])
        self.pt_cur = ax.scatter(pts[:, 0], pts[:, 1], c=resid, cmap="autumn_r", vmin=0, vmax=20, s=6)
        ax.set_xlim(-0.5, 319.5)
        ax.set_ylim(239.5, -0.5)
        ax.set_title("courante : points algo (jaune → rouge = résidu), + cyan = référence", fontsize=9)
        ax.axis("off")
        self.artists.append(self.pt_cur)

        ax = fig.add_subplot(gs[0, 10:15])
        if "diff" in ph:
            ax.imshow(ph["diff"], cmap="RdBu_r", vmin=-40, vmax=40)
            ax.set_title(f"différence après recalage {'référence' if ref['ok'] else 'algo'} et gain/offset", fontsize=9)
        ax.axis("off")

        ax = fig.add_subplot(gs[0, 15:20])
        ax.plot(r["s0"]["hist"], color="tab:blue", lw=0.8, label="préc.")
        ax.plot(r["s1"]["hist"], color="tab:red", lw=0.8, label="cour.")
        ax.set_yticks([])
        ax.set_xlim(0, 255)
        ax.set_title("histogrammes et courbe tonale (noir)", fontsize=9)
        ax.legend(fontsize=7, loc="upper left")
        if ph.get("tone_x") is not None and len(ph.get("tone_x", [])):
            a2 = ax.twinx()
            a2.plot(ph["tone_x"], ph["tone_y"], "k.-", lw=0.8, ms=3)
            a2.plot([0, 255], [0, 255], ":", color="gray", lw=0.8)
            a2.set_ylim(0, 255)
            a2.tick_params(labelsize=7)
        ax.tick_params(labelsize=7)

        # ---- surfaces de coût et trajectoires
        self.line_red = self._surface(fig.add_subplot(gs[1, 0:5]), res, "red")
        self.line_full = self._surface(fig.add_subplot(gs[1, 5:10]), res, "full")

        # ---- coût et paramètres par itération (en pixels pleine échelle)
        n_red = len(res["traj_red"])
        traj = res["traj_red"] + res["traj_full"]
        self.n_red, self.n_tot = n_red, len(traj)
        it = np.arange(len(traj))
        cost = np.array([t["cost"] for t in traj], float) / 1024.0
        tx = np.array([t["tx"] / 65536.0 * (8 if k < n_red else 1) for k, t in enumerate(traj)])
        ty = np.array([t["ty"] / 65536.0 * (8 if k < n_red else 1) for k, t in enumerate(traj)])
        th = np.array([t["theta"] / 65536.0 for t in traj])
        nv = np.array([t["n"] for t in traj])
        self.series = (it, cost, tx, ty, th)

        ax = fig.add_subplot(gs[1, 10:15])
        ax.semilogy(it, np.maximum(cost, 1e-2), color="0.8")
        ln_c, = ax.semilogy([], [], "k.-", ms=4)
        ax.axvline(n_red - 0.5, color="gray", ls="--", lw=0.8)
        a2 = ax.twinx()
        a2.plot(it, nv, color="tab:green", lw=0.7, alpha=0.6)
        a2.set_ylim(0, 280)
        a2.tick_params(labelsize=7, colors="tab:green")
        ax.set_title("coût moyen (noir), points valides (vert) | 40x30 puis 320x240", fontsize=9)
        ax.tick_params(labelsize=7)

        ax = fig.add_subplot(gs[1, 15:20])
        ax.plot(it, tx, color="tab:blue", alpha=0.2)
        ax.plot(it, ty, color="tab:orange", alpha=0.2)
        ln_x, = ax.plot([], [], ".-", color="tab:blue", ms=4, label="tx (px)")
        ln_y, = ax.plot([], [], ".-", color="tab:orange", ms=4, label="ty (px)")
        if ref["ok"]:
            ax.axhline(ref["params"][0], color="tab:blue", ls=":")
            ax.axhline(ref["params"][1], color="tab:orange", ls=":")
        ax.axvline(n_red - 0.5, color="gray", ls="--", lw=0.8)
        a2 = ax.twinx()
        a2.plot(it, th, color="tab:purple", alpha=0.2)
        ln_t, = a2.plot([], [], ".-", color="tab:purple", ms=3)
        if ref["ok"]:
            a2.axhline(ref["params"][2], color="tab:purple", ls=":")
        a2.tick_params(labelsize=7, colors="tab:purple")
        ax.legend(fontsize=7, loc="best")
        ax.set_title("paramètres ; theta (violet, rad) ; pointillés = référence", fontsize=9)
        ax.tick_params(labelsize=7)
        self.ln_series = (ln_c, ln_x, ln_y, ln_t)
        self.artists += [self.line_red[0], self.line_red[1], self.line_full[0], self.line_full[1],
                         ln_c, ln_x, ln_y, ln_t]

        # ---- recherche exhaustive : 5 cartes 5x5
        grid = res["grid"].astype(float)
        grid[res["grid"] == vc.UINT32_MAX] = np.nan
        grid /= 1024.0
        sub = gs[2, 0:9].subgridspec(1, 5, wspace=0.08)
        vmin, vmax = np.nanmin(grid) if np.isfinite(grid).any() else 0, np.nanpercentile(grid, 95) if np.isfinite(grid).any() else 1
        bk, by, bx = np.unravel_index(max(res["grid_best"], 0), (5, 5, 5))
        for k in range(5):
            ax = fig.add_subplot(sub[0, k])
            ax.imshow(grid[k], cmap="viridis_r", vmin=vmin, vmax=max(vmax, vmin + 1), extent=(-40, 40, 40, -40))
            ax.set_title(f"θ={vc.THETA_VALS[k] / 65536:+.1f}", fontsize=8)
            ax.set_xticks([-32, 0, 32])
            ax.set_yticks([-32, 0, 32] if k == 0 else [])
            ax.tick_params(labelsize=7)
            if k == bk:
                ax.plot(vc.T_VALS[bx] * 8, vc.T_VALS[by] * 8, "rs", mfc="none", ms=11, mew=2)
            if ref["ok"] and k == int(np.argmin([abs(t / 65536 - ref["params"][2]) for t in vc.THETA_VALS])):
                ax.plot(*np.clip(ref["params"][:2], -39, 39), "wx", ms=9, mew=2)
            if k == 2:
                ax.set_xlabel(f"recherche exhaustive (tx, ty en px QVGA) ; carré rouge = choisi ; x blanc = référence ; unicité {res['uniq_q8'] / 256:.2f}", fontsize=8)

        # ---- bandes et lignes
        ax = fig.add_subplot(gs[2, 9:12])
        if "profil_lignes" in ph:
            ax.plot(100 * ph["profil_lignes"], np.arange(240), "k", lw=0.8)
            ax.set_title(f"bandes : {ph['bandes_pct']:.1f} % / {ph['bandes_periode']:.0f} l. (SNR {ph['bandes_snr']:.0f})", fontsize=8)
        ax.set_ylim(239, 0)
        ax.set_xlabel("rapport cour./préc. − 1 (%)", fontsize=7)
        ax.tick_params(labelsize=7)

        ax = fig.add_subplot(gs[2, 12:14])
        nr = ref.get("non_rigide")
        if nr is not None and ref["ok"]:
            yy = np.arange(8) * 30 + 15
            ax.plot(nr["bandes_lignes"][:, 0], yy, "o-", ms=3, label="dx")
            ax.plot(nr["bandes_lignes"][:, 1], yy, "o-", ms=3, label="dy")
            ax.axvline(0, color="gray", lw=0.6)
            ax.legend(fontsize=7)
        ax.set_ylim(239, 0)
        ax.set_title("résidu par ligne (px)", fontsize=8)
        ax.tick_params(labelsize=7)

        ax = fig.add_subplot(gs[2, 14:20])
        ax.axis("off")
        ax.text(0.0, 1.04, self._report(r), family="monospace", fontsize=7.6, va="top", transform=ax.transAxes)

        for a in self.artists:
            a.set_animated(animate)

    def _report(self, r):
        res, d, s0, s1 = r["res"], r["d"], r["s0"], r["s1"]
        ref, ph, q = d["ref"], d["photo"], res["q"]
        tx, ty, th, dv = res["p_full"].as_float()
        L = [f"algo  tx {tx:+7.2f}  ty {ty:+7.2f}  th {th:+.4f}  div {dv:+.4f}"]
        if ref["ok"]:
            a, b, c, e = ref["params"]
            L.append(f"réf.  tx {a:+7.2f}  ty {b:+7.2f}  th {c:+.4f}  div {e:+.4f}")
            L.append(f"écart RMS {d['err_rms']:.2f} px (max {d['err_max']:.2f}) ; grille {d['err_grille']:.1f}, réduit {d['err_reduit']:.1f}")
            L.append(f"départ réf. : écart {d['err_depuis_ref']:.2f} px, coût {d['cout_depuis_ref']:.1f} (algo {d['cout_final']:.1f})")
        else:
            L.append(f"référence non fiable ({ref['n_inliers']} appuis / {ref['n_coins']} coins)")
        if q:
            L.append(f"points {q['n_valid']}  iter {len(res['traj_red']) - 1}+{q['n_iter']}  convergé {q['converged']}  coût norm. {min(q['cost_norm_q8'], 65535) / (1 << vc.COST_NORM_BITS):.5f}")
            L.append(f"h_tx {q['h_tx']}  h_ty {q['h_ty']}  gain {q['gain_q8'] / 256:.3f}  off {q['offset_q4'] / 16:+.1f}")
        L.append(f"résidus > 10 niv. {d['outliers_pct']:.0f} %   débordements int32 {res['overflows']}")
        if ph["valide"]:
            L.append(f"image : gain {ph['a']:.3f} off {ph['b']:+.1f} résidu {ph['residu_mad']:.1f} non-lin. {ph['non_linearite']:.1f}")
        L.append(f"netteté {s0['nettete_lap']:.0f} → {s1['nettete_lap']:.0f}   flou x/y {s1['flou_x']:.2f}/{s1['flou_y']:.2f}")
        L.append(f"anisotropie {s1['anisotropie']:.2f} (dir. flou ? {s1['angle_flou_deg']:.0f}°)")
        L.append(f"moy. {s0['moyenne']:.0f} → {s1['moyenne']:.0f}  σ {s1['ecart_type']:.0f}  sat {s1['sat_bas_pct']:.1f}/{s1['sat_haut_pct']:.1f} %  trous hist. {s1['niveaux_absents']}")
        nr = ref.get("non_rigide")
        if nr and ref["ok"]:
            L.append(f"résidu simil./affine/ligne {nr['res_sim']:.2f}/{nr['res_aff']:.2f}/{nr['res_ligne']:.2f} px")
            L.append(f"cisaillement {nr['cisaillement_px']:+.2f}  étirement vert. {nr['etirement_vert_px']:+.2f} px")
        return "\n".join(L)

    def _surface(self, ax, res, level):
        """Coupe du coût en (tx, ty) à theta et div finaux, avec la trajectoire projetée."""
        ref = res and self.r["d"]["ref"]
        red = level == "red"
        traj = res["traj_red"] if red else res["traj_full"]
        xs = np.array([t["tx"] for t in traj]) / 65536.0
        ys = np.array([t["ty"] for t in traj]) / 65536.0
        allx, ally = list(xs), list(ys)
        rx = ry = None
        if ref["ok"]:
            f = 8.0 if red else 1.0
            rx, ry = ref["params"][0] / f, ref["params"][1] / f
            allx.append(np.clip(rx, -12 if red else -90, 12 if red else 90))
            ally.append(np.clip(ry, -12 if red else -90, 12 if red else 90))
        cx, cy = (min(allx) + max(allx)) / 2, (min(ally) + max(ally)) / 2
        half = max(max(allx) - min(allx), max(ally) - min(ally)) / 2 + (2.0 if red else 8.0)
        half = max(half, 5.0 if red else 12.0)
        n = 49
        gx, gy = np.linspace(cx - half, cx + half, n), np.linspace(cy - half, cy + half, n)
        p = res["p_red"] if red else res["p_full"]
        surf = vd.cost_surface(res["points_ref_red"] if red else res["points_ref"],
                               res["conv_red"] if red else res["conv"], p, 8 if red else 16, gx, gy)
        ext = (gx[0], gx[-1], gy[-1], gy[0])
        ax.imshow(np.log10(surf + 1), extent=ext, cmap="viridis_r", aspect="equal")
        if np.isfinite(surf).sum() > 20:
            ax.contour(gx, gy, np.log10(surf + 1), 10, colors="k", linewidths=0.3, alpha=0.5)
        if red:
            T = [t * 1.0 for t in vc.T_VALS]
            ax.plot(*np.meshgrid(T, T), ".", color="white", ms=3)
        if rx is not None:
            ax.plot(rx, ry, "x", color="cyan", ms=11, mew=2)
        ax.plot(xs[0], ys[0], "o", color="white", ms=7, mec="k")
        ax.set_xlim(gx[0], gx[-1])
        ax.set_ylim(gy[-1], gy[0])
        name = "40x30" if red else "320x240"
        ax.set_title(f"descente {name} : coupe du coût (x cyan = référence)", fontsize=9)
        ax.tick_params(labelsize=7)
        line, = ax.plot([], [], ".-", color="red", lw=1.2, ms=4)
        head, = ax.plot([], [], "o", color="red", mec="white", ms=7)
        line.xy = (xs, ys)
        return line, head

    def set_step(self, k):
        """k = 0 .. n_tot-1 : itérations 40x30 puis 320x240."""
        res = self.r["res"]
        for lines, lo, n in ((self.line_red, 0, self.n_red), (self.line_full, self.n_red, self.n_tot - self.n_red)):
            line, head = lines
            m = min(max(k - lo + 1, 0), n)
            xs, ys = line.xy
            line.set_data(xs[:m], ys[:m])
            head.set_data(xs[m - 1:m], ys[m - 1:m])
        it, cost, tx, ty, th = self.series
        ln_c, ln_x, ln_y, ln_t = self.ln_series
        m = k + 1
        ln_c.set_data(it[:m], np.maximum(cost[:m], 1e-2))
        ln_x.set_data(it[:m], tx[:m])
        ln_y.set_data(it[:m], ty[:m])
        ln_t.set_data(it[:m], th[:m])
        # position des points sur l'image courante à cette itération
        if k < self.n_red:
            t, f = res["traj_red"][k], 8.0
        else:
            t, f = res["traj_full"][k - self.n_red], 1.0
        m_ = vd.sim_matrix(f * t["tx"] / 65536, f * t["ty"] / 65536, t["theta"] / 65536, t["div"] / 65536)
        self.pt_cur.set_offsets(vd.apply_matrix(m_, self.pts))


# ---------------------------------------------------------------------------
# Interface interactive
# ---------------------------------------------------------------------------
def interactive(seq, start, delay, out_dir, auto):
    import matplotlib.pyplot as plt
    for key in list(plt.rcParams):
        if key.startswith("keymap."):
            plt.rcParams[key] = []
    dash = Dashboard(plt)
    st = {"n": start, "k": 0, "pause": False, "auto": auto, "delay": delay,
          "load": True, "step": False, "quit": False}

    def on_key(e):
        key = e.key
        if key == " ":
            st["pause"] = not st["pause"]
        elif key in ("right", "n"):
            st["n"], st["load"] = min(st["n"] + 1, len(seq.pairs) - 1), True
        elif key in ("left", "p"):
            st["n"], st["load"] = max(st["n"] - 1, 0), True
        elif key == ".":
            st["pause"], st["step"] = True, True
        elif key == "r":
            st["k"] = 0
        elif key == "a":
            st["auto"] = not st["auto"]
        elif key == "+":
            st["delay"] = max(st["delay"] / 1.6, 0.005)
        elif key == "-":
            st["delay"] = min(st["delay"] * 1.6, 2.0)
        elif key == "e":
            os.makedirs(out_dir, exist_ok=True)
            path = os.path.join(out_dir, f"vue_{dash.r['i1']:05d}.png")
            state = [a.get_animated() for a in dash.artists]
            for a in dash.artists:
                a.set_animated(False)
            dash.fig.savefig(path, dpi=110)
            for a, s in zip(dash.artists, state):
                a.set_animated(s)
            dash.bg = None
            print("enregistré :", path)
        elif key == "q":
            st["quit"] = True

    dash.fig.canvas.mpl_connect("key_press_event", on_key)
    dash.fig.canvas.mpl_connect("close_event", lambda e: st.update(quit=True))
    plt.show(block=False)
    done_since = None
    while not st["quit"]:
        if st["load"]:
            st["load"] = False
            r = seq.compute(st["n"])
            dash.build(r, animate=True)
            st["k"], done_since = 0, None
            dash.set_step(0)
            dash.fig.canvas.draw()
        last = dash.n_tot - 1
        dash.set_step(min(st["k"], last))
        dash.blit()
        if st["step"]:
            st["step"] = False
            st["k"] = min(st["k"] + 1, last)
        elif not st["pause"]:
            if st["k"] < last:
                st["k"] += 1
                done_since = None
            elif st["auto"] and st["n"] < len(seq.pairs) - 1:
                done_since = done_since or time.time()
                if time.time() - done_since > max(10 * st["delay"], 0.5):
                    st["n"], st["load"] = st["n"] + 1, True
        dash.fig.canvas.start_event_loop(st["delay"])
    plt.close("all")


# ---------------------------------------------------------------------------
# Mode batch et synthèse
# ---------------------------------------------------------------------------
def synthesis(rows, plt, out_dir):
    col = lambda k: np.array([r[k] for r in rows], float)
    diag = [r["diagnostic"] for r in rows]
    n = len(rows)
    ok = np.array([d == "OK" for d in diag])
    judged = np.array([d == "OK" or d.startswith("échec") for d in diag])
    L = [f"Paires analysées : {n}",
         f"Paires avec indices manquants : {int((col('indices_manquants') > 0).sum())}",
         f"Référence exploitable : {int(judged.sum())} / {n}"]
    if judged.any():
        L.append(f"Réussite (écart RMS ≤ {vd.SEUILS['echec_px']} px) : {100 * ok[judged].mean():.1f} % des paires jugées")
    L.append("")
    L.append("Diagnostics :")
    for name in sorted(set(diag), key=lambda s: -diag.count(s)):
        L.append(f"  {diag.count(name):5d}  {name}")
    L.append("")
    L.append("Réussite selon la présence de chaque condition (paires jugées) :")
    L.append(f"  {'condition':<20}{'fréquence':>10}{'avec':>9}{'sans':>9}")
    names = sorted({f for r in rows for f in r["drapeaux"].split(", ") if f} | ({"saut d'indice"} if (col("indices_manquants") > 0).any() else set()))
    for name in names:
        if name == "saut d'indice":
            has = col("indices_manquants") > 0
        else:
            has = np.array([name in r["drapeaux"].split(", ") for r in rows])
        a, b = has & judged, ~has & judged
        pa = f"{100 * ok[a].mean():.0f} %" if a.any() else "-"
        pb = f"{100 * ok[b].mean():.0f} %" if b.any() else "-"
        L.append(f"  {name:<20}{100 * has.mean():>8.0f} %{pa:>9}{pb:>9}")
    L.append("")
    L.append("Médianes :")
    for k in ("ecart_rms_px", "gain_image", "offset_image", "bandes_pct", "bandes_periode_lignes",
              "deformation_px", "nettete", "flou_x", "flou_y", "points_valides", "iter_plein"):
        v = col(k)
        v = v[np.isfinite(v)]
        if v.size:
            L.append(f"  {k:<24}{np.median(v):10.3f}   (10 % {np.percentile(v, 10):.3f} ; 90 % {np.percentile(v, 90):.3f})")
    # indicateurs disponibles À BORD : lesquels séparent les réussites des échecs ?
    groups = [("OK", ok), ("échec", judged & ~ok), ("réf. non fiable", ~judged)]
    L += ["", "Médianes des indicateurs internes de l'algo par groupe (pour choisir une porte de rejet) :",
          "  " + f"{'indicateur':<24}" + "".join(f"{g:>17}" for g, _ in groups)]
    for k in ("cout_norm", "unicite_grille", "points_valides", "iter_plein", "h_tx", "h_ty",
              "residus_satures_pct", "nettete"):
        v = col(k)
        cells = []
        for _, m_ in groups:
            sel = v[m_ & np.isfinite(v)]
            cells.append(f"{np.median(sel):.3g}" if sel.size else "-")
        L.append("  " + f"{k:<24}" + "".join(f"{c:>17}" for c in cells))
    per, snr, amp = col("bandes_periode_lignes"), col("bandes_snr"), col("bandes_pct")
    m = np.isfinite(per) & (snr > vd.SEUILS["bandes_snr"]) & (amp > vd.SEUILS["bandes_pct"])
    if m.sum() >= 5:
        p = np.median(per[m])
        L += ["", f"Bandes nettes sur {int(m.sum())} paires, période médiane {p:.1f} lignes.",
              f"HYPOTHÈSE scintillement 100 Hz : durée d'une ligne ≈ {10000 / p:.0f} µs, lecture des 240 lignes ≈ {2400 / p:.1f} ms."]
    L += ["", "Les seuils sont dans vision_diag.SEUILS. La référence OpenCV n'est pas une vérité terrain.",
          "Une association condition / échec n'établit pas à elle seule la cause."]
    text = "\n".join(L)
    with open(os.path.join(out_dir, "synthese.txt"), "w", encoding="utf-8") as f:
        f.write(text + "\n")
    print("\n" + text)

    x = col("img")
    fig, axs = plt.subplots(7, 1, figsize=(15, 14), sharex=True)
    for ax, comp, label in ((axs[0], "tx", "tx (px)"), (axs[1], "ty", "ty (px)")):
        ax.plot(x, col(f"ref_{comp}_px"), "k.-", lw=0.7, ms=3, label="référence")
        ax.plot(x, col(f"{comp}_px"), "r.", ms=4, label="algo")
        ax.set_ylabel(label)
        ax.legend(fontsize=8)
    axs[2].plot(x, col("ref_theta_rad"), "k.-", lw=0.7, ms=3)
    axs[2].plot(x, col("theta_rad"), "r.", ms=4)
    axs[2].set_ylabel("theta (rad)")
    for k, lab in (("ecart_apres_grille_px", "après grille"), ("ecart_apres_reduit_px", "après 40x30"), ("ecart_rms_px", "final")):
        axs[3].semilogy(x, np.maximum(col(k), 0.05), ".", ms=3, label=lab)
    axs[3].axhline(vd.SEUILS["echec_px"], color="gray", ls="--")
    axs[3].set_ylabel("écart RMS (px)")
    axs[3].legend(fontsize=8)
    axs[4].plot(x, col("nettete"), "k", lw=0.8)
    axs[4].set_ylabel("netteté")
    axs[5].plot(x, col("gain_image"), label="gain mesuré")
    axs[5].plot(x, col("gain_algo"), label="gain algo", lw=0.8)
    axs[5].set_ylabel("gain")
    axs[5].legend(fontsize=8)
    axs[6].plot(x, col("bandes_pct"), label="bandes (%)")
    axs[6].plot(x, col("deformation_px"), label="déformation (px)")
    axs[6].set_ylabel("bandes / déform.")
    axs[6].set_xlabel("indice d'image")
    axs[6].legend(fontsize=8)
    for i in x[col("indices_manquants") > 0]:
        for ax in axs:
            ax.axvline(i, color="orange", alpha=0.25, lw=3)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "synthese.png"), dpi=100)
    plt.close(fig)


def batch(seq, out_dir, save_png, worst, point):
    # Ne pas changer de backend ici : sous Spyder, cela fait échouer %run en fin d'exécution.
    import matplotlib.pyplot as plt
    was_interactive = plt.isinteractive()
    plt.ioff()
    os.makedirs(out_dir, exist_ok=True)
    rows = []
    t0 = time.time()
    dash = Dashboard(plt) if (save_png or worst) else None

    def snapshot(r):
        dash.build(r, animate=False)
        dash.set_step(dash.n_tot - 1)
        dash.fig.savefig(os.path.join(out_dir, f"vue_{r['i1']:05d}.png"), dpi=100)

    for n in range(len(seq.pairs)):
        r = seq.compute(n)
        rows.append(row_of(r))
        if save_png:
            snapshot(r)
        if (n + 1) % 20 == 0 or n + 1 == len(seq.pairs):
            print(f"{n + 1}/{len(seq.pairs)} paires ({time.time() - t0:.0f} s)")
    write_csv(os.path.join(out_dir, "resultats_paires.csv"), rows, point)
    synthesis(rows, plt, out_dir)
    if worst and not save_png:
        err = np.array([r["ecart_rms_px"] for r in rows])
        order = [i for i in np.argsort(-np.nan_to_num(err, nan=-1)) if np.isfinite(err[i])][:worst]
        for i in order:
            snapshot(seq.compute(int(i)))
    if dash is not None:
        plt.close(dash.fig)
    if was_interactive:
        plt.ion()
    print(f"\nRésultats dans : {os.path.abspath(out_dir)}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dossier", help="dossier contenant les img_XXXXX.png")
    ap.add_argument("--batch", action="store_true", help="traite tout sans interface")
    ap.add_argument("--sortie", help="dossier de sortie (défaut : DOSSIER/etude)")
    ap.add_argument("--debut", type=int, help="indice de la première image courante affichée")
    ap.add_argument("--delai", type=float, default=0.05, help="secondes par itération animée")
    ap.add_argument("--auto", action="store_true", help="enchaîne les paires")
    ap.add_argument("--signe", action="store_true", help="USE_GN_DIAG = 0 (ancienne descente par le signe)")
    ap.add_argument("--ignorer-sauts", action="store_true", help="écarte les paires à indices non consécutifs")
    ap.add_argument("--png", action="store_true", help="batch : une vue PNG par paire")
    ap.add_argument("--pires", type=int, default=0, help="batch : vues PNG des N plus grands écarts")
    ap.add_argument("--csv-point", action="store_true", help="CSV avec virgule séparatrice et point décimal")
    ap.add_argument("--gn4", action="store_true", help="descente avec système 4x4 complet (GN_FULL = 1)")
    a = ap.parse_args()
    vc.GN_FULL = a.gn4
    seq = Sequence(a.dossier, use_gn=not a.signe, skip_gaps=a.ignorer_sauts)
    out = a.sortie or os.path.join(a.dossier, "etude_signe" if a.signe else "etude_gn4" if a.gn4 else "etude")
    print(f"{len(seq.files)} images, {len(seq.pairs)} paires")
    if a.batch:
        batch(seq, out, a.png, a.pires, a.csv_point)
    else:
        start = 0
        if a.debut is not None:
            start = next((n for n, k in enumerate(seq.pairs) if seq.files[k][0] >= a.debut), len(seq.pairs) - 1)
        interactive(seq, start, a.delai, out, a.auto)


if __name__ == "__main__":
    main()
