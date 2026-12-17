# -*- coding: utf-8 -*-
"""
Gain d'une estimation multi-références (1, 5, 10, 50 trames) pour le suivi d'orientation.

  python etude_multiref.py DOSSIER          sur vos images (dérive jugée par fermeture)
  python etude_multiref.py --simu           séquences synthétiques à orientation connue

Principe (causal, transposable à bord) :
  * référence 1 trame : algorithme inchangé (recherche exhaustive + descentes) ;
  * références plus anciennes : seuls leurs POINTS sont mémorisés, pas de grille,
    descentes initialisées par la prédiction ;
  * fusion pondérée par la qualité, avec rejet des désaccords.
L'orientation est une matrice de rotation 3x3 : tx, ty -> lacet/tangage (focale), theta -> roulis.

Fermeture (images réelles) : si une image tardive revoit la scène d'une image ancienne, on les
recale directement (sans accumulation) et on compare à l'orientation accumulée. Faire revenir
la caméra plusieurs fois à son orientation de départ.
"""

import argparse
import os

import numpy as np
import cv2
import matplotlib.pyplot as plt

import vision_core as vc
import vision_diag as vd
from etude_vision import list_images, load_gray

C = (160.0, 120.0)           # point principal supposé


# ---------------- rotations ----------------------------------------------------
def rodrigues(v):
    return cv2.Rodrigues(np.asarray(v, np.float64))[0]


def rotvec(R):
    return cv2.Rodrigues(R)[0].ravel()


def ortho(R):
    """Réorthonormalise (évite l'amplification des erreurs d'arrondi)."""
    U, _, Vt = np.linalg.svd(R)
    return U @ Vt


def align_z(b):
    """Rotation minimale amenant l'axe optique sur le rayon b."""
    b = b / np.linalg.norm(b)
    axis = np.array([-b[1], b[0], 0.0])
    s = np.linalg.norm(axis)
    return rodrigues(axis / s * np.arctan2(s, b[2])) if s > 1e-12 else np.eye(3)


# grille couvrant la zone des points de référence (pixels bruts)
GRID = np.array([(x, y) for y in np.linspace(16, 224, 8) for x in np.linspace(16, 304, 10)])


def _rays(p, f):
    r = np.c_[(p[:, 0] - C[0]) / f, (p[:, 1] - C[1]) / f, np.ones(len(p))]
    return r / np.linalg.norm(r, axis=1, keepdims=True)


def rot_from_params(p, f):
    """Rotation 3D (Kabsch) la plus proche du champ de déplacement mesuré par la similitude.
    Évite le biais de perspective qu'aurait la conversion directe tx -> atan(tx / f)."""
    tx, ty, th, _ = vd.matrix_to_params(vd.algo_matrix(p), vp=C)     # le zoom (avance) est centré sur le point principal
    q = vd.apply_matrix(vd.sim_matrix(tx, ty, th, 0.0, vp=C), GRID)  # on le retire : il n'est pas une rotation
    U, _, Vt = np.linalg.svd(_rays(q, f).T @ _rays(GRID, f))
    return U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt


def params_from_rot(R, f):
    """Similitude la plus proche d'une rotation : initialisation de la descente."""
    r = _rays(GRID, f) @ R.T
    q = np.c_[C[0] + f * r[:, 0] / r[:, 2], C[1] + f * r[:, 1] / r[:, 2]]
    x, y = (GRID - vd.VP_RAW).T
    o, z = np.ones_like(x), np.zeros_like(x)
    A = np.vstack([np.c_[x, -y, o, z], np.c_[y, x, z, o]])
    a, b, tx, ty = np.linalg.lstsq(A, np.r_[q[:, 0] - vd.VP_RAW[0], q[:, 1] - vd.VP_RAW[1]], rcond=None)[0]
    return vc.Params(vc.VP_FULL, int(tx * 65536), int(ty * 65536), int(np.arctan2(b, a) * 65536),
                     int((np.hypot(a, b) - 1) * 65536))


def angle_deg(Ra, Rb):
    return float(np.degrees(np.linalg.norm(rotvec(Ra @ Rb.T))))


# ---------------- estimation ---------------------------------------------------
class Frame:
    def __init__(self, img):
        self.conv_red = vc.gaussian_blur_7x7(vc.red_image(img))
        self.conv = vc.gaussian_blur_9x9(img)
        self.pts_red = vc.extract_points_red(self.conv_red)
        self.pts = vc.extract_points(vc.norme_gradient_L1(self.conv), self.conv)


def estimate(ref, cur, init=None):
    """init=None : algorithme d'origine ; sinon descentes initialisées, sans grille.
    Retourne (params, qualité, évaluations de points)."""
    p = vc.Params(vc.VP_RED)
    evals = 0
    if init is None:
        vc.exhaustive_init_ex(ref.pts_red, cur.conv_red, p)
        evals += 125 * 102
    else:
        p.tx, p.ty, p.theta, p.div = init.tx >> 3, init.ty >> 3, init.theta, init.div
    traj, _ = vc.optim_gn_diag_q16(cur.conv_red, ref.pts_red, p, 30, 4, quality=False)
    evals += (len(traj) + 1) * vc.MAX_POINTS_R
    p.tx, p.ty, p.vp_x, p.vp_y = p.tx << 3, p.ty << 3, vc.VP_FULL[0], vc.VP_FULL[1]
    traj, q = vc.optim_gn_diag_q16(cur.conv, ref.pts, p, 30, 7)
    evals += (len(traj) + 2) * vc.MAX_POINTS
    return p, q, evals


def cost_ratio(q):
    """Coût moyen / variance (format Q COST_NORM_BITS)."""
    return q["cost_norm_q8"] / float(1 << vc.COST_NORM_BITS)


def usable(q, cost_max):
    return q["n_valid"] >= 80 and cost_ratio(q) <= cost_max


def track(images, lags, f, cost_max=0.35, gate_deg=1.0, cache=None):
    """-> orientations [R_k], masque « image fiable », statistiques."""
    frames = cache if cache is not None else [Frame(i) for i in images]
    R, good = [np.eye(3)], [True]
    step = np.eye(3)
    evals, used = 0, {L: 0 for L in lags}
    for k in range(1, len(frames)):
        cand = []                                          # (orientation, poids, retard)
        p, q, e = estimate(frames[k - 1], frames[k])
        evals += e
        R1 = rot_from_params(p, f) @ R[k - 1]
        ok1 = usable(q, cost_max)
        if ok1:
            cand.append((R1, 1.0 / (0.02 + cost_ratio(q)), 1))
        pred = R1 if ok1 else step @ R[k - 1]              # à défaut : vitesse précédente
        for L in lags:
            j = k - L
            if L == 1 or j < 0 or not good[j]:
                continue
            init = params_from_rot(pred @ R[j].T, f)
            if max(abs(init.tx), abs(init.ty)) > 100 << 16 or abs(init.theta) > 30000:
                continue                                   # recouvrement insuffisant
            p, q, e = estimate(frames[j], frames[k], init)
            evals += e
            if usable(q, cost_max):
                cand.append((rot_from_params(p, f) @ R[j], 1.0 / (0.02 + cost_ratio(q)), L))
        if not cand:
            R.append(pred)
            good.append(False)
        else:
            vecs = np.array([rotvec(c[0] @ pred.T) for c in cand])
            med = np.median(vecs, axis=0)
            keep = np.degrees(np.linalg.norm(vecs - med, axis=1)) <= gate_deg
            if not keep.any():
                keep[:] = True
            w = np.array([c[1] for c in cand]) * keep
            R.append(rodrigues((w[:, None] * vecs).sum(0) / w.sum()) @ pred)
            good.append(True)
            for c, kp in zip(cand, keep):
                used[c[2]] += int(kp)
        R[k] = ortho(R[k])
        step = R[k] @ R[k - 1].T
    n = len(frames) - 1
    return R, np.array(good), {"evals": evals / n, "used": {L: 100 * v / n for L, v in used.items()}}


# ---------------- simulation ---------------------------------------------------
def simulate(seed, n, f, amplitude=1.0):
    """Caméra en rotation pure devant une scène plane lointaine ; flou, bruit, gain variables."""
    rng = np.random.default_rng(seed)
    S = 1100
    tex = np.full((S, S), 110, np.float32)
    for _ in range(1500):
        x, y = rng.integers(0, S, 2)
        cv2.rectangle(tex, (int(x), int(y)), (int(x + rng.integers(6, 60)), int(y + rng.integers(6, 60))),
                      float(rng.integers(30, 225)), -1)
    tex = cv2.GaussianBlur(tex + rng.normal(0, 5, tex.shape).astype(np.float32), (0, 0), 0.8)
    K = np.array([[f, 0, C[0]], [0, f, C[1]], [0, 0, 1]])
    T = np.array([[f, 0, S / 2], [0, f, S / 2], [0, 0, 1]])
    # trajectoire lisse qui revient près du départ : sommes de sinusoïdes
    t = np.arange(n)
    ang = np.zeros((n, 3))
    for ax, amp in enumerate(amplitude * np.array((0.16, 0.20, 0.25))):          # tangage, lacet, roulis (rad)
        for per, a in ((rng.uniform(90, 160), 0.7), (rng.uniform(25, 45), 0.3)):
            ph = rng.uniform(0, 6.28)
            ang[:, ax] += amp * a * (np.sin(2 * np.pi * t / per + ph) - np.sin(ph))
    imgs, Rs = [], []
    for k in range(n):
        R = rodrigues(ang[k])
        img = cv2.warpPerspective(tex, T @ R.T @ np.linalg.inv(K), (320, 240),
                                  flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
        if k and rng.random() < 0.08:                      # flou de bougé : 8 % des images
            length = int(rng.integers(7, 22)) | 1
            ker = np.zeros((length, length), np.float32)
            ker[length // 2] = 1.0 / length
            M = cv2.getRotationMatrix2D((length // 2, length // 2), rng.uniform(0, 180), 1)
            ker = cv2.warpAffine(ker, M, (length, length))
            img = cv2.filter2D(img, -1, ker / ker.sum())
        img = img * rng.uniform(0.95, 1.05) + rng.uniform(-4, 4) + rng.normal(0, 2.5, img.shape)
        imgs.append(np.clip(img, 0, 255).astype(np.uint8))
        Rs.append(R)
    return imgs, [R @ Rs[0].T for R in Rs]


CONFIGS = [(1,), (1, 5), (1, 5, 10), (1, 5, 10, 50)]


def run_simu(a):
    table = {c: [] for c in CONFIGS}
    for seed in range(a.graines):
        imgs, truth = simulate(seed, a.images, a.focale, a.amplitude)
        cache = [Frame(i) for i in imgs]
        for cfg in CONFIGS:
            R, good, st = track(imgs, cfg, a.focale, cache=cache)
            err = np.array([angle_deg(x, y) for x, y in zip(R, truth)])
            table[cfg].append((np.sqrt(np.mean(err ** 2)), err.max(), err[-1], st["evals"], 100 * (~good).mean()))
            if seed == 0:
                plt.plot(err, label="+".join(map(str, cfg)))
        print(f"séquence {seed + 1}/{a.graines} terminée")
    print(f"\n{a.graines} séquences de {a.images} images ; erreur d'orientation en degrés")
    print(f"{'références':<14}{'RMS':>8}{'max':>8}{'finale':>8}{'évals/image':>13}{'sans mesure':>13}")
    for cfg in CONFIGS:
        m = np.mean(table[cfg], axis=0)
        print(f"{'+'.join(map(str, cfg)):<14}{m[0]:8.3f}{m[1]:8.3f}{m[2]:8.3f}{m[3]:13.0f}{m[4]:11.1f} %")
    plt.xlabel("image")
    plt.ylabel("erreur d'orientation (°), séquence 1")
    plt.legend()
    plt.show()


def run_real(a):
    files = list_images(a.dossier)
    imgs = [load_gray(p) for _, p in files]
    idx = [i for i, _ in files]
    cache = [Frame(i) for i in imgs]
    res = {cfg: track(imgs, cfg, a.focale, cache=cache) for cfg in CONFIGS}

    # fermetures : couples éloignés recalés directement, validés par l'algo ET par OpenCV
    closures = []
    for k in range(60, len(imgs), 5):
        for j in range(0, k - 50, 10):
            ref = vd.reference_motion(imgs[j], imgs[k])
            if not ref["ok"] or ref["n_inliers"] < 40:
                continue
            tx, ty, th, _ = ref["params"]
            if max(abs(tx), abs(ty)) > 60 or abs(th) > 0.35:
                continue
            init = vc.Params(vc.VP_FULL, int(tx * 65536), int(ty * 65536), int(th * 65536), 0)
            p, q, _ = estimate(cache[j], cache[k], init)
            m_err, _ = vd.field_error(vd.algo_matrix(p), ref["m"], vd.points_raw(cache[j].pts))
            if usable(q, 0.35) and m_err < 2.0:
                closures.append((j, k, rot_from_params(p, a.focale)))
                break
    print(f"{len(imgs)} images, {len(closures)} fermetures trouvées")
    print(f"{'références':<14}{'ferm. RMS °':>12}{'ferm. max °':>12}{'évals/image':>13}{'sans mesure':>13}")
    for cfg, (R, good, st) in res.items():
        err = np.array([angle_deg(R[k] @ R[j].T, Rc) for j, k, Rc in closures])
        rms = f"{np.sqrt(np.mean(err ** 2)):12.3f}{err.max():12.3f}" if err.size else f"{'-':>12}{'-':>12}"
        print(f"{'+'.join(map(str, cfg)):<14}{rms}{st['evals']:13.0f}{100 * (~good).mean():11.1f} %")
    print("Part des images où chaque retard est retenu (%) :", {L: round(v) for L, v in res[CONFIGS[-1]][2]["used"].items()})

    fig, axs = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
    for cfg, (R, _, _) in res.items():
        v = np.degrees([rotvec(x) for x in R])
        for ax, col in zip(axs, range(3)):
            ax.plot(idx, v[:, col], lw=1, label="+".join(map(str, cfg)))
    for ax, name in zip(axs, ("tangage (x)", "lacet (y)", "roulis (z)")):
        ax.set_ylabel(name + " °")
    axs[0].legend()
    axs[0].set_title("orientation accumulée (vecteur rotation)")
    plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dossier", nargs="?")
    ap.add_argument("--simu", action="store_true")
    ap.add_argument("--focale", type=float, default=281.0, help="focale en pixels")
    ap.add_argument("--images", type=int, default=400)
    ap.add_argument("--amplitude", type=float, default=1.0,
                    help="simu : 1 = grands mouvements 3 axes, 0.15 = petites oscillations (croisière)")
    ap.add_argument("--graines", type=int, default=6)
    ap.add_argument("--gn4", action="store_true", help="descente avec système 4x4 complet")
    a = ap.parse_args()
    vc.GN_FULL = a.gn4
    if a.simu:
        run_simu(a)
    elif a.dossier and os.path.isdir(a.dossier):
        run_real(a)
    else:
        ap.error("donner un dossier d'images ou --simu")


if __name__ == "__main__":
    main()
