# -*- coding: utf-8 -*-
"""
Diagnostics hors carte (flottant, OpenCV) : cohérence des couples d'images, référence de
mouvement indépendante, surfaces de coût et classement des causes d'échec.

Rien ici ne modifie l'estimateur. La « référence » n'est PAS une vérité terrain : c'est une
seconde mesure (coins de Harris/Shi-Tomasi + Lucas-Kanade pyramidal + RANSAC) faite sur les
images brutes. Elle est marquée non fiable quand elle a trop peu d'appuis.

Coordonnées : les points de l'algorithme sont dans l'image filtrée ; ils correspondent aux
pixels bruts (x + 4, y + 4). Le centre vp = (152, 112) vaut donc (156, 116) en image brute.
"""

import numpy as np
import cv2

import vision_core as vc

VP_RAW = (vc.VP_FULL[0] / 65536.0 + vc.OFFSET_FULL, vc.VP_FULL[1] / 65536.0 + vc.OFFSET_FULL)

# ---------------------------------------------------------------------------
# Seuils de signalement : valeurs de départ, à ajuster sur vos séquences.
# ---------------------------------------------------------------------------
SEUILS = {
    "echec_px": 3.0,          # écart RMS algo / référence au-delà duquel on parle d'échec
    "flou_ratio": 0.6,        # netteté courante / précédente (ou l'inverse) en dessous
    "flou_crete": 0.55,       # indice de flou absolu (0 net, 1 très flou)
    "gain": 0.07,             # |a - 1|
    "offset": 8.0,            # |b| en niveaux
    "non_lineaire": 5.0,      # écart RMS de la courbe tonale à une droite, niveaux
    "bandes_pct": 3.0,        # amplitude des bandes horizontales, % de la luminance
    "bandes_snr": 6.0,        # pic spectral / médiane
    "rs_px": 1.5,             # amplitude non expliquée par une similitude (cisaillement etc.)
    "saturation_pct": 5.0,
    "uniq": 1.15,             # grille ambiguë si 2e coût / meilleur < seuil
    "aniso": 8.0,             # rapport h_tx / h_ty (problème d'ouverture)
}


# ---------------------------------------------------------------------------
# Indicateurs sur une image
# ---------------------------------------------------------------------------
def crete_blur(img, axis):
    """Indice de flou de Crete (0 = net, 1 = flou) selon un axe : on refloute et on compare."""
    f = img.astype(np.float32)
    ksize = (1, 9) if axis == 0 else (9, 1)
    b = cv2.blur(f, ksize)
    df = np.abs(np.diff(f, axis=axis))
    db = np.abs(np.diff(b, axis=axis))
    v = np.maximum(0, df - db)
    s = df.sum()
    return float((s - v.sum()) / s) if s > 0 else 1.0


def image_stats(img):
    f = img.astype(np.float32)
    hist = np.bincount(img.ravel(), minlength=256).astype(np.float64)
    ph = hist / hist.sum()
    p1, p50, p99 = np.percentile(img, [1, 50, 99])
    lap = cv2.Laplacian(f, cv2.CV_32F, ksize=3)
    gx = cv2.Sobel(f, cv2.CV_32F, 1, 0, ksize=3) / 8
    gy = cv2.Sobel(f, cv2.CV_32F, 0, 1, ksize=3) / 8
    jxx, jyy, jxy = float((gx * gx).mean()), float((gy * gy).mean()), float((gx * gy).mean())
    d = np.hypot(jxx - jyy, 2 * jxy)
    coh = d / (jxx + jyy + 1e-9)
    # direction de MOINDRE gradient : direction probable du flou de bougé (si la scène est isotrope)
    ang = (0.5 * np.degrees(np.arctan2(2 * jxy, jxx - jyy)) + 90.0) % 180.0
    lo, hi = int(p1), int(p99)
    inner = hist[lo:hi + 1]
    return {
        "moyenne": float(f.mean()), "ecart_type": float(f.std()),
        "p1": float(p1), "p50": float(p50), "p99": float(p99),
        "sat_bas_pct": 100.0 * float((img <= 2).mean()),
        "sat_haut_pct": 100.0 * float((img >= 253).mean()),
        "entropie": float(-(ph[ph > 0] * np.log2(ph[ph > 0])).sum()),
        "niveaux_absents": int((inner == 0).sum()),     # peigne = gain numérique / courbe tonale
        "nettete_lap": float(lap.var()),
        "nettete_rel": float(lap.var() / max(f.var(), 1.0)),
        "tenengrad": jxx + jyy,
        "flou_x": crete_blur(img, 1), "flou_y": crete_blur(img, 0),
        "anisotropie": float(coh), "angle_flou_deg": float(ang),
        "hist": hist,
    }


def sharpness_map(img, nx=8, ny=6):
    lap = cv2.Laplacian(img.astype(np.float32), cv2.CV_32F, ksize=3)
    h, w = img.shape
    return np.array([[lap[j * h // ny:(j + 1) * h // ny, i * w // nx:(i + 1) * w // nx].var()
                      for i in range(nx)] for j in range(ny)])


# ---------------------------------------------------------------------------
# Modèles de mouvement
# ---------------------------------------------------------------------------
def sim_matrix(tx, ty, theta, div, vp=VP_RAW):
    """Matrice 2x3 de q = vp + (1+div) R(theta) (p - vp) + t."""
    s = 1.0 + div
    a, b = s * np.cos(theta), s * np.sin(theta)
    cx, cy = vp
    return np.array([[a, -b, cx + tx - (a * cx - b * cy)],
                     [b, a, cy + ty - (b * cx + a * cy)]], np.float64)


def apply_matrix(m, pts):
    return pts @ m[:, :2].T + m[:, 2]


def matrix_to_params(m, vp=VP_RAW):
    a, b = m[0, 0], m[1, 0]
    q = apply_matrix(m, np.array([vp], np.float64))[0]
    return float(q[0] - vp[0]), float(q[1] - vp[1]), float(np.arctan2(b, a)), float(np.hypot(a, b) - 1.0)


def _irls(A, b, n_it=6):
    """Moindres carrés repondérés (Huber 1 px) sur des déplacements 2D empilés [x..., y...]."""
    n = b.size // 2
    w = np.ones(n)
    for _ in range(n_it):
        sw = np.sqrt(np.concatenate([w, w]))
        sol = np.linalg.lstsq(A * sw[:, None], b * sw, rcond=None)[0]
        res = (A @ sol - b)
        r = np.hypot(res[:n], res[n:])
        w = np.minimum(1.0, 1.0 / np.maximum(r, 1e-9))
    return sol, r


def non_rigid_analysis(p0, p1):
    """
    Compare similitude (4 p.), affine (6 p.) et affine + termes en y² (8 p.).
    Un obturateur roulant avec mouvement variable laisse un résidu qui dépend de la LIGNE ;
    la parallaxe et la perspective aussi : c'est un indice, pas une preuve.
    """
    x = (p0[:, 0] - VP_RAW[0]) / 160.0
    y = (p0[:, 1] - VP_RAW[1]) / 120.0
    d = p1 - p0
    b = np.concatenate([d[:, 0], d[:, 1]])
    z, o = np.zeros_like(x), np.ones_like(x)
    a_sim = np.vstack([np.stack([o, z, x * 160, -y * 120], 1), np.stack([z, o, y * 120, x * 160], 1)])
    a_aff = np.vstack([np.stack([o, x, y, z, z, z], 1), np.stack([z, z, z, o, x, y], 1)])
    a_row = np.vstack([np.stack([o, x, y, y * y, z, z, z, z], 1), np.stack([z, z, z, z, o, x, y, y * y], 1)])
    s_sim, r_sim = _irls(a_sim, b)
    s_aff, r_aff = _irls(a_aff, b)
    _, r_row = _irls(a_row, b)
    med = lambda r: float(np.median(r))

    # déplacement non « similaire » aux coins, d'après le modèle affine
    corners = np.array([[-1, -1], [1, -1], [-1, 1], [1, 1]], np.float64)
    cx, cy = corners[:, 0], corners[:, 1]
    aff = np.stack([s_aff[0] + s_aff[1] * cx + s_aff[2] * cy, s_aff[3] + s_aff[4] * cx + s_aff[5] * cy], 1)
    sim = np.stack([s_sim[0] + s_sim[2] * cx * 160 - s_sim[3] * cy * 120,
                    s_sim[1] + s_sim[2] * cy * 120 + s_sim[3] * cx * 160], 1)
    n = len(x)
    res_xy = (a_sim @ s_sim - b)
    res_x, res_y = -res_xy[:n], -res_xy[n:]
    bands = np.full((8, 2), np.nan)
    for k in range(8):
        m = (p0[:, 1] >= 30 * k) & (p0[:, 1] < 30 * (k + 1))
        if m.sum() >= 4:
            bands[k] = np.median(res_x[m]), np.median(res_y[m])
    return {
        "res_sim": med(r_sim), "res_aff": med(r_aff), "res_ligne": med(r_row),
        "deformation_px": float(np.hypot(*(aff - sim).T).max()),
        # parties NON rigides du modèle affine, insensibles à la rotation et au zoom, en px sur 240 lignes
        "cisaillement_px": float(240 * (s_aff[2] / 120 + s_aff[4] / 160)),
        "etirement_vert_px": float(240 * (s_aff[5] / 120 - s_aff[1] / 160)),
        "bandes_lignes": bands,
    }


def reference_motion(prev, cur):
    """Mesure de mouvement indépendante sur les images brutes."""
    out = {"ok": False, "n_coins": 0, "n_inliers": 0}
    p0 = cv2.goodFeaturesToTrack(prev, maxCorners=500, qualityLevel=0.005, minDistance=6, blockSize=5)
    if p0 is None or len(p0) < 8:
        return out
    lk = dict(winSize=(21, 21), maxLevel=4,
              criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 40, 0.01))
    p1, st1, _ = cv2.calcOpticalFlowPyrLK(prev, cur, p0, None, **lk)
    back, st2, _ = cv2.calcOpticalFlowPyrLK(cur, prev, p1, None, **lk)
    fb = np.linalg.norm((back - p0).reshape(-1, 2), axis=1)
    good = (st1.ravel() == 1) & (st2.ravel() == 1) & (fb < 1.0)
    a, b = p0.reshape(-1, 2)[good].astype(np.float64), p1.reshape(-1, 2)[good].astype(np.float64)
    out["n_coins"] = int(good.sum())
    if len(a) < 8:
        return out
    cv2.setRNGSeed(0)
    m, inl = cv2.estimateAffinePartial2D(a, b, method=cv2.RANSAC, ransacReprojThreshold=2.0,
                                         maxIters=3000, confidence=0.995)
    if m is None:
        return out
    inl = inl.ravel().astype(bool)
    res = np.linalg.norm(apply_matrix(m, a) - b, axis=1)
    out.update(n_inliers=int(inl.sum()), taux_inliers=float(inl.mean()), m=m,
               residu=float(np.median(res[inl])) if inl.any() else np.inf,
               params=matrix_to_params(m), p0=a, p1=b, inliers=inl)
    out["ok"] = out["n_inliers"] >= 20 and out["taux_inliers"] >= 0.35 and out["residu"] < 1.2
    wide = res < 6.0      # seuil large : ne pas rejeter ce que la similitude explique mal
    if wide.sum() >= 20:
        out["non_rigide"] = non_rigid_analysis(a[wide], b[wide])
    return out


# ---------------------------------------------------------------------------
# Photométrie et bandes, après recalage
# ---------------------------------------------------------------------------
def photometry_pair(prev, cur, m):
    """prev recalée sur cur avec la matrice m (prev -> cur), puis comparaison."""
    h, w = prev.shape
    warped = cv2.warpAffine(prev.astype(np.float32), m[:2], (w, h), flags=cv2.INTER_LINEAR,
                            borderMode=cv2.BORDER_REPLICATE)
    inside = cv2.warpAffine(np.ones((h, w), np.float32), m[:2], (w, h), flags=cv2.INTER_LINEAR,
                            borderValue=0)
    mask = cv2.erode((inside > 0.999).astype(np.uint8), np.ones((9, 9), np.uint8),
                     borderType=cv2.BORDER_CONSTANT, borderValue=0) > 0
    # léger flou : limite l'effet des erreurs de recalage inférieures au pixel
    wb = cv2.GaussianBlur(warped, (0, 0), 1.0)
    cb = cv2.GaussianBlur(cur.astype(np.float32), (0, 0), 1.0)
    out = {"valide": mask.mean() > 0.2, "warped": warped, "mask": mask}
    if not out["valide"]:
        return out
    use = mask & (wb > 5) & (wb < 250) & (cb > 5) & (cb < 250)
    if use.sum() < 2000:
        out["valide"] = False
        return out
    x, y = wb[use].astype(np.float64), cb[use].astype(np.float64)
    wgt = np.ones_like(x)
    a, b = 1.0, 0.0
    for _ in range(8):
        sw = wgt.sum()
        mx, my = (wgt * x).sum() / sw, (wgt * y).sum() / sw
        var = (wgt * (x - mx) ** 2).sum() / sw
        a = (wgt * (x - mx) * (y - my)).sum() / sw / var if var > 4 else 1.0
        b = my - a * mx
        r = np.abs(y - a * x - b)
        wgt = np.minimum(1.0, 6.0 / np.maximum(r, 1e-6))
    diff = np.where(mask, cb - (a * wb + b), 0)
    out.update(a=float(a), b=float(b), diff=diff,
               residu_mad=float(1.4826 * np.median(np.abs(y - a * x - b))))

    # courbe tonale : médiane de I_cur par tranche de I_ref
    bins = np.arange(0, 257, 8)
    k = np.digitize(x, bins) - 1
    cx, cy, cn = [], [], []
    for i in np.unique(k):
        m_i = k == i
        if m_i.sum() >= 150:
            cx.append(np.median(x[m_i]))
            cy.append(np.median(y[m_i]))
            cn.append(m_i.sum())
    out["tone_x"], out["tone_y"] = np.array(cx), np.array(cy)
    if len(cx) >= 4:
        cn = np.sqrt(np.array(cn, np.float64))
        coef = np.polyfit(cx, cy, 1, w=cn)
        out["non_linearite"] = float(np.sqrt(np.average((np.polyval(coef, cx) - cy) ** 2, weights=cn)))
    else:
        out["non_linearite"] = np.nan

    # profil par ligne du rapport I_cur / I_ref compensé : bandes d'éclairage
    ratio = np.where(use, (cb + 8) / (np.maximum(a * wb + b, 0) + 8), np.nan)
    count = use.sum(axis=1)
    rows = np.flatnonzero(count >= 60)
    out["profil_lignes"] = np.full(h, np.nan)
    for r_ in rows:
        out["profil_lignes"][r_] = np.nanmedian(ratio[r_]) - 1.0
    out.update(bandes_pct=0.0, bandes_periode=np.nan, bandes_snr=0.0)
    if rows.size > 120:
        i0, i1 = rows[0], rows[-1] + 1
        prof = np.interp(np.arange(i0, i1), rows, out["profil_lignes"][rows])
        t = np.arange(prof.size)
        prof = prof - np.polyval(np.polyfit(t, prof, 2), t)
        win = np.hanning(prof.size)
        nfft = 2048
        spec = np.abs(np.fft.rfft(prof * win, nfft))
        freq = np.fft.rfftfreq(nfft)
        band = (freq > 1 / 120.0) & (freq < 1 / 8.0)
        kp = np.flatnonzero(band)[np.argmax(spec[band])]
        out["bandes_pct"] = float(100 * 2 * spec[kp] / win.sum())   # amplitude crête
        out["bandes_periode"] = float(1.0 / freq[kp])
        out["bandes_snr"] = float(spec[kp] / (np.median(spec[band]) + 1e-12))
    return out


# ---------------------------------------------------------------------------
# Surfaces de coût (même critère que la descente, évalué sur une grille tx, ty)
# ---------------------------------------------------------------------------
def cost_surface(points_ref, img_f, p, lever_edge, txs, tys):
    """
    Coût de Huber moyen avec compensation gain/offset sur tous les points, theta et div fixés.
    txs, tys en pixels de l'échelle. Retour (len(tys), len(txs)), NaN si < 24 points.
    """
    h, w = img_f.shape
    x, y, pix, _ = vc.unpack_points(points_ref)
    p0 = p.copy()
    p0.tx = p0.ty = 0
    xw0, yw0, _, _ = vc.warp_points(x, y, p0)
    out = np.full((len(tys), len(txs)), np.nan)
    tx_q = np.round(np.asarray(txs) * 65536).astype(np.int64)
    pr = pix.astype(np.float64)
    for j, ty in enumerate(tys):
        xw = xw0[None, :] + tx_q[:, None]
        yw = np.broadcast_to(yw0 + int(round(ty * 65536)), xw.shape)
        xi, yi = xw >> 16, yw >> 16
        ok = (xi > 0) & (xi < w - lever_edge) & (yi > 0) & (yi < h - lever_edge)
        ic = vc.read_bilineaire(img_f, xw, yw) / 65536.0
        wk = ok.astype(np.float64)
        n = wk.sum(1)
        sp, spp = wk @ pr, wk @ (pr * pr)
        sc, spc = (wk * ic).sum(1), (wk * ic) @ pr
        den = n * spp - sp * sp
        a = np.where(den > n * n, (n * spc - sp * sc) / np.where(den == 0, 1, den), 1.0)
        a = np.clip(a, 0.5, 2.0)
        b = np.clip((sc - a * sp) / np.maximum(n, 1), -80, 80)
        e = np.abs(ic - (a[:, None] * pr[None, :] + b[:, None]))
        rho = np.where(e < 10, e * e, 20 * e - 100) * wk
        out[j] = np.where(n >= 24, rho.sum(1) / np.maximum(n, 1), np.nan)
    return out


# ---------------------------------------------------------------------------
# Écart algo / référence et analyse d'un couple
# ---------------------------------------------------------------------------
def points_raw(points_ref):
    x, y, _, _ = vc.unpack_points(points_ref)
    return np.stack([x, y], 1).astype(np.float64) + vc.OFFSET_FULL


def algo_matrix(p):
    return sim_matrix(*p.as_float())


def field_error(m_a, m_b, pts):
    d = np.linalg.norm(apply_matrix(m_a, pts) - apply_matrix(m_b, pts), axis=1)
    return float(np.sqrt((d * d).mean())), float(d.max())


def descent_from_reference(res, ref):
    """
    Contre-expérience : relance la descente pleine résolution en partant de la référence.
    Retourne l'écart final à la référence (px RMS) et le coût final.
    """
    tx, ty, th, dv = ref["params"]
    p = vc.Params(vc.VP_FULL, int(round(tx * 65536)), int(round(ty * 65536)),
                  int(round(th * 65536)), int(round(dv * 65536)))
    traj, _ = vc.optim_gn_diag_q16(res["conv"], res["points_ref"], p, 30, 7, quality=False)
    err, _ = field_error(algo_matrix(p), ref["m"], points_raw(res["points_ref"]))
    return err, traj[-1]["cost"] / 1024.0, p


def analyse_pair(prev, cur, res, stats_prev, stats_cur):
    """Rassemble tous les indicateurs d'un couple. res : sortie de VisionModule.process(cur)."""
    d = {}
    ref = reference_motion(prev, cur)
    d["ref"] = ref
    pts = points_raw(res["points_ref"])
    m_algo = algo_matrix(res["p_full"])
    m_cmp = ref["m"] if ref["ok"] else m_algo
    d["photo"] = photometry_pair(prev, cur, m_cmp)

    d["err_rms"] = d["err_max"] = d["err_grille"] = d["err_reduit"] = np.nan
    d["err_depuis_ref"] = np.nan
    d["cout_depuis_ref"] = np.nan
    if ref["ok"]:
        d["err_rms"], d["err_max"] = field_error(m_algo, ref["m"], pts)

        def to_full(pp):          # paramètres de l'échelle réduite -> pleine échelle
            tx, ty, th, dv = pp.as_float()
            return sim_matrix(8 * tx, 8 * ty, th, dv)

        d["err_grille"], _ = field_error(to_full(res["p_grid"]), ref["m"], pts)
        d["err_reduit"], _ = field_error(to_full(res["p_red"]), ref["m"], pts)
        d["err_depuis_ref"], d["cout_depuis_ref"], d["p_depuis_ref"] = descent_from_reference(res, ref)
    d["cout_final"] = res["traj_full"][-1]["cost"] / 1024.0

    # distribution des résidus de l'algo
    last = res["q"]["last"] if res["q"] and "last" in res["q"] else None
    if last is None:
        last = vc.gn_accumulate(res["points_ref"], res["conv"], res["p_full"], 7, 256, 0, 2560)
    d["residus"] = last["e8"] / 256.0
    d["idx_valides"] = last["idx"]
    d["outliers_pct"] = 100.0 * float((np.abs(d["residus"]) > 10).mean()) if last["n"] else 100.0
    _, _, _, g = vc.unpack_points(res["points_ref"])
    d["points_faibles_pct"] = 100.0 * float((g <= 5).mean())
    d["drapeaux"] = flags(res, d, stats_prev, stats_cur)
    d["diagnostic"] = verdict(res, d)
    return d


def flags(res, d, s0, s1):
    """Conditions défavorables détectées sur le couple."""
    f = []
    s = SEUILS
    ratio = min(s1["nettete_lap"], s0["nettete_lap"]) / max(s1["nettete_lap"], s0["nettete_lap"], 1e-6)
    d["ratio_nettete"] = float(s1["nettete_lap"] / max(s0["nettete_lap"], 1e-6))
    if max(s0["flou_x"], s0["flou_y"], s1["flou_x"], s1["flou_y"]) > s["flou_crete"]:
        f.append("flou")
    if ratio < s["flou_ratio"]:
        f.append("netteté variable")
    ph = d["photo"]
    if ph["valide"]:
        if abs(ph["a"] - 1) > s["gain"] or abs(ph["b"]) > s["offset"]:
            f.append("gain/offset")
        if ph["non_linearite"] > s["non_lineaire"]:
            f.append("courbe tonale")
        if ph["bandes_pct"] > s["bandes_pct"] and ph["bandes_snr"] > s["bandes_snr"]:
            f.append("bandes")
    if max(s1["sat_bas_pct"], s1["sat_haut_pct"]) > s["saturation_pct"]:
        f.append("saturation")
    nr = d["ref"].get("non_rigide")
    if nr and d["ref"]["ok"] and nr["deformation_px"] > s["rs_px"]:
        f.append("déformation")
    if d["ref"]["ok"]:
        tx, ty, th, _ = d["ref"]["params"]
        if max(abs(tx), abs(ty)) > 32 or abs(th) > 0.2:
            f.append("hors grille")
    if 0 < res["uniq_q8"] / 256.0 < s["uniq"]:
        f.append("grille ambiguë")
    q = res["q"]
    if q:
        h1, h2 = max(q["h_tx"], 1), max(q["h_ty"], 1)
        if max(h1, h2) / min(h1, h2) > s["aniso"]:
            f.append("texture orientée")
        if not q["converged"]:
            f.append("non convergé")
        if q["n_valid"] < 100:
            f.append("peu de points")
    return f


def verdict(res, d):
    """Où se situe la cause d'échec (si la référence est exploitable)."""
    s = SEUILS["echec_px"]
    if not d["ref"]["ok"]:
        return "référence non fiable"
    if d["err_rms"] <= s:
        return "OK"
    if d["err_depuis_ref"] <= s:
        # le bon minimum existe : l'algorithme ne l'a pas atteint
        if d["err_grille"] > 12:
            return "échec : initialisation (grille)"
        if d["err_reduit"] > 8:
            return "échec : descente réduite"
        return "échec : descente pleine résolution"
    if d["cout_final"] < 0.9 * d["cout_depuis_ref"]:
        return "échec : le coût préfère une mauvaise position"
    return "échec : pas de minimum stable près de la référence"
