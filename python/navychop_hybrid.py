#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
navychop_hybrid.py - Outil d'aide a l'hybridation multi-capteurs (Navychop)

Entrees : les CSV issus de decode_logs.py / navychop_tool.py (dans un meme dossier)
    logs_fast.csv    t, qw,qx,qy,qz, altitude, ...          (25 Hz)
    logs_acc.csv     t, a_x,a_y,a_z                         (~8 Hz, repere IMU, m/s2 lineaire)
    logs_mag.csv     t, mag_x,mag_y,mag_z                   (~1 Hz, repere IMU, uT)
    logs_vision.csv  t, theta, tx, ty, div, cost            (~8 Hz, mouvement entre 2 images)
                     + (format v3) frame_id, t_rx, theta_rad, uniq, n_valid, gain, flags, n_iter, ...
                     theta en rad x 256, tx/ty en px ; t = instant de capture estime
    logs_gps.csv     (ignore pour l'instant)
Les colonnes de qualite (cost, uniq, n_valid, ...) sont facultatives : absentes (anciens logs / trame
vision v1), les controles qui en dependent sont simplement sautes.

Ce que fait l'outil
    1. Synchronisation : rotation du gyro (quaternion GRV) entre 2 images successives
       (interpolation SLERP) -> increment de rotation phi (3 axes, repere IMU).
    2. Calibration vision <-> inertiel : retard temporel (tau), matrice A telle que
       [tx, ty, theta] ~= A . phi  (axes camera, signes, echelle pixels/rad), ajustee de
       facon robuste (le module de vision fournit des estimations aberrantes).
    3. Detection des aberrations : residu robuste (MAD), valeurs "collees" aux butees,
       et indicateur de qualite par image (a defaut de `cost` fourni par le module).
    4. Flux derote : mouvement image restant une fois la rotation gyro retiree
       (= information de translation, la seule que la vision apporte en plus du gyro).
    5. Controles complementaires : coherence magnetometre / quaternion (derive en cap),
       bruit du barometre, correlation flux derote / vitesse issue de l'accelerometre.
    6. Coherence de la vision avec les autres capteurs (format v3) :
       - qualite annoncee par la vision (cost, uniq, n_valid, convergence) vs residu reel par rapport au
         gyro : pouvoir discriminant (AUC) et seuil de rejet propose ;
       - latence de reception, trames perdues ;
       - zoom (div) vs vitesse le long de l'axe optique (accelerometre) et vitesse verticale baro ;
       - synthese OK / ATTENTION (seuils indicatifs).
    7. Exports : CSV enrichi, rapport JSON (parametres a reporter dans le code embarque)
       et figures PNG.

Usage :
    python navychop_hybrid.py DOSSIER_CSV [--out DOSSIER_SORTIE] [--no-show]
    (sous Spyder : modifier DEFAULT_DIR ci-dessous puis F5)
"""
import argparse
import glob
import json
import os
import sys

import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation as Rot, Slerp
from scipy.signal import butter, filtfilt

import matplotlib
if "--no-show" in sys.argv:
    matplotlib.use("Agg")
import matplotlib.pyplot as plt

DEFAULT_DIR = "."          # dossier contenant les logs_*.csv (usage Spyder)
LAG_RANGE = (-0.10, 0.50)  # plage de recherche du retard vision/inertiel (s)
LAG_STEP = 0.01
OUT_K = 3.0                # seuil aberration : |residu| > OUT_K * sigma_robuste
CH = ["tx", "ty", "theta"]
AXES_PRIOR = {"tx": "y", "ty": "x", "theta": "z"}   # a priori physique (camera solidaire de l'IMU) ; "auto" pour chercher
AXES = AXES_PRIOR


# ----------------------------------------------------------------------------
# Chargement
# ----------------------------------------------------------------------------
def find_csv(folder, key):
    """Trouve <prefixe>logs_<key>.csv ou <nom>_<key>.csv (decode_logs.py) ; le plus recent si plusieurs."""
    c = glob.glob(os.path.join(folder, f"*logs_{key}.csv"))
    if not c:
        c = [p for p in glob.glob(os.path.join(folder, f"*_{key}.csv")) if "merged" not in p]
    if not c:
        raise FileNotFoundError(f"logs_{key}.csv introuvable dans {folder}")
    c.sort(key=os.path.getmtime, reverse=True)
    if len(c) > 1:
        print(f"[{key}] plusieurs fichiers, utilise le plus recent : {os.path.basename(c[0])}")
    return c[0]


OPT_VISION_COLS = ["div", "cost", "frame_id", "t_rx", "uniq", "n_valid", "gain", "flags", "n_iter"]


def load(folder):
    d = {k: pd.read_csv(find_csv(folder, k)) for k in ["fast", "acc", "mag", "vision", "gps"]}
    f = d["fast"]
    f = f[np.r_[True, np.diff(f.t.values) > 1e-6]].reset_index(drop=True)  # temps strictement croissants
    d["fast"] = f
    v = d["vision"]
    for c in OPT_VISION_COLS:                      # colonnes absentes (anciens logs) -> NaN
        if c not in v.columns:
            v[c] = np.nan
    return d


# ----------------------------------------------------------------------------
# Rotation gyro entre images
# ----------------------------------------------------------------------------
def attitude(fast):
    R = Rot.from_quat(fast[["qx", "qy", "qz", "qw"]].values)
    return Slerp(fast.t.values, R), fast.t.values


def regularize_times(tv, fid=None):
    """Ajuste t_k = t0 + k*T. k = numero d'image : frame_id deroule (16 bits) si disponible et coherent,
    sinon arrondi de (t - t0)/T (detecte les images perdues)."""
    dt = np.diff(tv)
    T = np.median(dt)
    k = np.round((tv - tv[0]) / T)
    if fid is not None and len(fid) > 3 and np.all(np.isfinite(fid)):
        f = np.asarray(fid, float)                       # deroulement 16 bits (np.unwrap(period=) exige numpy >= 1.21)
        f = f + 65536.0 * np.cumsum(np.r_[0, np.diff(f) < -32768])
        kk = f - f[0]
        if np.all(np.diff(kk) > 0):
            Tf = np.polyfit(kk, tv, 1)[0]
            if 0.7 * T < Tf < 1.3 * T:           # compteur coherent avec la cadence observee
                k = kk
    A = np.c_[np.ones_like(k), k]
    t0, Tf = np.linalg.lstsq(A, tv, rcond=None)[0]
    return t0 + Tf * k, Tf, k


def rot_increments(S, tf, tv, tau, T):
    """Increment de rotation (rotvec, repere IMU) entre image k-1 et k, decale de tau."""
    t1 = np.clip(tv - tau, tf[0], tf[-1])
    t0 = np.clip(tv - T - tau, tf[0], tf[-1])
    return (S(t0).inv() * S(t1)).as_rotvec()


# ----------------------------------------------------------------------------
# Ajustement robuste  y = phi . a   (IRLS Huber puis moindres carres sur les meilleurs residus)
# ----------------------------------------------------------------------------
MOVE_DEG = 0.5   # une image est "en mouvement" si le gyro tourne de plus de MOVE_DEG entre 2 images


def mad_sigma(r):
    return 1.4826 * np.median(np.abs(r - np.median(r))) + 1e-9


def robust_fit(P, y, n_iter=30):
    """Moindres carres robustes (Huber puis 60 % meilleurs residus). P : (n, p)."""
    w = np.ones(len(y))
    a = np.zeros(P.shape[1])
    for _ in range(n_iter):
        W = np.sqrt(w)[:, None]
        a = np.linalg.lstsq(P * W, y * W[:, 0], rcond=None)[0]
        r = y - P @ a
        c = 1.345 * mad_sigma(r)
        w = np.where(np.abs(r) <= c, 1.0, c / np.maximum(np.abs(r), 1e-12))
    for _ in range(5):
        r = y - P @ a
        keep = np.abs(r) <= np.quantile(np.abs(r), 0.6)
        a = np.linalg.lstsq(P[keep], y[keep], rcond=None)[0]
    return a


def fit_channels(P, Y, valid, axes=None):
    """Modele structure : chaque canal vision = gain * (un seul axe gyro), axe choisi automatiquement.
    valid : (n,3) booleens, images utilisables pour l'ajustement de chaque canal (mouvement, non bloquees).
    Retourne A (3x3, une entree non nulle par ligne), residus (n,3), sigma robuste (3,), axes (3,)."""
    A = np.zeros((3, 3)); res = np.zeros_like(Y); sig = np.zeros(3); axis = [0, 0, 0]
    for k in range(3):
        m = valid[:, k]
        best = None
        cand = range(3) if axes is None else ["xyz".index(axes[CH[k]])]
        for j in cand:
            a = robust_fit(P[m][:, [j]], Y[m, k])
            r = Y[m, k] - P[m][:, [j]] @ a
            c = np.median(np.abs(r))                 # critere de choix de l'axe
            if best is None or c < best[0]:
                best = (c, j, a[0])
        _, j, g = best
        A[k, j] = g; axis[k] = j
        res[:, k] = Y[:, k] - P[:, j] * g
        r = res[m, k]
        sig[k] = mad_sigma(r[np.abs(r) <= np.quantile(np.abs(r), 0.7)]) * 1.2
    return A, res, sig, axis


def full_matrix(P, Y, valid):
    """Matrice 3x3 libre (diagnostic des couplages / defauts d'alignement camera)."""
    return np.array([robust_fit(P[valid[:, k]], Y[valid[:, k], k]) for k in range(3)])


def lag_scan(S, tf, tv, Y, T, stuck, axes=None):
    """Retard tau minimisant la mediane des residus (normalisee), images en mouvement et non bloquees."""
    taus = np.arange(LAG_RANGE[0], LAG_RANGE[1] + 1e-9, LAG_STEP)
    cost = []
    for tau in taus:
        P = rot_increments(S, tf, tv, tau, T)
        move = np.linalg.norm(P, axis=1) > np.radians(MOVE_DEG)
        valid = move[:, None] & ~stuck
        if valid.sum(axis=0).min() < 20:
            cost.append(np.inf); continue
        _, res, _, _ = fit_channels(P, Y, valid, axes)
        c = 0.0
        for k in range(3):
            m = valid[:, k]
            c += np.median(np.abs(res[m, k])) / mad_sigma(Y[m, k])
        cost.append(c)
    cost = np.array(cost)
    return taus, cost, taus[int(np.argmin(cost))]


# ----------------------------------------------------------------------------
# Aberrations
# ----------------------------------------------------------------------------
def stuck_values(y, min_count=3, thr=0.5):
    """Valeurs identiques (a 1e-6) repetees >= min_count fois et |v| > thr (px ou deg) :
    le recalage retombe sur des valeurs discretes (grille / butee) quand il n'accroche pas."""
    flag = np.zeros(len(y), bool)
    vals, cnt = np.unique(np.round(y, 6), return_counts=True)
    for v, c in zip(vals, cnt):
        if c >= min_count and abs(v) > thr:
            flag |= np.isclose(y, v, atol=1e-6)
    return flag


# ----------------------------------------------------------------------------
# Magnetometre / baro / accelerometre
# ----------------------------------------------------------------------------
def mag_check(S, tf, mag):
    t = mag.t.values
    m = mag[["mag_x", "mag_y", "mag_z"]].values
    ok = (t > tf[0]) & (t < tf[-1]) & (np.linalg.norm(m, axis=1) > 1e-6)
    R = S(t[ok])
    me = R.apply(m[ok])               # champ exprime dans le repere terrestre du GRV
    norm = np.linalg.norm(m[ok], axis=1)
    incl = np.degrees(np.arcsin(me[:, 2] / norm))
    head = np.degrees(np.arctan2(me[:, 1], me[:, 0]))   # direction du champ horizontal (cap relatif)
    return t[ok], me, norm, incl, head


def lowpass_v_from_acc(S, tf, acc, fc=0.3):
    """Vitesse terrestre = integrale de l'acceleration (derive retiree par passe-haut)."""
    t = acc.t.values
    a = acc[["a_x", "a_y", "a_z"]].values
    ok = (t > tf[0]) & (t < tf[-1])
    t, a = t[ok], a[ok]
    ae = S(t).apply(a)
    dt = np.median(np.diff(t))
    v = np.cumsum(ae, axis=0) * dt
    b, aa = butter(2, fc / (0.5 / dt), btype="high")
    return t, filtfilt(b, aa, v, axis=0), ae


# ----------------------------------------------------------------------------
# Coherence de la vision avec les autres capteurs
# ----------------------------------------------------------------------------
def auc_bad_high(x, bad):
    """Probabilite qu'une image aberrante ait un indicateur x plus grand qu'une image saine (0.5 = inutile)."""
    from scipy.stats import rankdata
    r = rankdata(x)
    nb, ng = bad.sum(), (~bad).sum()
    return float((r[bad].sum() - nb * (nb + 1) / 2) / (nb * ng))


def quality_vs_residual(vis, res, thr, move):
    """Les indicateurs de qualite de la vision predisent-ils les images dont le residu / gyro est aberrant ?
    x est oriente 'grand = mauvais'. Seuil propose : plus grande valeur de x gardant >= 95 % d'images saines."""
    from scipy.stats import spearmanr
    z = np.max(np.abs(res) / thr, axis=1)                 # > 1 : au moins un canal aberrant
    bad_all = z > 1
    feats = {"cost": (vis["cost"].values, +1), "uniq": (vis["uniq"].values, +1),
             "n_valid": (vis["n_valid"].values, -1), "n_iter": (vis["n_iter"].values, +1),
             "non_converge": (1.0 - (vis["flags"].values.astype(float) % 2), +1)}
    out = {}
    for name, (x, sgn) in feats.items():
        x = x * sgn
        m = move & np.isfinite(x)
        if m.sum() < 30:
            out[name] = None; continue
        bad = bad_all[m]
        if bad.sum() < 5 or (~bad).sum() < 5:
            out[name] = {"n": int(m.sum()), "remarque": "trop peu d'images aberrantes (ou saines) pour conclure"}; continue
        xm = x[m]
        e = {"n": int(m.sum()), "aberrantes_pct": round(float(100 * bad.mean()), 1),
             "AUC": round(auc_bad_high(xm, bad), 2),
             "spearman_vs_residu": round(float(spearmanr(xm, z[m])[0]), 2)}
        if name != "non_converge" and len(np.unique(xm)) > 5:
            o = np.argsort(xm, kind="stable")
            good_cum = np.cumsum(~bad[o]) / np.arange(1, len(o) + 1)
            ok = np.where((good_cum >= 0.95) & (np.arange(1, len(o) + 1) >= 20))[0]
            if len(ok):
                i = ok[-1]
                e["seuil_propose"] = round(float(sgn * xm[o][i]), 3)
                e["images_gardees_pct"] = round(float(100 * (i + 1) / len(o)), 1)
        else:
            e["aberrantes_pct_si_x=1"] = round(float(100 * bad[xm > 0.5].mean()), 1) if (xm > 0.5).any() else None
        out[name] = e
    # taux d'images saines par quintile de cout (lecture directe de l'utilite du cout)
    bins = None
    x = vis["cost"].values
    m = move & np.isfinite(x)
    if m.sum() >= 50:
        qs = np.quantile(x[m], np.linspace(0, 1, 6))
        qs[-1] += 1e-9
        bins = []
        for a, b in zip(qs[:-1], qs[1:]):
            s_ = m & (x >= a) & (x < b)
            bins.append({"cost_de": round(float(a), 3), "a": round(float(b), 3), "n": int(s_.sum()),
                         "saines_pct": round(float(100 * (~bad_all[s_]).mean()), 1)})
    return out, bins, z


def timing_check(vis, tv_raw, tv, kimg, T):
    rep = {"periode_ms": round(1e3 * float(T), 2),
           "images_perdues_estimees": int(kimg[-1] - len(kimg) + 1),
           "gigue_instant_vs_cadence_ms_rms": round(float(1e3 * np.std(tv_raw - tv)), 2)}
    lat = (vis["t_rx"].values - vis["t"].values) * 1e3
    lat = lat[np.isfinite(lat)]
    if len(lat):
        rep["latence_capture_reception_ms"] = {"moy": round(float(lat.mean()), 1), "std": round(float(lat.std()), 1),
                                               "max": round(float(lat.max()), 1)}
    return rep, lat


def div_check(vis, tv, fast, ta, vacc, vIMU, inlier):
    """Zoom (div) vs vitesse le long de l'axe optique (axe z IMU), vitesse verticale accel et derivee du baro."""
    from scipy.stats import spearmanr
    div = vis["div"].values.astype(float)
    if not np.isfinite(div).sum() > 30 or np.nanstd(div) < 1e-9:
        return None, None
    tf_ = fast.t.values
    w = max(1, int(0.5 / np.median(np.diff(tf_))))
    a_s = np.convolve(fast.altitude.values, np.ones(w) / w, mode="same")
    dalt = np.interp(tv, tf_, np.gradient(a_s, tf_))
    vz_e = np.interp(tv, ta, vacc[:, 2])
    cand = {"vitesse_axe_z_IMU(acc)": vIMU[:, 2], "vitesse_verticale_terre(acc)": vz_e, "d(altitude_baro)/dt": dalt}
    rep = {}
    for nm, v in cand.items():
        r = {}
        for lab, m in (("toutes", np.isfinite(div)), ("saines", np.isfinite(div) & inlier)):
            if m.sum() > 20:
                r[lab] = round(float(spearmanr(div[m], v[m])[0]), 2)
        rep[nm] = r
    return rep, cand


def synthese(rep):
    """Verdicts indicatifs (seuils empiriques a ajuster avec l'experience)."""
    L = []
    def add(ok, nom, detail): L.append(("OK" if ok else "ATTENTION", nom, detail))
    ve = rep["variance_expliquee_par_gyro_images_retenues"]
    add(min(ve.values()) > 0.7, "vision coherente avec le gyro (variance expliquee > 0.7)", ve)
    tau = rep["retard_vision_vs_gyro_s"]
    add(abs(tau) <= 0.03, "datation : retard residuel vision/gyro |tau| <= 30 ms", f"{tau*1e3:.0f} ms")
    add(rep["taux_image_entierement_utilisable_pct"] > 60, "images exploitables > 60 % (en mouvement)",
        f'{rep["taux_image_entierement_utilisable_pct"]:.0f} %')
    mg = rep["magnetometre"]
    add(mg["norme_uT_std"] < 0.1 * mg["norme_uT_moy"], "magnetometre : norme stable (< 10 %)",
        f'{mg["norme_uT_moy"]:.1f} +- {mg["norme_uT_std"]:.1f} uT')
    add(mg["inclinaison_deg_std"] < 10, "magnetometre : inclinaison stable dans le repere GRV (< 10 deg)",
        f'{mg["inclinaison_deg_std"]:.1f} deg')
    add(rep["images_perdues_estimees"] <= 0.02 * max(1, rep["images_en_mouvement"]) + 2, "peu d'images perdues",
        rep["images_perdues_estimees"])
    q = rep.get("qualite_vision_vs_residu_gyro", {}).get("cost")
    if q and "AUC" in q:
        add(q["AUC"] > 0.65, "le cout de la vision discrimine les images aberrantes (AUC > 0.65)", q["AUC"])
    return L


# ----------------------------------------------------------------------------
# Programme principal
# ----------------------------------------------------------------------------
def _js(o):
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    return str(o)


def main(folder, out, show=True, axes=None):
    global AXES
    AXES = axes
    os.makedirs(out, exist_ok=True)
    d = load(folder)
    S, tf = attitude(d["fast"])
    vis = d["vision"].copy()
    tv_raw = vis.t.values
    tv, T, kimg = regularize_times(tv_raw, vis["frame_id"].values)
    n_gap = int(kimg[-1] - len(kimg) + 1)
    Y = vis[CH].values

    # --- 1) retard + calibration ---------------------------------------------------------
    stuck = np.column_stack([stuck_values(Y[:, k]) for k in range(3)])    # (n,3) par canal
    taus, cost, tau = lag_scan(S, tf, tv, Y, T, stuck, AXES)
    P = rot_increments(S, tf, tv, tau, T)
    move = np.linalg.norm(P, axis=1) > np.radians(MOVE_DEG)
    valid = move[:, None] & ~stuck
    A, res, sig, axis = fit_channels(P, Y, valid, AXES)
    Afull = full_matrix(P, Y, valid)
    # seuil d'aberration par canal : OUT_K sigma, avec un plancher = quantum de la mesure
    thr = np.maximum(OUT_K * sig, 4 / 256.)
    inl_ch = (np.abs(res) < thr) & ~stuck                                  # (n,3) canal exploitable
    inlier = inl_ch.all(axis=1)                                            # image entierement exploitable
    quality = np.clip(1 - np.max(np.abs(res) / thr, axis=1), 0, 1) * (~stuck.any(axis=1))

    # correlation (Spearman) canal x axe gyro sur les valeurs non bloquees en mouvement : sert a verifier l'a priori
    from scipy.stats import spearmanr
    corr_axes = np.array([[spearmanr(Y[valid[:, k], k], P[valid[:, k], j])[0] for j in range(3)] for k in range(3)])

    # part de variance expliquee par le gyro, canal par canal (images en mouvement retenues)
    expl = []
    for k in range(3):
        sel = move & inl_ch[:, k]
        expl.append(1 - np.var(res[sel, k]) / np.var(Y[sel, k]))

    # --- 2) flux derote -------------------------------------------------------------------
    resid = np.where(inl_ch, res, np.nan)   # mouvement image non explique par la rotation (par canal)

    # --- 3) controles annexes -------------------------------------------------------------
    tm, me, mnorm, incl, head = mag_check(S, tf, d["mag"])
    ta, vacc, ae = lowpass_v_from_acc(S, tf, d["acc"])
    # correlation flux derote (par seconde) / vitesse accelerometre (repere IMU)
    rate = resid / T
    ia = np.interp(tv, ta, np.arange(len(ta)))
    vI = np.array([np.interp(tv, ta, vacc[:, j]) for j in range(3)]).T     # terrestre
    vIMU = np.array([S(np.clip(tv, tf[0], tf[-1]))[i].inv().apply(vI[i]) for i in range(len(tv))])
    corr_v = np.full((3, 3), np.nan)
    for k in range(3):
        ok = np.isfinite(rate[:, k])
        for j in range(3):
            corr_v[k, j] = np.corrcoef(rate[ok, k], vIMU[ok, j])[0, 1]

    alt = d["fast"].altitude.values
    # --- 4) rapport -----------------------------------------------------------------------
    rep = {
        "periode_vision_s": float(T),
        "images_perdues_estimees": n_gap,
        "gigue_reception_ms_rms": float(1e3 * np.std(tv_raw - tv)),
        "retard_vision_vs_gyro_s": float(tau),
        "images_en_mouvement": int(move.sum()),
        "axe_IMU_par_canal": {CH[k]: "xyz"[axis[k]] for k in range(3)},
        "gain_par_canal_[px_ou_deg]_par_rad": {CH[k]: round(float(A[k, axis[k]]), 2) for k in range(3)},
        "correlation_canal_x_axe_gyro_(lignes tx,ty,theta ; colonnes x,y,z)": corr_axes.round(2).tolist(),
        "matrice_A_modele_structure": A.round(2).tolist(),
        "matrice_A_libre_diagnostic": Afull.round(1).tolist(),
        "sigma_residu_robuste": dict(zip(CH, sig.round(3).tolist())),
        "seuil_aberration": dict(zip(CH, thr.round(3).tolist())),
        "variance_expliquee_par_gyro_images_retenues": dict(zip(CH, np.round(expl, 2).tolist())),
        "taux_canal_utilisable_pct_images_en_mouvement": dict(zip(CH, (100 * inl_ch[move].mean(axis=0)).round(1).tolist())),
        "taux_valeurs_collees_pct_images_en_mouvement": dict(zip(CH, (100 * stuck[move].mean(axis=0)).round(1).tolist())),
        "taux_image_entierement_utilisable_pct": float(100 * inlier[move].mean()),
        "valeurs_collees_frequentes": {CH[k]: sorted({round(abs(float(x)), 3) for x in Y[stuck[:, k], k]})[:12] for k in range(3)},
        "magnetometre": {
            "norme_uT_moy": float(mnorm.mean()), "norme_uT_std": float(mnorm.std()),
            "inclinaison_deg_moy": float(incl.mean()), "inclinaison_deg_std": float(incl.std()),
            "cap_champ_deg_std": float(np.degrees(np.std(np.unwrap(np.radians(head))))),
        },
        "baro_altitude_m": {"moy": float(alt.mean()), "std": float(alt.std()), "min": float(alt.min()), "max": float(alt.max())},
        "correlation_flux_derote_vs_vitesse_acc": corr_v.round(2).tolist(),
        "lignes": "lignes = tx,ty,theta ; colonnes = vitesse IMU x,y,z",
    }
    q_rep, q_bins, zres = quality_vs_residual(vis, res, thr, move)
    rep["qualite_vision_vs_residu_gyro"] = q_rep
    if q_bins:
        rep["taux_images_saines_par_quintile_de_cout"] = q_bins
    t_rep, lat = timing_check(vis, tv_raw, tv, kimg, T)
    rep["datation"] = t_rep
    d_rep, d_cand = div_check(vis, tv, d["fast"], ta, vacc, vIMU, inlier)
    if d_rep:
        rep["zoom_div_correlation_spearman"] = d_rep
    syn = synthese(rep)
    rep["synthese"] = [{"statut": s_, "controle": n_, "valeur": v_} for s_, n_, v_ in syn]
    with open(os.path.join(out, "hybrid_report.json"), "w", encoding="utf-8") as fh:
        json.dump(rep, fh, indent=2, ensure_ascii=False, default=_js)

    out_df = vis.copy()
    out_df["t_reg"] = tv
    for j, n in enumerate("xyz"):
        out_df[f"gyro_phi_{n}_rad"] = P[:, j]
    for k, n in enumerate(CH):
        out_df[f"res_{n}"] = res[:, k]
    out_df["inlier"] = inlier.astype(int)
    for k, n in enumerate(CH):
        out_df[f"stuck_{n}"] = stuck[:, k].astype(int)
        out_df[f"ok_{n}"] = inl_ch[:, k].astype(int)
    out_df["quality"] = quality
    out_df["res_norm_max"] = zres               # > 1 : residu aberrant par rapport au gyro
    out_df.to_csv(os.path.join(out, "vision_annotated.csv"), index=False)

    # --- 5) figures -----------------------------------------------------------------------
    t0 = tv[0]
    fig, ax = plt.subplots(4, 1, figsize=(12, 10), sharex=True)
    names = ["tx (px)", "ty (px)", "theta (rad x256)"]
    for k in range(3):
        pred = P @ A[k]
        ax[k].plot(tv - t0, Y[:, k], ".", ms=3, color="tab:red", alpha=.5, label="vision (brut)")
        ax[k].plot(tv[inl_ch[:, k]] - t0, Y[inl_ch[:, k], k], ".", ms=4, color="k", label="vision (retenu)")
        ax[k].plot(tv - t0, pred, "-", color="tab:blue", lw=1, label="prediction gyro")
        ax[k].set_ylabel(names[k]); ax[k].grid(alpha=.3)
    ax[0].legend(ncol=3, loc="upper right")
    ax[3].plot(tv - t0, quality, color="tab:green"); ax[3].set_ylabel("qualite (0-1)")
    ax[3].set_xlabel("t (s)"); ax[3].grid(alpha=.3)
    fig.suptitle(f"Vision vs rotation gyro  (retard = {tau*1e3:.0f} ms)"); fig.tight_layout()
    fig.savefig(os.path.join(out, "fig1_vision_vs_gyro.png"), dpi=130)

    fig, ax = plt.subplots(1, 3, figsize=(14, 4.2))
    ax[0].plot(taus * 1e3, cost); ax[0].axvline(tau * 1e3, color="r", ls="--")
    ax[0].set_xlabel("retard (ms)"); ax[0].set_ylabel("residu robuste normalise"); ax[0].set_title("Recherche du retard")
    for k in range(3):
        ax[1].plot(Y[:, k], res[:, k], ".", ms=3, label=CH[k])
    ax[1].set_xlabel("mesure vision"); ax[1].set_ylabel("residu apres gyro"); ax[1].legend(); ax[1].set_title("Residus")
    ax[2].hist(np.abs(Y[:, 0]), bins=60, alpha=.6, label="|tx|"); ax[2].hist(np.abs(Y[:, 2]), bins=60, alpha=.6, label="|theta|")
    ax[2].set_title("Valeurs collees (pics)"); ax[2].legend()
    for a_ in ax: a_.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(out, "fig2_diagnostic_vision.png"), dpi=130)

    fig, ax = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
    ax[0].plot(tm - t0, mnorm, "o-"); ax[0].set_ylabel("|B| (uT)")
    ax[1].plot(tm - t0, incl, "o-"); ax[1].set_ylabel("inclinaison champ (deg)")
    ax[2].plot(tf - t0, alt, label="baro"); ax[2].set_ylabel("altitude baro (m)")
    ax2 = ax[2].twinx(); ax2.plot(ta - t0, vacc[:, 2], color="tab:orange", lw=1); ax2.set_ylabel("vz acc (m/s, passe-haut)")
    ax[2].set_xlabel("t (s)")
    for a_ in ax: a_.grid(alpha=.3)
    fig.suptitle("Magnetometre (repere terrestre du GRV), baro, vitesse verticale accel"); fig.tight_layout()
    fig.savefig(os.path.join(out, "fig3_mag_baro_acc.png"), dpi=130)

    # fig4 : qualite annoncee par la vision, datation, zoom
    fig, ax = plt.subplots(2, 2, figsize=(13, 8))
    c = vis["cost"].values
    m = np.isfinite(c)
    if m.any():
        ax[0, 0].scatter(c[m], zres[m], s=8, c=move[m], cmap="coolwarm")
        ax[0, 0].axhline(1, color="r", ls="--"); ax[0, 0].set_yscale("log")
        ax[0, 0].set_xlabel("cout vision"); ax[0, 0].set_ylabel("residu / seuil (gyro)")
        ax[0, 0].set_title("Le cout predit-il l'erreur ? (rouge = en mouvement)")
    else:
        ax[0, 0].set_title("cout non disponible (trame v1 / ancien log)")
    if q_bins:
        ax[0, 1].bar(range(len(q_bins)), [b["saines_pct"] for b in q_bins])
        ax[0, 1].set_xticks(range(len(q_bins)))
        ax[0, 1].set_xticklabels([f'{b["cost_de"]:.2g}-{b["a"]:.2g}' for b in q_bins], rotation=20)
        ax[0, 1].set_ylabel("images saines (%)"); ax[0, 1].set_xlabel("quintile de cout")
        ax[0, 1].set_title("Taux d'images coherentes avec le gyro par quintile de cout")
    if len(lat):
        ax[1, 0].hist(lat, bins=40); ax[1, 0].set_xlabel("t_rx - t_capture (ms)")
        ax[1, 0].set_title("Latence capture -> reception")
    if d_cand is not None:
        ax[1, 1].plot(tv - t0, vis["div"].values / np.nanstd(vis["div"].values), ".-", label="div (norm.)")
        for nm, v in d_cand.items():
            ax[1, 1].plot(tv - t0, v / (np.nanstd(v) + 1e-12), lw=1, label=nm)
        ax[1, 1].legend(fontsize=7); ax[1, 1].set_xlabel("t (s)"); ax[1, 1].set_title("Zoom vs vitesses (normalises)")
    for a_ in ax.ravel(): a_.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(out, "fig4_qualite_datation_zoom.png"), dpi=130)

    if show:
        plt.show()
    plt.close("all")
    print(json.dumps(rep, indent=2, ensure_ascii=False, default=_js))
    print("\n=== SYNTHESE (seuils indicatifs) ===")
    for s_, n_, v_ in syn:
        print(f"[{s_:9s}] {n_} : {v_}")
    return rep


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", nargs="?", default=DEFAULT_DIR)
    ap.add_argument("--out", default=None)
    ap.add_argument("--no-show", action="store_true")
    ap.add_argument("--axes", default="prior",
                    help="'prior' (tx<-y, ty<-x, theta<-z), 'auto' (recherche) ou 'tx=y,ty=x,theta=z'")
    a = ap.parse_args()
    if a.axes == "prior":
        ax_ = AXES_PRIOR
    elif a.axes == "auto":
        ax_ = None
    else:
        ax_ = dict(kv.split("=") for kv in a.axes.split(","))
    main(a.folder, a.out or os.path.join(a.folder, "hybrid_out"), show=not a.no_show, axes=ax_)
