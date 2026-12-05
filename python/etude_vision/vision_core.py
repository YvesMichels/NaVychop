# -*- coding: utf-8 -*-
"""
Portage Python (arithmétique entière) du module vision Navychop.

Source de référence : main.cpp (vision), image_process.cpp, transformation.cpp.
Les noms de fonctions et de variables suivent le C++ pour faciliter la relecture croisée.

Règles de fidélité :
  * aucune opération flottante dans l'estimateur ;
  * >> arithmétique (identique à gcc sur int32 signé) ;
  * division entière tronquée vers zéro comme en C (fonction cdiv, et non //) ;
  * accumulateurs int32 repliés (wrap) comme sur l'ESP32, avec compteur de débordements.

Vérification : voir verif_cpp.py (compare octet par octet avec le C++ compilé sur PC).
"""

import numpy as np

JDIM, IDIM = 320, 240
JDIM_R, IDIM_R = 40, 30
MAX_POINTS, MAX_POINTS_R = 266, 204

Q16_ONE = 1 << 16
PI_Q16 = 205887
TWO_PI_Q16 = 2 * PI_Q16
HALF_PI_Q16 = PI_Q16 // 2

GN_MAX_POINTS = 272
H_MIN = 256
HUBER_DELTA_Q16 = 655360                      # 10 niveaux de gris
THETA_VALS = (-13107, -6554, 0, 6554, 13107)  # grille exhaustive
T_VALS = (-4, -2, 0, 2, 4)
UINT32_MAX = 0xFFFFFFFF

# Centres de transformation (repère de l'image FILTRÉE), cf. main.cpp
VP_RED = ((JDIM_R // 2 - 4) << 16, (IDIM_R // 2 - 4) << 16)
VP_FULL = ((JDIM // 2 - 8) << 16, (IDIM // 2 - 8) << 16)

# Le filtre ne calcule que la zone valide : le pixel (x, y) filtré correspond au pixel
# (x + OFFSET, y + OFFSET) de l'image brute.
OFFSET_FULL = 4   # noyau 9x9
OFFSET_RED = 3    # noyau 7x7 (en pixels réduits)

# Descente : False = diagonale (code d'origine), True = système 4x4 complet (GN_FULL = 1)
GN_FULL = False

# Format de cost_norm (COST_NORM_BITS de transformation.h)
COST_NORM_BITS = 16

# Débordements int32 détectés (diagnostic ; remis à zéro par l'appelant)
overflow_count = 0


# --------------------------------------------------------------------------
# Outils d'arithmétique C
# --------------------------------------------------------------------------
def wrap32(v):
    """Replie un entier Python sur int32 (comportement de l'ESP32)."""
    global overflow_count
    w = ((int(v) + 0x80000000) & 0xFFFFFFFF) - 0x80000000
    if w != v:
        overflow_count += 1
    return w


def wrap64(v):
    return ((int(v) + (1 << 63)) & 0xFFFFFFFFFFFFFFFF) - (1 << 63)


def cdiv(a, b):
    """Division entière C : troncature vers zéro."""
    q = abs(a) // abs(b)
    return q if (a >= 0) == (b > 0) else -q


def q16_mul(a, b):
    """Scalaire ou tableau numpy int64."""
    return (a * b) >> 16


# --------------------------------------------------------------------------
# image_process.cpp
# --------------------------------------------------------------------------
KERNEL7 = (8, 27, 57, 72, 57, 27, 8)
KERNEL9 = (8, 18, 32, 45, 50, 45, 32, 18, 8)


def red_image(img):
    """Moyenne de blocs 8x8 (somme >> 6) : 320x240 -> 40x30."""
    s = img.reshape(IDIM_R, 8, JDIM_R, 8).astype(np.int32).sum(axis=(1, 3))
    return (s >> 6).astype(np.uint8)


def _blur_stream(img, kernel):
    """Flou séparable en deux passes 8 bits, zone valide seulement, reste à zéro."""
    k = len(kernel)
    h, w = img.shape
    src = img.astype(np.uint32)
    hor = np.zeros((h, w - k + 1), np.uint32)
    for n, c in enumerate(kernel):
        hor += c * src[:, n:n + w - k + 1]
    hor = (hor >> 8) & 0xFF
    ver = np.zeros((h - k + 1, w - k + 1), np.uint32)
    for n, c in enumerate(kernel):
        ver += c * hor[n:n + h - k + 1, :]
    out = np.zeros((h, w), np.uint8)
    out[:h - k + 1, :w - k + 1] = (ver >> 8).astype(np.uint8)
    return out


def gaussian_blur_7x7(img):
    return _blur_stream(img, KERNEL7)


def gaussian_blur_9x9(img):
    return _blur_stream(img, KERNEL9)


def norme_gradient_L1(img):
    """|dx| + |dy| par différences centrées, bords répliqués, saturé à 255."""
    p = np.pad(img.astype(np.int32), 1, mode="edge")
    g = np.abs(p[1:-1, 2:] - p[1:-1, :-2]) + np.abs(p[2:, 1:-1] - p[:-2, 1:-1])
    return np.minimum(g, 255).astype(np.uint8)


def _pack_points(x, y, pix, grad):
    x = np.asarray(x, np.int64)
    y = np.asarray(y, np.int64)
    return (((y & 0x1FF) << 23) | ((x & 0x1FF) << 14)
            | ((np.asarray(pix, np.int64) & 0xFF) << 6) | (np.asarray(grad, np.int64) & 0x3F))


def extract_points(im_grad, im_gauss):
    """Maximum de gradient par bloc 16x16 (premier maximum en balayage ligne par ligne)."""
    xs, ys, pix, grad = [], [], [], []
    for by in range(0, IDIM - 16, 16):
        for bx in range(0, JDIM - 16, 16):
            blk = im_grad[by:by + 16, bx:bx + 16]
            k = int(np.argmax(blk))            # argmax = premier maximum, comme « v > max_val »
            m = int(blk.flat[k])
            iy, ix = by + k // 16, bx + k % 16
            xs.append(ix)
            ys.append(iy)
            pix.append(int(im_gauss[iy, ix]))
            grad.append(min(m, 63))
    return _pack_points(xs, ys, pix, grad)


def extract_points_red(im_gauss):
    """Grille régulière, un pixel sur deux (12 x 17 = 204 points)."""
    ys, xs = np.mgrid[0:IDIM_R - 8 + 1:2, 0:JDIM_R - 8 + 1:2]
    xs, ys = xs.ravel(), ys.ravel()
    return _pack_points(xs, ys, im_gauss[ys, xs], 0)


def unpack_points(pts):
    """-> x, y, valeur, gradient (int64)."""
    return ((pts >> 14) & 0x1FF, (pts >> 23) & 0x1FF, (pts >> 6) & 0xFF, pts & 0x3F)


# --------------------------------------------------------------------------
# transformation.cpp
# --------------------------------------------------------------------------
SIN_LUT = (
    0, 402, 804, 1206, 1608, 2009, 2410, 2811,
    3212, 3612, 4011, 4410, 4808, 5205, 5602, 5998,
    6393, 6786, 7179, 7571, 7962, 8351, 8739, 9126,
    9512, 9896, 10278, 10659, 11039, 11417, 11793, 12167,
    12539, 12910, 13279, 13645, 14010, 14372, 14732, 15090,
    15446, 15800, 16151, 16499, 16846, 17189, 17530, 17869,
    18204, 18537, 18868, 19195, 19519, 19841, 20159, 20475,
    20787, 21096, 21403, 21705, 22005, 22301, 22594, 22884,
    23170, 23452, 23731, 24007, 24279, 24547, 24811, 25072,
    25329, 25582, 25832, 26077, 26319, 26556, 26790, 27019,
    27245, 27466, 27683, 27896, 28105, 28310, 28510, 28706,
    28898, 29085, 29268, 29447, 29621, 29791, 29956, 30117,
    30273, 30424, 30571, 30714, 30852, 30985, 31113, 31237,
    31356, 31470, 31580, 31685, 31785, 31880, 31971, 32057,
    32137, 32213, 32285, 32351, 32412, 32469, 32521, 32567,
    32609, 32646, 32678, 32705, 32728, 32745, 32757, 32765,
    32767,
)


def q16_sin(theta):
    theta = int(theta)
    while theta < 0:
        theta += TWO_PI_Q16
    while theta >= TWO_PI_Q16:
        theta -= TWO_PI_Q16
    sign = 1
    if theta >= PI_Q16:
        theta -= PI_Q16
        sign = -1
    if theta > HALF_PI_Q16:
        theta = PI_Q16 - theta
    pos = ((theta * 128) << 16) // HALF_PI_Q16
    idx, frac = pos >> 16, pos & 0xFFFF
    if idx >= 128:
        return sign * (32767 << 1)
    y0, y1 = SIN_LUT[idx], SIN_LUT[idx + 1]
    return sign * ((y0 + (((y1 - y0) * frac) >> 16)) << 1)


def q16_cos(theta):
    return q16_sin(HALF_PI_Q16 - int(theta))


class Params:
    """transform_param_q16_t"""
    __slots__ = ("div", "theta", "tx", "ty", "vp_x", "vp_y")

    def __init__(self, vp=(0, 0), tx=0, ty=0, theta=0, div=0):
        self.vp_x, self.vp_y = int(vp[0]), int(vp[1])
        self.tx, self.ty, self.theta, self.div = int(tx), int(ty), int(theta), int(div)

    def copy(self):
        return Params((self.vp_x, self.vp_y), self.tx, self.ty, self.theta, self.div)

    def as_float(self):
        """tx, ty (px de l'échelle courante), theta (rad), div (sans unité)."""
        return (self.tx / 65536.0, self.ty / 65536.0, self.theta / 65536.0, self.div / 65536.0)


def warp_points(x, y, p):
    """Positions transformées (Q16.16) + vecteurs dxr, dyr (relatifs au centre)."""
    c, s = q16_cos(p.theta), q16_sin(p.theta)
    scale = Q16_ONE + p.div
    dx = (x << 16) - p.vp_x
    dy = (y << 16) - p.vp_y
    dxp = q16_mul(dx, scale)
    dyp = q16_mul(dy, scale)
    dxr = q16_mul(dxp, c) - q16_mul(dyp, s)
    dyr = q16_mul(dxp, s) + q16_mul(dyp, c)
    return p.vp_x + dxr + p.tx, p.vp_y + dyr + p.ty, dxr, dyr


def read_bilineaire(img, xw, yw):
    """Lecture bilinéaire Q16.16 ; 0 hors image."""
    h, w = img.shape
    x0, y0 = xw >> 16, yw >> 16
    ok = (x0 >= 0) & (x0 < w - 1) & (y0 >= 0) & (y0 < h - 1)
    x0 = np.where(ok, x0, 0)
    y0 = np.where(ok, y0, 0)
    fx = (xw >> 8) & 0xFF
    fy = (yw >> 8) & 0xFF
    f = img.ravel().astype(np.int64)
    base = y0 * w + x0
    i0 = f[base] * (256 - fx) + f[base + 1] * fx
    i1 = f[base + w] * (256 - fx) + f[base + w + 1] * fx
    return np.where(ok, i0 * (256 - fy) + i1 * fy, 0)


def photo_fit(pr, ic4):
    """Régression I_cur = a.I_ref + b ; retourne (a_q8, b_q8). pr, ic4 : tableaux int64."""
    n = int(pr.size)
    if n < 8:
        return 256, 0
    sp = int(pr.sum())
    spp = wrap32(int((pr * pr).sum()))
    sc4 = wrap32(int(ic4.sum()))
    spc4 = wrap32(int((pr * ic4).sum()))
    den = n * spp - sp * sp
    num = n * spc4 - sp * sc4
    a = 256
    if den > n * n:
        a = wrap32(cdiv(num << 4, den))
        a = min(max(a, 128), 512)
    b_q4 = cdiv(wrap32(sc4 - wrap32((a * sp) >> 4)), n)
    b = b_q4 << 4
    b = min(max(b, -(80 << 8)), 80 << 8)
    return a, b


def huber_cost_q16(points_ref, img_cur, p, huber_delta_q16=HUBER_DELTA_Q16, details=False):
    """Coût de la recherche exhaustive : un point sur deux, unité niveaux² x 1024."""
    h, w = img_cur.shape
    d8 = huber_delta_q16 >> 8
    pts = points_ref[0::2]
    x, y, pix, _ = unpack_points(pts)
    xw, yw, _, _ = warp_points(x, y, p)
    xi, yi = xw >> 16, yw >> 16
    ok = (xi >= 0) & (xi <= w - 8) & (yi >= 0) & (yi <= h - 8)
    idx = np.flatnonzero(ok)[:GN_MAX_POINTS // 2 + 1]
    n = int(idx.size)
    if n < 8:
        return (UINT32_MAX, n) if details else UINT32_MAX
    ic16 = read_bilineaire(img_cur, xw[idx], yw[idx])
    pr = pix[idx]
    a_q8, b_q8 = photo_fit(pr, ic16 >> 12)
    e8 = (ic16 >> 8) - (a_q8 * pr + b_q8)
    ae8 = np.abs(e8)
    rho = np.where(ae8 < d8, ae8 * ae8, 2 * d8 * ae8 - d8 * d8)
    cost = (int((rho >> 6).sum()) & UINT32_MAX) // n
    return (cost, n) if details else cost


def exhaustive_init_ex(points_ref, img_cur, p_init, huber_delta_q16=HUBER_DELTA_Q16):
    """
    125 candidats. Modifie p_init (comme le C++).
    Retourne (meilleur coût, uniq_q8, costs[k_theta, k_ty, k_tx], n_valid[...], indice du meilleur).
    """
    costs = np.full((5, 5, 5), UINT32_MAX, np.int64)
    nval = np.zeros((5, 5, 5), np.int32)
    best_cost, best_idx, idx = UINT32_MAX, -1, 0
    for k in range(5):
        for iy, ty in enumerate(T_VALS):
            for ix, tx in enumerate(T_VALS):
                p = Params((p_init.vp_x, p_init.vp_y), tx << 16, ty << 16, THETA_VALS[k])
                c, n = huber_cost_q16(points_ref, img_cur, p, huber_delta_q16, details=True)
                costs[k, iy, ix] = c
                nval[k, iy, ix] = n
                if c < best_cost:
                    best_cost, best_idx = c, idx
                    p_init.div, p_init.theta, p_init.tx, p_init.ty = p.div, p.theta, p.tx, p.ty
                idx += 1
    uniq = 0
    if best_idx >= 0:
        kb, yb, xb = best_idx // 25, (best_idx // 5) % 5, best_idx % 5
        flat = costs.ravel()
        j = np.arange(125)
        far = (j // 25 != kb) | (np.abs((j // 5) % 5 - yb) >= 2) | (np.abs(j % 5 - xb) >= 2)
        second = int(flat[far].min())
        base = best_cost if best_cost > 0 else 1
        uniq = min((second << 8) // base, 65535)
    return best_cost, uniq, costs, nval, best_idx


# ---------------- Gauss-Newton diagonal -----------------------------------
def gn_accumulate(points_ref, img_cur, p, lever_sh, a_q8, b_q8, d8):
    h, w = img_cur.shape
    edg = 8 if h < 64 else 16
    x, y, pix, _ = unpack_points(points_ref)
    xw, yw, dxr, dyr = warp_points(x, y, p)
    xi, yi = xw >> 16, yw >> 16
    valid = (xi > 0) & (xi < w - edg) & (yi > 0) & (yi < h - edg)
    idx = np.flatnonzero(valid)

    ic16 = read_bilineaire(img_cur, xw[idx], yw[idx])
    pr = pix[idx]
    e8 = (ic16 >> 8) - (a_q8 * pr + b_q8)
    ae8 = np.abs(e8)
    psi = np.clip(e8, -d8, d8)
    # poids ≈ 2^-sh : différence des positions du bit de poids fort (équivalent à __builtin_clz)
    blen = np.frexp(np.maximum(ae8, 1).astype(np.float64))[1]
    sh = np.where(ae8 > d8, blen - int(d8).bit_length(), 0).astype(np.int64)
    rho = np.where(ae8 < d8, ae8 * ae8, 2 * d8 * ae8 - d8 * d8)

    f = img_cur.ravel().astype(np.int64)
    base = yi[idx] * w + xi[idx]
    ix = f[base + 1] - f[base]
    iy = f[base + w] - f[base]
    rx = dxr[idx] >> 12
    ry = dyr[idx] >> 12
    jac = (ix, iy,
           (iy * rx - ix * ry) >> (4 + lever_sh),
           (ix * rx + iy * ry) >> (4 + lever_sh))
    return {
        "g": [wrap32(int((psi * j).sum())) for j in jac],
        "h": [wrap32(int(((j * j) >> sh).sum())) for j in jac],
        "hx": [wrap32(int(((jac[i] * jac[k]) >> sh).sum()))
               for i, k in ((0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3))],
        "cost": int((rho >> 6).sum()) & UINT32_MAX,
        "n": int(idx.size),
        "pr": pr,
        "ic4": ic16 >> 12,
        "idx": idx,                  # indices des points valides
        "e8": e8,                    # résidus (niveaux x 256), pour les diagnostics
        "xw": xw, "yw": yw,
    }


def _snapshot(it, p, acc, a_q8, b_q8, step=None):
    return {"it": it, "tx": p.tx, "ty": p.ty, "theta": p.theta, "div": p.div,
            "n": acc["n"], "cost": acc["cost"] / max(acc["n"], 1),  # niveaux² x 1024
            "a_q8": a_q8, "b_q8": b_q8,
            "g": list(acc["g"]), "h": list(acc["h"]),
            "step": [0, 0, 0, 0] if step is None else list(step)}


def gn_solve4(acc):
    """Portage de gn_solve4 (float simple précision, même ordre d'opérations)."""
    f = np.float32
    idx = ((-1, 0, 1, 2), (0, -1, 3, 4), (1, 3, -1, 5), (2, 4, 5, -1))
    L = [[f(0)] * 4 for _ in range(4)]
    D = [f(0)] * 4
    for j in range(4):
        hd = wrap32(acc["h"][j] + H_MIN)
        v = f(hd) + f(hd >> 6)
        for k in range(j):
            v = v - L[j][k] * L[j][k] * D[k]
        if not v > f(1):
            return None
        D[j] = v
        for i in range(j + 1, 4):
            w = f(acc["hx"][idx[i][j]])
            for k in range(j):
                w = w - L[i][k] * L[j][k] * D[k]
            L[i][j] = w / v
    d = [f(0)] * 4
    for i in range(4):
        d[i] = f(acc["g"][i]) * f(256)
        for k in range(i):
            d[i] = d[i] - L[i][k] * d[k]
    d = [d[i] / D[i] for i in range(4)]
    for i in range(3, -1, -1):
        for k in range(i + 1, 4):
            d[i] = d[i] - L[k][i] * d[k]
    return d


def optim_gn_diag_q16(img_cur, points_ref, p, nb_iter_max, lever_sh,
                      huber_delta_q16=HUBER_DELTA_Q16, quality=True):
    """
    Modifie p. Retourne (trajectoire, qualité).
    trajectoire[k] = état AVANT l'itération k (k=0 : point de départ) ; le dernier élément
    est l'état final. Le coût et les points valides sont évalués à la position de l'état.
    """
    max_step = (4 << 16, 4 << 16, 6 << 16, 3 << 16)
    stop = 1 << 11
    d8 = huber_delta_q16 >> 8
    traj = []

    acc = gn_accumulate(points_ref, img_cur, p, lever_sh, 256, 0, d8)
    a_q8, b_q8 = photo_fit(acc["pr"], acc["ic4"])

    it_done, converged = 0, 0
    for it in range(nb_iter_max):
        used_a, used_b = a_q8, b_q8
        acc = gn_accumulate(points_ref, img_cur, p, lever_sh, a_q8, b_q8, d8)
        a_q8, b_q8 = photo_fit(acc["pr"], acc["ic4"])
        it_done += 1
        if acc["n"] < 8:
            traj.append(_snapshot(it, p, acc, used_a, used_b))
            break
        st = []
        df = gn_solve4(acc) if GN_FULL else None
        if df is not None:
            st = [int(min(max(df[i], np.float32(-max_step[i])), np.float32(max_step[i]))) for i in range(4)]
        for i in range(4 if df is None else 0):
            d = wrap32(cdiv(acc["g"][i] << 8, wrap32(acc["h"][i] + H_MIN)))
            d = min(max(d, -max_step[i]), max_step[i])
            st.append((d * 3) >> 2)
        traj.append(_snapshot(it, p, acc, used_a, used_b, st))
        p.tx -= st[0]
        p.ty -= st[1]
        p.theta -= st[2] >> lever_sh
        p.div -= st[3] >> lever_sh
        if abs(st[0]) < stop and abs(st[1]) < stop and abs(st[2]) < stop:
            converged = 1
            break

    last = gn_accumulate(points_ref, img_cur, p, lever_sh, a_q8, b_q8, d8)
    traj.append(_snapshot(it_done, p, last, a_q8, b_q8))

    q = None
    if quality:
        n = last["n"]
        q = {"n_valid": n, "n_iter": it_done,
             "flags": (1 if converged else 0) | (2 if n < 24 else 0),
             "converged": converged,
             "h_tx": last["h"][0], "h_ty": last["h"][1],
             "gain_q8": a_q8, "offset_q4": b_q8 >> 4}
        if n >= 8:
            pr = last["pr"]
            sp = int(pr.sum())
            var_n2 = n * int((pr * pr).sum()) - sp * sp
            v = var_n2 if var_n2 > n * n else n * n
            cn = cdiv(cdiv((last["cost"] * n) << (COST_NORM_BITS - 8), 4), v)
            q["cost_norm_q8"] = min(cn, 0x7FFFFFFF)
        else:
            q["cost_norm_q8"] = 0x7FFFFFFF
        q["last"] = last
    else:
        q = {"n_valid": last["n"], "n_iter": it_done, "converged": converged,
             "flags": (1 if converged else 0), "gain_q8": a_q8, "offset_q4": b_q8 >> 4,
             "last": last}
    return traj, q


# ---------------- Ancienne descente par le signe (USE_GN_DIAG = 0) --------
def huber_gradient_q16(points_ref, img_cur, p, huber_delta_q16):
    h, w = img_cur.shape
    edg = 8 if h < 64 else 16
    x, y, pix, _ = unpack_points(points_ref)
    c, s = q16_cos(p.theta), q16_sin(p.theta)
    scale = Q16_ONE + p.div
    dx = (x << 16) - p.vp_x
    dy = (y << 16) - p.vp_y
    dxp, dyp = q16_mul(dx, scale), q16_mul(dy, scale)
    xw = p.vp_x + q16_mul(dxp, c) - q16_mul(dyp, s) + p.tx
    yw = p.vp_y + q16_mul(dxp, s) + q16_mul(dyp, c) + p.ty
    xi, yi = xw >> 16, yw >> 16
    idx = np.flatnonzero((xi > 0) & (xi < w - edg) & (yi > 0) & (yi < h - edg))

    e = read_bilineaire(img_cur, xw[idx], yw[idx]) - (pix[idx] << 16)
    wh = np.where(np.abs(e) < huber_delta_q16, e << 1,
                  np.where(e >= 0, huber_delta_q16 << 1, -(huber_delta_q16 << 1)))
    f = img_cur.ravel().astype(np.int64)
    base = yi[idx] * w + xi[idx]
    ix = (f[base + 1] - f[base]) << 16
    iy = (f[base + w] - f[base]) << 16
    dx, dy, dxp, dyp = dx[idx], dy[idx], dxp[idx], dyp[idx]
    jdiv = ix * (q16_mul(dx, c) - q16_mul(dy, s)) + iy * (q16_mul(dx, s) + q16_mul(dy, c))
    jth = ix * (-q16_mul(dxp, s) - q16_mul(dyp, c)) + iy * (q16_mul(dxp, c) - q16_mul(dyp, s))

    # int64 avec repliement : le produit w_h * J peut dépasser 2^63 (numpy replie comme le C++)
    with np.errstate(over="ignore"):
        g_div = int(((wh * jdiv) >> 16).sum())
        g_th = int(((wh * jth) >> 16).sum())
        g_tx = int((wh * ix).sum())
        g_ty = int((wh * iy).sum())
    out = [wrap64(v) >> 8 >> 16 for v in (g_tx, g_ty, g_th, g_div)]
    return [((v + 0x80000000) & 0xFFFFFFFF) - 0x80000000 for v in out], int(idx.size)


def optim_huber_grad_q16(img_cur, points_ref, p, nb_iter, step0, huber_delta_q16=HUBER_DELTA_Q16):
    """step0 = (tx, ty, theta, div). Modifie p. Retourne la trajectoire."""
    alpha = 1 << 15
    traj = []

    def snap(it, step):
        cost, n = huber_cost_q16(points_ref, img_cur, p, huber_delta_q16, details=True)
        traj.append({"it": it, "tx": p.tx, "ty": p.ty, "theta": p.theta, "div": p.div,
                     "n": n, "cost": float(cost) if n >= 8 else np.nan,
                     "a_q8": 256, "b_q8": 0, "g": [0] * 4, "h": [0] * 4, "step": step})

    for it in range(nb_iter):
        alpha = (alpha * 29491) >> 15
        steps = [(s0 * alpha) >> 15 for s0 in step0]
        g, _ = huber_gradient_q16(points_ref, img_cur, p, huber_delta_q16)
        applied = [steps[i] if g[i] > 0 else (-steps[i] if g[i] < 0 else 0) for i in range(4)]
        snap(it, applied)
        p.tx -= applied[0]
        p.ty -= applied[1]
        p.theta -= applied[2]
        p.div -= applied[3]
    snap(nb_iter, [0] * 4)
    return traj


# --------------------------------------------------------------------------
# main.cpp : loop()
# --------------------------------------------------------------------------
class VisionModule:
    """
    Reproduit loop() : une image de mémoire (les points de l'image précédente).
    use_gn : USE_GN_DIAG de main.cpp.
    """

    def __init__(self, use_gn=True):
        self.use_gn = use_gn
        self.reset()

    def reset(self):
        # points « static » à zéro au démarrage, comme sur la carte
        self.points_ref = np.zeros(MAX_POINTS, np.int64)
        self.points_ref_red = np.zeros(MAX_POINTS_R, np.int64)
        self.has_ref = False
        self.frame_id = 0

    def process(self, img):
        """img : uint8 240x320 brute (telle que sortie de la caméra)."""
        global overflow_count
        if img.shape != (IDIM, JDIM) or img.dtype != np.uint8:
            raise ValueError("image attendue : uint8 240x320")
        overflow_count = 0
        r = {"has_ref": self.has_ref}

        # ---- image réduite
        p = Params(VP_RED)
        im_red = red_image(img)
        conv_red = gaussian_blur_7x7(im_red)
        r["im_red"], r["conv_red"] = im_red, conv_red
        r["points_ref_red"] = self.points_ref_red.copy()
        r["points_ref"] = self.points_ref.copy()

        init_cost, uniq, costs, nval, best_idx = exhaustive_init_ex(self.points_ref_red, conv_red, p)
        r.update(init_cost=init_cost, uniq_q8=uniq, grid=costs, grid_n=nval, grid_best=best_idx)
        r["p_grid"] = p.copy()

        if self.use_gn:
            traj_red, q_red = optim_gn_diag_q16(conv_red, self.points_ref_red, p, 30, 4, quality=False)
        else:
            traj_red = optim_huber_grad_q16(conv_red, self.points_ref_red, p, 25,
                                            (10000, 10000, 1000, 500))
            q_red = None
        r["traj_red"], r["q_red"], r["p_red"] = traj_red, q_red, p.copy()

        next_red = extract_points_red(conv_red)

        # ---- image complète
        conv = gaussian_blur_9x9(img)
        grad = norme_gradient_L1(conv)
        r["conv"], r["grad"] = conv, grad

        p.tx = wrap32(p.tx << 3)
        p.ty = wrap32(p.ty << 3)
        p.vp_x, p.vp_y = VP_FULL
        r["p_init_full"] = p.copy()

        if self.use_gn:
            traj, q = optim_gn_diag_q16(conv, self.points_ref, p, 30, 7)
        else:
            traj = optim_huber_grad_q16(conv, self.points_ref, p, 25, (30000, 30000, 500, 200))
            q = None
        r["traj_full"], r["q"], r["p_full"] = traj, q, p.copy()

        # ---- références pour l'image suivante
        self.points_ref_red = next_red
        self.points_ref = extract_points(grad, conv)
        r["points_next"] = self.points_ref.copy()
        r["frame_id"] = self.frame_id
        r["overflows"] = overflow_count
        self.has_ref = True
        self.frame_id += 1
        return r


def frame_v2_fields(r):
    """Champs de la trame 0x43 tels que le module principal les décoderait (entiers bruts)."""
    p, q = r["p_full"], r["q"]

    def s16(v):
        v &= 0xFFFF
        return v - 0x10000 if v & 0x8000 else v

    def usat(v):
        return min(v & UINT32_MAX, 65535)

    return {
        "theta": s16(p.theta), "tx": s16(p.tx >> 8), "ty": s16(p.ty >> 8),
        "frame_id": r["frame_id"] & 0xFFFF, "div": s16(p.div >> 3),
        "flags": q["flags"], "n_iter": q["n_iter"], "uniq_q8": r["uniq_q8"],
        "cost_norm_q8": usat(q["cost_norm_q8"]), "gain_q8": s16(q["gain_q8"]),
        "h_tx": usat((q["h_tx"] & UINT32_MAX) >> 10), "h_ty": usat((q["h_ty"] & UINT32_MAX) >> 10),
        "n_valid": q["n_valid"],
    }
