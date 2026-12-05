/**
 * \copyright Vychop
 * \brief fonctions de traitement d'images et communication debogue et sauvegarde. 
 * Fonctions Co-écrites par Chat-GPT
 */

#include <Arduino.h>
#include "transformation.h"
#include "image_process.h"

/*
bits 31 ............... 23 | 22 ............... 14 | 13 .............. 6 | 5 .............. 0
        y (9 bits)              x (9 bits)             valeur pixel         valeur HF
*/

#define Y_SHIFT     23
#define X_SHIFT     14
#define PIX_SHIFT   6
#define COORD_MASK  0x1FF   // 9 bits
#define LOW_MASK    0x3FFF  // 14 bits
#define PIX_MASK    0xFF    // 8 bits
#define Q16_SHIFT   16
#define Q16_ONE     (1 << Q16_SHIFT)
#define PI_Q16      205887   // π   * 2^16
#define TWO_PI_Q16  (2 * PI_Q16)
#define HALF_PI_Q16 (PI_Q16 / 2)

#define SIN_LUT_SIZE 128

// LUT 129 valeurs en Q1.15
static int16_t sin_lut[SIN_LUT_SIZE + 1] = {
        0,    402,    804,   1206,   1608,   2009,   2410,   2811,
     3212,   3612,   4011,   4410,   4808,   5205,   5602,   5998,
     6393,   6786,   7179,   7571,   7962,   8351,   8739,   9126,
     9512,   9896,  10278,  10659,  11039,  11417,  11793,  12167,
    12539,  12910,  13279,  13645,  14010,  14372,  14732,  15090,
    15446,  15800,  16151,  16499,  16846,  17189,  17530,  17869,
    18204,  18537,  18868,  19195,  19519,  19841,  20159,  20475,
    20787,  21096,  21403,  21705,  22005,  22301,  22594,  22884,
    23170,  23452,  23731,  24007,  24279,  24547,  24811,  25072,
    25329,  25582,  25832,  26077,  26319,  26556,  26790,  27019,
    27245,  27466,  27683,  27896,  28105,  28310,  28510,  28706,
    28898,  29085,  29268,  29447,  29621,  29791,  29956,  30117,
    30273,  30424,  30571,  30714,  30852,  30985,  31113,  31237,
    31356,  31470,  31580,  31685,  31785,  31880,  31971,  32057,
    32137,  32213,  32285,  32351,  32412,  32469,  32521,  32567,
    32609,  32646,  32678,  32705,  32728,  32745,  32757,  32765,
    32767,
};

static inline int32_t q16_mul(int32_t a, int32_t b) {
    return (int32_t)(((int64_t)a * b) >> Q16_SHIFT);
}

int32_t q16_sin(int32_t theta)
{
    // normalisation [0, 2π[
    while (theta < 0)           theta += TWO_PI_Q16;
    while (theta >= TWO_PI_Q16) theta -= TWO_PI_Q16;

    int sign = 1;

    // quadrant 3 & 4
    if (theta >= PI_Q16) {
        theta -= PI_Q16;
        sign = -1;
    }

    // quadrant 2
    if (theta > HALF_PI_Q16) {
        theta = PI_Q16 - theta;
    }

    // maintenant : theta ∈ [0, π/2]

    int32_t pos = ((int64_t)theta * SIN_LUT_SIZE << 16) / HALF_PI_Q16;
    int32_t idx  = pos >> 16;
    int32_t frac = pos & 0xFFFF;

    if (idx >= SIN_LUT_SIZE)
        return sign * (32767 << 1);

    int32_t y0 = sin_lut[idx];
    int32_t y1 = sin_lut[idx + 1];

    int32_t y = y0 + (((y1 - y0) * frac) >> 16);

    return sign * (y << 1);   // Q16.16
}


int32_t q16_cos(int32_t theta) {
    return q16_sin(HALF_PI_Q16 - theta);
}

static inline int32_t q16_sqrt(int32_t x)
{
    if (x <= 0)
        return 0;

    // Estimation initiale : sqrt(x) ≈ x si x < 1, sinon 1
    int32_t y = (x < Q16_ONE) ? Q16_ONE : x;

    // Newton-Raphson : y = 0.5 * (y + x / y)
    for (int i = 0; i < 4; i++)
    {
        y = (y + (int32_t)(((int64_t)x << Q16_SHIFT) / y)) >> 1;
    }

    return y;
}

static inline int32_t q16_div(int32_t a, int32_t b)
{
    if (b == 0)
        return 0;

    return (int32_t)(((int64_t)a << Q16_SHIFT) / b);
}

uint32_t transform_point(
    uint32_t p,
    int32_t vp_x, int32_t vp_y,
    int32_t tx, int32_t ty,
    int32_t sin_theta,
    int32_t cos_theta,
    int32_t div
) {
    // Extraction
    int32_t y = (p >> Y_SHIFT) & COORD_MASK;
    int32_t x = (p >> X_SHIFT) & COORD_MASK;
    uint32_t low = p & LOW_MASK;

    // Passage en Q16.16
    int32_t x_q = x << Q16_SHIFT;
    int32_t y_q = y << Q16_SHIFT;

    // Repère point de fuite
    int32_t dx = x_q - vp_x;
    int32_t dy = y_q - vp_y;

    // Divergence radiale (trapèze)
    // scale = 1 + div
    int32_t scale = Q16_ONE + div;
    dx = q16_mul(dx, scale);
    dy = q16_mul(dy, scale);

    // Rotation
    int32_t dx_r = q16_mul(dx, cos_theta) - q16_mul(dy, sin_theta);
    int32_t dy_r = q16_mul(dx, sin_theta) + q16_mul(dy, cos_theta);

    // Retour image + translation
    //int32_t x_out = vp_x + dx_r + tx;
    //int32_t y_out = vp_y + dy_r + ty;
    int32_t x_out = vp_x + dx_r + tx;
    int32_t y_out = vp_y + dy_r + ty;

    // Retour entier + saturation
    int32_t xi = x_out >> Q16_SHIFT;
    int32_t yi = y_out >> Q16_SHIFT;

    if (xi < 0) xi = 0;
    if (xi > 511) xi = 511;
    if (yi < 0) yi = 0;
    if (yi > 511) yi = 511;

    // Reconstruction uint32_t
    return ((uint32_t)yi << Y_SHIFT) |
           ((uint32_t)xi << X_SHIFT) |
           low;
}

void transform_points(
    uint32_t *points_in,
    uint32_t *points_out,
    uint16_t nb_points,
    int32_t vp_x, int32_t vp_y,
    int32_t tx, int32_t ty,
    int32_t theta,
    int32_t div
) {
    // pre-calcul rotation
    int32_t cos_theta = q16_cos(theta);
    int32_t sin_theta = q16_sin(theta);
    for (uint16_t i = 0; i < nb_points; i++) {
        points_out[i] = transform_point(points_in[i], vp_x, vp_y, tx, ty, sin_theta, cos_theta, div);
    }
}


/* ====================================================================
 *  Compensation photométrique  I_cur ≈ a·I_ref + b
 *  (le gain et l'offset automatiques de la caméra changent d'une image à l'autre ;
 *   sans compensation, la descente dérive dès ~10 % d'écart de gain)
 *  Sommes 32 bits : I_ref <= 255 ; I_cur en Q4 (<= 4080)
 *    Spp <= 1,7e7 ; Spc4 <= 2,8e8 ; Sc4 <= 1,1e6   (266 points)
 * ==================================================================== */
#ifndef PHOTO_COMP
#define PHOTO_COMP 1        /* 1 : compensation gain/offset ; 0 : désactivée (a = 1, b = 0) */
#endif
#define GN_MAX_POINTS 272
#define H_MIN         256   /* plancher de H : évite /0 et gèle un paramètre sans texture */
#define GN_FULL       1     /* 1 : système 4x4 complet (couplages), 0 : diagonal d'origine */

typedef struct { int32_t n, sp, spp, sc4, spc4; } photo_sums_t;

static inline void photo_sums_add(photo_sums_t *s, int32_t pix_ref, int32_t ic16)
{
    int32_t ic4 = ic16 >> 12;
    s->n++;
    s->sp   += pix_ref;
    s->spp  += pix_ref * pix_ref;
    s->sc4  += ic4;
    s->spc4 += pix_ref * ic4;
}

/* Régression I_cur = a·I_ref + b en forme fermée (a en Q8, b en Q8 niveaux de gris) */
static inline void photo_fit(const photo_sums_t *s, int32_t *a_q8, int32_t *b_q8)
{
    *a_q8 = 256;
    *b_q8 = 0;
#if PHOTO_COMP
    if (s->n < 8) return;
    const int64_t n   = s->n;
    const int64_t den = n * s->spp - (int64_t)s->sp * s->sp;      /* n² · var(I_ref) */
    const int64_t num = n * s->spc4 - (int64_t)s->sp * s->sc4;    /* n² · cov, I_cur en Q4 */
    int32_t a = 256;
    if (den > n * n) {                                            /* variance de référence >= 1 niveau² */
        a = (int32_t)((num << 4) / den);
        if (a < 128) a = 128;
        if (a > 512) a = 512;
    }
    /* b = (Sc - a·Sp) / n   en Q4, puis Q8 */
    int32_t b_q4 = (int32_t)((s->sc4 - (int32_t)(((int64_t)a * s->sp) >> 4)) / (int32_t)n);
    int32_t b = b_q4 << 4;
    if (b >  (80 << 8)) b =  (80 << 8);
    if (b < -(80 << 8)) b = -(80 << 8);
    *a_q8 = a;
    *b_q8 = b;
#endif
}

uint32_t huber_cost_q16(
    uint32_t *points_ref,
    uint16_t nb_points,
    uint8_t *img_cur,
    uint16_t jdim,
    uint16_t idim,
    transform_param_q16_t *p,
    int32_t huber_delta_q16
) {
    const int32_t c = q16_cos(p->theta);
    const int32_t s = q16_sin(p->theta);
    const int32_t scale = Q16_ONE + p->div;
    const int32_t d8 = huber_delta_q16 >> 8;             /* delta en Q8 (niveaux de gris x 256) */

    int32_t ic8[GN_MAX_POINTS / 2 + 1];
    int32_t pr [GN_MAX_POINTS / 2 + 1];
    photo_sums_t ps = {0, 0, 0, 0, 0};
    int n = 0;

    /* passe 1 : lecture bilinéaire + sommes photométriques */
    for (uint16_t i_pts = 0; i_pts < nb_points && n < GN_MAX_POINTS / 2 + 1; i_pts += 2) {
        uint32_t wpt = points_ref[i_pts];

        int32_t y = (wpt >> Y_SHIFT) & COORD_MASK;
        int32_t x = (wpt >> X_SHIFT) & COORD_MASK;
        int32_t pix_ref = (wpt >> PIX_SHIFT) & PIX_MASK;

        int32_t dx = q16_mul((x << Q16_SHIFT) - p->vp_x, scale);
        int32_t dy = q16_mul((y << Q16_SHIFT) - p->vp_y, scale);

        int32_t dxr = q16_mul(dx, c) - q16_mul(dy, s);
        int32_t dyr = q16_mul(dx, s) + q16_mul(dy, c);

        int32_t xw = p->vp_x + dxr + p->tx;
        int32_t yw = p->vp_y + dyr + p->ty;

        int32_t xi = xw >> Q16_SHIFT;
        int32_t yi = yw >> Q16_SHIFT;

        if (xi >= 0 && xi <= jdim-8 && yi >= 0 && yi <= idim-8) { // 8 pour les images réduites en prenant en compte l'interpolation
            int32_t Ic16 = read_bilineaire(img_cur, xw, yw, idim, jdim);
            ic8[n] = Ic16 >> 8;
            pr[n]  = pix_ref;
            photo_sums_add(&ps, pix_ref, Ic16);
            n++;
        }
    }

    if (n < 8) return UINT32_MAX;

    int32_t a_q8, b_q8;
    photo_fit(&ps, &a_q8, &b_q8);

    /* passe 2 : coût de Huber sur le résidu compensé, en 32 bits */
    uint32_t cost = 0;
    for (int k = 0; k < n; k++) {
        int32_t e8  = ic8[k] - (a_q8 * pr[k] + b_q8);
        int32_t ae8 = e8 >= 0 ? e8 : -e8;
        int32_t rho = (ae8 < d8) ? ae8 * ae8 : 2 * d8 * ae8 - d8 * d8;
        cost += (uint32_t)(rho >> 6);                    /* <= 1,2e7 par point, x133 < 2^32 */
    }
    return cost / (uint32_t)n;                           /* niveaux de gris² x 1024 */
}

uint32_t exhaustive_init_ex(
    uint32_t *points_ref,
    uint16_t nb_points,
    uint8_t *img_cur,
    uint16_t jdim,
    uint16_t idim,
    transform_param_q16_t *p_init,
    int32_t huber_delta_q16,
    uint16_t *uniq_q8
) {
    static const int32_t theta_vals[5] = { -13107, -6554, 0, 6554, 13107 };

    uint32_t costs[125];
    uint32_t best_cost = UINT32_MAX;
    int best_idx = -1;
    int idx = 0;

    for (uint8_t k = 0; k < 5; k++) {
        for (int32_t ty = -4; ty <= 4; ty += 2) {
            for (int32_t tx = -4; tx <= 4; tx += 2) {

                transform_param_q16_t p_test = {
                    .div   = 0,
                    .theta = theta_vals[k],
                    .tx    = tx << Q16_SHIFT,
                    .ty    = ty << Q16_SHIFT,
                    .vp_x  = p_init->vp_x,
                    .vp_y  = p_init->vp_y
                };

                uint32_t c = huber_cost_q16(points_ref, nb_points, img_cur, jdim, idim, &p_test, huber_delta_q16);
                costs[idx] = c;

                if (c < best_cost) {
                    best_cost = c;
                    best_idx = idx;
                    p_init->div = p_test.div;
                    p_init->theta = p_test.theta;
                    p_init->tx = p_test.tx;
                    p_init->ty = p_test.ty;
                }
                idx++;
            }
        }
    }

    if (uniq_q8) {
        *uniq_q8 = 0;
        if (best_idx >= 0) {
            /* meilleur candidat « distinct » : autre angle, ou translation éloignée d'au moins 2 pas de grille */
            const int kb = best_idx / 25, yb = (best_idx / 5) % 5, xb = best_idx % 5;
            uint32_t second = UINT32_MAX;
            for (int j = 0; j < 125; j++) {
                const int kk = j / 25, yy = (j / 5) % 5, xx = j % 5;
                const int dyy = yy > yb ? yy - yb : yb - yy;
                const int dxx = xx > xb ? xx - xb : xb - xx;
                if ((kk != kb || dyy >= 2 || dxx >= 2) && costs[j] < second) second = costs[j];
            }
            uint32_t base = best_cost > 0 ? best_cost : 1;
            uint64_t u = ((uint64_t)second << 8) / base;
            *uniq_q8 = (uint16_t)(u > 65535 ? 65535 : u);
        }
    }
    return best_cost;
}

uint32_t exhaustive_init(
    uint32_t *points_ref,
    uint16_t nb_points,
    uint8_t *img_cur,
    transform_param_q16_t *p_init,
    int32_t huber_delta_q16
) {
    return exhaustive_init_ex(points_ref, nb_points, img_cur, JDIM_R, IDIM_R, p_init, huber_delta_q16, NULL);
}



void huber_gradient_q16(
    uint32_t *points_ref,
    int nb_points,
    uint8_t *img_cur,
    int jdim, int idim,
    transform_param_q16_t *p,
    int32_t huber_delta_q16,
    transform_grad_q16_t *g_out
)
{
    int64_t g_div = 0;
    int64_t g_theta = 0;
    int64_t g_tx = 0;
    int64_t g_ty = 0;


    int32_t c = q16_cos(p->theta);
    int32_t s = q16_sin(p->theta);
    int32_t scale = Q16_ONE + p->div;
    int edg = 16;
    if(idim < 64){
        edg = 8;
    }

    for (int i = 0; i < nb_points; i++) {

        uint32_t w = points_ref[i];

        int32_t y = (w >> Y_SHIFT) & COORD_MASK;
        int32_t x = (w >> X_SHIFT) & COORD_MASK;
        int32_t pix_ref = (w >> PIX_SHIFT) & PIX_MASK;

        int32_t x_q = x << Q16_SHIFT;
        int32_t y_q = y << Q16_SHIFT;

        int32_t dx = x_q - p->vp_x;
        int32_t dy = y_q - p->vp_y;

        int32_t dxp = q16_mul(dx, scale);
        int32_t dyp = q16_mul(dy, scale);

        int32_t dxr = q16_mul(dxp, c) - q16_mul(dyp, s);
        int32_t dyr = q16_mul(dxp, s) + q16_mul(dyp, c);

        int32_t xw = p->vp_x + dxr + p->tx;
        int32_t yw = p->vp_y + dyr + p->ty;

        int xi = xw >> Q16_SHIFT;
        int yi = yw >> Q16_SHIFT;

        if (xi <= 0 || xi >= jdim - edg ||
            yi <= 0 || yi >= idim - edg)
            continue;

        /* ---- erreur photométrique ---- */
        int32_t Ic = read_bilineaire(img_cur, xw, yw, idim, jdim);
        int32_t e = Ic - (pix_ref << Q16_SHIFT);  // Q16.16

        /* ---- dérivée du Huber ---- */
        int32_t ae = e >= 0 ? e : -e;
        int32_t w_h;

        if (ae < huber_delta_q16) {
            w_h = e << 1;  // 2e
        } else {
            w_h = (e >= 0) ? (huber_delta_q16 << 1)
                           : -(huber_delta_q16 << 1);
        }

        /* ---- simple gradient image ---- */
        // décentré de 0.5 pixel mais suffisant pour une descente de gradient sanchant le filtrage gaussien appliqué à l'image
        int32_t Ix =
            ((int32_t)img_cur[yi * jdim + xi + 1]
           - (int32_t)img_cur[yi * jdim + xi]) << Q16_SHIFT;

        int32_t Iy =
            ((int32_t)img_cur[(yi + 1) * jdim + xi]
           - (int32_t)img_cur[yi * jdim + xi]) << Q16_SHIFT;

        /* ---- dérivées géométriques ---- */
        int32_t dxd_div = q16_mul(dx, c) - q16_mul(dy, s);
        int32_t dyd_div = q16_mul(dx, s) + q16_mul(dy, c);

        int32_t dxd_th = -q16_mul(dxp, s) - q16_mul(dyp, c);
        int32_t dyd_th =  q16_mul(dxp, c) - q16_mul(dyp, s);

        /* ---- accumulation gradient ---- */
        g_div   += (int64_t)w_h *
                   ((int64_t)Ix * dxd_div +
                    (int64_t)Iy * dyd_div) >> Q16_SHIFT;

        g_theta += (int64_t)w_h *
                   ((int64_t)Ix * dxd_th +
                    (int64_t)Iy * dyd_th) >> Q16_SHIFT;

        g_tx += (int64_t)w_h * Ix;
        g_ty += (int64_t)w_h * Iy;
    }
    // division par 256 (environ égal au nombre de points) 
    // calcul exact non nécessaire car ici seule la direction compte : variable = variable - k * signe(grad)
    g_div = g_div >> 8;
    g_theta = g_theta >> 8;
    g_tx = g_tx >> 8;
    g_ty = g_ty >> 8;
    g_out->div   = (int32_t)(g_div   >> Q16_SHIFT);
    g_out->theta = (int32_t)(g_theta >> Q16_SHIFT);
    g_out->tx    = (int32_t)(g_tx    >> Q16_SHIFT);
    g_out->ty    = (int32_t)(g_ty    >> Q16_SHIFT);
}


/* ====================================================================
 *  Descente par le signe (corrigée) : conservée pour comparaison / repli
 *  Corrections : alpha en Q15 (plus de débordement int32 : 32768*29491 < 2^31)
 *                et sens de la mise à jour (g est le vrai gradient -> p -= pas).
 * ==================================================================== */
void optim_huber_grad_q16(
    uint8_t *img_cur, int idim, int jdim,
    uint32_t *points_ref, int nb_points,
    transform_param_q16_t *p, int nb_iter,
    int32_t step0_tx, int32_t step0_ty, int32_t step0_theta, int32_t step0_div, int32_t huber_delta_q16, int32_t *logs)
{
    (void)logs;
    int32_t alpha_q15 = 1 << 15;                         // alpha = 1.0 en Q15

    for (int it = 0; it < nb_iter; it++) {
        alpha_q15 = (alpha_q15 * 29491) >> 15;           // x0.9 (29491 = 0.9 en Q15)

        // step0 < 2^16 x quelques px : step0 * alpha_q15 reste < 2^31 tant que step0 < 65535 (1 px Q16)
        int32_t step_tx    = (int32_t)(((int64_t)step0_tx    * alpha_q15) >> 15);
        int32_t step_ty    = (int32_t)(((int64_t)step0_ty    * alpha_q15) >> 15);
        int32_t step_theta = (int32_t)(((int64_t)step0_theta * alpha_q15) >> 15);
        int32_t step_div   = (int32_t)(((int64_t)step0_div   * alpha_q15) >> 15);

        transform_grad_q16_t g;
        huber_gradient_q16(points_ref, nb_points, img_cur, jdim, idim, p, huber_delta_q16, &g);

        if (g.tx > 0)         p->tx -= step_tx;
        else if (g.tx < 0)    p->tx += step_tx;

        if (g.ty > 0)         p->ty -= step_ty;
        else if (g.ty < 0)    p->ty += step_ty;

        if (g.theta > 0)      p->theta -= step_theta;
        else if (g.theta < 0) p->theta += step_theta;

        if (g.div > 0)        p->div -= step_div;
        else if (g.div < 0)   p->div += step_div;
    }
}

/* ====================================================================
 *  Gauss-Newton diagonal, 32 bits dans la boucle des points
 *    pas_i = - g_i / (H_ii + H_MIN)   (g = Σ psi(e)·J_i, H_ii = Σ w(e)·J_i²)
 *  Invariant au contraste ; tx, ty, theta' = LEVER·theta, div' = LEVER·div en pixels.
 *  Compensation photométrique I_cur ≈ a·I_ref + b recalculée à chaque itération
 *  (a, b issus de l'itération précédente ; une passe préliminaire les initialise).
 * ==================================================================== */
typedef struct {
    int32_t g[4];
    int32_t h[4];
#if GN_FULL
    int32_t hx[6];       /* termes croisés : 01 02 03 12 13 23 */
#endif
    uint32_t cost;       /* Σ rho >> 6 (niveaux² x 1024) */
    int32_t n;
    photo_sums_t ps;
} gn_acc_t;

static void gn_accumulate(uint32_t *points_ref, int nb_points, uint8_t *img_cur,
                          int jdim, int idim, const transform_param_q16_t *p,
                          int lever_sh, int32_t a_q8, int32_t b_q8, int32_t d8, gn_acc_t *a)
{
    const int32_t c = q16_cos(p->theta);
    const int32_t s = q16_sin(p->theta);
    const int32_t scale = Q16_ONE + p->div;
    const int edg = (idim < 64) ? 8 : 16;
    const int clz_d = __builtin_clz((uint32_t)d8);

    for (int i = 0; i < 4; i++) { a->g[i] = 0; a->h[i] = 0; }
#if GN_FULL
    for (int i = 0; i < 6; i++) a->hx[i] = 0;
#endif
    a->cost = 0; a->n = 0;
    a->ps.n = a->ps.sp = a->ps.spp = a->ps.sc4 = a->ps.spc4 = 0;

    for (int i = 0; i < nb_points; i++) {
        const uint32_t w = points_ref[i];
        const int32_t y = (w >> Y_SHIFT) & COORD_MASK;
        const int32_t x = (w >> X_SHIFT) & COORD_MASK;
        const int32_t pix_ref = (w >> PIX_SHIFT) & PIX_MASK;

        const int32_t dxp = q16_mul((x << Q16_SHIFT) - p->vp_x, scale);
        const int32_t dyp = q16_mul((y << Q16_SHIFT) - p->vp_y, scale);
        const int32_t dxr = q16_mul(dxp, c) - q16_mul(dyp, s);
        const int32_t dyr = q16_mul(dxp, s) + q16_mul(dyp, c);

        const int32_t xw = p->vp_x + dxr + p->tx;
        const int32_t yw = p->vp_y + dyr + p->ty;
        const int xi = xw >> Q16_SHIFT;
        const int yi = yw >> Q16_SHIFT;
        if (xi <= 0 || xi >= jdim - edg || yi <= 0 || yi >= idim - edg) continue;

        const int32_t Ic16 = read_bilineaire(img_cur, xw, yw, idim, jdim);
        photo_sums_add(&a->ps, pix_ref, Ic16);

        /* erreur compensée en Q8 (niveaux x 256), |e8| <= ~1,3e5 */
        const int32_t e8  = (Ic16 >> 8) - (a_q8 * pix_ref + b_q8);
        const int32_t ae8 = e8 < 0 ? -e8 : e8;
        const int32_t psi = e8 > d8 ? d8 : (e8 < -d8 ? -d8 : e8);
        const int sh = (ae8 > d8) ? (clz_d - __builtin_clz((uint32_t)ae8)) : 0;   /* poids ≈ 2^-sh */
        const int32_t rho = (ae8 < d8) ? ae8 * ae8 : 2 * d8 * ae8 - d8 * d8;
        a->cost += (uint32_t)(rho >> 6);

        const int32_t Ix = (int32_t)img_cur[yi * jdim + xi + 1]   - (int32_t)img_cur[yi * jdim + xi];
        const int32_t Iy = (int32_t)img_cur[(yi + 1) * jdim + xi] - (int32_t)img_cur[yi * jdim + xi];

        const int32_t rx = dxr >> 12;                    /* Q4 px */
        const int32_t ry = dyr >> 12;
        const int32_t J0 = Ix;
        const int32_t J1 = Iy;
        const int32_t J2 = (Iy * rx - Ix * ry) >> (4 + lever_sh);   /* theta' */
        const int32_t J3 = (Ix * rx + Iy * ry) >> (4 + lever_sh);   /* div'   */

        a->g[0] += psi * J0;  a->h[0] += (J0 * J0) >> sh;
        a->g[1] += psi * J1;  a->h[1] += (J1 * J1) >> sh;
        a->g[2] += psi * J2;  a->h[2] += (J2 * J2) >> sh;
        a->g[3] += psi * J3;  a->h[3] += (J3 * J3) >> sh;
#if GN_FULL
        /* |somme| <= sqrt(h_ii * h_jj) : pas de débordement supplémentaire */
        a->hx[0] += (J0 * J1) >> sh;  a->hx[1] += (J0 * J2) >> sh;  a->hx[2] += (J0 * J3) >> sh;
        a->hx[3] += (J1 * J2) >> sh;  a->hx[4] += (J1 * J3) >> sh;  a->hx[5] += (J2 * J3) >> sh;
#endif
        a->n++;
    }
}

#if GN_FULL
/* Résout (H + amortissement) d = 256.g par LDLt en float, une fois par itération.
   Retourne 0 si la matrice n'est pas définie positive (repli sur le diagonal).
   fp-contract=off : pas de fusion multiplication-addition, pour la comparaison PC / carte. */
__attribute__((optimize("fp-contract=off")))
static int gn_solve4(const gn_acc_t *a, float d[4])
{
    static const int IDX[4][4] = { {-1, 0, 1, 2}, {0, -1, 3, 4}, {1, 3, -1, 5}, {2, 4, 5, -1} };
    float L[4][4], D[4];

    for (int j = 0; j < 4; j++) {
        const int32_t hd = a->h[j] + H_MIN;
        float v = (float)hd + (float)(hd >> 6);              /* diagonale + 1/64 */
        for (int k = 0; k < j; k++) v -= L[j][k] * L[j][k] * D[k];
        if (!(v > 1.0f)) return 0;
        D[j] = v;
        for (int i = j + 1; i < 4; i++) {
            float w = (float)a->hx[IDX[i][j]];
            for (int k = 0; k < j; k++) w -= L[i][k] * L[j][k] * D[k];
            L[i][j] = w / v;
        }
    }
    for (int i = 0; i < 4; i++) {
        d[i] = (float)a->g[i] * 256.0f;
        for (int k = 0; k < i; k++) d[i] -= L[i][k] * d[k];
    }
    for (int i = 0; i < 4; i++) d[i] /= D[i];
    for (int i = 3; i >= 0; i--)
        for (int k = i + 1; k < 4; k++) d[i] -= L[k][i] * d[k];
    return 1;
}
#endif

void optim_gn_diag_q16(uint8_t *img_cur, int idim, int jdim,
                       uint32_t *points_ref, int nb_points,
                       transform_param_q16_t *p, int nb_iter_max, int lever_sh,
                       int32_t huber_delta_q16, motion_quality_t *q)
{
    static const int32_t MAX_STEP[4] = { 4 << 16, 4 << 16, 6 << 16, 3 << 16 };
    const int32_t STOP = 1 << 11;                        /* 1/32 px */
    const int32_t d8 = huber_delta_q16 >> 8;
    gn_acc_t a;
    int32_t a_q8 = 256, b_q8 = 0;
    uint8_t it_done = 0, converged = 0;

    /* passe préliminaire : estimation initiale de a, b */
    gn_accumulate(points_ref, nb_points, img_cur, jdim, idim, p, lever_sh, a_q8, b_q8, d8, &a);
    photo_fit(&a.ps, &a_q8, &b_q8);

    for (int it = 0; it < nb_iter_max; it++) {
        gn_accumulate(points_ref, nb_points, img_cur, jdim, idim, p, lever_sh, a_q8, b_q8, d8, &a);
        photo_fit(&a.ps, &a_q8, &b_q8);                  /* servira à l'itération suivante */
        it_done++;
        if (a.n < 8) break;

        int32_t st[4];
        int solved = 0;
#if GN_FULL
        float df[4];
        solved = gn_solve4(&a, df);
        if (solved) {
            for (int i = 0; i < 4; i++) {                    /* pas complet, borné */
                const float m = (float)MAX_STEP[i];
                st[i] = (int32_t)(df[i] > m ? m : (df[i] < -m ? -m : df[i]));
            }
        }
#endif
        for (int i = 0; i < 4 && !solved; i++) {
            int32_t d = (int32_t)(((int64_t)a.g[i] << 8) / (a.h[i] + H_MIN));   /* px Q16 */
            if (d >  MAX_STEP[i]) d =  MAX_STEP[i];
            if (d < -MAX_STEP[i]) d = -MAX_STEP[i];
            st[i] = (d * 3) >> 2;
        }
        p->tx    -= st[0];
        p->ty    -= st[1];
        p->theta -= st[2] >> lever_sh;
        p->div   -= st[3] >> lever_sh;

        const int32_t a0 = st[0] < 0 ? -st[0] : st[0];
        const int32_t a1 = st[1] < 0 ? -st[1] : st[1];
        const int32_t a2 = st[2] < 0 ? -st[2] : st[2];
        if (a0 < STOP && a1 < STOP && a2 < STOP) { converged = 1; break; }
    }

    if (q) {
        gn_accumulate(points_ref, nb_points, img_cur, jdim, idim, p, lever_sh, a_q8, b_q8, d8, &a);
        q->n_valid = (uint16_t)a.n;
        q->n_iter  = it_done;
        q->flags   = (uint8_t)((converged ? 1 : 0) | (a.n < 24 ? 2 : 0));
        q->h_tx    = a.h[0];
        q->h_ty    = a.h[1];
        q->gain_q8 = (int16_t)a_q8;
        q->offset_q4 = (int16_t)(b_q8 >> 4);
        if (a.n >= 8) {
            const int64_t n = a.n;
            const int64_t var_n2 = n * a.ps.spp - (int64_t)a.ps.sp * a.ps.sp;   /* n² var */
            int64_t v = var_n2 > n * n ? var_n2 : n * n;
            /* coût moyen / variance : (a.cost / n / 1024) / (v / n²) = a.cost·n / (1024·v),
               soit a.cost·n / (4·v) en Q8, décalé ensuite jusqu'à COST_NORM_BITS */
            int64_t cn = (((int64_t)a.cost * n) << (COST_NORM_BITS - 8)) / 4 / v;
            q->cost_norm_q8 = (uint32_t)(cn > 0x7FFFFFFF ? 0x7FFFFFFF : cn);
        } else {
            q->cost_norm_q8 = 0x7FFFFFFF;
        }
        /* uniq_q8 : laissé tel quel (renseigné par l'appelant) */
    }
}
