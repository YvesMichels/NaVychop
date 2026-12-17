#include <string.h>
#include "motion_tracker.h"

mt_state_t mt_state;

void mt_reset(void) { memset(&mt_state, 0, sizeof(mt_state)); }

static inline int32_t clamp32(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : (v > hi ? hi : v); }

static uint32_t isqrt64(uint64_t x)
{
    uint64_t r = 0, b = 1ULL << 62;
    while (b > x) b >>= 2;
    while (b) {
        if (x >= r + b) { x -= r + b; r = (r >> 1) + b; }
        else r >>= 1;
        b >>= 2;
    }
    return (uint32_t)r;
}

uint32_t mt_init_reduced(uint32_t *points_ref_red, uint16_t nb_points, uint8_t *im_conv_red,
                         uint16_t jdim, uint16_t idim, transform_param_q16_t *p_red,
                         int32_t huber_delta_q16, uint16_t *uniq_q8)
{
    /* 1. grille d'origine (125 candidats, zoom nul) : modifie p_red */
    uint32_t best = exhaustive_init_ex(points_ref_red, nb_points, im_conv_red, jdim, idim, p_red, huber_delta_q16, uniq_q8);
    mt_state.used_prior = 0;

#if MT_PRIOR_GRID
    /* 2. mini-grille 3x3x3 centrée sur le mouvement précédent (échelle réduite : translation / 8) */
    if (mt_state.prior_valid) {
        const transform_param_q16_t *pv = &mt_state.prev;
        const int32_t cx = pv->tx >> 3, cy = pv->ty >> 3, ct = pv->theta;
        const int32_t cd = clamp32(pv->div, MT_DIV_MIN_Q16, MT_DIV_MAX_Q16);
        uint32_t best_p = UINT32_MAX;
        transform_param_q16_t pb = *p_red;
        for (int kt = -1; kt <= 1; kt++) {
            for (int iy = -1; iy <= 1; iy++) {
                for (int ix = -1; ix <= 1; ix++) {
                    transform_param_q16_t pt;
                    pt.div = cd;
                    pt.theta = ct + kt * MT_GRID_STEP_TH_Q16;
                    pt.tx = cx + ix * MT_GRID_STEP_PX_Q16;
                    pt.ty = cy + iy * MT_GRID_STEP_PX_Q16;
                    pt.vp_x = p_red->vp_x;
                    pt.vp_y = p_red->vp_y;
                    uint32_t c = huber_cost_q16(points_ref_red, nb_points, im_conv_red, jdim, idim, &pt, huber_delta_q16);
                    if (c < best_p) { best_p = c; pb = pt; }
                }
            }
        }
        if (best_p < best) {
            best = best_p;
            p_red->div = pb.div; p_red->theta = pb.theta; p_red->tx = pb.tx; p_red->ty = pb.ty;
            mt_state.used_prior = 1;
        }
    }
#endif
    return best;
}

void mt_update(const transform_param_q16_t *p_full, const motion_quality_t *q)
{
    mt_state_t *s = &mt_state;
    const uint8_t ok = (q->n_valid >= MT_USABLE_NVALID && q->cost_norm_q8 <= MT_USABLE_COST_Q16) ? 1 : 0;
    s->ok = ok;
    if (ok) {
        s->prev = *p_full;
        s->prior_valid = 1;
        s->n_bad = 0;
        /* cap : theta (rad Q16) -> 0,01° ; 18000 / PI_Q16 (205887) */
        s->psi_cdeg += (int32_t)((int64_t)p_full->theta * 18000 / 205887);
        uint32_t st = 13u + (uint32_t)(((uint64_t)q->cost_norm_q8 * 260u) >> 16);   /* 0,25° (1 + 20 coût), en 0,02° */
        if (st > 255u) st = 255u;
        s->psi_var += (uint64_t)st * st;
    } else {
        s->prior_valid = 0;
        if (s->n_bad < 255) s->n_bad++;
        s->psi_var += 255ull * 255ull;
    }
}

void mt_fill_frame(vf_frame_t *f, uint16_t frame_id, uint32_t t_capture_ms,
                   const transform_param_q16_t *p_full, const motion_quality_t *q)
{
    const mt_state_t *s = &mt_state;
    memset(f, 0, sizeof(*f));
    f->frame_id = frame_id;
    f->t_capture_ms = t_capture_ms;
    f->flags = (uint8_t)((s->n_bad == 0 ? VF_F_PSI_OK : 0) | (s->n_bad >= MT_LOST_AFTER ? VF_F_LOST : 0));
    f->n_bank = 0;
    f->n_desc = 0;
    f->psi_centideg = s->psi_cdeg;
    f->psi_sigma_cdeg50 = isqrt64(s->psi_var);               /* (0,02°) -> 0,02° : même unité que la trame */
    f->gain_q6 = (uint16_t)((q->gain_q8 + 2) >> 2);
    f->h_tx = vf_satu16((int32_t)((uint32_t)q->h_tx >> 10 > 65535u ? 65535u : (uint32_t)q->h_tx >> 10));
    f->h_ty = vf_satu16((int32_t)((uint32_t)q->h_ty >> 10 > 65535u ? 65535u : (uint32_t)q->h_ty >> 10));
    f->n_est = 1;
    vf_est_t *e = &f->est[0];
    e->age = 1;
    e->theta_q16 = p_full->theta;
    e->tx_q16 = p_full->tx;
    e->ty_q16 = p_full->ty;
    e->div_q16 = p_full->div;
    e->cost_q16 = q->cost_norm_q8;
    e->n_valid = q->n_valid;
    e->flags = (uint8_t)(((q->flags & 1) ? VF_E_CONV : 0) | ((q->flags & 2) ? VF_E_FEW : 0) |
                         (s->ok ? VF_E_USABLE : 0) | (s->used_prior ? VF_E_PRIOR : 0));
    e->kind = VF_KIND_PREV;
}
