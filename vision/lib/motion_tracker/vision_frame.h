/* Trame 0x44 : module vision -> module de navigation. Spécification : TRAME_VISION_V3.md.
 * Mêmes échelles et même ordre d'octets que vision_frame.py (petit-boutiste). Entiers uniquement : pas de flottant. */
#ifndef VISION_FRAME_H
#define VISION_FRAME_H
#include <stdint.h>
#include <stddef.h>

#define VF_FMT 0x44
#define VF_MAX_EST 5
#define VF_EST_SIZE 13
#define VF_HEAD_SIZE 23
#define VF_MAX_SIZE (VF_HEAD_SIZE + VF_EST_SIZE * VF_MAX_EST + 1)

/* drapeaux d'une estimation (bits 0..4) ; type dans les bits 5..6 */
#define VF_E_CONV 1
#define VF_E_FEW 2
#define VF_E_USABLE 4
#define VF_E_PROBE 8
#define VF_E_PRIOR 16
#define VF_KIND_PREV 0
#define VF_KIND_KEY 1
#define VF_KIND_RELOC 2
/* drapeaux de l'image */
#define VF_F_NEWKEY 1
#define VF_F_PSI_OK 2
#define VF_F_LOST 4

typedef struct {
    uint8_t  age;          /* écart d'images avec la référence */
    int32_t  theta_q16;    /* rad * 65536 (échelle interne Params.theta) */
    int32_t  tx_q16;       /* px * 65536 */
    int32_t  ty_q16;
    int32_t  div_q16;      /* sans unité * 65536 */
    uint32_t cost_q16;     /* coût normalisé * 65536 (cost_norm_q8 du module) */
    uint16_t n_valid;
    uint8_t  flags;        /* bits 0..4 */
    uint8_t  kind;
} vf_est_t;

typedef struct {
    uint16_t frame_id;
    uint32_t t_capture_ms;
    uint8_t  flags, n_bank, n_desc, n_est;
    int32_t  psi_centideg;      /* cap interne, 0,01° */
    uint32_t psi_sigma_cdeg50;  /* sigma * 50 (°) */
    uint16_t gain_q6;           /* gain photométrique * 64 */
    uint16_t h_tx, h_ty;
    vf_est_t est[VF_MAX_EST];
} vf_frame_t;

static inline int32_t vf_rshift_round(int32_t v, int s) { return (v + (1 << (s - 1))) >> s; }
static inline int16_t vf_sat16(int32_t v) { return v > 32767 ? 32767 : (v < -32768 ? -32768 : (int16_t)v); }
static inline uint8_t vf_sat8(int32_t v) { return v > 255 ? 255 : (v < 0 ? 0 : (uint8_t)v); }
static inline uint16_t vf_satu16(int32_t v) { return v > 65535 ? 65535 : (v < 0 ? 0 : (uint16_t)v); }
static inline void vf_p16(uint8_t *b, size_t *o, uint16_t v) { b[(*o)++] = v & 0xFF; b[(*o)++] = v >> 8; }
static inline void vf_p32(uint8_t *b, size_t *o, uint32_t v) { vf_p16(b, o, v & 0xFFFF); vf_p16(b, o, v >> 16); }

/* Écrit la trame dans buf (>= VF_MAX_SIZE) ; retourne la taille. */
static inline size_t vf_pack(const vf_frame_t *f, uint8_t *buf)
{
    size_t o = 0;
    uint8_t n = f->n_est > VF_MAX_EST ? VF_MAX_EST : f->n_est;
    buf[o++] = 0xAA; buf[o++] = 0x55; buf[o++] = 0xCC; buf[o++] = 0x33;
    buf[o++] = VF_FMT;
    vf_p16(buf, &o, f->frame_id);
    vf_p32(buf, &o, f->t_capture_ms);
    buf[o++] = n; buf[o++] = f->flags; buf[o++] = f->n_bank; buf[o++] = f->n_desc;
    vf_p16(buf, &o, (uint16_t)vf_sat16(f->psi_centideg));
    buf[o++] = vf_sat8((int32_t)f->psi_sigma_cdeg50);
    buf[o++] = vf_sat8((int32_t)f->gain_q6);
    vf_p16(buf, &o, f->h_tx); vf_p16(buf, &o, f->h_ty);
    for (uint8_t i = 0; i < n; i++) {
        const vf_est_t *e = &f->est[i];
        buf[o++] = e->age;
        vf_p16(buf, &o, (uint16_t)vf_sat16(vf_rshift_round(e->theta_q16, 3)));    /* 65536 -> 8192 */
        vf_p16(buf, &o, (uint16_t)vf_sat16(vf_rshift_round(e->tx_q16, 10)));      /* 65536 -> 64 */
        vf_p16(buf, &o, (uint16_t)vf_sat16(vf_rshift_round(e->ty_q16, 10)));
        vf_p16(buf, &o, (uint16_t)vf_sat16(vf_rshift_round(e->div_q16, 3)));
        vf_p16(buf, &o, vf_satu16((int32_t)(e->cost_q16 > 65535 ? 65535 : e->cost_q16)));
        buf[o++] = vf_sat8(e->n_valid >> 1);
        buf[o++] = (uint8_t)((e->flags & 0x1F) | ((e->kind & 3) << 5));
    }
    uint8_t x = 0;
    for (size_t i = 0; i < o; i++) x ^= buf[i];
    buf[o++] = x;
    return o;
}
#endif
