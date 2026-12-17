#include "vision_rx.h"
#include <string.h>

static inline uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static inline int16_t sat16(int32_t v) { return v > 32767 ? 32767 : (v < -32768 ? -32768 : (int16_t)v); }

void vision_rx_init(VisionRx *r)
{
    memset(r, 0, sizeof(*r));
}

const VisionRxStats *vision_rx_stats(const VisionRx *r) { return &r->st; }

// Taille des formats de longueur fixe (0 = format inconnu ou longueur variable)
static uint8_t size_for_fmt(uint8_t fmt)
{
    return fmt == VISION_FMT_V1 ? VISION_SIZE_V1 : (fmt == VISION_FMT_V2 ? VISION_SIZE_V2 : 0);
}

static inline uint8_t v3_size(uint8_t n_est) { return (uint8_t)(VISION_V3_HEAD_SIZE + VISION_V3_EST_SIZE * n_est + 1); }

// Décale le tampon jusqu'au prochain 0xAA possible (>= indice 1) et rejoue les octets restants.
static bool resync(VisionRx *r, uint32_t now_ms, VisionMeas *m);

// Datation : filtre minimum de (t_locale - t_ref_cam) avec oubli lent (dérive des quartz). Retourne l'offset (ms).
static int32_t update_offset(VisionRx *r, uint8_t fmt, uint32_t now_ms, uint32_t t_ref_cam)
{
    if (r->have_offset && r->last_fmt != fmt) r->have_offset = false;      // changement de format : référence différente
    r->last_fmt = fmt;
    const int32_t d_q4 = (int32_t)(now_ms - t_ref_cam) * 16;
    if (!r->have_offset) { r->offset_q4 = d_q4; r->have_offset = true; }
    else if (d_q4 < r->offset_q4) r->offset_q4 = d_q4;                      // trame lue au plus tôt : nouvelle borne
    else r->offset_q4 += (d_q4 - r->offset_q4) >> 8;                        // oubli lent
    r->st.offset_q4 = r->offset_q4;
    return (r->offset_q4 + 8) >> 4;
}

static void count_missed(VisionRx *r, uint16_t id)
{
    if (r->have_id) {
        const uint16_t gap = (uint16_t)(id - r->last_id);
        if (gap > 1 && gap < 1000) r->st.n_missed += gap - 1;
    }
    r->last_id = id;
    r->have_id = true;
}

static void decode_v3(VisionRx *r, uint32_t now_ms, VisionMeas *m)
{
    const uint8_t *b = r->buf;
    const uint8_t n = b[VISION_V3_NEST_IDX];

    m->frame_id  = rd16(&b[5]);
    m->t_cam_ms  = rd32(&b[7]);
    m->n_est     = n;
    m->v3_flags  = b[12];
    m->n_bank    = b[13];
    m->n_desc    = b[14];
    m->psi_cdeg  = (int16_t)rd16(&b[15]);
    m->psi_sig_50 = b[17];
    m->gain_q8   = (int16_t)((uint16_t)b[18] * 4u);        // x64 -> x256
    m->h_tx_k    = rd16(&b[19]);
    m->h_ty_k    = rd16(&b[21]);

    for (uint8_t i = 0; i < n; i++) {
        const uint8_t *e = &b[VISION_V3_HEAD_SIZE + VISION_V3_EST_SIZE * i];
        VisionEst &o = m->est[i];
        o.age       = e[0];
        o.theta_q13 = (int16_t)rd16(&e[1]);
        o.tx_q6     = (int16_t)rd16(&e[3]);
        o.ty_q6     = (int16_t)rd16(&e[5]);
        o.div_q13   = (int16_t)rd16(&e[7]);
        o.cost_q16  = rd16(&e[9]);
        o.n_valid   = (uint16_t)e[11] * 2u;
        o.flags     = e[12] & 0x1F;
        o.kind      = (e[12] >> 5) & 3;
    }

    // Champs historiques = estimation 0 (image précédente)
    if (n > 0) {
        const VisionEst &e0 = m->est[0];
        m->theta_q16 = (int16_t)((uint16_t)e0.theta_q13 << 3);       // rad x 65536 : repli naturel modulo 1 rad (+-0,5 rad)
        m->tx_q8     = sat16((int32_t)e0.tx_q6 * 4);
        m->ty_q8     = sat16((int32_t)e0.ty_q6 * 4);
        m->div_q13   = e0.div_q13;
        m->flags     = e0.flags & (VMEAS_FLAG_CONVERGED | VMEAS_FLAG_FEW_PTS);
        m->cost_q8   = e0.cost_q16 >> 8;
        m->n_valid   = e0.n_valid;
    } else {
        m->flags = VMEAS_FLAG_NOQUAL | VMEAS_FLAG_FEW_PTS;           // aucune estimation
    }

    // Datation : pas de t_end dans la trame, voir VISION_V3_PROC_MIN_MS
    m->t_end_ms = m->t_cam_ms;
    m->t_rx_ms  = now_ms;
    const int32_t off = update_offset(r, VISION_FMT_V3, now_ms, m->t_cam_ms);
    const uint32_t tx_ms = ((uint32_t)r->need * 10u * 1000u) / VISION_UART_BAUD;
    m->t_est_ms = m->t_cam_ms + (uint32_t)off - tx_ms - (uint32_t)VISION_V3_PROC_MIN_MS;

    // écart avec la capture précédente : valable seulement si les numéros d'image se suivent
    const bool consecutive = r->have_id && (uint16_t)(m->frame_id - r->last_id) == 1;
    const uint32_t dt = m->t_cam_ms - r->last_t_cam;
    m->dt_cam_ms = (consecutive && dt > 0 && dt < 65536) ? (uint16_t)dt : 0;
    r->last_t_cam = m->t_cam_ms;

    count_missed(r, m->frame_id);
}

static bool decode(VisionRx *r, uint32_t now_ms, VisionMeas *m)
{
    const uint8_t *b = r->buf;
    const uint8_t size = r->need;

    uint8_t x = 0;
    for (int i = 0; i < size - 1; i++) x ^= b[i];
    if (x != b[size - 1]) return false;

    memset(m, 0, sizeof(*m));
    m->fmt = b[4];

    if (m->fmt == VISION_FMT_V3) {
        decode_v3(r, now_ms, m);
        return true;
    }

    m->theta_q16 = (int16_t)rd16(&b[5]);
    m->tx_q8     = (int16_t)rd16(&b[7]);
    m->ty_q8     = (int16_t)rd16(&b[9]);

    const uint8_t *lg;
    if (m->fmt == VISION_FMT_V2) {
        m->frame_id = rd16(&b[11]);
        m->t_cam_ms = rd32(&b[13]);
        m->div_q13  = (int16_t)rd16(&b[17]);
        m->flags    = b[19];
        m->n_iter   = b[20];
        m->uniq_q8  = rd16(&b[21]);
        m->cost_q8  = rd16(&b[23]);
        m->gain_q8  = (int16_t)rd16(&b[25]);
        m->h_tx_k   = rd16(&b[27]);
        m->h_ty_k   = rd16(&b[29]);
        m->n_valid  = rd16(&b[31]);
        lg = &b[33];
    } else {
        lg = &b[11];
        m->frame_id = r->seq_v1++;
        m->flags = VMEAS_FLAG_NOQUAL;
    }
    for (int i = 0; i < 16; i++) m->logs[i] = (int32_t)rd32(lg + 4 * i);
    m->t_end_ms = (uint32_t)m->logs[VISION_LOG_IDX_END];
    if (m->fmt == VISION_FMT_V1) m->t_cam_ms = (uint32_t)m->logs[VISION_LOG_IDX_CAPTURE];
    m->proc_ms = (uint16_t)(m->t_end_ms - m->t_cam_ms);
    m->t_rx_ms = now_ms;

    // --- datation : t_local - t_end_cam = (durée d'émission + latence de lecture) >= valeur minimale ---
    const int32_t off = update_offset(r, m->fmt, now_ms, m->t_end_ms);
    const uint32_t tx_ms = ((uint32_t)size * 10u * 1000u) / VISION_UART_BAUD;  // durée d'émission de la trame
    // instant de capture (horloge locale) = t_cam + offset - durée d'émission
    m->t_est_ms = m->t_cam_ms + (uint32_t)off - tx_ms;

    // continuité des numéros (v2)
    if (m->fmt == VISION_FMT_V2) count_missed(r, m->frame_id);
    return true;
}

bool vision_rx_feed(VisionRx *r, uint8_t b, uint32_t now_ms, VisionMeas *m)
{
    // 1) recherche de la synchro AA 55 CC 33
    static const uint8_t SYNC[4] = { VISION_SYNC_1, VISION_SYNC_2, VISION_SYNC_3, VISION_SYNC_4 };
    r->st.n_bytes++;

    if (r->n < 4) {
        if (b == SYNC[r->n]) { r->buf[r->n++] = b; }
        else {
            // mauvais octet : repartir de zéro, mais cet octet peut être un nouveau 0xAA
            r->n = 0;
            if (b == SYNC[0]) r->buf[r->n++] = b;
        }
        return false;
    }

    r->buf[r->n++] = b;
    if (r->n == 5) {
        if (b == VISION_FMT_V3) {
            r->need = 0;                                 // longueur variable : connue après lecture de n_est
        } else {
            r->need = size_for_fmt(b);
            if (r->need == 0) { r->st.n_bad++; return resync(r, now_ms, m); }
        }
    }
    if (r->n == VISION_V3_NEST_IDX + 1 && r->buf[4] == VISION_FMT_V3) {
        const uint8_t n_est = r->buf[VISION_V3_NEST_IDX];
        if (n_est > VISION_V3_MAX_EST) { r->st.n_bad++; return resync(r, now_ms, m); }
        r->need = v3_size(n_est);
    }
    if (r->need && r->n == r->need) {
        const bool ok = decode(r, now_ms, m);
        if (ok) {
            r->st.n_ok++;
            r->n = 0; r->need = 0;
            return true;
        }
        r->st.n_bad++;
        return resync(r, now_ms, m);
    }
    return false;
}

static bool resync(VisionRx *r, uint32_t now_ms, VisionMeas *m)
{
    // Garde les octets reçus à partir du prochain 0xAA et les rejoue : une trame valide peut avoir commencé
    // à l'intérieur de la trame corrompue (octets perdus). Cas limite : si le rejeu complète une trame, les
    // octets restants du tampon sont abandonnés (au plus le début de la trame suivante).
    uint8_t tmp[VISION_SIZE_MAX];
    const uint8_t n = r->n;
    memcpy(tmp, r->buf, n);
    r->n = 0; r->need = 0;
    for (uint8_t i = 1; i < n; i++) {
        if (tmp[i] != VISION_SYNC_1) continue;
        const uint32_t keep = r->st.n_bytes;             // ces octets ont déjà été comptés
        bool got = false;
        for (uint8_t k = i; k < n && !got; k++) got = vision_rx_feed(r, tmp[k], now_ms, m);
        r->st.n_bytes = keep;
        return got;
    }
    return false;
}


void vision_to_rec(const VisionMeas &m, RecVisionV2 *r)
{
    r->type = REC_VISION_V2_TYPE;
    r->t16 = (uint16_t)m.t_est_ms;
    r->t_rx16 = (uint16_t)m.t_rx_ms;
    r->frame_id = m.frame_id;
    r->theta_q16 = m.theta_q16;
    r->tx_q8 = m.tx_q8;
    r->ty_q8 = m.ty_q8;
    r->div_q13 = m.div_q13;
    r->flags = m.flags;
    r->n_iter = m.n_iter;
    r->uniq_q8 = m.uniq_q8;
    r->cost_q8 = m.cost_q8;
    r->gain_q8 = m.gain_q8;
    r->h_tx_k = m.h_tx_k;
    r->h_ty_k = m.h_ty_k;
    r->n_valid = m.n_valid;
    r->fmt = m.fmt;
}
