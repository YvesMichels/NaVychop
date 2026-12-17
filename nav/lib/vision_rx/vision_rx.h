#ifndef VISION_RX_H
#define VISION_RX_H

// ============================================================================
//  Réception non bloquante des trames du module de vision (ESP32-CAM)
//    - trame v1 0x42 (76 octets, historique)
//    - trame v2 0x43 (98 octets, qualité + datation)
//    - trame v3 0x44 (24 à 89 octets, longueur variable : mesures brutes + cap interne, voir TRAME_VISION_V3.md)
//    - machine à états alimentée octet par octet (aucune dépendance Arduino dans le coeur :
//      testable sur PC) + enveloppe Stream pour le firmware
//    - datation : estime l'instant de capture dans l'horloge de CE module (millis)
//  Appel typique, une fois par boucle :
//        VisionMeas m;  while (vision_rx_poll(rx, Serial1, now_ms, m)) { ...utiliser m... }
//
//  Compatibilité : pour une trame v3, les champs historiques (theta_q16, tx_q8, ty_q8, div_q13, flags, cost_q8,
//  n_valid, gain_q8, h_tx_k, h_ty_k) reçoivent l'estimation 0 (image précédente, âge 1) ; le code existant
//  continue donc de fonctionner. Les champs propres à la v3 (psi, banque, estimations 1..4) sont à part.
// ============================================================================

#include <stdint.h>
#include <stddef.h>
#include "config.h"          // VISION_UART_BAUD

#define VISION_SYNC_1 0xAA
#define VISION_SYNC_2 0x55
#define VISION_SYNC_3 0xCC
#define VISION_SYNC_4 0x33
#define VISION_FMT_V1 0x42
#define VISION_FMT_V2 0x43
#define VISION_FMT_V3 0x44
#define VISION_SIZE_V1 76
#define VISION_SIZE_V2 98
// Trame v3 : 23 octets d'en-tête (synchro comprise) + 13 par estimation (0..5) + 1 octet de checksum
#define VISION_V3_HEAD_SIZE 23
#define VISION_V3_EST_SIZE  13
#define VISION_V3_MAX_EST   5
#define VISION_V3_NEST_IDX  11      // indice de n_est dans la trame : la taille est connue dès cet octet reçu
#define VISION_SIZE_V3_MAX  (VISION_V3_HEAD_SIZE + VISION_V3_EST_SIZE * VISION_V3_MAX_EST + 1)   // 89
#define VISION_SIZE_MAX     (VISION_SIZE_V2 > VISION_SIZE_V3_MAX ? VISION_SIZE_V2 : VISION_SIZE_V3_MAX)

// Indices dans les 16 mots de "logs" de la trame v1/v2 (horloge de la caméra, ms) : voir main.cpp vision
#define VISION_LOG_IDX_CAPTURE 1     // après esp_camera_fb_get()
#define VISION_LOG_IDX_END     10    // fin du calcul, juste avant l'envoi

#ifndef VISION_UART_BAUD
#define VISION_UART_BAUD 115200      // doit être égal à Serial.begin() du module vision
#endif
#ifndef VISION_POLL_BUDGET
#define VISION_POLL_BUDGET 160       // octets lus au plus par appel de vision_rx_poll (borne le temps passé)
#endif
// Trame v3 : pas de date de fin de calcul (t_end) dans la trame. L'offset d'horloge est donc estimé sur
// (t_locale - t_capture), qui contient la durée de calcul de la caméra. VISION_V3_PROC_MIN_MS = durée de calcul
// minimale capture -> envoi (à mesurer sur banc : proc_ms des logs v2, ou t_envoi - t_capture côté caméra) ;
// elle est retranchée pour retrouver l'instant de capture. Défaut 0 : t_est_ms est alors en retard d'environ cette durée.
#ifndef VISION_V3_PROC_MIN_MS
#define VISION_V3_PROC_MIN_MS 0
#endif

#define VMEAS_FLAG_CONVERGED 0x01    // pas final < 1/32 px
#define VMEAS_FLAG_FEW_PTS   0x02    // moins de 24 points valides
#define VMEAS_FLAG_NOQUAL    0x80    // ajouté par le récepteur : trame v1, pas d'indicateur de qualité

// Drapeaux d'une estimation v3 (VisionEst.flags, bits 0..4) et type (VisionEst.kind)
#define VEST_CONV    0x01
#define VEST_FEW     0x02
#define VEST_USABLE  0x04            // n_valid >= 80 et coût <= 0,35 (décidé côté caméra)
#define VEST_PROBE   0x08
#define VEST_PRIOR   0x10            // estimation issue de la mini-grille centrée sur le résultat précédent
#define VEST_KIND_PREV 0
#define VEST_KIND_KEY  1
#define VEST_KIND_RELOC 2
// Drapeaux de l'image v3 (VisionMeas.v3_flags)
#define VFRAME_NEWKEY 0x01
#define VFRAME_PSI_OK 0x02
#define VFRAME_LOST   0x04

// Une estimation de mouvement v3 (échelles de la trame, conversions : vision_est_*)
struct VisionEst {
    uint8_t  age;          // écart d'images avec la référence (1 = image précédente)
    int16_t  theta_q13;    // rad x 8192
    int16_t  tx_q6;        // px x 64 (QVGA)
    int16_t  ty_q6;
    int16_t  div_q13;      // zoom x 8192
    uint16_t cost_q16;     // coût normalisé x 65536, saturé (petit = bon)
    uint16_t n_valid;      // points valides (précision 2)
    uint8_t  flags;        // VEST_*
    uint8_t  kind;         // VEST_KIND_*
};

struct VisionMeas {
    uint8_t  fmt;          // 0x42, 0x43 ou 0x44
    uint16_t frame_id;     // v2/v3 : compteur de la caméra ; v1 : compteur du récepteur
    uint32_t t_cam_ms;     // instant de capture, horloge caméra
    uint32_t t_end_ms;     // fin du calcul / début d'émission, horloge caméra (v1/v2 ; v3 : = t_cam_ms, inconnu)
    uint32_t t_rx_ms;      // horloge locale : instant de la lecture de la fin de trame (précision = période de boucle)
    uint32_t t_est_ms;     // instant de capture estimé, horloge locale (millis())
    uint16_t proc_ms;      // durée capture -> fin de calcul (caméra) (v1/v2 ; 0 en v3)
    int16_t  theta_q16;    // rad x 65536, replié à +-0.5 rad (v3 : estimation 0)
    int16_t  tx_q8;        // px x 256 (QVGA), saturé (v3 : estimation 0)
    int16_t  ty_q8;
    int16_t  div_q13;      // div x 8192 (v2/v3 seulement, 0 en v1)
    uint8_t  flags;        // VMEAS_FLAG_* (v3 : bits 0..1 de l'estimation 0)
    uint8_t  n_iter;       // v1/v2 seulement
    uint16_t uniq_q8;      // ambiguïté de la recherche exhaustive (256 = deux candidats de même coût) ; v1/v2 seulement
    uint16_t cost_q8;      // coût de Huber normalisé, Q8 (petit = bon) (v3 : cost_q16 >> 8)
    int16_t  gain_q8;      // gain photométrique estimé
    uint16_t h_tx_k;       // information de texture sur tx (>>10)
    uint16_t h_ty_k;
    uint16_t n_valid;
    int32_t  logs[16];     // v1/v2 seulement (0 en v3)

    // --- v3 uniquement (n_est = 0 pour v1/v2) ---
    uint16_t dt_cam_ms;    // écart entre cette capture et la précédente (horloge caméra) ; 0 si inconnu (première trame ou trame manquante)
    uint8_t  n_est;        // nombre d'estimations valides dans est[] (0..5)
    uint8_t  v3_flags;     // VFRAME_*
    uint8_t  n_bank;       // images de référence en banque côté caméra
    uint8_t  n_desc;       // descentes de gradient effectuées côté caméra
    int16_t  psi_cdeg;     // cap interne fusionné par la caméra, 0,01 degré (repli +-327 deg)
    uint8_t  psi_sig_50;   // incertitude du cap, degré x 50
    VisionEst est[VISION_V3_MAX_EST];   // est[0] = image précédente (toujours)
};

struct VisionRxStats {
    uint32_t n_ok;         // trames valides
    uint32_t n_bad;        // checksum faux, format inconnu ou n_est > 5
    uint32_t n_missed;     // trames v2/v3 manquantes (trou dans frame_id)
    uint32_t n_bytes;      // octets lus
    int32_t  offset_q4;    // décalage horloge caméra -> locale (ms x 16), après filtre
};

// --- Enregistrement flash des trames v1/v2 (type 0xA6, 30 octets, little-endian) ---
#define REC_VISION_V2_TYPE 0xA6
#pragma pack(push, 1)
struct RecVisionV2 {
    uint8_t  type;         // REC_VISION_V2_TYPE
    uint16_t t16;          // t_est_ms & 0xFFFF  (instant de capture estimé, mêmes unités que RecAcc/RecMag)
    uint16_t t_rx16;       // t_rx_ms & 0xFFFF
    uint16_t frame_id;
    int16_t  theta_q16;
    int16_t  tx_q8;
    int16_t  ty_q8;
    int16_t  div_q13;
    uint8_t  flags;
    uint8_t  n_iter;
    uint16_t uniq_q8;
    uint16_t cost_q8;
    int16_t  gain_q8;
    uint16_t h_tx_k;
    uint16_t h_ty_k;
    uint16_t n_valid;
    uint8_t  fmt;          // 0x42 / 0x43 / 0x44
};
#pragma pack(pop)
static_assert(sizeof(RecVisionV2) == 30, "RecVisionV2");

// --- Coeur (sans Arduino) ---
struct VisionRx;
void vision_rx_init(VisionRx *r);
// Alimente avec un octet ; true si une trame valide vient d'être complétée (résultat dans *m).
bool vision_rx_feed(VisionRx *r, uint8_t b, uint32_t now_ms, VisionMeas *m);
const VisionRxStats *vision_rx_stats(const VisionRx *r);
void vision_to_rec(const VisionMeas &m, RecVisionV2 *rec);
// Conversions physiques (champs historiques)
static inline float vision_theta_rad(const VisionMeas &m) { return (float)m.theta_q16 / 65536.0f; }
static inline float vision_tx_px(const VisionMeas &m)     { return (float)m.tx_q8 / 256.0f; }
static inline float vision_ty_px(const VisionMeas &m)     { return (float)m.ty_q8 / 256.0f; }
static inline float vision_div(const VisionMeas &m)       { return (float)m.div_q13 / 8192.0f; }
// Conversions physiques v3 (pas de saturation : tx/ty de la trame v3 vont jusqu'à +-512 px)
static inline float vision_est_theta_rad(const VisionEst &e) { return (float)e.theta_q13 / 8192.0f; }
static inline float vision_est_tx_px(const VisionEst &e)     { return (float)e.tx_q6 / 64.0f; }
static inline float vision_est_ty_px(const VisionEst &e)     { return (float)e.ty_q6 / 64.0f; }
static inline float vision_est_div(const VisionEst &e)       { return (float)e.div_q13 / 8192.0f; }
static inline float vision_est_cost(const VisionEst &e)      { return (float)e.cost_q16 / 65536.0f; }
static inline float vision_psi_deg(const VisionMeas &m)      { return (float)m.psi_cdeg / 100.0f; }
static inline float vision_psi_sigma_deg(const VisionMeas &m){ return (float)m.psi_sig_50 / 50.0f; }
// Vitesses (estimation 0, image précédente) : valables si dt_cam_ms > 0 ; retourne 0 sinon
static inline float vision_dt_s(const VisionMeas &m)               { return (float)m.dt_cam_ms * 1e-3f; }
static inline float vision_theta_rate(const VisionMeas &m)         { return m.dt_cam_ms && m.n_est ? vision_est_theta_rad(m.est[0]) / vision_dt_s(m) : 0.0f; }  // rad/s
static inline float vision_tx_rate(const VisionMeas &m)            { return m.dt_cam_ms && m.n_est ? vision_est_tx_px(m.est[0]) / vision_dt_s(m) : 0.0f; }     // px/s
static inline float vision_ty_rate(const VisionMeas &m)            { return m.dt_cam_ms && m.n_est ? vision_est_ty_px(m.est[0]) / vision_dt_s(m) : 0.0f; }
static inline bool  vision_est_usable(const VisionEst &e)    { return (e.flags & VEST_USABLE) != 0; }

// Contexte (taille exposée pour allocation statique)
struct VisionRx {
    uint8_t  buf[VISION_SIZE_MAX];
    uint8_t  n;            // octets accumulés
    uint8_t  need;         // taille attendue (0 = pas encore connue)
    uint8_t  last_fmt;     // dernier format décodé (l'offset d'horloge est remis à zéro si le format change)
    uint16_t seq_v1;
    uint16_t last_id;
    uint32_t last_t_cam;   // t_capture de la trame v3 précédente
    bool     have_id;
    bool     have_offset;
    int32_t  offset_q4;    // t_local - t_end_cam (v1/v2) ou t_local - t_capture (v3), ms x 16 (filtre minimum à oubli lent)
    VisionRxStats st;
};

// Lecture d'un port série : vide au plus VISION_POLL_BUDGET octets ; true dès qu'une trame valide est prête (appeler en boucle).
// Template : accepte HardwareSerial, Stream ou toute classe avec available()/read() ; aucune dépendance à Arduino.h,
// aucun état caché (l'état est l'objet VisionRx passé en argument) et aucune compilation conditionnelle.
template <class Port>
bool vision_rx_poll(VisionRx &r, Port &port, uint32_t now_ms, VisionMeas &m)
{
    int budget = VISION_POLL_BUDGET;
    while (budget-- > 0 && port.available() > 0) {
        const int c = port.read();
        if (c < 0) break;
        if (vision_rx_feed(&r, (uint8_t)c, now_ms, &m)) return true;
    }
    return false;
}

#endif
