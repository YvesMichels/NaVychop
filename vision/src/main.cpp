#include "esp_camera.h"
#include <Arduino.h>

#include "image_process.h"
#include "transformation.h"
#include "verification.h"
#include "gaussian_dual_core.h"
#include "motion_tracker.h"
#include "vision_frame.h"

#define LED_FLASH_PIN 4
#define MAX_POINTS 266
#define MAX_POINTS_R 204 // 104 pour un filtre 15, 204 pour un filtre 7
#define N_IMAGES 30

/* --- Options de la mise à jour estimateur (voir CHANGELOG) ---
   USE_GN_DIAG : 1 = descente Gauss-Newton diagonale 32 bits + compensation gain/offset (recommandé)
                 0 = ancienne descente par le signe (alpha/sens corrigés dans transformation.cpp)
   FRAME_V2    : 1 = trame 0x43 (98 octets) avec n° d'image, date de capture, div, qualité
                 0 = trame 0x42 d'origine (76 octets), compatible avec les outils actuels            */
#define USE_GN_DIAG 1
#define FRAME_V2    1
#define FRAME_V3    1   /* 1 : trame 0x44 (mesures brutes + a priori de mouvement, voir TRAME_VISION_V3.md) ; prioritaire sur FRAME_V2 */

// Buffers temporaires pour PSRAM
static uint8_t (*psram_im_conv)[IDIM*JDIM] = nullptr;
static uint8_t (*psram_im_conv_red)[IDIM_R*JDIM_R] = nullptr;
static uint32_t (*psram_points_ref)[MAX_POINTS] = nullptr;
static uint32_t (*psram_points_ref_red)[MAX_POINTS_R] = nullptr;
// images en cache
static uint8_t im_conv[IDIM*JDIM];
// static uint8_t im_red[IDIM_R*JDIM_R]; <= suppression de im_red pour libérer de la mémoire (utilisation de im_conv à la place)
static uint8_t im_conv_red[IDIM_R*JDIM_R];
static uint32_t points_ref[MAX_POINTS];
static uint32_t points_ref_red[MAX_POINTS_R];
static int32_t logs[64]; // vecteur d'intrumentation du code pour les vérifications

// transformation
transform_param_q16_t p_red;
motion_quality_t q_mot;        // indicateurs de qualité (estimation sur l'image complète)
uint16_t uniq_q8 = 0;          // ambiguïté de la recherche exhaustive
uint32_t t_capture_ms = 0;     // date de fin de capture (millis) de l'image courante

sensor_t *s;

// gestion du temps
unsigned long tps_0, tps;
int ind_tps = 0;
uint32_t ind_im = 0;

/* A METTRE DANS COMMUNICATION */
#define SYNC_1 0xAA
#define SYNC_2 0x55
#define SYNC_3 0xCC
#define SYNC_4 0x33
#define TRANSFORM_FORMAT 0x42

#define TRANSFORM_FORMAT_V2 0x43
#define FRAME_V2_SIZE 98

static inline uint16_t sat_u16(uint32_t v) { return v > 65535u ? 65535u : (uint16_t)v; }

// Trame v2 : sync(4) fmt(1) theta(2) tx(2) ty(2) | id(2) t_capture(4) div(2) flags(1) n_iter(1)
//            uniq_q8(2) cost_norm_q8(2) gain_q8(2) h_tx>>10(2) h_ty>>10(2) n_valid(2) | logs 16x32 bits | xor
void send_transform_v2(const transform_param_q16_t *p, const motion_quality_t *q, uint16_t uniq,
                       uint16_t frame_id, uint32_t t_capture, int32_t *logs) {
    uint8_t buffer[FRAME_V2_SIZE];
    uint8_t checksum = 0;
    uint8_t *ptr = buffer;
    auto put8  = [&](uint8_t b) { *ptr++ = b; checksum ^= b; };
    auto put16 = [&](uint16_t v) { put8(v & 0xFF); put8(v >> 8); };
    auto put32 = [&](uint32_t v) { put16(v & 0xFFFF); put16(v >> 16); };

    put8(SYNC_1); put8(SYNC_2); put8(SYNC_3); put8(SYNC_4);
    put8(TRANSFORM_FORMAT_V2);
    put16((uint16_t)(p->theta & 0xFFFF));            // rad x 65536, repliement à +-0.5 rad
    put16((uint16_t)((p->tx >> 8) & 0xFFFF));        // px x 256
    put16((uint16_t)((p->ty >> 8) & 0xFFFF));
    put16(frame_id);
    put32(t_capture);
    put16((uint16_t)((p->div >> 3) & 0xFFFF));       // div x 8192
    put8(q->flags);
    put8(q->n_iter);
    put16(uniq);
    put16(sat_u16(q->cost_norm_q8));
    put16((uint16_t)q->gain_q8);
    put16(sat_u16((uint32_t)q->h_tx >> 10));
    put16(sat_u16((uint32_t)q->h_ty >> 10));
    put16(q->n_valid);
    for (int i = 0; i < 16; i++) put32((uint32_t)logs[i]);
    *ptr++ = checksum;
    Serial.write(buffer, FRAME_V2_SIZE);
}

void send_transform_and_cost(const transform_param_q16_t *p, uint32_t cost_q16, int32_t *logs) {
    uint8_t buffer[4 + 1 + 2 + 2 + 2 + 16*4 + 1]; // taille totale : sync + format + params + logs + checksum
    uint8_t checksum = 0;
    uint8_t *ptr = buffer;

    // --- Synchronisation ---
    *ptr++ = SYNC_1; checksum ^= SYNC_1;
    *ptr++ = SYNC_2; checksum ^= SYNC_2;
    *ptr++ = SYNC_3; checksum ^= SYNC_3;
    *ptr++ = SYNC_4; checksum ^= SYNC_4;

    // --- Format ---
    *ptr++ = TRANSFORM_FORMAT; checksum ^= TRANSFORM_FORMAT;


    const int32_t *params = (const int32_t *)p;

    // --- theta (16 bits) ---
    for (int i = 0; i < 2; i++) {
        uint8_t b = (params[1] >> (8*i)) & 0xFF;
        *ptr++ = b;
        checksum ^= b;
    }

    // --- tx (16 bits intermédiaire, bits 8..23) ---
    for (int i = 1; i <= 2; i++) {
        uint8_t b = (params[2] >> (8*i)) & 0xFF;
        *ptr++ = b;
        checksum ^= b;
    }

    // --- ty (16 bits intermédiaire, bits 8..23) ---
    for (int i = 1; i <= 2; i++) {
        uint8_t b = (params[3] >> (8*i)) & 0xFF;
        *ptr++ = b;
        checksum ^= b;
    }

    // --- logs (16 x 32 bits) ---
    for (int i = 0; i < 16; i++) {
        uint32_t v = (uint32_t)logs[i];
        for (int j = 0; j < 4; j++) {
            uint8_t b = (v >> (8*j)) & 0xFF;
            *ptr++ = b;
            checksum ^= b;
        }
    }

    // --- Checksum final ---
    *ptr++ = checksum;

    // --- Envoi en un seul appel ---
    Serial.write(buffer, 76);
}


void setup() {
    pinMode(LED_FLASH_PIN, OUTPUT);
    digitalWrite(LED_FLASH_PIN, LOW);

    // Initialisation UART
    Serial.begin(115200);
    Serial.setDebugOutput(false);

    // Allouer les buffers PSRAM
    psram_im_conv = (uint8_t (*)[IDIM * JDIM])
      ps_malloc(N_IMAGES * IDIM * JDIM * sizeof(uint8_t));

    psram_im_conv_red = (uint8_t (*)[IDIM_R * JDIM_R])
        ps_malloc(N_IMAGES * IDIM_R * JDIM_R * sizeof(uint8_t));

    psram_points_ref = (uint32_t (*)[MAX_POINTS])
        ps_malloc(N_IMAGES * MAX_POINTS * sizeof(uint32_t));

    psram_points_ref_red = (uint32_t (*)[MAX_POINTS_R])
        ps_malloc(N_IMAGES * MAX_POINTS_R * sizeof(uint32_t));


    if (!psram_im_conv || !psram_im_conv_red || !psram_points_ref || !psram_points_ref_red) {
        // PSRAM non disponible ou allocation échouée
        while(1) {
            digitalWrite(LED_FLASH_PIN, HIGH);
            delay(500);
            digitalWrite(LED_FLASH_PIN, LOW);
            delay(500);
        }
    }

    // Initialisation caméra AI Thinker
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;
    config.pin_d0       = 5;
    config.pin_d1       = 18;
    config.pin_d2       = 19;
    config.pin_d3       = 21;
    config.pin_d4       = 36;
    config.pin_d5       = 39;
    config.pin_d6       = 34;
    config.pin_d7       = 35;
    config.pin_xclk     = 0;
    config.pin_pclk     = 22;
    config.pin_vsync    = 25;
    config.pin_href     = 23;
    config.pin_sccb_sda = 26;
    config.pin_sccb_scl = 27;
    config.pin_pwdn     = 32;
    config.pin_reset    = -1;
    config.xclk_freq_hz = 24000000;
    config.pixel_format = PIXFORMAT_GRAYSCALE;
    config.frame_size   = FRAMESIZE_QVGA;
    config.jpeg_quality = 12;
    config.fb_count     = 2;

    if (esp_camera_init(&config) != ESP_OK) {
        // Caméra non initialisée
        while(1) {
            digitalWrite(LED_FLASH_PIN, HIGH);
            delay(200);
            digitalWrite(LED_FLASH_PIN, LOW);
            delay(200);
        }
    }

    // Création de la tâche Core 1, priorité 1, pinning Core 1
    gaussian_dual_core_init();
 
    digitalWrite(LED_FLASH_PIN, HIGH);
    delay(5);
    digitalWrite(LED_FLASH_PIN, LOW);
    delay(100);
    digitalWrite(LED_FLASH_PIN, HIGH);
    delay(5);
    digitalWrite(LED_FLASH_PIN, LOW);
    delay(200);

    // initialisation du temps
    tps_0 = millis();
    mt_reset();
}

void loop() {
    // Capture et traitement N_IMAGES
    
    ind_tps = 0;
    logs[ind_tps] = (int32_t) millis();
    ind_tps = ind_tps + 1;
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) {
        
        tps = millis() - tps_0;
        //t_capture_ms = (uint32_t)millis();
        t_capture_ms = (uint32_t)(((uint64_t)fb->timestamp.tv_sec * 1000000ULL + fb->timestamp.tv_usec) / 1000ULL);
        s = esp_camera_sensor_get();
        uint16_t aec_value = s->status.aec_value;
        uint8_t agc_gain  = s->status.agc_gain;
        uint8_t ae_level  = (int8_t)s->status.ae_level;
        uint32_t cam_param = aec_value + (ae_level << 16) + (agc_gain << 24);
        uint32_t init_cost;
        uint8_t* img = fb->buf;
        logs[ind_tps] = (int32_t) millis();
        ind_tps = ind_tps + 1;

        // Initialisation transformation de référence (image réduite 40x30)
        p_red.div   = 0;
        p_red.theta = 0;
        p_red.tx    = 0;
        p_red.ty    = 0;
        p_red.vp_x  = (JDIM_R / 2 - 4) << 16;
        p_red.vp_y  = (IDIM_R / 2 - 4) << 16;

        /* ==== ==== Traitement image réduite ==== ==== */
        // Réduction
        red_image(im_conv, img); // remplacement de im_red par im_conv (OK car plus d'espace)
        logs[ind_tps] = (int32_t) millis();
        ind_tps = ind_tps + 1;

        // Traitement image réduite
        gaussian_blur_7x7_stream_8bits(im_conv_red, im_conv, IDIM_R, JDIM_R); // remplacement de im_red par im_conv (OK car plus d'espace) 

        // pré-estimation sur l'image réduite
        logs[ind_tps] = (int32_t) millis();
        ind_tps = ind_tps + 1;

#if USE_GN_DIAG
#if FRAME_V3
        init_cost = mt_init_reduced(points_ref_red, MAX_POINTS_R, im_conv_red, JDIM_R, IDIM_R, &p_red, 655360, &uniq_q8);
#else
        init_cost = exhaustive_init_ex(points_ref_red, MAX_POINTS_R, im_conv_red, JDIM_R, IDIM_R, &p_red, 655360, &uniq_q8);
#endif
#else
        init_cost = exhaustive_init(points_ref_red, MAX_POINTS_R, im_conv_red, &p_red, 655360);
#endif
        
        logs[ind_tps] = (int32_t) millis();
        ind_tps = ind_tps + 1;

#if USE_GN_DIAG
        optim_gn_diag_q16(im_conv_red, IDIM_R, JDIM_R, points_ref_red, MAX_POINTS_R, &p_red, 30, 4, 655360, NULL);
#else
        optim_huber_grad_q16(im_conv_red, IDIM_R, JDIM_R, points_ref_red, MAX_POINTS_R, &p_red, 25, 10000, 10000, 1000, 500, 655360, logs);
#endif
        
        logs[ind_tps] = (int32_t) millis();
        ind_tps = ind_tps + 1;

        // extraction des points de l'image réduite pour l'image suivante
        extract_points_red(im_conv_red, points_ref_red);
        


        logs[ind_tps] = (int32_t) millis();
        ind_tps = ind_tps + 1;


        /* ==== ==== Traitement image complète ==== ==== */
        gaussian_blur_9x9_stream_8bits(im_conv, img, IDIM, JDIM);
        //gaussian_blur_15x15_dual_core(im_conv, img, IDIM, JDIM);
        logs[ind_tps] = (int32_t) millis();
        ind_tps = ind_tps + 1;

        norme_gradient_L1_8bits(img, im_conv, IDIM, JDIM);
        logs[ind_tps] = (int32_t) millis();
        ind_tps = ind_tps + 1;

        
        // passage à l'échelle supérieure
        p_red.tx    = p_red.tx<<3;
        p_red.ty    = p_red.ty<<3;
        p_red.vp_x  = (JDIM / 2 - 8) << 16;
        p_red.vp_y  = (IDIM / 2 - 8) << 16;

        // estimation sur l'image complète
#if USE_GN_DIAG
        optim_gn_diag_q16(im_conv, IDIM, JDIM, points_ref, MAX_POINTS, &p_red, 30, 7, 655360, &q_mot);
#else
        optim_huber_grad_q16(im_conv, IDIM, JDIM, points_ref, MAX_POINTS, &p_red, 25, 30000, 30000, 500, 200, 655360, logs);
        memset(&q_mot, 0, sizeof(q_mot));
#endif
        
        logs[ind_tps] = (int32_t) millis();
        ind_tps = ind_tps + 1;
        
        // Extraction des points d'intérets pour la trame suivante
        extract_points(img, im_conv, points_ref);
        
        logs[ind_tps] = (int32_t) millis();

#if FRAME_V3
        {
            static vf_frame_t vf;
            static uint8_t vf_buf[VF_MAX_SIZE];
            mt_update(&p_red, &q_mot);
            mt_fill_frame(&vf, (uint16_t)ind_im, t_capture_ms, &p_red, &q_mot);
            Serial.write(vf_buf, vf_pack(&vf, vf_buf));
        }
#elif FRAME_V2
        send_transform_v2(&p_red, &q_mot, uniq_q8, (uint16_t)ind_im, t_capture_ms, logs);
#else
        send_transform_and_cost(&p_red, init_cost, logs);
#endif
        ind_im = ind_im + 1;
    }

    
    
    esp_camera_fb_return(fb);

}
