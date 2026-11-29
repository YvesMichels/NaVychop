#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#include <Arduino.h>
#include <LittleFS.h>
#include "config.h"
#include "control.h"
#include "navigation.h"

struct logState
{
    // Temps
    unsigned long t;

    // Accélération
    int16_t a_x;         // 4 bits fractionnaire
    int16_t a_y;         // 4 bits fractionnaire
    int16_t a_z;         // 4 bits fractionnaire

    // magneto
    int16_t mag_x;         // 4 bits fractionnaire
    int16_t mag_y;         // 4 bits fractionnaire
    int16_t mag_z;         // 4 bits fractionnaire

    // Quaternion game rotation
    int16_t gqw;        // 14 bits fractionnaire
    int16_t gqx;        // 14 bits fractionnaire
    int16_t gqy;        // 14 bits fractionnaire
    int16_t gqz;        // 14 bits fractionnaire

    // Altitude / pression
    int16_t altitude;   // 6 bits fractionnaire

    // Intégrateurs
    int16_t eta_yaw;    // 6 bits fractionnaire
    int16_t eta_pitch;  // 6 bits fractionnaire
    int16_t eta_roll;   // 6 bits fractionnaire

    // Projections courantes
    int16_t proj_yaw;    // 14 bits fractionnaire
    int16_t proj_pitch;  // 14 bits fractionnaire
    int16_t proj_roll;   // 14 bits fractionnaire

    // Commandes sol
    int8_t cmd_yaw;    // 0 bits fractionnaire
    int8_t cmd_pitch;  // 0 bits fractionnaire
    int8_t cmd_roll;   // 0 bits fractionnaire

    // Commandes moteurs
    int8_t ctrl_yaw;    // 0 bits fractionnaire
    int8_t ctrl_pitch;  // 0 bits fractionnaire
    int8_t ctrl_roll;   // 0 bits fractionnaire

    // ESC principal
    uint8_t esc;        // 0 bits fractionnaire
};

enum LinkState : uint8_t {
    LINK_NO_FRAME = 0,   // démarrage : aucune trame pilote reçue
    LINK_LOST     = 1,   // timeout dépassé
    LINK_OK       = 2    // lien établi, commandes appliquées
};

struct CmdState {
    // Sorties de commande (valeurs 6 bits)
    uint8_t motor_6;
    uint8_t yaw_6;
    uint8_t pitch_6;
    uint8_t roll_6;

    // Demande de sauvegarde (événement : à consommer par main)
    uint8_t save_req;
    bool    save_pending;

    // Supervision du lien
    LinkState link;
    uint32_t last_cmd_ms;     // dernière trame pilote valide (lien OK) / dernière trame de reprise
    uint8_t  resume_count;    // trames consécutives de confirmation de reprise

    // Diagnostic
    uint32_t n_cmd;
    uint32_t n_save;
    uint16_t n_lost;          // nombre de passages en failsafe
};

struct vision_frame_t {
    int16_t  theta;
    int16_t  tx;
    int16_t  ty;
    int16_t  div;      // pas encore transmis par la carte vision
    uint8_t  cost;     // qualité de l'estimation (255 = inconnu)
    uint16_t t16;      // date (ms, base millis()-t_0) tronquée à 16 bits
    int32_t  logs[16];
};

struct VisionStats {
    uint32_t n_ok, n_bad_cs, n_bad_fmt, n_timeout;
    uint32_t max_avail;      // remplissage max du buffer RX vu à l'appel
    uint32_t max_parse_us;   // pire durée d'un appel
};

// Non bloquant. Renvoie true si une trame valide vient d'être décodée dans out.
// t_now_ms = millis() - t_0 (sert de date de repli si la trame n'en porte pas).
bool readVisionFrame(HardwareSerial &port, vision_frame_t &out, uint32_t t_now_ms);
const VisionStats &vision_stats();

void quantif_angle(int8_t* delta_angle, float angle, int16_t* last_angle, uint8_t nbits, uint8_t binpt);
bool lora_check_and_echo();

uint8_t crc8(const uint8_t* data, size_t len);

void motors_control(int8_t servo1, int8_t servo2, int8_t servo3, int8_t servo4, int8_t esc);

bool decode_lora_frame_to_cmd(uint8_t *rx_buffer, uint8_t *cmd);
bool lora_check_cmd(uint8_t *lora_cmd);
//void lora_failsafe(uint8_t lora_cmd[4], uint32_t last_lora_ms, uint32_t now_ms, uint8_t old_value, uint16_t timeout_ms);
void lora_cmd_init(CmdState &c);
// Traite UNE trame valide (types 0x01 / 0x02, les autres sont ignorés).
void lora_cmd_set(CmdState &c, const uint8_t lora_cmd[4], uint32_t now_ms);
// À appeler à chaque tour, trame reçue ou non : timeout et failsafe.
void lora_cmd_supervise(CmdState &c, uint32_t now_ms);


uint8_t addLog(
    logState &s, 
    uint16_t &logIndex, 
    unsigned long t,
    float ax, float ay, float az,
    float mag_x, float mag_y, float mag_z,
    const Quaternion& q_game,
    const AttitudeState& att,
    uint8_t cmd_yaw, uint8_t cmd_pitch, uint8_t cmd_roll, 
    const ControlState& ctrl,
    int8_t esc);
void saveLogsToFlash(logState *buffer, uint16_t packetIndex, uint16_t count = LOG_SIZE);
void sendLogsCSVFromFlash();
void sendLogsCSV(logState &s);
void checkUartAndTriggerDump(uint8_t sync_state, logState *buffer);
void sendRotation(float R[3][3]);

// ===== BEGIN REC_CTRL (communication.h) =====
// ============================================================================
//  Pilotage des enregistrements : LoRa (station sol) OU USB (banc / intégration)
//
//  Une seule fonction décide : rec_ctrl_step(). Elle reçoit la demande LoRa déjà décodée
//  (CmdState.save_req) et lit l'USB elle-même. Un seul analyseur lit Serial : il remplace
//  checkUartAndTriggerDump(), qui consommait déjà les octets du port.
//
//  Commandes USB (équivalentes ; binaire = robuste, texte = pratique au moniteur série) :
//      binaire (4 octets, même synchro que le dump existant)       texte (terminé par \n)
//      AA 55 CC 33  dump des logs (inchangé)                       dump
//      AA 55 CC 36  démarrer l'enregistrement                      rec start   | start
//      AA 55 CC 37  arrêter l'enregistrement                       rec stop    | stop
//      AA 55 CC 38  demander l'état                                status
//  Réponse (une ligne texte, à chaque commande) :
//      $REC,<ack>,<etat>,<src>,<n_start>,<n_stop>,<n_refus>,<blocs>,<perdus>,<err_flash>,<vis_ok>,<vis_bad>,<vis_manques>
//        ack  : OK | IGNORE (déjà dans cet état) | REFUSE (garde) | DUMP_OK | DUMP_KO | DUMP_REFUSE | STATUS
//        etat : REC (en cours) | IDLE ; src : LORA | USB | NONE (dernière source ayant agi)
// ============================================================================

// ============================================================================
#include "vision_rx.h"       // VisionRxStats (compteurs vision recopiés dans l'acquittement)

#ifndef REC_USB_ENABLED
#define REC_USB_ENABLED 1            // 0 : ignore l'USB (vol) ; le dump AA 55 CC 33 reste alors traité
#endif
#ifndef REC_USB_ASCII
#define REC_USB_ASCII 1              // commandes texte acceptées
#endif
#ifndef REC_RESTART_GUARD_MS
#define REC_RESTART_GUARD_MS 500     // refuse un start juste après un stop : la tâche flash doit avoir fermé le fichier
#endif
#ifndef REC_DUMP_REFUSE_IF_LINK_OK
#define REC_DUMP_REFUSE_IF_LINK_OK 1 // le dump suspend la boucle d'asservissement : refusé si la liaison LoRa pilote est active
#endif
#ifndef REC_USB_STOP_ALWAYS
#define REC_USB_STOP_ALWAYS 1        // un stop USB est toujours accepté ; start USB refusé si REC_USB_ENABLED = 0
#endif

#define USB_SYNC4_DUMP   0x33
#define USB_SYNC4_START  0x36
#define USB_SYNC4_STOP   0x37
#define USB_SYNC4_STATUS 0x38

enum UsbCmd : uint8_t { USB_CMD_NONE = 0, USB_CMD_REC_START, USB_CMD_REC_STOP, USB_CMD_DUMP, USB_CMD_STATUS };
enum RecSrc : uint8_t { REC_SRC_NONE = 0, REC_SRC_LORA = 1, REC_SRC_USB = 2 };

struct UsbParser {
    uint8_t state;        // 0 repos, 1..3 octets de synchro vus
    uint8_t n;            // longueur de la ligne texte en cours
    char    line[20];
};

struct RecCtrl {
    UsbParser usb;
    uint8_t   last_src;      // RecSrc
    uint32_t  n_start, n_stop, n_refused;
    uint32_t  last_stop_ms;
    bool      stopped_once;
};

void rec_ctrl_init(RecCtrl *r);

// Analyseur pur (sans Arduino) : un octet -> commande éventuelle
UsbCmd usb_parser_feed(UsbParser *p, uint8_t b);

// Demande de démarrage / arrêt (appelle log_start / log_stop). Retourne true si une action a été engagée.
bool rec_ctrl_request(RecCtrl *r, uint8_t req /*1 start, 2 stop*/, RecSrc src, uint32_t now_ms, const char **ack);

// À appeler UNE fois par boucle.
//   lora_req : 0 = rien, 1/2 = demande LoRa (CmdState.save_req) déjà consommée (save_pending remis à false par l'appelant)
//   link_ok  : (CmdState.link == LINK_OK)
//   vstats   : statistiques de réception vision (peut être NULL)
//   usb      : port USB (Serial) ; lu sans bloquer, sortie des acquittements
// À appeler UNE fois par boucle.
//   lora_req : 0 = rien, 1/2 = demande LoRa (CmdState.save_req) déjà consommée (save_pending remis à false par l'appelant)
//   link_ok  : (CmdState.link == LINK_OK)
//   vstats   : statistiques de réception vision (peut être NULL)
//   usb      : port USB (Serial) ; lu sans bloquer, sortie des acquittements
void rec_ctrl_step(RecCtrl *r, Stream &usb, uint8_t lora_req, bool link_ok, const VisionRxStats *vstats, uint32_t now_ms);
// ===== END REC_CTRL (communication.h) =====

#endif