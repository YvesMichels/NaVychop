// Test : envoi d'images QVGA mono8 en Wi-Fi (TCP) depuis l'ESP32-CAM.
// Wi-Fi "cam_navychop" (mot de passe : navychop), serveur 192.168.4.1:3333
#include <Arduino.h>
#include <WiFi.h>
#include "esp_camera.h"

#define W          320
#define H          240
#define IMG_SIZE   (W * H)
#define PERIOD_MS  125     // cadence visee ; mettre 0 pour mesurer le maximum
#define NB_TAMPONS 20      // file en PSRAM (20 x 76 ko = 1,5 Mo)

struct __attribute__((packed)) Header {   // 20 octets
  uint32_t magic;          // 0x31474D49 = "IMG1"
  uint32_t index;
  uint64_t t_capture_us;   // fb->timestamp
  uint32_t prev_send_ms;   // duree d'envoi de l'image precedente
};
struct Trame { Header h; uint8_t img[IMG_SIZE]; };

static Trame *tampons[NB_TAMPONS];
static QueueHandle_t libres, pleins;
static volatile bool actif = false;
static volatile uint32_t compteur = 0, perdues = 0;
static WiFiServer serveur(3333);

static void erreur(const char *msg) {
  pinMode(4, OUTPUT);
  while (true) {
    Serial.println(msg);
    digitalWrite(4, HIGH); delay(20);
    digitalWrite(4, LOW);  delay(500);
  }
}

static bool init_camera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = 5;   c.pin_d1 = 18;  c.pin_d2 = 19;  c.pin_d3 = 21;
  c.pin_d4 = 36;  c.pin_d5 = 39;  c.pin_d6 = 34;  c.pin_d7 = 35;
  c.pin_xclk = 0; c.pin_pclk = 22; c.pin_vsync = 25; c.pin_href = 23;
  c.pin_sccb_sda = 26; c.pin_sccb_scl = 27;
  c.pin_pwdn = 32; c.pin_reset = -1;
  c.xclk_freq_hz = 24000000;
  c.pixel_format = PIXFORMAT_GRAYSCALE;
  c.frame_size   = FRAMESIZE_QVGA;
  c.jpeg_quality = 12;
  c.fb_count     = 2;
  c.grab_mode    = CAMERA_GRAB_LATEST;
  c.fb_location  = CAMERA_FB_IN_PSRAM;
  return esp_camera_init(&c) == ESP_OK;
}

// Capture a cadence fixe ; si la file est pleine, l'image est perdue
// mais son numero est consomme (trou visible cote PC).
static void tache_capture(void *) {
  TickType_t reveil = xTaskGetTickCount();
  for (;;) {
    if (PERIOD_MS > 0) vTaskDelayUntil(&reveil, pdMS_TO_TICKS(PERIOD_MS));
    else vTaskDelay(1);
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) continue;
    if (actif && fb->len == IMG_SIZE) {
      uint32_t num = compteur++;
      int i;
      if (xQueueReceive(libres, &i, 0) == pdTRUE) {
        tampons[i]->h = {0x31474D49, num,
          (uint64_t)fb->timestamp.tv_sec * 1000000ULL + fb->timestamp.tv_usec, 0};
        memcpy(tampons[i]->img, fb->buf, IMG_SIZE);
        xQueueSend(pleins, &i, 0);
      } else {
        perdues++;
      }
    }
    esp_camera_fb_return(fb);
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  if (!init_camera()) erreur("ECHEC camera");

  libres = xQueueCreate(NB_TAMPONS, sizeof(int));
  pleins = xQueueCreate(NB_TAMPONS, sizeof(int));
  for (int i = 0; i < NB_TAMPONS; i++) {
    tampons[i] = (Trame *)ps_malloc(sizeof(Trame));
    if (!tampons[i]) erreur("ECHEC PSRAM");
    xQueueSend(libres, &i, 0);
  }

  WiFi.softAP("cam_navychop", "navychop", 6);
  WiFi.setSleep(false);
  serveur.begin();
  xTaskCreatePinnedToCore(tache_capture, "capture", 4096, NULL, 2, NULL, 1);
}

void loop() {
  WiFiClient client = serveur.available();
  if (!client) { delay(10); return; }
  client.setNoDelay(true);

  int i;
  while (xQueueReceive(pleins, &i, 0) == pdTRUE) xQueueSend(libres, &i, 0);
  compteur = 0;
  perdues = 0;
  actif = true;
  uint32_t duree = 0;

  while (client.connected()) {
    if (xQueueReceive(pleins, &i, pdMS_TO_TICKS(100)) != pdTRUE) continue;
    tampons[i]->h.prev_send_ms = duree;
    const uint8_t *p = (const uint8_t *)tampons[i];
    size_t reste = sizeof(Trame);
    uint32_t t0 = millis(), dernier = t0;
    while (reste > 0 && client.connected()) {
      size_t n = client.write(p, min(reste, (size_t)1436));
      if (n > 0) { p += n; reste -= n; dernier = millis(); }
      else if (millis() - dernier > 3000) break;
      else delay(1);
    }
    duree = millis() - t0;
    xQueueSend(libres, &i, 0);
    if (reste > 0) break;   // envoi incomplet : on ferme la connexion
  }

  actif = false;
  client.stop();
  Serial.printf("Fin : %u images capturees, %u perdues\n", compteur, perdues);
}
