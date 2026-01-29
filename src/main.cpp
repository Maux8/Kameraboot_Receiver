#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <ArduinoJson.h>  
#include <esp_wifi.h> 
#include <esp_system.h>

// -------------------- MACs --------------------
static const uint8_t SENDER_MAC[6] = {0xA4, 0xF0, 0x0F, 0x5A, 0x4F, 0x1C}; // a4:f0:0f:5a:4f:1c

// -------------------- Data model --------------------
struct MotorCommand {
  bool dir;
  uint8_t pwm;
};

#pragma pack(push, 1)
struct EspNowMotorPacket {
  uint32_t t_ms;
  int16_t stick_x;
  int16_t stick_y;
  MotorCommand m1;
  MotorCommand m2;
  uint16_t crc;
};
#pragma pack(pop)

// -------------------- Motor Pins --------------------
const int DIR1 = 33;
const int PWM1 = 25;
const int DIR2 = 27;
const int PWM2 = 26;

// PWM via LEDC
static const int PWM_FREQ = 20000; // 20 kHz
static const int PWM_RES  = 8;     // 0..255
static const int PWM_CH1  = 0;
static const int PWM_CH2  = 1;

// -------------------- Shared State (primitive, volatile) --------------------
static volatile uint8_t  g_m1_pwm = 0;
static volatile uint8_t  g_m2_pwm = 0;
static volatile uint8_t  g_m1_dir = 0;
static volatile uint8_t  g_m2_dir = 0;

static volatile uint32_t g_lastRxMs = 0;
static volatile bool     g_hasRx    = false;

static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

// ---- HINZUGEFÜGT: Telemetry Felder für JSON Print (aus dem Paket) ----
static volatile uint32_t g_pkt_t_ms = 0;
static volatile int16_t  g_stick_x  = 0;
static volatile int16_t  g_stick_y  = 0;

// -------------------- Helpers --------------------
static bool macEquals(const uint8_t* a, const uint8_t* b) {
  for (int i = 0; i < 6; i++) if (a[i] != b[i]) return false;
  return true;
}

static uint16_t crc16_simple(const uint8_t* data, size_t len) {
  uint16_t c = 0xA5A5;
  for (size_t i = 0; i < len; i++) {
    c ^= data[i];
    c = (uint16_t)((c << 5) | (c >> 11));
  }
  return c;
}

static void motorsStop() {
  digitalWrite(DIR1, LOW);
  digitalWrite(DIR2, LOW);
  ledcWrite(PWM_CH1, 0);
  ledcWrite(PWM_CH2, 0);
}

static void applyMotorOutputs(bool dir1, uint8_t pwm1, bool dir2, uint8_t pwm2) {
  digitalWrite(DIR1, dir1 ? HIGH : LOW);
  digitalWrite(DIR2, dir2 ? HIGH : LOW);
  ledcWrite(PWM_CH1, pwm1);
  ledcWrite(PWM_CH2, pwm2);
}

// -------------------- ESP-NOW RX callback --------------------
static void onRecv(const uint8_t *mac_addr, const uint8_t *data, int data_len) {
  if (!macEquals(mac_addr, SENDER_MAC)) return;
  if (data_len != (int)sizeof(EspNowMotorPacket)) return;

  EspNowMotorPacket pkt{};
  memcpy(&pkt, data, sizeof(pkt));

  // CRC check
  uint16_t rxCrc = pkt.crc;
  pkt.crc = 0;
  uint16_t calc = crc16_simple((const uint8_t*)&pkt, sizeof(pkt));
  if (calc != rxCrc) return;

  portENTER_CRITICAL_ISR(&g_mux);
  g_m1_pwm = pkt.m1.pwm;
  g_m2_pwm = pkt.m2.pwm;
  g_m1_dir = pkt.m1.dir ? 1 : 0;
  g_m2_dir = pkt.m2.dir ? 1 : 0;

  // ---- HINZUGEFÜGT: stick/t aus Paket übernehmen ----
  g_pkt_t_ms = pkt.t_ms;
  g_stick_x  = pkt.stick_x;
  g_stick_y  = pkt.stick_y;

  g_lastRxMs = millis();
  g_hasRx = true;
  portEXIT_CRITICAL_ISR(&g_mux);
}

void setup() {
  Serial.begin(115200);

  pinMode(DIR1, OUTPUT);
  pinMode(DIR2, OUTPUT);

  ledcSetup(PWM_CH1, PWM_FREQ, PWM_RES);
  ledcSetup(PWM_CH2, PWM_FREQ, PWM_RES);
  ledcAttachPin(PWM1, PWM_CH1);
  ledcAttachPin(PWM2, PWM_CH2);

  motorsStop();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.disconnect(false);  // disconnect aber nicht forget config
  delay(100);

  Serial.printf("WiFi mode after setup: %d\n", (int)WiFi.getMode());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init FAILED");
    while (true) delay(1000);
  }

  esp_now_register_recv_cb(onRecv);

  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, SENDER_MAC, 6);
  peer.channel = 0;  // 0 = automatisch
  peer.encrypt = false;
  peer.ifidx = WIFI_IF_STA;

  Serial.printf("Receiver adding peer SENDER_MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                SENDER_MAC[0], SENDER_MAC[1], SENDER_MAC[2],
                SENDER_MAC[3], SENDER_MAC[4], SENDER_MAC[5]);
  Serial.printf("Peer channel: %d (0=auto), ifidx: %d\n", peer.channel, peer.ifidx);

  esp_err_t err = esp_now_add_peer(&peer);
  Serial.printf("esp_now_add_peer: %d (0=OK, 12396=NOT_FOUND)\n", (int)err);
  if (err != ESP_OK) {
    Serial.printf("ERROR: Peer add failed with code %d\n", (int)err);
  } else {
    Serial.println("Sender peer added successfully!");
  }

  uint8_t sta[6];
  esp_read_mac(sta, ESP_MAC_WIFI_STA);
  Serial.printf("Receiver ESP_MAC_WIFI_STA: %02X:%02X:%02X:%02X:%02X:%02X\n",
                sta[0], sta[1], sta[2], sta[3], sta[4], sta[5]);
}

void loop() {
  const uint32_t now = millis();
  const uint32_t FAILSAFE_MS = 250;

  // Snapshot shared state
  uint8_t  m1_pwm, m2_pwm;
  bool     m1_dir, m2_dir;
  uint32_t lastRx;
  bool     hasRx;

  // ---- HINZUGEFÜGT: Telemetry Snapshot ----
  uint32_t pkt_t;
  int16_t  stick_x;
  int16_t  stick_y;

  portENTER_CRITICAL(&g_mux);
  m1_pwm = g_m1_pwm;
  m2_pwm = g_m2_pwm;
  m1_dir = (g_m1_dir != 0);
  m2_dir = (g_m2_dir != 0);
  lastRx = g_lastRxMs;
  hasRx  = g_hasRx;

  // ---- HINZUGEFÜGT: Telemetry aus Shared State kopieren ----
  pkt_t   = g_pkt_t_ms;
  stick_x = g_stick_x;
  stick_y = g_stick_y;

  portEXIT_CRITICAL(&g_mux);

  if (!hasRx || (now - lastRx) > FAILSAFE_MS) {
    motorsStop();
    delay(5);
    return;
  }

  applyMotorOutputs(m1_dir, m1_pwm, m2_dir, m2_pwm);

  // ---- HINZUGEFÜGT: JSON Serial Print wie früher (~30 Hz) ----
  static uint32_t lastSend = 0;
  if (now - lastSend >= 33) {
    lastSend = now;

    StaticJsonDocument<256> doc;
    doc["t"] = pkt_t;         // Zeitstempel aus Sender-Paket
    doc["stick_x"] = stick_x;
    doc["stick_y"] = stick_y;

    JsonObject jm1 = doc.createNestedObject("m1");
    jm1["dir"] = m1_dir;
    jm1["pwm"] = m1_pwm;

    JsonObject jm2 = doc.createNestedObject("m2");
    jm2["dir"] = m2_dir;
    jm2["pwm"] = m2_pwm;

    serializeJson(doc, Serial);
    Serial.print("\n");       // wichtig für deine '\n'-basierte Qt Logik
  }

  delay(5);
}
