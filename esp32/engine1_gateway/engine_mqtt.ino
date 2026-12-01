#include <WiFi.h>
#include <PubSubClient.h>
#include "secrets.h"
 
#define STM_RX_PIN 16
#define STM_TX_PIN 17
#define STM_BAUD   115200
 
#define STALL_MS   3000   /* PWM > 0 but tach == 0 for this long -> stall alarm */
#define LINK_MS    3000   /* no valid frame for this long -> STM32 link down     */
 
WiFiClient net;
PubSubClient mqtt(net);
 
const char *T_VIB    = "engine1/vibration";
const char *T_RPM    = "engine1/rpm";
const char *T_STATUS = "engine1/status";
const char *T_GW     = "engine1/gateway";
const char *T_PWM    = "engine1/pwm";
const char *T_ONLINE = "engine1/online";
const char *T_CMD    = "engine1/cmd";
 
/* latest values from the STM32 */
uint16_t rms_mg = 0, freq_cHz = 0, fft_rpm = 0, amp1x_mg = 0;
uint8_t  flags = 0, base_pct = 0;
uint16_t tach_rpm = 0, missed = 0, i2c_err = 0;
 
uint8_t  pwm_set = 0;
uint32_t tach_zero_since = 0;
uint32_t last_frame_ms = 0;
uint32_t frames_ok = 0, frames_bad = 0;
 
/* ---------------- helpers ---------------- */
static uint8_t crc8(const uint8_t *d, int n)
{
  uint8_t c = 0;
  while (n--) {
    c ^= *d++;
    for (int i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}
 
static uint16_t u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
 
static void pub(const char *topic, const char *msg, bool retained = false)
{
  if (mqtt.connected()) mqtt.publish(topic, msg, retained);
}
 
static const char *tf(bool b) { return b ? "true" : "false"; }
 
/* ---------------- STM32 -> MQTT ---------------- */
static void publishVibration()
{
  char m[128];
  snprintf(m, sizeof m, "{\"rms_g\":%.3f,\"freq_hz\":%.2f,\"rpm\":%u,\"amp1x_g\":%.3f}",
           rms_mg / 1000.0f, freq_cHz / 100.0f, fft_rpm, amp1x_mg / 1000.0f);
  pub(T_VIB, m);
}
 
static void publishStatus()
{
  char m[220];
 
  /* RPM comparison: FFT estimate vs IR tach reference */
  if (fft_rpm > 0 && tach_rpm > 0) {
    float err = 100.0f * ((float)fft_rpm - (float)tach_rpm) / (float)tach_rpm;
    snprintf(m, sizeof m, "{\"fft\":%u,\"tach\":%u,\"err_pct\":%.1f}", fft_rpm, tach_rpm, err);
  } else {
    snprintf(m, sizeof m, "{\"fft\":%u,\"tach\":%u,\"err_pct\":null}", fft_rpm, tach_rpm);
  }
  pub(T_RPM, m);
 
  /* stall: motor commanded to run but the tach sees nothing */
  bool stall = false;
  if (pwm_set > 0 && tach_rpm == 0) {
    if (tach_zero_since == 0) tach_zero_since = millis();
    stall = (millis() - tach_zero_since) > STALL_MS;
  } else {
    tach_zero_since = 0;
  }
 
  snprintf(m, sizeof m,
           "{\"vib_alarm\":%s,\"baseline_ready\":%s,\"sensor_fault\":%s,\"stall\":%s,"
           "\"baseline_pct\":%u,\"pwm\":%u,\"missed\":%u,\"i2c_err\":%u}",
           tf(flags & 0x01), tf(flags & 0x04), tf(flags & 0x10), tf(stall),
           base_pct, pwm_set, missed, i2c_err);
  pub(T_STATUS, m);
}
 
static void handleFrame(const uint8_t *f)
{
  uint16_t id = (uint16_t)((f[1] << 8) | f[2]);
  const uint8_t *d = f + 3;
 
  if (id == 0x0100) {
    rms_mg = u16(d); freq_cHz = u16(d + 2); fft_rpm = u16(d + 4); amp1x_mg = u16(d + 6);
    publishVibration();
  } else if (id == 0x01FF) {
    flags = d[0]; base_pct = d[1]; tach_rpm = u16(d + 2); missed = u16(d + 4); i2c_err = u16(d + 6);
    publishStatus();
  }
  /* 0x0101 temperature frames are ignored */
}
 
/* byte-by-byte frame parser with resync on CRC error */
static uint8_t fb[12];
static int fpos = 0;
 
static void feed(uint8_t b)
{
  if (fpos == 0) { if (b == 0xA5) fb[fpos++] = b; return; }
  fb[fpos++] = b;
  if (fpos < 12) return;
 
  if (crc8(fb + 1, 10) == fb[11]) {
    frames_ok++;
    last_frame_ms = millis();
    handleFrame(fb);
    fpos = 0;
  } else {
    frames_bad++;
    fpos = 0;
    for (int k = 1; k < 12; k++) {          /* restart from the next 0xA5 inside the buffer */
      if (fb[k] == 0xA5) {
        memmove(fb, fb + k, 12 - k);
        fpos = 12 - k;
        break;
      }
    }
  }
}
 
/* ---------------- MQTT -> STM32 ---------------- */
static void sendPwm(uint8_t p)
{
  uint8_t f[12] = {0xA5, 0x02, 0x00, p, 0, 0, 0, 0, 0, 0, 0, 0};
  f[11] = crc8(f + 1, 10);
  Serial2.write(f, sizeof f);
  pwm_set = p;
 
  char m[8];
  snprintf(m, sizeof m, "%u", p);
  pub(T_PWM, m, true);
  Serial.printf("PWM -> STM32: %u%%\n", p);
}
 
void onMessage(char *topic, byte *payload, unsigned int len)
{
  /* accepts {"pwm":60} or 60 : take the first number in the payload */
  int val = -1;
  for (unsigned int i = 0; i < len; i++) {
    if (payload[i] >= '0' && payload[i] <= '9') {
      val = 0;
      while (i < len && payload[i] >= '0' && payload[i] <= '9') { val = val * 10 + (payload[i] - '0'); i++; }
      break;
    }
  }
  if (val < 0) { Serial.printf("cmd ignored: %.*s\n", len, (const char *)payload); return; }
  if (val > 100) val = 100;
  sendPwm((uint8_t)val);
}
 
/* ---------------- connections (non-blocking so UART keeps draining) ---------------- */
static void ensureMqtt()
{
  static uint32_t lastTry = 0;
  static uint32_t backoff = 1000;
  if (mqtt.connected() || WiFi.status() != WL_CONNECTED) return;
  if (millis() - lastTry < backoff) return;
  lastTry = millis();
 
  String cid = "engine1-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  Serial.print("MQTT: connecting... ");
  if (mqtt.connect(cid.c_str(), T_ONLINE, 1, true, "offline")) {
    Serial.println("OK");
    mqtt.publish(T_ONLINE, "online", true);
    mqtt.subscribe(T_CMD);
    backoff = 1000;
  } else {
    Serial.printf("failed rc=%d, retry in %lu ms\n", mqtt.state(), (unsigned long)backoff);
    if (backoff < 16000) backoff *= 2;
  }
}
 
static void reportWifi()
{
  static wl_status_t prev = WL_IDLE_STATUS;
  wl_status_t now = WiFi.status();
  if (now == prev) return;
  prev = now;
  if (now == WL_CONNECTED) Serial.printf("WiFi OK, IP %s\n", WiFi.localIP().toString().c_str());
  else                     Serial.println("WiFi: not connected (retrying)");
}
 
/* ---------------- setup / loop ---------------- */
void setup()
{
  Serial.begin(115200);
  Serial2.setRxBufferSize(1024);
  Serial2.begin(STM_BAUD, SERIAL_8N1, STM_RX_PIN, STM_TX_PIN);
 
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("WiFi: connecting to %s\n", WIFI_SSID);
 
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMessage);
  mqtt.setBufferSize(512);
}
 
void loop()
{
  while (Serial2.available()) feed((uint8_t)Serial2.read());
 
  reportWifi();
  ensureMqtt();
  mqtt.loop();
 
  static uint32_t lastGw = 0;
  if (millis() - lastGw >= 5000) {
    lastGw = millis();
    bool link = (last_frame_ms != 0) && (millis() - last_frame_ms < LINK_MS);
    char m[128];
    snprintf(m, sizeof m, "{\"link\":%s,\"frames_ok\":%lu,\"frames_bad\":%lu,\"rssi\":%d}",
             tf(link), (unsigned long)frames_ok, (unsigned long)frames_bad, (int)WiFi.RSSI());
    pub(T_GW, m);
    Serial.printf("STM32 link %s | ok %lu bad %lu | MQTT %s\n", link ? "UP" : "DOWN",
                  (unsigned long)frames_ok, (unsigned long)frames_bad,
                  mqtt.connected() ? "connected" : "down");
  }
}
 