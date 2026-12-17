// ESP32 + MPU accel -> OSC over UDP to Max
//   /imu/tilt  x y       -1..1
//   /imu/accel x y z     raw g, ~33 Hz
//   /imu/shake amt       0.2..1
//   /imu/mode  0/1       button toggle

#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <string.h>
#include <math.h>

const char*    WIFI_SSID = "wifipass";       // 2.4 GHz only
const char*    WIFI_PASS = "1234567890";
const char*    MAX_IP    = "111.11.11.1";
const uint16_t MAX_PORT  = 7400;             // [udpreceive 7400]

const int BUTTON_PIN = 4;

// tuning
const float    TILT_FULL         = 0.70f;    // g for full tilt (~45 deg)
const float    DEADZONE          = 0.04f;
const float    SMOOTH            = 0.15f;    // lower = smoother
const int      SIGN_X            = -1;
const int      SIGN_Y            = -1;
const float    SHAKE_THRESH      = 0.80f;    // g away from 1 g
const float    SHAKE_FULL        = 2.50f;
const uint32_t SHAKE_COOLDOWN_MS = 250;
const uint32_t SAMPLE_MS         = 10;       // 100 Hz

// mpu
const uint8_t MPU_ADDR         = 0x68;      
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;
const uint8_t REG_PWR_MGMT_1   = 0x6B;
const float   ACCEL_LSB_PER_G  = 8192.0f;    // +/-4 g

WiFiUDP   udp;
IPAddress maxIp;
uint8_t   pkt[64];

bool     modeState = false;
bool     lastBtn = HIGH;
uint32_t lastBtnMs = 0;

float fx = 0, fy = 0;          // smoothed accel
float offX = 0, offY = 0;      // rest offsets
uint32_t lastSample = 0, lastShake = 0, lastAcc = 0, lastWifiCheck = 0;

// I2C
void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool readAccel(float& ax, float& ay, float& az) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)6) != 6) return false;

  uint8_t b[6];
  for (int i = 0; i < 6; i++) b[i] = Wire.read();
  ax = (int16_t)((b[0] << 8) | b[1]) / ACCEL_LSB_PER_G;
  ay = (int16_t)((b[2] << 8) | b[3]) / ACCEL_LSB_PER_G;
  az = (int16_t)((b[4] << 8) | b[5]) / ACCEL_LSB_PER_G;
  return true;
}

// OSC
size_t putStr(uint8_t* p, const char* s) {
  size_t n = strlen(s) + 1;
  memcpy(p, s, n);
  size_t padded = (n + 3) & ~(size_t)3;
  memset(p + n, 0, padded - n);
  return padded;
}

size_t putFloat(uint8_t* p, float f) {
  uint32_t u;
  memcpy(&u, &f, 4);
  p[0] = u >> 24;
  p[1] = u >> 16;
  p[2] = u >> 8;
  p[3] = u;
  return 4;
}

// sends 1-3 floats
void sendOsc(const char* addr, int count, float a, float b = 0, float c = 0) {
  const char* tags = count == 3 ? ",fff" : (count == 2 ? ",ff" : ",f");
  size_t n = putStr(pkt, addr);
  n += putStr(pkt + n, tags);
  n += putFloat(pkt + n, a);
  if (count > 1) n += putFloat(pkt + n, b);
  if (count > 2) n += putFloat(pkt + n, c);

  udp.beginPacket(maxIp, MAX_PORT);
  udp.write(pkt, n);
  udp.endPacket();
}

float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

float shapeTilt(float v) {
  if (fabsf(v) < DEADZONE) return 0.0f;
  return clampf(v, -1.0f, 1.0f);
}

// average a bunch of flat readings at boot
void calibrateRest() {
  delay(500);
  float sx = 0, sy = 0;
  int n = 0;
  for (int i = 0; i < 200; i++) {
    float ax, ay, az;
    if (readAccel(ax, ay, az)) { sx += ax; sy += ay; n++; }
    delay(5);
  }
  if (n > 0) { offX = sx / n; offY = sy / n; }
  fx = offX;
  fy = offY;
}

void setup() {
  Wire.begin(21, 22);          // SDA, SCL
  Wire.setClock(400000);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  writeReg(REG_PWR_MGMT_1, 0x00);      // wake up
  delay(100);
  writeReg(REG_ACCEL_CONFIG, 0x08);    // +/-4 g

  maxIp.fromString(MAX_IP);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) delay(300);

  calibrateRest();             // hold it flat
}

void loop() {
  uint32_t now = millis();

  if (now - lastWifiCheck > 5000) {
    lastWifiCheck = now;
    if (WiFi.status() != WL_CONNECTED) WiFi.reconnect();
  }

  if (now - lastSample < SAMPLE_MS) return;
  lastSample = now;

  float ax, ay, az;
  if (!readAccel(ax, ay, az)) return;

  bool online = WiFi.status() == WL_CONNECTED;

  // button toggles mode
  bool btn = digitalRead(BUTTON_PIN);
  if (btn == LOW && lastBtn == HIGH && now - lastBtnMs > 50) {
    modeState = !modeState;
    lastBtnMs = now;
    if (online) sendOsc("/imu/mode", 1, modeState ? 1.0f : 0.0f);
  }
  lastBtn = btn;

  // tilt
  fx += SMOOTH * (ax - fx);
  fy += SMOOTH * (ay - fy);
  float tx = SIGN_X * shapeTilt((fx - offX) / TILT_FULL);
  float ty = SIGN_Y * shapeTilt((fy - offY) / TILT_FULL);
  if (online) sendOsc("/imu/tilt", 2, tx, ty);

  // raw accel
  if (online && now - lastAcc >= 30) {
    lastAcc = now;
    sendOsc("/imu/accel", 3, ax, ay, az);
  }

  // shake
  float mag = sqrtf(ax * ax + ay * ay + az * az);
  float dyn = fabsf(mag - 1.0f);
  if (dyn > SHAKE_THRESH && now - lastShake > SHAKE_COOLDOWN_MS) {
    lastShake = now;
    float amt = clampf((dyn - SHAKE_THRESH) / (SHAKE_FULL - SHAKE_THRESH), 0.2f, 1.0f);
    if (online) sendOsc("/imu/shake", 1, amt);
  }
}