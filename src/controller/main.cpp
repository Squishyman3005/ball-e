#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include "joystick_packet.h"

// ------------------------- Pins -------------------------
constexpr int PIN_SDA = 6;
constexpr int PIN_SCL = 7;
constexpr int PIN_JX  = 0;   // must be ADC1 (GPIO0-4)
constexpr int PIN_JY  = 1;
constexpr int PIN_BTN = 10;
// Joystick VDD is powered from this pin (driven high at boot), so the joystick and the OLED don't have to share
// the C3's single 3V3 pin. The joystick's two pots draw well under 1 mA. -1 = joystick VDD wired to 3V3 instead.
constexpr int PIN_JOY_PWR = 4;

constexpr bool  INVERT_X     = false;  // flip if the dot moves the wrong way
constexpr bool  INVERT_Y     = false;
// The stick button also drives the robot (short press = start/stop, 1 s hold = raise legs), so switching screen
// modes needs a much longer hold.
constexpr uint32_t MODE_HOLD_MS = 3000;
constexpr float DEADZONE     = 0.15f;  // radial inner deadzone: pots jitter, and the center shifts ~0.1 when the OLED loads 3V3
constexpr float OUTER_MARGIN = 0.03f;  // so full deflection reliably reaches 1.0
constexpr int   ADC_CLIP_MV  = 2450;   // C3 ADC saturates ~2.5 V
constexpr int   OVERSAMPLE   = 8;
constexpr float EMA_ALPHA    = 0.35f;  // 0..1, lower = smoother but laggier
constexpr float MIN_SPAN_MV  = 300.f;  // reject calibrations with less travel than this per side

// I2C speed while drawing. 400000 = fast; change to 100000 if the screen glitches or freezes.
constexpr uint32_t OLED_I2C_HZ = 400000;

// Yellow band = rows 0-15 (header), blue band = rows 16-63 (gauge + readout)
Adafruit_SSD1306 display(128, 64, &Wire, -1, OLED_I2C_HZ, 100000);
constexpr int CX = 25, CY = 40, R = 23;
constexpr int TXT_X = 54;

struct Cal { float minX, ctrX, maxX, minY, ctrY, maxY; bool valid; };
Cal cal, pending;
Preferences prefs;

enum Mode { LIVE, TRACE, CALIBRATE, MODE_COUNT };
Mode mode = LIVE;
enum CalStep { CAL_CENTER, CAL_SWEEP };
CalStep calStep = CAL_CENTER;

bool useDeadzone = true;
float rx, ry;  // oversampled mV
float fx, fy;  // filtered mV
bool  trace[2 * R + 1][2 * R + 1];

char     msg[22] = "";
uint32_t msgUntil = 0;

JoystickPacket   pkt = {};
volatile uint32_t lastAckAt = 0;  // millis() of the last packet the receiver acknowledged
constexpr uint32_t LINK_TIMEOUT_MS = 500;

// ------------------------- Helpers -------------------------
void flash(const char *m, uint32_t ms = 1500) {
  strncpy(msg, m, sizeof(msg) - 1);
  msg[sizeof(msg) - 1] = 0;
  msgUntil = millis() + ms;
}

float readMv(int pin) {
  uint32_t s = 0;
  for (int i = 0; i < OVERSAMPLE; i++) s += analogReadMilliVolts(pin);
  return s / (float)OVERSAMPLE;
}

void sampleStick() {
  rx = readMv(PIN_JY);
  ry = readMv(PIN_JX);
  fx += EMA_ALPHA * (rx - fx);
  fy += EMA_ALPHA * (ry - fy);
}

// 0 = nothing, 1 = short press (on release), 2 = long press (while held)
int pollButton() {
  static bool stable = HIGH, lastRead = HIGH, longFired = false;
  static uint32_t changedAt = 0, downAt = 0;
  bool r = digitalRead(PIN_BTN);
  uint32_t now = millis();
  
  // Debouncing
  if (r != lastRead) { lastRead = r; changedAt = now; }
  if (now - changedAt > 25 && r != stable) {
    stable = r;
    if (stable == LOW) { downAt = now; longFired = false; }
    else if (!longFired) return 1;
  }
  if (stable == LOW && !longFired && now - downAt > MODE_HOLD_MS) { longFired = true; return 2; }
  return 0;
}

// normalizes from -1 to 1 with 0 at center
float normAxis(float v, float mn, float ctr, float mx) {
  float n = (v >= ctr) ? (v - ctr) / fmaxf(mx - ctr, 1.f)
                       : (v - ctr) / fmaxf(ctr - mn, 1.f);
  return n / (1.f - OUTER_MARGIN);
}

void normalize(float xmv, float ymv, float &nx, float &ny, bool shaped) {
  nx = normAxis(xmv, cal.minX, cal.ctrX, cal.maxX);
  ny = normAxis(ymv, cal.minY, cal.ctrY, cal.maxY);
  if (INVERT_X) nx = -nx;
  if (INVERT_Y) ny = -ny;
  if (!shaped) return;
  float r = hypotf(nx, ny);
  if (r > 1.f) { nx /= r; ny /= r; r = 1.f; }
  if (useDeadzone) {
    if (r < DEADZONE) { nx = ny = 0; }
    else { float s = (r - DEADZONE) / (1.f - DEADZONE) / r; nx *= s; ny *= s; }
  }
}

// Converts joystick output to pixels on screen circle
void toScreen(float nx, float ny, int &px, int &py) {
  px = CX + (int)lroundf(nx * R);
  py = CY - (int)lroundf(ny * R);
}

void clearTrace() { memset(trace, 0, sizeof(trace)); }

// ------------------------- Persistence -------------------------
// loads calibration from flash memory 
void loadCal() {
  prefs.begin("joycal", true);
  cal.valid = prefs.getBool("valid", false);
  if (cal.valid) {
    cal.minX = prefs.getFloat("minX"); cal.ctrX = prefs.getFloat("ctrX"); cal.maxX = prefs.getFloat("maxX");
    cal.minY = prefs.getFloat("minY"); cal.ctrY = prefs.getFloat("ctrY"); cal.maxY = prefs.getFloat("maxY");
  }
  prefs.end();
}

// saves calibration to flash memory
void saveCal(const Cal &c) {
  prefs.begin("joycal", false);
  prefs.putFloat("minX", c.minX); prefs.putFloat("ctrX", c.ctrX); prefs.putFloat("maxX", c.maxX);
  prefs.putFloat("minY", c.minY); prefs.putFloat("ctrY", c.ctrY); prefs.putFloat("maxY", c.maxY);
  prefs.putBool("valid", true);
  prefs.end();
}

// ------------------------- Drawing -------------------------
void drawHeader(const char *title, const char *hint) {
  display.setCursor(0, 0);
  display.print(title);
  const char *flag = nullptr;
  if (rx >= ADC_CLIP_MV || ry >= ADC_CLIP_MV) flag = "CLIP";
  else if (!cal.valid) flag = "UNCAL";
  else if (millis() - lastAckAt > LINK_TIMEOUT_MS) flag = "NOLINK";
  if (flag) { display.setCursor(128 - 6 * strlen(flag), 0); display.print(flag); }
  display.setCursor(0, 8);
  display.print(millis() < msgUntil ? msg : hint);
}

void drawGauge() {
  display.drawCircle(CX, CY, R, SSD1306_WHITE);
  for (int i = -R + 3; i <= R - 3; i += 3) {
    display.drawPixel(CX + i, CY, SSD1306_WHITE);
    display.drawPixel(CX, CY + i, SSD1306_WHITE);
  }
}

void drawDot(float nx, float ny) {
  int px, py;
  toScreen(nx, ny, px, py);
  display.fillCircle(px, py, 2, SSD1306_WHITE);
}

void drawReadout(float nx, float ny) {
  char b[16];
  float r = hypotf(nx, ny);
  int deg = (int)lroundf(atan2f(ny, nx) * 180.f / PI);
  if (deg < 0) deg += 360;
  snprintf(b, sizeof b, "X%5d %+.2f", (int)fx, nx); display.setCursor(TXT_X, 18); display.print(b);
  snprintf(b, sizeof b, "Y%5d %+.2f", (int)fy, ny); display.setCursor(TXT_X, 28); display.print(b);
  snprintf(b, sizeof b, "R  %.2f", r);              display.setCursor(TXT_X, 38); display.print(b);
  snprintf(b, sizeof b, "A  %3d deg", r > 0.05f ? deg : 0); display.setCursor(TXT_X, 48); display.print(b);
}

// ------------------------- Modes -------------------------
void runLive(bool pressed) {
  (void)pressed;  // the short press belongs to the robot (start/stop); the deadzone stays on
  float nx, ny;
  normalize(fx, fy, nx, ny, true);
  drawHeader("LIVE", "hold 3s: mode");
  drawGauge();
  drawDot(nx, ny);
  drawReadout(nx, ny);
}

void runTrace(bool pressed) {
  if (pressed) { clearTrace(); flash("trace cleared"); }
  float nx, ny;
  normalize(fx, fy, nx, ny, false);
  int px, py;
  toScreen(nx, ny, px, py);
  int tx = px - (CX - R), ty = py - (CY - R);
  if (tx >= 0 && tx <= 2 * R && ty >= 0 && ty <= 2 * R) trace[ty][tx] = true;

  drawHeader("TRACE", "roll edge, tap=clr");
  display.drawCircle(CX, CY, R, SSD1306_WHITE);
  for (int y = 0; y <= 2 * R; y++)
    for (int x = 0; x <= 2 * R; x++)
      if (trace[y][x]) display.drawPixel(CX - R + x, CY - R + y, SSD1306_WHITE);
  drawDot(nx, ny);
  drawReadout(nx, ny);
}

void runCalibrate(bool pressed) {
  char b[16];
  float ctrX = (calStep == CAL_SWEEP) ? pending.ctrX : cal.ctrX;
  float ctrY = (calStep == CAL_SWEEP) ? pending.ctrY : cal.ctrY;
  float nx = (fx - ctrX) / 1250.f, ny = (fy - ctrY) / 1250.f;
  if (INVERT_X) nx = -nx;
  if (INVERT_Y) ny = -ny;

  if (calStep == CAL_CENTER) {
    drawHeader("CAL 1/2 CENTER", "let go, tap btn");
    if (pressed) {
      delay(400);  // let the stick settle after the click
      float sx = 0, sy = 0;
      for (int i = 0; i < 64; i++) { sx += readMv(PIN_JX); sy += readMv(PIN_JY); delay(2); }
      pending.ctrX = sx / 64; pending.ctrY = sy / 64;
      pending.minX = pending.maxX = pending.ctrX;
      pending.minY = pending.maxY = pending.ctrY;
      calStep = CAL_SWEEP;
      flash("center captured");
    }
    snprintf(b, sizeof b, "X %4d mV", (int)fx); display.setCursor(TXT_X, 18); display.print(b);
    snprintf(b, sizeof b, "Y %4d mV", (int)fy); display.setCursor(TXT_X, 28); display.print(b);
  } else {
    pending.minX = fminf(pending.minX, rx); pending.maxX = fmaxf(pending.maxX, rx);
    pending.minY = fminf(pending.minY, ry); pending.maxY = fmaxf(pending.maxY, ry);
    drawHeader("CAL 2/2 SWEEP", "roll edges, tap");
    snprintf(b, sizeof b, "x%4d-%4d", (int)pending.minX, (int)pending.maxX); display.setCursor(TXT_X, 18); display.print(b);
    snprintf(b, sizeof b, "y%4d-%4d", (int)pending.minY, (int)pending.maxY); display.setCursor(TXT_X, 28); display.print(b);
    snprintf(b, sizeof b, "c%4d %4d", (int)pending.ctrX, (int)pending.ctrY); display.setCursor(TXT_X, 38); display.print(b);

    if (pressed) {
      bool ok = (pending.maxX - pending.ctrX > MIN_SPAN_MV) && (pending.ctrX - pending.minX > MIN_SPAN_MV) &&
                (pending.maxY - pending.ctrY > MIN_SPAN_MV) && (pending.ctrY - pending.minY > MIN_SPAN_MV);
      if (ok) {
        pending.valid = true;
        cal = pending;
        saveCal(cal);
        mode = LIVE;
        flash("saved!");
      } else {
        calStep = CAL_CENTER;
        flash("range small, retry");
      }
    }
  }
  drawGauge();
  drawDot(constrain(nx, -1.f, 1.f), constrain(ny, -1.f, 1.f));
}

// ------------------------- ESP-NOW -------------------------
// Runs in the Wi-Fi task; SUCCESS means the receiver's radio acknowledged the packet.
void onSent(const esp_now_send_info_t *info, esp_now_send_status_t status) {
  if (status == ESP_NOW_SEND_SUCCESS) lastAckAt = millis();
}

void initEspNow() {
  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW init failed"); return; }
  esp_now_register_send_cb(onSent);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, RECEIVER_MAC, 6);
  peer.channel = ESPNOW_CHANNEL;
  peer.ifidx   = WIFI_IF_STA;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) Serial.println("ESP-NOW add peer failed");
}

// Only LIVE mode drives the robot. In TRACE/CALIBRATE the stick is swept to its limits, so those modes send a
// centered stick and no button: the link stays fresh (the robot keeps balancing) but it won't move or toggle.
void sendStick(float nx, float ny) {
  bool live = mode == LIVE;
  pkt.seq++;
  pkt.nx = live ? nx : 0;
  pkt.ny = live ? ny : 0;
  pkt.pressed = live && digitalRead(PIN_BTN) == LOW;
  esp_now_send(RECEIVER_MAC, (const uint8_t *)&pkt, sizeof pkt);
}

// ------------------------- Setup / loop -------------------------
void setup() {
  if (PIN_JOY_PWR >= 0) {  // power the joystick first so it has settled before the centre is read below
    pinMode(PIN_JOY_PWR, OUTPUT);
    digitalWrite(PIN_JOY_PWR, HIGH);
  }
  Serial.begin(115200);
  pinMode(PIN_BTN, INPUT_PULLUP);
  analogReadResolution(12);

  Wire.begin(PIN_SDA, PIN_SCL);

  // I2C scan: the SSD1306 should answer at 0x3C (some modules use 0x3D).
  // display.begin() below doesn't check for an ACK, so this is the only way to tell if the screen is wired up.
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) { Serial.printf("I2C device found at 0x%02X\n", addr); found++; }
  }
  if (!found) Serial.printf("I2C scan: no devices on SDA=%d SCL=%d - check OLED wiring/power\n", PIN_SDA, PIN_SCL);

  // reset=true, periphBegin=false -> keep the SDA/SCL pins set above
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C, true, false)) {
    Serial.println("SSD1306 init failed");
    while (true) delay(1000);
  }
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  fx = rx = readMv(PIN_JX);
  fy = ry = readMv(PIN_JY);
  loadCal();
  if (!cal.valid) {  // placeholder until a real calibration is saved
    cal = { fx - 1000, fx, fx + 1000, fy - 1000, fy, fy + 1000, false };
  }
  clearTrace();
  initEspNow();
}

void loop() {
  int ev = pollButton();
  if (ev == 2) {
    mode = Mode((mode + 1) % MODE_COUNT);
    if (mode == CALIBRATE) calStep = CAL_CENTER;
    if (mode == TRACE) clearTrace();
  }

  sampleStick();
  display.clearDisplay();
  switch (mode) {
    case LIVE:      runLive(ev == 1); break;
    case TRACE:     runTrace(ev == 1); break;
    case CALIBRATE: runCalibrate(ev == 1); break;
    default: break;
  }
  display.display();

  static uint32_t lastSend = 0;
  if (millis() - lastSend >= 20) {
    lastSend = millis();
    float nx, ny;
    normalize(fx, fy, nx, ny, true);
    sendStick(nx, ny);
  }

  static uint32_t lastLog = 0;
  if (millis() - lastLog >= 100) {
    lastLog = millis();
    float nx, ny;
    normalize(fx, fy, nx, ny, true);
    Serial.printf("X %4d mV  Y %4d mV  |  nx %+.2f  ny %+.2f  |  btn %d\n",
                  (int)fx, (int)fy, nx, ny, digitalRead(PIN_BTN) == LOW);
  }
}
