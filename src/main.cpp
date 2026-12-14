/*
 * 2026 FRC REBUILT Hub node, Talos Field Control Protocol v1.7.
 *
 * Replaces the 4201 UDP node. The Hub is an HTTP client of the Arena (POST /api/v1.7/hubs/{red|blue}-hub/sync every
 * 100 ms) and an HTTP server for the engineering tool (/debug/*, port 8085). Everything the protocol decides is in
 * hub_logic.h and is tested on a laptop; this file is the hardware around it.
 *
 *   sensor task (core 0, 1 kHz)   four photogates -> confirmed balls with their first-blocked time
 *   loop() (core 1)               sync client, engineering server, phase logic, outputs every 40 ms
 *
 * Two boards (HUB_BOARD_WAVESHARE):
 *   0  ESP32-S3 + W5500 module + Uno: W5500 on SPI (CS 14, MISO 12, MOSI 11, SCK 13), photogates on GPIO 40, 41, 42, 47
 *      (low = blocked), GPIO 15 -> Uno D2 at 9600 baud, 6-byte frames (the Uno firmware in uno/ draws the lights and motor).
 *   1  Waveshare ESP32-S3-POE-ETH-8DI-8DO, no Uno: on-board W5500 (CS 16, MISO 14, MOSI 13, SCK 15, RST 39), photogates
 *      on DI1..DI4 (GPIO 4..7, low = blocked), motor PWM on header IO1 (GPIO 1, Talon FX yellow wire; green to GND),
 *      WS2812 strip data on header RXD (GPIO 44). The 8 DO terminals are not used.
 */

#include <Arduino.h>
#include <ArduinoJson.h>
#include <Ethernet.h>
#include <SPI.h>
#include <esp_timer.h>
#include <math.h>

#include "hub_logic.h"

#ifndef HUB_BOARD_WAVESHARE
#define HUB_BOARD_WAVESHARE 0
#endif
#if HUB_BOARD_WAVESHARE
#include <FastLED.h>
#include <esp_task_wdt.h>
#endif

#ifndef HUB_IS_RED
#define HUB_IS_RED 0
#endif
#ifndef TALOS_KEY
#error "TALOS_KEY is not set: export TALOS_HUB_KEY before building (see README)"
#endif
#ifndef ENGINEERING_KEY
#error "ENGINEERING_KEY is not set: export TALOS_ENGINEERING_KEY before building (see README)"
#endif
#ifndef BENCH_MOTOR_TEST
#define BENCH_MOTOR_TEST 0   // 1 = let engineering overrides run the motors outside a match (bench use only)
#endif

using namespace hub;

constexpr int MY_ALLIANCE = HUB_IS_RED ? RED : BLUE;
constexpr const char *HUB_ID = HUB_IS_RED ? "red-hub" : "blue-hub";

// ---- network ------------------------------------------------------------------------------------------------------
// Static addresses on the shop LAN (172.30.10.0/24). The Arena is the gateway, where talos-cheesy-bridge runs.
byte MAC_ADDRESS[] = {0xCC, 0xCC, 0xCC, 0xCC, 0xCC, HUB_IS_RED ? 0xED : 0xBE};
IPAddress DEVICE_IP(172, 30, 10, HUB_IS_RED ? 203 : 202);
IPAddress GATEWAY_IP(172, 30, 10, 1);
IPAddress SUBNET_MASK(255, 255, 255, 0);
#ifndef ARENA_PORT
#define ARENA_PORT 8094   // the protocol text says 8084; on this gateway Talos-EnergyLab owns that
#endif
IPAddress ARENA_IP(172, 30, 10, 1);
constexpr uint16_t ENGINEERING_PORT = 8085;

constexpr unsigned long SYNC_PERIOD_MS = 100;
constexpr unsigned long SYNC_DEADLINE_MS = 200;     // a request that has not finished by now is closed, not waited for
constexpr size_t RX_MAX = 640;

// ---- hardware -----------------------------------------------------------------------------------------------------
constexpr unsigned long OUTPUT_INTERVAL_MS = 40;
#if HUB_BOARD_WAVESHARE
constexpr int W5500_CS = 16, W5500_MISO = 14, W5500_MOSI = 13, W5500_SCK = 15, W5500_RST = 39;
constexpr int IR_PINS[] = {4, 5, 6, 7};       // DI1..DI4; a conducting sensor drives the optocoupler and the pin goes low
constexpr int MOTOR_PIN = 1;                  // header IO1
constexpr int LED_PIN = 44;                   // header RXD (UART0 is unused: the log is on native USB)
constexpr uint16_t LED_COUNT = 300;
constexpr uint32_t MOTOR_PWM_HZ = 200;        // the same signal the Uno made: 1500 us stopped, 1350 us full forward
constexpr uint8_t MOTOR_PWM_BITS = 14;
constexpr float MOTOR_NEUTRAL_US = 1500.0f, MOTOR_FULL_FORWARD_US = 1350.0f;
constexpr uint32_t LOOP_WATCHDOG_MS = 1000;   // a stuck loop reboots, which stops the PWM and so the motor
#else
constexpr int W5500_CS = 14, W5500_MISO = 12, W5500_MOSI = 11, W5500_SCK = 13;
constexpr int UNO_COMMAND_TX_PIN = 15;
constexpr uint32_t UNO_COMMAND_BAUD = 9600;
constexpr uint8_t UNO_SYNC_0 = 0xA5, UNO_SYNC_1 = 0x5A, UNO_VERSION = 0xA0;
constexpr int IR_PINS[] = {40, 41, 42, 47};   // both Hubs, as wired (33..37 are not usable inputs on a PSRAM module)
#endif
constexpr size_t SENSORS = 4;

// There is ONE motor output (the Uno's D9, or IO1). The protocol has two motor targets, so the physical motor follows
// `rollers` and `feeder` is carried in the status but has nothing to drive. Change UNO_MOTOR_FROM_FEEDER to 1 to drive
// it from the feeder. The Uno also has only ten fixed light patterns: PULSE is its flash and brightness cannot change.
// The Waveshare board draws the requested colour and brightness itself, PULSE as the same flash.
#ifndef UNO_MOTOR_FROM_FEEDER
#define UNO_MOTOR_FROM_FEEDER 0
#endif

#if !HUB_BOARD_WAVESHARE
enum UnoPattern : uint8_t {
  U_OFF = 0, U_RED, U_BLUE, U_RED_FLASH, U_BLUE_FLASH, U_RED_CHASE, U_BLUE_CHASE, U_GREEN, U_PURPLE, U_WHITE
};
#endif

// ---- sensor task: balls --------------------------------------------------------------------------------------------
// A ball is a beam that goes blocked and stays blocked for CONFIRM_MS. Its time is when it FIRST went blocked, which is
// what the scoring windows use. A beam held blocked for ever still scores once, 15 ms after it first blocked.
constexpr size_t RING = 128;
volatile uint64_t ringTime[RING];
volatile uint32_t ringHead = 0;     // written by the sensor task
volatile uint32_t ringTail = 0;     // written by loop()
volatile uint64_t pendingFirst[SENSORS] = {};   // first-blocked time of a ball still being confirmed, 0 = none
volatile uint32_t rawCounts[SENSORS] = {};
volatile bool blockedNow[SENSORS] = {};

void sensorTask(void *) {
  bool wasBlocked[SENSORS];
  uint64_t lastAccepted[SENSORS] = {};
  for (size_t i = 0; i < SENSORS; ++i) wasBlocked[i] = (digitalRead(IR_PINS[i]) == LOW);
  for (;;) {
    const uint64_t now = (uint64_t)esp_timer_get_time();
    for (size_t i = 0; i < SENSORS; ++i) {
      const bool blocked = (digitalRead(IR_PINS[i]) == LOW);
      blockedNow[i] = blocked;
      if (blocked && !wasBlocked[i]) {
        rawCounts[i] = rawCounts[i] + 1;     // engineering raw count: every blocking edge, whatever it turns out to be
        if (now - lastAccepted[i] > (uint64_t)DEBOUNCE_MS * 1000) pendingFirst[i] = now;
      }
      if (pendingFirst[i] != 0) {
        if (!blocked) {
          pendingFirst[i] = 0;                // let go before the confirmation time: a glitch, not a ball
        } else if (now - pendingFirst[i] >= (uint64_t)CONFIRM_MS * 1000) {
          const uint32_t head = ringHead;
          ringTime[head % RING] = pendingFirst[i];
          ringHead = head + 1;
          lastAccepted[i] = pendingFirst[i];
          pendingFirst[i] = 0;
        }
      }
      wasBlocked[i] = blocked;
    }
    vTaskDelay(1);
  }
}

uint64_t oldestPending() {
  uint64_t oldest = 0;
  for (size_t i = 0; i < SENSORS; ++i) {
    const uint64_t t = pendingFirst[i];
    if (t != 0 && (oldest == 0 || t < oldest)) oldest = t;
  }
  return oldest;
}

// ---- state --------------------------------------------------------------------------------------------------------
MatchState state(MY_ALLIANCE);
EthernetClient syncClient;
EthernetServer engineeringServer(ENGINEERING_PORT);
#if !HUB_BOARD_WAVESHARE
HardwareSerial unoLink(1);
#endif

struct Override {
  bool active = false;
  bool hasRollers = false, hasFeeder = false, hasLed = false;
  float rollers = 0, feeder = 0;
  Led led;
};
Override override_;

uint32_t syncOk = 0, syncFail = 0;
unsigned long lastOutputMs = 0;

// ---- outputs ------------------------------------------------------------------------------------------------------
struct Outputs {
  Motor motor;
  Led led;
};

Outputs computeOutputs(uint64_t nowUs) {
  const Phase phase = state.ack();
  const uint32_t elapsed = state.elapsedMs(nowUs);
  Outputs out;
  out.motor = motorPreset(phase);
  out.led = phaseLed(phase, elapsed, MY_ALLIANCE, state.firstInactive());

  const bool safe = (phase == STAFF_SAFE || phase == ALL_SAFE);
  if (override_.active && !safe) {
    if (override_.hasRollers) out.motor.rollers = override_.rollers;
    if (override_.hasFeeder) out.motor.feeder = override_.feeder;
    if (override_.hasLed) out.led = override_.led;
  }
  if (safe) {
    out.motor = {0.0f, 0.0f};                       // the post-match safe states never run a motor, override or not
  }
  // Safety interlocks: a stopped, aborted, timed-out or between-match Hub has no motor, whatever was asked of it.
  const bool matchOrBench = inMatch(phase) || (BENCH_MOTOR_TEST && (phase == IDLE || phase == PRESTART));
  if (!matchOrBench) out.motor = {0.0f, 0.0f};
  if (phase == ABORTED || phase == TIMEOUT) out.led = Led{};
  out.motor.rollers = constrain(out.motor.rollers, 0.0f, 1.0f);
  out.motor.feeder = constrain(out.motor.feeder, 0.0f, 1.0f);
  return out;
}

#if HUB_BOARD_WAVESHARE
// ---- outputs: motor PWM and LED strip on this board -----------------------------------------------------------------
CRGB leds[LED_COUNT];

void setupOutputs() {
  ledcAttach(MOTOR_PIN, MOTOR_PWM_HZ, MOTOR_PWM_BITS);
  FastLED.addLeds<WS2812B, LED_PIN, GRB>(leds, LED_COUNT);
  FastLED.setBrightness(255);
}

void setMotor(float duty) {
  const float us = MOTOR_NEUTRAL_US - (MOTOR_NEUTRAL_US - MOTOR_FULL_FORWARD_US) * constrain(duty, 0.0f, 1.0f);
  ledcWrite(MOTOR_PIN, (uint32_t)(us * MOTOR_PWM_HZ * (1u << MOTOR_PWM_BITS) / 1e6f + 0.5f));
}

CRGB scaledColor(uint32_t rgb, float brightness) {
  CRGB c((rgb >> 16) & 0xFF, (rgb >> 8) & 0xFF, rgb & 0xFF);
  c.nscale8_video((uint8_t)(constrain(brightness, 0.0f, 1.0f) * 255.0f + 0.5f));
  return c;
}

// The Uno's chase: a white-tipped band sweeping the strip twice a second over the base colour.
void renderChase(const CRGB &base, const CRGB &white, unsigned long now) {
  fill_solid(leds, LED_COUNT, base);
  constexpr int chasePeriodMs = 500, chaseSpanMs = 250;
  const int chaseIndex = (int)(((now % chasePeriodMs) * LED_COUNT) / chaseSpanMs) % LED_COUNT;
  constexpr int halfWidth = (LED_COUNT * 44) / 100 / 2;
  for (int offset = -halfWidth; offset <= halfWidth; ++offset) {
    int target = (chaseIndex + offset) % LED_COUNT;
    if (target < 0) target += LED_COUNT;
    const uint8_t whiteMix = (uint8_t)(((halfWidth - abs(offset)) * 255) / halfWidth);
    leds[target] = blend(base, white, whiteMix);
  }
}

void renderLeds(const Led &led) {
  const unsigned long now = millis();
  const CRGB base = scaledColor(led.rgb, led.brightness);
  switch (led.mode) {
    case LedMode::Solid: fill_solid(leds, LED_COUNT, base); break;
    case LedMode::Pulse: fill_solid(leds, LED_COUNT, (now % 1000) < 500 ? CRGB::Black : base); break;
    case LedMode::Chase: renderChase(base, scaledColor(COLOR_WHITE, led.brightness), now); break;
    case LedMode::Off:
    default: fill_solid(leds, LED_COUNT, CRGB::Black); break;
  }
  FastLED.show();
}

void writeOutputs(const Outputs &out) {
  setMotor(UNO_MOTOR_FROM_FEEDER ? out.motor.feeder : out.motor.rollers);
  renderLeds(out.led);
}
#else
UnoPattern nearestPattern(uint32_t rgb, bool preferRedBlue) {
  struct Candidate { uint32_t rgb; UnoPattern pattern; };
  static const Candidate candidates[] = {{COLOR_RED, U_RED}, {COLOR_BLUE, U_BLUE}, {COLOR_GREEN, U_GREEN},
                                         {COLOR_PURPLE, U_PURPLE}, {COLOR_WHITE, U_WHITE}};
  const int r = (rgb >> 16) & 0xFF, g = (rgb >> 8) & 0xFF, b = rgb & 0xFF;
  long best = -1;
  UnoPattern pick = U_OFF;
  for (const Candidate &c : candidates) {
    if (preferRedBlue && c.pattern != U_RED && c.pattern != U_BLUE) continue;
    const int dr = r - (int)((c.rgb >> 16) & 0xFF), dg = g - (int)((c.rgb >> 8) & 0xFF), db = b - (int)(c.rgb & 0xFF);
    const long d = (long)dr * dr + (long)dg * dg + (long)db * db;
    if (best < 0 || d < best) { best = d; pick = c.pattern; }
  }
  return pick;
}

UnoPattern toUnoPattern(const Led &led) {
  if (led.mode == LedMode::Off || led.brightness <= 0.0f) return U_OFF;
  const bool animated = (led.mode == LedMode::Pulse || led.mode == LedMode::Chase);
  const UnoPattern base = nearestPattern(led.rgb, animated);
  if (!animated) return base;
  const bool red = (base == U_RED);
  return led.mode == LedMode::Pulse ? (red ? U_RED_FLASH : U_BLUE_FLASH) : (red ? U_RED_CHASE : U_BLUE_CHASE);
}

uint8_t crc8Atm(const uint8_t *data, size_t length) {
  uint8_t crc = 0;
  for (size_t i = 0; i < length; ++i) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; ++bit) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

void sendUnoFrame(const Outputs &out) {
  const float duty = UNO_MOTOR_FROM_FEEDER ? out.motor.feeder : out.motor.rollers;
  const uint8_t dutyByte = (uint8_t)(duty * 255.0f + 0.5f);
  uint8_t frame[] = {UNO_SYNC_0, UNO_SYNC_1, (uint8_t)(UNO_VERSION | (dutyByte > 0 ? 0x01 : 0x00)),
                     (uint8_t)toUnoPattern(out.led), dutyByte, 0};
  frame[sizeof(frame) - 1] = crc8Atm(frame, sizeof(frame) - 1);
  unoLink.write(frame, sizeof(frame));
}

void setupOutputs() { unoLink.begin(UNO_COMMAND_BAUD, SERIAL_8N1, -1, UNO_COMMAND_TX_PIN); }
void writeOutputs(const Outputs &out) { sendUnoFrame(out); }   // one frame; the Uno stops itself after 300 ms of silence
#endif

// Case-insensitive search for a header name (the GNU extension for this is not guaranteed on this core).
const char *findNoCase(const char *haystack, const char *needle) {
  const size_t n = strlen(needle);
  for (; *haystack; ++haystack) if (strncasecmp(haystack, needle, n) == 0) return haystack;
  return nullptr;
}

// ---- sync client --------------------------------------------------------------------------------------------------
enum class Net : uint8_t { Wait, Read };
Net net = Net::Wait;
unsigned long lastSendMs = 0, requestDeadlineMs = 0;
uint64_t sendUs = 0;
char rx[RX_MAX + 1];
size_t rxLen = 0;

void startRequest() {
  lastSendMs = millis();
  if (!syncClient.connected()) {
    syncClient.stop();
    syncClient.setConnectionTimeout(60);
    if (!syncClient.connect(ARENA_IP, ARENA_PORT)) {
      ++syncFail;
      return;
    }
  }
  char body[96];
  const int bodyLen = snprintf(body, sizeof(body), "{\"phase\":\"%s\",\"auto_fuel\":%lu,\"teleop_fuel\":%lu}",
                               phaseName(state.ack()), (unsigned long)state.autoFuel(),
                               (unsigned long)state.teleopFuel());
  char head[300];
  const int headLen = snprintf(head, sizeof(head),
                               "POST /api/v1.7/hubs/%s/sync HTTP/1.1\r\nHost: %d.%d.%d.%d:%d\r\n"
                               "X-Talos-Key: %s\r\nContent-Type: application/json\r\nContent-Length: %d\r\n"
                               "Connection: keep-alive\r\n\r\n",
                               HUB_ID, ARENA_IP[0], ARENA_IP[1], ARENA_IP[2], ARENA_IP[3], ARENA_PORT, TALOS_KEY,
                               bodyLen);
  syncClient.write((const uint8_t *)head, headLen);
  syncClient.write((const uint8_t *)body, bodyLen);
  sendUs = (uint64_t)esp_timer_get_time();
  requestDeadlineMs = lastSendMs + SYNC_DEADLINE_MS;
  rxLen = 0;
  net = Net::Read;
}

// Returns true once a complete response is in `rx`; fills `bodyStart`, `status`.
bool responseComplete(int &status, const char *&bodyStart, bool &closeAfter) {
  rx[rxLen] = 0;
  const char *headerEnd = strstr(rx, "\r\n\r\n");
  if (headerEnd == nullptr) return false;
  status = 0;
  if (strncmp(rx, "HTTP/1.", 7) == 0) status = atoi(rx + 9);
  int contentLength = 0;
  closeAfter = false;
  for (const char *line = strstr(rx, "\r\n"); line != nullptr && line < headerEnd; line = strstr(line + 2, "\r\n")) {
    const char *h = line + 2;
    if (strncasecmp(h, "Content-Length:", 15) == 0) contentLength = atoi(h + 15);
    if (strncasecmp(h, "Connection:", 11) == 0 && h < headerEnd && findNoCase(h, "close") != nullptr && findNoCase(h, "close") < headerEnd) closeAfter = true;
  }
  bodyStart = headerEnd + 4;
  return (rx + rxLen) - bodyStart >= contentLength;
}

void finishRequest(bool ok, bool closeConnection) {
  if (!ok) ++syncFail;
  if (closeConnection || !ok) syncClient.stop();
  net = Net::Wait;
}

void serviceSync() {
  const unsigned long now = millis();
  if (net == Net::Wait) {
    if (now - lastSendMs >= SYNC_PERIOD_MS) startRequest();
    return;
  }
  while (syncClient.available() && rxLen < RX_MAX) rx[rxLen++] = (char)syncClient.read();
  int status = 0;
  const char *body = nullptr;
  bool closeAfter = false;
  if (responseComplete(status, body, closeAfter)) {
    bool ok = false;
    if (status == 200) {
      JsonDocument doc;
      if (!deserializeJson(doc, body) && doc["phase"].is<const char *>() && doc["elapsed_ms"].is<uint32_t>()) {
        Phase target;
        int fi = NOBODY;
        const char *firstInactive = doc["first_inactive"].is<const char *>() ? doc["first_inactive"].as<const char *>() : nullptr;
        if (firstInactive != nullptr) fi = strcmp(firstInactive, "red") == 0 ? RED : (strcmp(firstInactive, "blue") == 0 ? BLUE : NOBODY);
        if (parsePhase(doc["phase"].as<const char *>(), target)) {
          const uint64_t nowUs = (uint64_t)esp_timer_get_time();
          state.onResponse(target, doc["elapsed_ms"].as<uint32_t>(), fi, nowUs, (uint32_t)(nowUs - sendUs));
          ++syncOk;
          ok = true;
        }
      }
    } else if (status == 401) {
      Serial.println("[SYNC] 401: the Arena does not accept this Hub's key");
    }
    finishRequest(ok, closeAfter);
  } else if (rxLen >= RX_MAX || now > requestDeadlineMs || !syncClient.connected()) {
    finishRequest(false, true);       // never wait on a stale request: close it and ask again
  }
}

// ---- engineering server -------------------------------------------------------------------------------------------
bool hasKey(JsonObjectConst object, const char *key) {
  for (JsonPairConst pair : object) if (strcmp(pair.key().c_str(), key) == 0) return true;
  return false;
}

bool parseHexColor(const char *text, uint32_t &rgb) {
  if (text == nullptr || text[0] != '#' || strlen(text) != 7) return false;
  char *end = nullptr;
  const unsigned long v = strtoul(text + 1, &end, 16);
  if (*end != 0) return false;
  rgb = (uint32_t)v;
  return true;
}

bool parseLed(JsonVariantConst v, Led &led) {
  if (!v.is<JsonObjectConst>()) return false;
  JsonObjectConst o = v.as<JsonObjectConst>();
  const char *mode = o["mode"].is<const char *>() ? o["mode"].as<const char *>() : nullptr;
  if (mode == nullptr) return false;
  if (strcmp(mode, "OFF") == 0) led.mode = LedMode::Off;
  else if (strcmp(mode, "SOLID") == 0) led.mode = LedMode::Solid;
  else if (strcmp(mode, "PULSE") == 0) led.mode = LedMode::Pulse;
  else if (strcmp(mode, "CHASE") == 0) led.mode = LedMode::Chase;
  else return false;
  led.rgb = 0;
  if (led.mode != LedMode::Off && !parseHexColor(o["color"].is<const char *>() ? o["color"].as<const char *>() : nullptr, led.rgb)) return false;
  led.brightness = 1.0f;
  if (hasKey(o, "brightness")) {
    if (!(o["brightness"].is<float>() || o["brightness"].is<int>())) return false;
    led.brightness = o["brightness"].as<float>();
    if (!(led.brightness >= 0.0f && led.brightness <= 1.0f)) return false;
  }
  return true;
}

void ledToJson(JsonObject o, const Led &led) {
  static const char *const modes[] = {"OFF", "SOLID", "PULSE", "CHASE"};
  o["mode"] = modes[(int)led.mode];
  char color[8];
  snprintf(color, sizeof(color), "#%06lX", (unsigned long)led.rgb);
  o["color"] = color;
  o["brightness"] = led.brightness;
}

void sendJson(EthernetClient &client, int code, const char *reason, const String &body) {
  client.printf("HTTP/1.1 %d %s\r\nContent-Type: application/json\r\nContent-Length: %u\r\nConnection: close\r\n\r\n%s",
                code, reason, (unsigned)body.length(), body.c_str());
}

void handleEngineering(EthernetClient &client) {
  // Read the whole request, but never for long: this runs in the same loop as the sync.
  char req[900];
  size_t len = 0;
  const unsigned long start = millis();
  int bodyAt = -1, contentLength = 0;
  while (millis() - start < 60 && len < sizeof(req) - 1) {
    while (client.available() && len < sizeof(req) - 1) req[len++] = (char)client.read();
    req[len] = 0;
    const char *headerEnd = strstr(req, "\r\n\r\n");
    if (headerEnd != nullptr) {
      bodyAt = (int)(headerEnd + 4 - req);
      const char *cl = findNoCase(req, "Content-Length:");
      contentLength = (cl != nullptr && cl < headerEnd) ? atoi(cl + 15) : 0;
      if ((int)len - bodyAt >= contentLength) break;
    }
    delay(1);
  }
  req[len] = 0;
  if (bodyAt < 0) { sendJson(client, 400, "Bad Request", "{\"error\":\"incomplete request\"}"); return; }

  char method[8] = {0}, path[40] = {0};
  sscanf(req, "%7s %39s", method, path);
  const char *key = findNoCase(req, "X-Engineering-Key:");
  bool authorised = false;
  if (key != nullptr && key < req + bodyAt) {
    key += 18;
    while (*key == ' ') ++key;
    const size_t keyLen = strlen(ENGINEERING_KEY);
    authorised = strncmp(key, ENGINEERING_KEY, keyLen) == 0 && (key[keyLen] == '\r' || key[keyLen] == '\n' || key[keyLen] == 0);
  }
  if (!authorised) { sendJson(client, 401, "Unauthorized", "{\"error\":\"bad or missing X-Engineering-Key\"}"); return; }

  const uint64_t nowUs = (uint64_t)esp_timer_get_time();
  if (strcmp(path, "/debug/status") == 0 && strcmp(method, "GET") == 0) {
    const Outputs out = computeOutputs(nowUs);
    JsonDocument doc;
    doc["hub_id"] = HUB_ID;
    doc["phase"] = phaseName(state.ack());
    doc["elapsed_ms"] = state.elapsedMs(nowUs);
    if (state.firstInactive() == NOBODY) doc["first_inactive"] = nullptr;
    else doc["first_inactive"] = state.firstInactive() == RED ? "red" : "blue";
    doc["auto_fuel"] = state.autoFuel();
    doc["teleop_fuel"] = state.teleopFuel();
    JsonObject sensors = doc["sensors"].to<JsonObject>();
    JsonArray blocked = sensors["blocked"].to<JsonArray>();
    JsonArray raw = sensors["raw_counts"].to<JsonArray>();
    for (size_t i = 0; i < SENSORS; ++i) { blocked.add((bool)blockedNow[i]); raw.add((uint32_t)rawCounts[i]); }
    JsonObject motor = doc["motor"].to<JsonObject>();
    motor["rollers"] = out.motor.rollers;
    motor["feeder"] = out.motor.feeder;
    ledToJson(doc["led"].to<JsonObject>(), out.led);
    if (!override_.active) {
      doc["override"] = nullptr;
    } else {
      JsonObject o = doc["override"].to<JsonObject>();
      if (override_.hasRollers) o["rollers"] = override_.rollers; else o["rollers"] = nullptr;
      if (override_.hasFeeder) o["feeder"] = override_.feeder; else o["feeder"] = nullptr;
      if (override_.hasLed) ledToJson(o["led"].to<JsonObject>(), override_.led); else o["led"] = nullptr;
    }
    JsonObject link = doc["sync"].to<JsonObject>();
    link["ok"] = syncOk;
    link["failed"] = syncFail;
    link["age_ms"] = state.syncAgeMs(nowUs);
    String body;
    serializeJson(doc, body);
    sendJson(client, 200, "OK", body);
    return;
  }
  if (strcmp(path, "/debug/override") == 0 && strcmp(method, "PUT") == 0) {
    JsonDocument doc;
    if (deserializeJson(doc, req + bodyAt, len - bodyAt) || !doc.is<JsonObject>()) {
      sendJson(client, 400, "Bad Request", "{\"error\":\"invalid JSON\"}");
      return;
    }
    JsonObjectConst o = doc.as<JsonObjectConst>();
    if (!hasKey(o, "rollers") || !hasKey(o, "feeder") || !hasKey(o, "led")) {
      sendJson(client, 400, "Bad Request", "{\"error\":\"rollers, feeder and led are all required (null = use the phase preset)\"}");
      return;
    }
    Override next;
    next.active = true;
    for (int which = 0; which < 2; ++which) {
      const char *name = which == 0 ? "rollers" : "feeder";
      JsonVariantConst v = o[name];
      if (v.isNull()) continue;
      if (!(v.is<float>() || v.is<int>()) || !(v.as<float>() >= 0.0f && v.as<float>() <= 1.0f)) {
        sendJson(client, 400, "Bad Request", "{\"error\":\"motor targets are 0..1 or null\"}");
        return;
      }
      if (which == 0) { next.hasRollers = true; next.rollers = v.as<float>(); }
      else { next.hasFeeder = true; next.feeder = v.as<float>(); }
    }
    if (!o["led"].isNull()) {
      if (!parseLed(o["led"], next.led)) {
        sendJson(client, 400, "Bad Request", "{\"error\":\"led needs mode OFF|SOLID|PULSE|CHASE, color #RRGGBB, brightness 0..1\"}");
        return;
      }
      next.hasLed = true;
    }
    override_ = next;
    sendJson(client, 200, "OK", "{\"ok\":true}");
    return;
  }
  if (strcmp(path, "/debug/override") == 0 && strcmp(method, "DELETE") == 0) {
    override_ = Override();
    sendJson(client, 200, "OK", "{\"ok\":true}");
    return;
  }
  if (strcmp(path, "/debug/stop") == 0 && strcmp(method, "POST") == 0) {
    override_.active = true;                 // zero both motors and keep any light setting
    override_.hasRollers = override_.hasFeeder = true;
    override_.rollers = override_.feeder = 0.0f;
    sendJson(client, 200, "OK", "{\"ok\":true}");
    return;
  }
  sendJson(client, 404, "Not Found", "{\"error\":\"unknown endpoint\"}");
}

void serviceEngineering() {
  EthernetClient client = engineeringServer.available();
  if (client) {
    handleEngineering(client);
    client.flush();
    client.stop();
  }
}

// ---- setup / loop -------------------------------------------------------------------------------------------------
void connectEthernet() {
#if HUB_BOARD_WAVESHARE
  pinMode(W5500_RST, OUTPUT);                  // the on-board W5500's reset is wired to the ESP32: release it cleanly
  digitalWrite(W5500_RST, LOW);
  delay(10);
  digitalWrite(W5500_RST, HIGH);
  delay(200);
#endif
  SPI.begin(W5500_SCK, W5500_MISO, W5500_MOSI, W5500_CS);
  Ethernet.init(W5500_CS);
  Ethernet.begin(MAC_ADDRESS, DEVICE_IP, GATEWAY_IP, GATEWAY_IP, SUBNET_MASK);
  if (Ethernet.localIP() == IPAddress(0, 0, 0, 0)) {
    Serial.println("[ETH] Failed to configure the static address");
    for (;;) delay(1000);   // no network is not a match; the motors and lights were already left off
  }
  engineeringServer.begin();
  Serial.printf("[ETH] %s at %s; Arena %s:%d; engineering server on %u\n", HUB_ID, Ethernet.localIP().toString().c_str(),
                ARENA_IP.toString().c_str(), ARENA_PORT, ENGINEERING_PORT);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.printf("\n=== Talos Field Control v1.7 Hub [%s] ===\n", HUB_ID);
  for (size_t i = 0; i < SENSORS; ++i) pinMode(IR_PINS[i], INPUT_PULLUP);
  setupOutputs();
  writeOutputs(Outputs{});                     // start with everything off
  lastOutputMs = millis();
  xTaskCreatePinnedToCore(sensorTask, "gates", 4096, nullptr, 5, nullptr, 0);
  connectEthernet();
#if HUB_BOARD_WAVESHARE
  // No Uno to stop the motor on its own any more: if loop() ever stops, the watchdog reboots, and a rebooting ESP32
  // sends no PWM, which a Talon FX treats as disabled.
  const esp_task_wdt_config_t wdt = {LOOP_WATCHDOG_MS, 0, true};
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);
  esp_task_wdt_add(nullptr);
#endif
}

// Every blocking edge on the serial log, so the photogates can be checked with only a USB cable.
void logGateEdges() {
  static uint32_t seen[SENSORS] = {};
  for (size_t i = 0; i < SENSORS; ++i) {
    const uint32_t n = rawCounts[i];
    if (n != seen[i]) {
      seen[i] = n;
      Serial.printf("[GATE] %u blocked (raw %lu)\n", (unsigned)(i + 1), (unsigned long)n);
    }
  }
}

void loop() {
  serviceEngineering();
  serviceSync();

  while (ringTail != ringHead) {                // hand finished balls to the logic, in order
    state.onBall(ringTime[ringTail % RING]);
    ringTail = ringTail + 1;
  }
  const uint64_t nowUs = (uint64_t)esp_timer_get_time();
  const Phase before = state.ack();
  state.tick(nowUs, oldestPending());
  if (state.takeClearOverrides()) override_ = Override();
  if (state.ack() != before) {
    Serial.printf("[PHASE] %s -> %s (auto %lu, teleop %lu)\n", phaseName(before), phaseName(state.ack()),
                  (unsigned long)state.autoFuel(), (unsigned long)state.teleopFuel());
  }

  if (millis() - lastOutputMs >= OUTPUT_INTERVAL_MS) {
    lastOutputMs = millis();
    writeOutputs(computeOutputs(nowUs));
  }
  logGateEdges();
#if HUB_BOARD_WAVESHARE
  esp_task_wdt_reset();
#endif
  delay(1);
}
