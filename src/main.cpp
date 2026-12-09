/*
 * 2026 FRC REBUILT Hub node, Talos Field Control Protocol v1.7.
 *
 * Replaces the 4201 UDP node. The Hub is an HTTP client of the Arena (POST /api/v1.7/hubs/{red|blue}-hub/sync every
 * 100 ms) and an HTTP server for the engineering tool (/debug/*, port 8085). Everything the protocol decides is in
 * hub_logic.h and is tested on a laptop; this file is the hardware around it.
 *
 *   sensor task (core 0, 1 kHz)   four photogates -> confirmed balls with their first-blocked time
 *   loop() (core 1)               sync client, engineering server, phase logic, Uno link every 40 ms
 *
 * Hardware is unchanged: W5500 on SPI (CS 14, MISO 12, MOSI 11, SCK 13), photogates on GPIO 33..36 (low = blocked),
 * GPIO 15 -> Uno D2 at 9600 baud, 6-byte frames (the Uno firmware in uno/ is not changed).
 */

#include <Arduino.h>
#include <ArduinoJson.h>
#include <Ethernet.h>
#include <SPI.h>
#include <esp_timer.h>
#include <math.h>

#include "hub_logic.h"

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
constexpr int W5500_CS = 14, W5500_MISO = 12, W5500_MOSI = 11, W5500_SCK = 13;
constexpr int UNO_COMMAND_TX_PIN = 15;
constexpr uint32_t UNO_COMMAND_BAUD = 9600;
constexpr unsigned long UNO_COMMAND_INTERVAL_MS = 40;
constexpr uint8_t UNO_SYNC_0 = 0xA5, UNO_SYNC_1 = 0x5A, UNO_VERSION = 0xA0;
constexpr int IR_PINS[] = {33, 34, 35, 36};
constexpr size_t SENSORS = 4;

// The Uno has ONE motor output (D9) and ten fixed light patterns. The protocol has two motor targets and free colours,
// so: the physical motor follows `rollers`, `feeder` is carried in the status but has nothing to drive, PULSE is shown
// as the Uno's flash, and brightness cannot be changed. Change UNO_MOTOR_FROM_FEEDER to 1 to drive it from the feeder.
#ifndef UNO_MOTOR_FROM_FEEDER
#define UNO_MOTOR_FROM_FEEDER 0
#endif
#ifndef MOTOR_SCALE
#define MOTOR_SCALE 1.0f   // global ceiling on motor duty while calibrating
#endif

enum UnoPattern : uint8_t {
  U_OFF = 0, U_RED, U_BLUE, U_RED_FLASH, U_BLUE_FLASH, U_RED_CHASE, U_BLUE_CHASE, U_GREEN, U_PURPLE, U_WHITE
};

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
HardwareSerial unoLink(1);

struct Override {
  bool active = false;
  bool hasRollers = false, hasFeeder = false, hasLed = false;
  float rollers = 0, feeder = 0;
  Led led;
};
Override override_;

uint32_t syncOk = 0, syncFail = 0;
unsigned long lastUnoMs = 0;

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
  out.motor.rollers = constrain(out.motor.rollers * MOTOR_SCALE, 0.0f, 1.0f);
  out.motor.feeder = constrain(out.motor.feeder * MOTOR_SCALE, 0.0f, 1.0f);
  return out;
}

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
  unoLink.begin(UNO_COMMAND_BAUD, SERIAL_8N1, -1, UNO_COMMAND_TX_PIN);
  sendUnoFrame(Outputs{});                     // start with everything off
  lastUnoMs = millis();
  xTaskCreatePinnedToCore(sensorTask, "gates", 4096, nullptr, 5, nullptr, 0);
  connectEthernet();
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

  if (millis() - lastUnoMs >= UNO_COMMAND_INTERVAL_MS) {
    lastUnoMs = millis();
    sendUnoFrame(computeOutputs(nowUs));       // one frame per interval; the Uno stops itself after 300 ms of silence
  }
  delay(1);
}
