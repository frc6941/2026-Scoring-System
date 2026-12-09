/*
 * Talos Field Control Protocol v1.7 - Hub logic, with no Arduino or network code in it so that it can be tested on a
 * laptop (see test/host_test.cpp). Everything the protocol decides lives here: which phase the Hub has acknowledged,
 * how a ball is classified from its first-blocked time, what the lights and motors should do in each phase.
 *
 * The one rule behind most of it: the Arena decides the phase, the Hub never moves itself through a normal match, and a
 * ball is classified by the Hub's own estimate of match time at the moment it was first seen, not by whichever phase
 * name happens to have arrived last.
 */
#pragma once

#include <stdint.h>
#include <string.h>

namespace hub {

enum Phase : uint8_t {
  IDLE, PRESTART, AUTO, AUTO_DRAIN, TRANSITION_SHIFT, SHIFT_1, SHIFT_2, SHIFT_3, SHIFT_4, ENDGAME, POST_DRAIN,
  POST_MATCH, STAFF_SAFE, ALL_SAFE, ABORTED, TIMEOUT, PHASE_COUNT
};

inline const char *phaseName(Phase p) {
  static const char *const names[PHASE_COUNT] = {
      "IDLE", "PRESTART", "AUTO", "AUTO_DRAIN", "TRANSITION_SHIFT", "SHIFT_1", "SHIFT_2", "SHIFT_3",
      "SHIFT_4", "ENDGAME", "POST_DRAIN", "POST_MATCH", "STAFF_SAFE", "ALL_SAFE", "ABORTED", "TIMEOUT"};
  return p < PHASE_COUNT ? names[p] : "IDLE";
}

inline bool parsePhase(const char *text, Phase &out) {
  if (text == nullptr) return false;
  for (uint8_t i = 0; i < PHASE_COUNT; ++i) {
    if (strcmp(text, phaseName(static_cast<Phase>(i))) == 0) {
      out = static_cast<Phase>(i);
      return true;
    }
  }
  return false;
}

// A phase in which a match is being played and balls are counted.
inline bool inMatch(Phase p) { return p >= AUTO && p <= POST_DRAIN; }

// ---- timeline (protocol section 3), milliseconds from the start of AUTO -------------------------------------------
constexpr uint32_t AUTO_END_MS = 20000;
constexpr uint32_t AUTO_WINDOW_END_MS = 23000;       // AUTO counting window is [0, 23000) for both Hubs
constexpr uint32_t SHIFT_START_MS = 33000;           // first_inactive must be known by here
constexpr uint32_t MATCH_END_MS = 163000;
constexpr uint32_t POST_DRAIN_END_MS = 166000;       // the last counting window closes here
constexpr uint32_t SHIFT_END_MS[4] = {58000, 83000, 108000, 133000};
constexpr uint32_t PULSE_LEAD_MS = 3000;             // protocol section 3: the 3 s before going inactive or the end

constexpr uint32_t SYNC_TIMEOUT_MS = 500;            // protocol 3.2 item 6
constexpr uint32_t CONFIRM_MS = 15;                  // a beam must stay blocked this long to be a ball (a finite wait)
constexpr uint32_t DEBOUNCE_MS = 50;                 // minimum gap between two balls on one gate, as the old firmware
constexpr uint32_t SETTLE_MARGIN_MS = 5;

enum Alliance : int8_t { NOBODY = -1, RED = 0, BLUE = 1 };

enum class Bucket : uint8_t { None, Auto, Teleop, Unknown };

// Which counter a ball first blocked at tMs belongs to. `firstInactive` is NOBODY until the Arena has decided.
// Table in protocol 3.1: both AUTO windows [0,23000); then, for the Hub that goes inactive FIRST,
// [23000,36000) [58000,86000) [108000,166000), and for the other Hub [23000,61000) [83000,111000) [133000,166000).
inline Bucket classify(uint32_t tMs, int me, int firstInactive) {
  if (tMs < AUTO_WINDOW_END_MS) return Bucket::Auto;
  if (tMs >= POST_DRAIN_END_MS) return Bucket::None;
  if (tMs < SHIFT_START_MS) return Bucket::Teleop;   // 23-33 s: both Hubs count whichever way the decision goes
  if (firstInactive == NOBODY) return Bucket::Unknown;
  if (me == firstInactive) {
    return (tMs < 36000 || (tMs >= 58000 && tMs < 86000) || tMs >= 108000) ? Bucket::Teleop : Bucket::None;
  }
  return (tMs < 61000 || (tMs >= 83000 && tMs < 111000) || tMs >= 133000) ? Bucket::Teleop : Bucket::None;
}

// ---- lights -------------------------------------------------------------------------------------------------------
enum class LedMode : uint8_t { Off, Solid, Pulse, Chase };

struct Led {
  LedMode mode = LedMode::Off;
  uint32_t rgb = 0;
  float brightness = 1.0f;
};

constexpr uint32_t COLOR_RED = 0xFF0000, COLOR_BLUE = 0x0000FF, COLOR_WHITE = 0xFFFFFF, COLOR_PURPLE = 0x800080,
                   COLOR_GREEN = 0x00FF00;

inline uint32_t ownColor(int me) { return me == RED ? COLOR_RED : COLOR_BLUE; }

// Is this Hub's own light on in shift k (1..4)? The Hub that goes inactive first is active in the even shifts.
inline bool activeInShift(int k, int me, int firstInactive) {
  const bool first = (me == firstInactive);
  return first ? (k % 2 == 0) : (k % 2 == 1);
}

// The default light for a phase (protocol section 3 table). `elapsedMs` is the Hub's own estimate.
inline Led phaseLed(Phase p, uint32_t elapsedMs, int me, int firstInactive) {
  const uint32_t own = ownColor(me);
  switch (p) {
    case AUTO:
    case AUTO_DRAIN:
      return {LedMode::Solid, own, 1.0f};
    case TRANSITION_SHIFT:
      // The Hub that is about to go inactive chases own colour with white; the other stays solid.
      return (firstInactive != NOBODY && me == firstInactive) ? Led{LedMode::Chase, own, 1.0f}
                                                              : Led{LedMode::Solid, own, 1.0f};
    case SHIFT_1:
    case SHIFT_2:
    case SHIFT_3:
    case SHIFT_4: {
      const int k = p - SHIFT_1 + 1;
      if (firstInactive == NOBODY) return {LedMode::Solid, own, 1.0f};  // undecided: the Arena aborts, do not go dark
      if (!activeInShift(k, me, firstInactive)) return {};              // inactive: off
      // Pulse for the last 3 s of an active period that ends in inactivity. SHIFT_4 of the first-inactive Hub runs
      // straight on into ENDGAME, so it does not pulse until the end of the match.
      if (k < 4 && elapsedMs + PULSE_LEAD_MS >= SHIFT_END_MS[k - 1]) return {LedMode::Pulse, own, 1.0f};
      return {LedMode::Solid, own, 1.0f};
    }
    case ENDGAME:
      return elapsedMs + PULSE_LEAD_MS >= MATCH_END_MS ? Led{LedMode::Pulse, own, 1.0f} : Led{LedMode::Solid, own, 1.0f};
    case POST_DRAIN:
      return {LedMode::Solid, COLOR_WHITE, 1.0f};
    case STAFF_SAFE:
      return {LedMode::Solid, COLOR_PURPLE, 1.0f};
    case ALL_SAFE:
      return {LedMode::Solid, COLOR_GREEN, 1.0f};
    default:  // IDLE PRESTART POST_MATCH ABORTED TIMEOUT
      return {};
  }
}

// ---- motors -------------------------------------------------------------------------------------------------------
struct Motor {
  float rollers = 0.0f;
  float feeder = 0.0f;
};

// CALIBRATE: the protocol leaves these numbers to the engineering team ("固件中的阶段配置表"). They are 0..1, 0 = stop,
// and they are the only thing to edit. The default while a match is running is full speed (1.0), as the old
// firmware did. Lower it per phase here, or for everything at once with -D MOTOR_SCALE. A Hub being inactive does not by itself stop the motors (protocol section 3).
inline Motor motorPreset(Phase p) {
  switch (p) {
    case AUTO:             return {1.00f, 1.00f};
    case AUTO_DRAIN:       return {1.00f, 1.00f};
    case TRANSITION_SHIFT: return {1.00f, 1.00f};
    case SHIFT_1:          return {1.00f, 1.00f};
    case SHIFT_2:          return {1.00f, 1.00f};
    case SHIFT_3:          return {1.00f, 1.00f};
    case SHIFT_4:          return {1.00f, 1.00f};
    case ENDGAME:          return {1.00f, 1.00f};
    case POST_DRAIN:       return {1.00f, 1.00f};
    default:               return {0.0f, 0.0f};  // IDLE PRESTART POST_MATCH STAFF_SAFE ALL_SAFE ABORTED TIMEOUT
  }
}

// ---- match state --------------------------------------------------------------------------------------------------
// One instance, used from a single thread. The sensor task hands finished balls over as first-blocked timestamps
// (microseconds on the same clock as `nowUs`), and tells us the oldest ball that is still being confirmed.
class MatchState {
 public:
  explicit MatchState(int myAlliance) : me_(myAlliance) {}

  Phase ack() const { return ack_; }                      // the phase this Hub has received and finished handling
  int firstInactive() const { return firstInactive_; }
  uint32_t autoFuel() const { return autoFuel_; }
  uint32_t teleopFuel() const { return teleopFuel_; }
  uint32_t syncAgeMs(uint64_t nowUs) const { return lastSyncUs_ == 0 ? 0xFFFFFFFFu : (uint32_t)((nowUs - lastSyncUs_) / 1000); }
  int me() const { return me_; }

  // True once, after something that clears engineering overrides (match end, abort, timeout, restart of a match).
  bool takeClearOverrides() { bool v = clearOverrides_; clearOverrides_ = false; return v; }

  uint32_t elapsedMs(uint64_t nowUs) const {
    if (!anchored_) return 0;
    const int64_t us = anchorElapsedUs_ + (int64_t)(nowUs - anchorUs_);
    return us < 0 ? 0 : (uint32_t)(us / 1000);
  }

  // A valid response from the Arena. `rttUs` lets us assume the Arena's clock reading was taken half a round trip ago.
  void onResponse(Phase target, uint32_t elapsedMs, int firstInactive, uint64_t nowUs, uint32_t rttUs) {
    target_ = target;
    haveTarget_ = true;
    lastSyncUs_ = nowUs;
    if (inMatch(target)) {
      const int64_t estimate = (int64_t)elapsedMs * 1000 + rttUs / 2;
      // Time only ever moves forward: a correction must not take us back into a window that has already closed.
      if (!anchored_ || estimate > anchorElapsedUs_ + (int64_t)(nowUs - anchorUs_)) {
        anchored_ = true;
        anchorElapsedUs_ = estimate;
        anchorUs_ = nowUs;
      }
    }
    if (firstInactive != NOBODY && firstInactive_ == NOBODY && (inMatch(ack_) || inMatch(target))) {
      firstInactive_ = firstInactive;        // decided once per match, never changed afterwards
      reclassifyUnknown();
    }
  }

  // A ball that stayed blocked long enough to count, first blocked at t0Us.
  void onBall(uint64_t t0Us) {
    if (!anchored_ || !inMatch(ack_) || finalized_) return;
    const int64_t us = anchorElapsedUs_ + ((int64_t)t0Us - (int64_t)anchorUs_);
    if (us < 0) return;                       // first blocked before AUTO started
    place((uint32_t)(us / 1000));
  }

  // Call often. `pendingOldestUs` is the first-blocked time of the oldest ball still being confirmed, or 0 for none.
  void tick(uint64_t nowUs, uint64_t pendingOldestUs) {
    if (inMatch(ack_) && lastSyncUs_ != 0 && nowUs - lastSyncUs_ > (uint64_t)SYNC_TIMEOUT_MS * 1000) {
      enter(TIMEOUT);   // no valid sync for 500 ms: stop, lights off, no more official scoring, and no automatic resume
      return;
    }
    if (!haveTarget_) return;
    advance(nowUs, pendingOldestUs);
  }

 private:
  int me_;
  Phase ack_ = IDLE;
  Phase target_ = IDLE;
  bool haveTarget_ = false;
  int firstInactive_ = NOBODY;
  uint32_t autoFuel_ = 0, teleopFuel_ = 0;
  bool autoFrozen_ = false, finalized_ = false, clearOverrides_ = false;
  bool anchored_ = false;
  int64_t anchorElapsedUs_ = 0;
  uint64_t anchorUs_ = 0;
  uint64_t lastSyncUs_ = 0;
  uint32_t unknown_[64] = {};
  uint8_t unknownCount_ = 0;

  void place(uint32_t tMs) {
    switch (classify(tMs, me_, firstInactive_)) {
      case Bucket::Auto:   if (!autoFrozen_) ++autoFuel_; break;
      case Bucket::Teleop: ++teleopFuel_; break;
      case Bucket::Unknown: if (unknownCount_ < 64) unknown_[unknownCount_++] = tMs; break;
      case Bucket::None:   break;
    }
  }

  void reclassifyUnknown() {
    const uint8_t n = unknownCount_;
    unknownCount_ = 0;
    for (uint8_t i = 0; i < n; ++i) place(unknown_[i]);
  }

  void enter(Phase p) {
    ack_ = p;
    if (p == ABORTED || p == TIMEOUT || p == IDLE || p == POST_MATCH) clearOverrides_ = true;
    if (p == IDLE || p == ABORTED || p == TIMEOUT) anchored_ = false;   // no clock outside a match
  }

  void startPrestart() {
    // First entry only: zero everything, and only after that report PRESTART with zero. Repeats do nothing.
    autoFuel_ = teleopFuel_ = 0;
    autoFrozen_ = finalized_ = false;
    firstInactive_ = NOBODY;
    unknownCount_ = 0;
    anchored_ = false;
    ack_ = PRESTART;
  }

  // The AUTO window closed at 23000 ms. Done when the clock has passed it by the confirmation time and no ball that
  // was first blocked before it is still waiting to be confirmed.
  bool settled(uint32_t boundaryMs, uint64_t nowUs, uint64_t pendingOldestUs) const {
    if (!anchored_) return false;
    if (elapsedMs(nowUs) < boundaryMs + CONFIRM_MS + SETTLE_MARGIN_MS) return false;
    if (pendingOldestUs == 0) return true;
    const int64_t us = anchorElapsedUs_ + ((int64_t)pendingOldestUs - (int64_t)anchorUs_);
    return us >= (int64_t)boundaryMs * 1000;
  }

  void advance(uint64_t nowUs, uint64_t pendingOldestUs) {
    const Phase t = target_;
    if (ack_ == TIMEOUT) {                    // only the Arena's abort or idle gets us out; the match is never resumed
      if (t == ABORTED) enter(ABORTED);
      else if (t == IDLE) enter(IDLE);
      return;
    }
    if (t == ack_ && !(inMatch(t))) return;
    switch (t) {
      case IDLE:
        enter(IDLE);
        break;
      case ABORTED:
        enter(ABORTED);
        break;
      case PRESTART:
        if (ack_ == IDLE || ack_ == ABORTED || ack_ == POST_MATCH || ack_ == STAFF_SAFE || ack_ == ALL_SAFE)
          startPrestart();
        break;
      case AUTO:
        if (ack_ == PRESTART && anchored_) ack_ = AUTO;   // a Hub that was not in PRESTART must not join a running match
        break;
      case STAFF_SAFE:
      case ALL_SAFE:
        if (ack_ == POST_MATCH || ack_ == STAFF_SAFE || ack_ == ALL_SAFE) ack_ = t;
        break;
      case POST_MATCH:
        if (!inMatch(ack_)) break;
        if (!autoFrozen_) {
          if (!settled(AUTO_WINDOW_END_MS, nowUs, pendingOldestUs)) break;
          autoFrozen_ = true;
        }
        if (!settled(POST_DRAIN_END_MS, nowUs, pendingOldestUs)) {
          if (ack_ < POST_DRAIN) ack_ = POST_DRAIN;
          break;
        }
        finalized_ = true;                    // both totals are frozen from here until the next PRESTART
        enter(POST_MATCH);
        break;
      default:  // AUTO_DRAIN .. POST_DRAIN
        if (!inMatch(ack_) || t < ack_) break;
        if (t >= TRANSITION_SHIFT && !autoFrozen_) {
          // Finish the AUTO window and freeze auto_fuel BEFORE reporting TRANSITION_SHIFT: the Arena decides
          // first_inactive from it the moment it hears us say so.
          if (!settled(AUTO_WINDOW_END_MS, nowUs, pendingOldestUs)) {
            if (ack_ < AUTO_DRAIN) ack_ = AUTO_DRAIN;
            break;
          }
          autoFrozen_ = true;
        }
        ack_ = t;
        break;
    }
  }
};

}  // namespace hub
