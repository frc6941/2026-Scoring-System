// Host test for hub_logic.h:  g++ -std=c++17 -I src test/host_test.cpp -o host_test && ./host_test
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

#include "hub_logic.h"

using namespace hub;

static int failures = 0;
#define CHECK(cond)                                                                    \
  do {                                                                                 \
    if (!(cond)) {                                                                     \
      std::printf("FAIL line %d: %s\n", __LINE__, #cond);                              \
      ++failures;                                                                      \
    }                                                                                  \
  } while (0)

static uint64_t us(uint32_t ms) { return (uint64_t)ms * 1000; }

// Plays the Arena for one Hub: a clock, and the phase the Arena would be sending at each match time.
struct Rig {
  MatchState s;
  uint64_t base = 5000000;           // the Hub's own clock is not at zero when the match starts
  explicit Rig(int me) : s(me) {}
  uint64_t at(uint32_t matchMs) const { return base + us(matchMs); }
  void arena(Phase p, uint32_t matchMs, int fi = NOBODY) {
    s.onResponse(p, matchMs, fi, at(matchMs), 2000);
    s.tick(at(matchMs), 0);
  }
  void prestart() { arena(PRESTART, 0); }
  void start() { prestart(); arena(AUTO, 0); }
};

static void test_windows() {
  CHECK(classify(0, RED, NOBODY) == Bucket::Auto);
  CHECK(classify(22999, BLUE, NOBODY) == Bucket::Auto);
  CHECK(classify(23000, RED, NOBODY) == Bucket::Teleop);
  CHECK(classify(32999, BLUE, NOBODY) == Bucket::Teleop);
  CHECK(classify(33000, RED, NOBODY) == Bucket::Unknown);     // cannot decide without first_inactive
  // red goes inactive first
  CHECK(classify(35999, RED, RED) == Bucket::Teleop);
  CHECK(classify(36000, RED, RED) == Bucket::None);
  CHECK(classify(57999, RED, RED) == Bucket::None);
  CHECK(classify(58000, RED, RED) == Bucket::Teleop);
  CHECK(classify(85999, RED, RED) == Bucket::Teleop);
  CHECK(classify(86000, RED, RED) == Bucket::None);
  CHECK(classify(107999, RED, RED) == Bucket::None);
  CHECK(classify(108000, RED, RED) == Bucket::Teleop);
  CHECK(classify(165999, RED, RED) == Bucket::Teleop);
  CHECK(classify(166000, RED, RED) == Bucket::None);
  CHECK(classify(60999, BLUE, RED) == Bucket::Teleop);
  CHECK(classify(61000, BLUE, RED) == Bucket::None);
  CHECK(classify(82999, BLUE, RED) == Bucket::None);
  CHECK(classify(83000, BLUE, RED) == Bucket::Teleop);
  CHECK(classify(110999, BLUE, RED) == Bucket::Teleop);
  CHECK(classify(111000, BLUE, RED) == Bucket::None);
  CHECK(classify(133000, BLUE, RED) == Bucket::Teleop);
  // blue first: the two rows swap
  CHECK(classify(36000, BLUE, BLUE) == Bucket::None);
  CHECK(classify(36000, RED, BLUE) == Bucket::Teleop);
}

static void test_a_whole_match() {
  Rig r(RED);
  r.s.tick(r.at(0), 0);
  CHECK(r.s.ack() == IDLE);
  r.prestart();
  CHECK(r.s.ack() == PRESTART);
  r.arena(AUTO, 0);
  CHECK(r.s.ack() == AUTO);
  for (uint32_t t : {1000u, 5000u, 22990u}) r.s.onBall(r.at(t));
  r.arena(AUTO, 21000);
  r.arena(AUTO_DRAIN, 20000);                    // (backwards time from the Arena is ignored for the clock)
  CHECK(r.s.autoFuel() == 3);
  // The Arena says TRANSITION at 23000, but the AUTO window is not closed yet at the Hub: 23000 + 15 + 5 ms.
  r.s.onResponse(TRANSITION_SHIFT, 23000, NOBODY, r.at(23000), 2000);
  r.s.tick(r.at(23001), 0);
  CHECK(r.s.ack() == AUTO_DRAIN);
  r.s.tick(r.at(23030), 0);
  CHECK(r.s.ack() == TRANSITION_SHIFT);
  CHECK(r.s.autoFuel() == 3);
  r.s.onBall(r.at(24000));                       // 23-33 s: counts either way
  CHECK(r.s.teleopFuel() == 1);
  r.s.onResponse(TRANSITION_SHIFT, 25000, RED, r.at(25000), 2000);
  CHECK(r.s.firstInactive() == RED);
  r.s.onResponse(SHIFT_1, 33000, RED, r.at(33000), 2000);
  r.s.tick(r.at(33000), 0);
  CHECK(r.s.ack() == SHIFT_1);
  r.s.onBall(r.at(40000));                       // red is inactive: not counted
  CHECK(r.s.teleopFuel() == 1);
  r.s.onResponse(SHIFT_2, 58000, RED, r.at(58000), 2000);
  r.s.tick(r.at(58000), 0);
  r.s.onBall(r.at(60000));
  CHECK(r.s.teleopFuel() == 2);
  r.s.onResponse(ENDGAME, 133000, RED, r.at(133000), 2000);
  r.s.tick(r.at(133000), 0);
  CHECK(r.s.ack() == ENDGAME);
  r.s.onResponse(POST_DRAIN, 163000, RED, r.at(163000), 2000);
  r.s.tick(r.at(163000), 0);
  r.s.onBall(r.at(165900));                      // the last window closes at 166000
  CHECK(r.s.teleopFuel() == 3);
  // POST_MATCH arrives at 166000 but cannot be acknowledged until a ball still being confirmed is in.
  r.s.onResponse(POST_MATCH, 166000, RED, r.at(166000), 2000);
  r.s.tick(r.at(166010), r.at(165995));          // first blocked at 165995, still confirming
  CHECK(r.s.ack() == POST_DRAIN);
  r.s.onBall(r.at(165995));
  r.s.tick(r.at(166030), 0);
  CHECK(r.s.ack() == POST_MATCH);
  CHECK(r.s.teleopFuel() == 4 && r.s.autoFuel() == 3);
  CHECK(r.s.takeClearOverrides());
  // Frozen: later balls and repeated syncs change nothing, and the score survives the safe states.
  r.s.onBall(r.at(167000));
  r.s.onResponse(POST_MATCH, 166000, RED, r.at(167000), 2000);
  r.s.tick(r.at(167000), 0);
  CHECK(r.s.teleopFuel() == 4);
  r.s.onResponse(STAFF_SAFE, 166000, RED, r.at(168000), 2000);
  r.s.tick(r.at(168000), 0);
  CHECK(r.s.ack() == STAFF_SAFE && r.s.teleopFuel() == 4);
  r.s.onResponse(ALL_SAFE, 166000, RED, r.at(169000), 2000);
  r.s.tick(r.at(169000), 0);
  CHECK(r.s.ack() == ALL_SAFE);
  // The next PRESTART is the only thing that zeroes it, and a repeat of it does not zero again.
  r.s.onResponse(PRESTART, 0, NOBODY, r.at(170000), 2000);
  r.s.tick(r.at(170000), 0);
  CHECK(r.s.ack() == PRESTART && r.s.teleopFuel() == 0 && r.s.autoFuel() == 0 && r.s.firstInactive() == NOBODY);
}

static void test_a_hub_that_was_not_ready_does_not_join() {
  Rig r(BLUE);
  r.arena(AUTO, 5000);            // booted into a match that is already running
  CHECK(r.s.ack() == IDLE);
  r.arena(SHIFT_2, 60000);
  CHECK(r.s.ack() == IDLE);
  r.s.onBall(r.at(60000));
  CHECK(r.s.teleopFuel() == 0 && r.s.autoFuel() == 0);
}

static void test_prestart_is_required_before_auto() {
  Rig r(RED);
  r.arena(IDLE, 0);
  r.arena(AUTO, 0);
  CHECK(r.s.ack() == IDLE);
}

static void test_timeout_and_recovery() {
  Rig r(RED);
  r.start();
  r.arena(AUTO, 1000);
  r.s.tick(r.at(1499), 0);
  CHECK(r.s.ack() == AUTO);
  r.s.tick(r.at(1501), 0);                       // 500 ms without a valid sync
  CHECK(r.s.ack() == TIMEOUT);
  CHECK(r.s.takeClearOverrides());
  r.arena(AUTO, 2000);                            // coming back does not resume the match
  CHECK(r.s.ack() == TIMEOUT);
  r.arena(PRESTART, 0);                           // and does not go straight to a rematch either
  CHECK(r.s.ack() == TIMEOUT);
  r.arena(ABORTED, 0);
  CHECK(r.s.ack() == ABORTED);
  r.arena(PRESTART, 0);
  CHECK(r.s.ack() == PRESTART);
}

static void test_abort_mid_match() {
  Rig r(RED);
  r.start();
  r.s.onBall(r.at(1000));
  r.arena(ABORTED, 2000);
  CHECK(r.s.ack() == ABORTED);
  CHECK(r.s.takeClearOverrides());
  r.s.onBall(r.at(3000));
  CHECK(r.s.autoFuel() == 1);                     // no scoring after an abort
}

static void test_first_inactive_is_decided_once() {
  Rig r(BLUE);
  r.start();
  r.arena(AUTO_DRAIN, 21000);
  r.s.onResponse(TRANSITION_SHIFT, 24000, RED, r.at(24000), 2000);
  r.s.tick(r.at(24000), 0);
  r.s.onResponse(SHIFT_1, 34000, BLUE, r.at(34000), 2000);   // a different answer later is ignored
  CHECK(r.s.firstInactive() == RED);
}

static void test_a_ball_seen_before_the_decision_is_classified_after_it() {
  Rig r(RED);
  r.start();
  r.s.onResponse(TRANSITION_SHIFT, 23500, NOBODY, r.at(23500), 2000);
  r.s.tick(r.at(23600), 0);
  r.s.onBall(r.at(40000));                        // red may or may not be inactive yet; it is not known
  CHECK(r.s.teleopFuel() == 0);
  r.s.onResponse(SHIFT_1, 41000, RED, r.at(41000), 2000);   // red first: 40 s is inside red's inactive span
  CHECK(r.s.teleopFuel() == 0);

  Rig b(RED);
  b.start();
  b.s.onResponse(TRANSITION_SHIFT, 23500, NOBODY, b.at(23500), 2000);
  b.s.tick(b.at(23600), 0);
  b.s.onBall(b.at(40000));
  b.s.onResponse(SHIFT_1, 41000, BLUE, b.at(41000), 2000);  // blue first: red is active at 40 s
  CHECK(b.s.teleopFuel() == 1);
}

static void test_time_never_goes_backwards() {
  Rig r(RED);
  r.start();
  r.s.onResponse(AUTO, 10000, NOBODY, r.at(10000), 0);
  const uint32_t before = r.s.elapsedMs(r.at(10500));
  r.s.onResponse(AUTO, 9000, NOBODY, r.at(10500), 0);      // a late or stale reading
  CHECK(r.s.elapsedMs(r.at(10500)) >= before);
}

static void test_lights() {
  // AUTO solid own colour, TRANSITION chase for the first-inactive Hub only.
  CHECK(phaseLed(AUTO, 100, RED, NOBODY).mode == LedMode::Solid && phaseLed(AUTO, 100, RED, NOBODY).rgb == COLOR_RED);
  CHECK(phaseLed(AUTO, 100, BLUE, NOBODY).rgb == COLOR_BLUE);
  CHECK(phaseLed(TRANSITION_SHIFT, 25000, RED, RED).mode == LedMode::Chase);
  CHECK(phaseLed(TRANSITION_SHIFT, 25000, BLUE, RED).mode == LedMode::Solid);
  // SHIFT_1: the non-first Hub is active, the first-inactive Hub is off.
  CHECK(phaseLed(SHIFT_1, 40000, BLUE, RED).mode == LedMode::Solid);
  CHECK(phaseLed(SHIFT_1, 40000, RED, RED).mode == LedMode::Off);
  // pulse for the last 3 s before going inactive
  CHECK(phaseLed(SHIFT_1, 54999, BLUE, RED).mode == LedMode::Solid);
  CHECK(phaseLed(SHIFT_1, 55000, BLUE, RED).mode == LedMode::Pulse);
  CHECK(phaseLed(SHIFT_2, 80000, RED, RED).mode == LedMode::Pulse);
  CHECK(phaseLed(SHIFT_3, 105000, BLUE, RED).mode == LedMode::Pulse);
  // the first-inactive Hub's SHIFT_4 runs on into ENDGAME: no pulse at 130 s, pulse for the last 3 s of the match
  CHECK(phaseLed(SHIFT_4, 131000, RED, RED).mode == LedMode::Solid);
  CHECK(phaseLed(ENDGAME, 150000, RED, RED).mode == LedMode::Solid);
  CHECK(phaseLed(ENDGAME, 160000, RED, RED).mode == LedMode::Pulse);
  CHECK(phaseLed(ENDGAME, 160000, BLUE, RED).mode == LedMode::Pulse);
  CHECK(phaseLed(SHIFT_4, 131000, BLUE, RED).mode == LedMode::Off);
  CHECK(phaseLed(POST_DRAIN, 164000, RED, RED).rgb == COLOR_WHITE);
  CHECK(phaseLed(POST_MATCH, 170000, RED, RED).mode == LedMode::Off);
  CHECK(phaseLed(STAFF_SAFE, 0, RED, RED).rgb == COLOR_PURPLE);
  CHECK(phaseLed(ALL_SAFE, 0, RED, RED).rgb == COLOR_GREEN);
  CHECK(phaseLed(ABORTED, 0, RED, RED).mode == LedMode::Off);
  CHECK(phaseLed(TIMEOUT, 0, RED, RED).mode == LedMode::Off);
  // no motor outside a match, and none in a safe state
  for (Phase p : {IDLE, PRESTART, POST_MATCH, STAFF_SAFE, ALL_SAFE, ABORTED, TIMEOUT}) {
    CHECK(motorPreset(p).rollers == 0.0f && motorPreset(p).feeder == 0.0f);
  }
}

static void test_phase_names() {
  Phase p;
  CHECK(parsePhase("SHIFT_3", p) && p == SHIFT_3);
  CHECK(!parsePhase("shift_3", p));
  CHECK(!parsePhase(nullptr, p));
  for (uint8_t i = 0; i < PHASE_COUNT; ++i) {
    Phase q;
    CHECK(parsePhase(phaseName(static_cast<Phase>(i)), q) && q == i);
  }
}

int main() {
  test_windows();
  test_a_whole_match();
  test_a_hub_that_was_not_ready_does_not_join();
  test_prestart_is_required_before_auto();
  test_timeout_and_recovery();
  test_abort_mid_match();
  test_first_inactive_is_decided_once();
  test_a_ball_seen_before_the_decision_is_classified_after_it();
  test_time_never_goes_backwards();
  test_lights();
  test_phase_names();
  if (failures == 0) std::puts("all host tests passed");
  return failures == 0 ? 0 : 1;
}
