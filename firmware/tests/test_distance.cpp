#include "distance_logic.h"
#include "test_runner.h"

using namespace logic;

TEST(echo_timeout_is_invalid) {
  CHECK_EQ(echoMicrosToCm(0), DISTANCE_INVALID);
  CHECK(!isDistanceValid(echoMicrosToCm(0)));
}

TEST(echo_width_converts_to_cm) {
  CHECK_EQ(echoMicrosToCm(58), 1);
  CHECK_EQ(echoMicrosToCm(580), 10);
  CHECK_EQ(echoMicrosToCm(5800), 100);
  CHECK_EQ(echoMicrosToCm(57), 0);  // closer than 1 cm is still a reading
  CHECK(isDistanceValid(echoMicrosToCm(57)));
}

TEST(echo_huge_width_never_aliases_invalid) {
  CHECK(isDistanceValid(echoMicrosToCm(0xFFFFFFFFul)));
}

TEST(median_starts_invalid_until_two_samples) {
  Median3 m;
  CHECK_EQ(m.median(), DISTANCE_INVALID);
  CHECK_EQ(m.update(40), DISTANCE_INVALID);
  CHECK_EQ(m.update(42), 42);
}

TEST(median_rejects_single_spike_and_single_dropout) {
  Median3 m;
  m.update(50);
  m.update(50);
  CHECK_EQ(m.update(3), 50);                 // spurious short echo
  CHECK_EQ(m.update(50), 50);
  CHECK_EQ(m.update(DISTANCE_INVALID), 50);  // one missed echo
  CHECK_EQ(m.update(DISTANCE_INVALID), DISTANCE_INVALID);  // really gone
}

TEST(median_all_orderings) {
  const uint16_t perms[6][3] = {{1, 2, 3}, {1, 3, 2}, {2, 1, 3},
                                {2, 3, 1}, {3, 1, 2}, {3, 2, 1}};
  for (const auto& p : perms) {
    Median3 m;
    m.update(p[0]);
    m.update(p[1]);
    CHECK_EQ(m.update(p[2]), 2);
  }
}

TEST(echo_longer_than_limit_is_invalid) {
  CHECK_EQ(echoMicrosToCm(5800, 12000), 100);
  CHECK_EQ(echoMicrosToCm(12000, 12000), 206);
  CHECK(!isDistanceValid(echoMicrosToCm(12001, 12000)));
  CHECK(!isDistanceValid(echoMicrosToCm(38000, 12000)));  // HC-SR04 "no object"
  CHECK(!isDistanceValid(echoMicrosToCm(0, 12000)));
}

TEST(echo_capture_measures_rise_to_fall) {
  EchoCapture c;
  c.arm();
  CHECK_EQ(c.widthMicros(), 0);  // nothing yet
  c.onEdge(true, 1000);
  CHECK_EQ(c.widthMicros(), 0);  // still high
  c.onEdge(false, 3320);
  CHECK_EQ(c.widthMicros(), 2320);
  CHECK_EQ(echoMicrosToCm(c.widthMicros()), 40);
}

TEST(echo_capture_ignores_edges_when_not_armed) {
  EchoCapture c;
  c.onEdge(true, 100);
  c.onEdge(false, 900);
  CHECK_EQ(c.widthMicros(), 0);
}

TEST(echo_capture_ignores_stale_falling_edge_of_previous_ping) {
  EchoCapture c;
  c.arm();
  c.onEdge(true, 1000);   // echo of ping 1 goes high and stays high
  c.arm();                // ping 2 is armed while the line is still high
  c.onEdge(false, 39000); // late fall of ping 1
  CHECK_EQ(c.widthMicros(), 0);
  c.onEdge(true, 40000);
  c.onEdge(false, 40580);
  CHECK_EQ(c.widthMicros(), 580);
}

TEST(echo_capture_keeps_first_pulse_only) {
  EchoCapture c;
  c.arm();
  c.onEdge(true, 0);
  c.onEdge(false, 580);
  c.onEdge(true, 5000);  // second reflection / noise
  c.onEdge(false, 9000);
  CHECK_EQ(c.widthMicros(), 580);
}

TEST(echo_capture_survives_micros_wraparound) {
  EchoCapture c;
  c.arm();
  c.onEdge(true, 0xFFFFFF00u);
  c.onEdge(false, 0x00000100u);
  CHECK_EQ(c.widthMicros(), 0x200);
}

TEST(echo_capture_rearm_clears_previous_result) {
  EchoCapture c;
  c.arm();
  c.onEdge(true, 0);
  c.onEdge(false, 580);
  c.arm();
  CHECK_EQ(c.widthMicros(), 0);
}

TEST(scan_without_focus_is_plain_rotation) {
  SensorScan scan;
  const Sensor expected[8] = {Sensor::Front, Sensor::Rear, Sensor::Left,
                              Sensor::Right, Sensor::Front, Sensor::Rear,
                              Sensor::Left, Sensor::Right};
  for (Sensor e : expected) {
    CHECK(scan.next(false, Sensor::Front) == e);
  }
}

TEST(scan_with_focus_takes_every_second_slot) {
  SensorScan scan;
  const Sensor expected[12] = {
      Sensor::Rear, Sensor::Front, Sensor::Rear, Sensor::Left,
      Sensor::Rear, Sensor::Right, Sensor::Rear, Sensor::Front,
      Sensor::Rear, Sensor::Left,  Sensor::Rear, Sensor::Right};
  for (Sensor e : expected) {
    CHECK(scan.next(true, Sensor::Rear) == e);
  }
}

TEST(scan_never_fires_the_same_sensor_twice_in_a_row) {
  // Whatever the focus does, two consecutive slots use different sensors,
  // so a sensor always has at least one slot to go quiet.
  SensorScan scan;
  const Sensor foci[4] = {Sensor::Front, Sensor::Rear, Sensor::Left,
                          Sensor::Right};
  Sensor previous = scan.next(false, Sensor::Front);
  for (int i = 0; i < 400; ++i) {
    const bool hasFocus = (i / 7) % 3 != 0;
    const Sensor s = scan.next(hasFocus, foci[(i / 11) % 4]);
    CHECK(s != previous);
    previous = s;
  }
}

TEST(scan_visits_every_sensor_within_six_slots) {
  for (uint8_t f = 0; f < SENSOR_COUNT; ++f) {
    for (int withFocus = 0; withFocus < 2; ++withFocus) {
      SensorScan scan;
      int lastSeen[4] = {0, 0, 0, 0};
      for (int slot = 1; slot <= 60; ++slot) {
        const Sensor s = scan.next(withFocus != 0, static_cast<Sensor>(f));
        lastSeen[static_cast<int>(s)] = slot;
        for (int k = 0; k < 4; ++k) {
          CHECK(slot - lastSeen[k] <= 6);
        }
      }
    }
  }
}
