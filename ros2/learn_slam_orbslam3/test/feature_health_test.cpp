// feature_health_test.cpp — checks learn_slam::FeatureHealth
// (feature_health.hpp, ROADMAP step-21). Prints one line per failed check
// and exits 1 if any failed; tests/test_feature_health.py runs it.
// Copyright: MIT (learn-slam).
#include <cstdio>

#include "learn_slam_orbslam3/feature_health.hpp"

static int failed = 0;
#define CHECK(c)                                                   \
  do {                                                             \
    if (!(c)) {                                                    \
      std::printf("FAIL line %d: %s\n", __LINE__, #c);             \
      ++failed;                                                    \
    }                                                              \
  } while (0)

int main() {
  using learn_slam::AccelWindow;
  using learn_slam::FeatureHealth;
  {  // enough features: healthy
    FeatureHealth h(10, 1.0);
    for (int k = 0; k < 100; ++k) CHECK(h.update(k * 0.05, 36, true));
  }
  {  // a short dip (the take-off, 0.65 s at 5-11) stays healthy
    FeatureHealth h(10, 1.0);
    for (int k = 0; k < 13; ++k) CHECK(h.update(k * 0.05, 6, true));
    for (int k = 13; k < 60; ++k) CHECK(h.update(k * 0.05, 30, true));
  }
  {  // too few for 1 s: unhealthy from then on, until 1 s with enough again
    FeatureHealth h(10, 1.0);
    for (int k = 0; k < 20; ++k) CHECK(h.update(k * 0.05, 36, true));       // 0 .. 0.95
    for (int k = 20; k < 40; ++k) CHECK(h.update(k * 0.05, 6, true));       // 1.00 .. 1.95: < 1 s low
    CHECK(!h.update(2.00, 6, true));                                         // 1 s low
    CHECK(!h.update(2.50, 6, true));
    for (int k = 0; k < 20; ++k) CHECK(!h.update(2.55 + k * 0.05, 36, true));   // 2.55 .. 3.50: < 1 s good
    CHECK(h.update(3.55, 36, true));                                          // 1 s good again
    CHECK(h.unhealthy_spans() == 1);
  }
  {  // a gap in the frames counts as time
    FeatureHealth h(10, 1.0);
    CHECK(h.update(0.0, 6, true));
    CHECK(!h.update(1.0, 6, true));
  }
  {  // few features while the IMU says the vehicle accelerates (step-16's 10 m/s
     // corner: 3-8 features for 1.2 s, error 0.08-0.15 m) is no divergence
    FeatureHealth h(10, 1.0);
    for (int k = 0; k < 40; ++k) CHECK(h.update(k * 0.05, 5, false));
    // the same count at rest is one: 1 s of it
    for (int k = 40; k < 60; ++k) CHECK(h.update(k * 0.05, 5, true));   // 2.00 .. 2.95
    CHECK(!h.update(3.00, 5, true));
  }
  {  // a moving stretch breaks the low-at-rest count
    FeatureHealth h(10, 1.0);
    for (int k = 0; k < 15; ++k) CHECK(h.update(k * 0.05, 5, true));
    CHECK(h.update(0.75, 5, false));
    for (int k = 16; k < 30; ++k) CHECK(h.update(k * 0.05, 5, true));   // 0.80 .. 1.45: < 1 s
  }
  {  // review: the frame that turns healthy again says so once (a new world for EKF2)
    FeatureHealth h(10, 1.0);
    for (int k = 0; k < 21; ++k) h.update(k * 0.05, 5, true);      // unhealthy at 1.00
    CHECK(!h.healthy());
    CHECK(!h.just_recovered());
    for (int k = 21; k < 41; ++k) h.update(k * 0.05, 36, true);    // 1.05 .. 2.00: < 1 s good
    CHECK(!h.just_recovered());
    CHECK(h.update(2.05, 36, true));                                  // 1 s good: healthy again
    CHECK(h.just_recovered());
    CHECK(h.update(2.10, 36, true));
    CHECK(!h.just_recovered());
  }
  {  // exactly the minimum is enough
    FeatureHealth h(10, 1.0);
    for (int k = 0; k < 40; ++k) CHECK(h.update(k * 0.05, 10, true));
  }
  {  // review: the at-rest window is the 1 s up to the frame's IMU time
    AccelWindow w(1.0);
    for (int k = 0; k <= 400; ++k) w.add(k * 0.005, 0.0, 0.0, -9.81);   // standing, 0 .. 2 s
    CHECK(w.at_rest(2.0, 0.3));
    // a jerk after the frame does not count for it
    for (int k = 1; k <= 40; ++k) w.add(2.0 + k * 0.005, (k % 2) ? 2.0 : -2.0, 0.0, -9.81);
    CHECK(w.at_rest(2.0, 0.3));
    CHECK(!w.at_rest(2.2, 0.3));
    // samples older than the window are dropped
    w.trim(2.2);
    CHECK(w.size() <= 202 + 1);
    CHECK(w.size() >= 200);
    // too few samples: not at rest
    AccelWindow e(1.0);
    CHECK(!e.at_rest(1.0, 0.3));
    e.add(0.9, 0.0, 0.0, -9.81);
    CHECK(!e.at_rest(1.0, 0.3));
  }
  if (failed) std::printf("%d check(s) failed\n", failed);
  else std::printf("all checks passed\n");
  return failed ? 1 : 0;
}
