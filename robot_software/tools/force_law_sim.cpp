// Offline check of the drawing force law against a plant shaped like the December 9 slope runs.
//
//   g++ -std=c++17 -O2 -Isrc/pinchy_force_controller/include tools/force_law_sim.cpp -o /tmp/force_law_sim
//   /tmp/force_law_sim
//
// Plant (from ~/.ros/pinchy_force/20261209T055944-db2f5145.jsonl, fixed and pressure runs):
//  - Reading vs spring-block compression c: 3.41 V free; -0.46 V/mm for the first 1.5 mm
//    (2.72 V), then -0.03 V/mm over the ~5 mm spring travel, then steep (bottoming out).
//  - Stiction: the block follows the paper in, but on the way out it stays stuck up to
//    `stuck_mm` compressed (in-air readings of 2.75-2.93 V were recorded between strokes).
//  - False "in air" readings with the pen on paper: 0.1-0.7 s jumps to 3.41 V while dragging
//    (`dropouts` 1), also during the press and hold before the path (2), or one 2.2 s one (3);
//    17 of 19 recorded on December 9 lasted <= 0.7 s, two lasted 2.2 s and 4.5 s.
//  - Servo: first-order lag (80 ms) on the commanded normal offset.
// The stroke's face sits 3 mm below the nominal path (the pen modes' stand-off), plus an
// error that can drift along the stroke (the mouth of the Dec 9 smiley needed ~2 mm more).
#include <cstdio>
#include <random>
#include <string>
#include <vector>
#include "pinchy_force_controller/law.hpp"
using namespace pinchy_force_controller;

struct Scenario {const char *name; double error_mm, drift_mm, stuck_mm; int dropouts;};
struct Tuning {std::string name; double press, speed, accel, seek, gain, window; bool absolute; bool touch_band=false; bool owner_band=false;};

static double reading(double c_mm) {
  if (c_mm <= 0) return 3.41;
  if (c_mm < 1.5) return 3.41 - .46 * c_mm;
  if (c_mm < 5.) return 2.72 - .03 * (c_mm - 1.5);
  return 2.615 - .5 * (c_mm - 5.);
}

struct Result {bool ok; double skip, start_s, mean_c, max_c, min_c; std::string why;};

static Result run(const Scenario &sc, const Tuning &tu, unsigned seed) {
  std::mt19937 rng(seed); std::uniform_real_distribution<double> u(0, 1);
  const double dt = .02, stroke_s = 4., free_v = 3.41;
  double c = sc.stuck_mm, actual = 0.;                  // block compression (mm), real offset (m)
  const double baseline = reading(c);
  Law l; auto &L = l.limits;
  L.contact = baseline - .10; L.overload = (tu.absolute ? free_v : baseline) - 1.0;
  if (tu.absolute) {L.high = tu.touch_band ? L.contact - .02 : std::min(free_v - .50, L.contact - .02); L.low = free_v - .90;}
  else {L.high = baseline - .22; L.low = baseline - .45;}
  // Owner, December 9 (after the 10:51 run): stay in 3.1-3.3 V, every threshold from free air.
  if (tu.owner_band) {L.contact = free_v - .10; L.high = free_v - .11; L.low = free_v - .31; L.overload = free_v - 1.;}
  L.release = std::min(.06, .5 * (L.contact - L.overload));
  L.press = tu.press; L.speed = tu.speed; L.accel = tu.accel; L.seek = tu.seek; L.gain = tu.gain; L.window = tu.window;
  L.min_offset = -.008; L.max_offset = .002;   // 3 mm stand-off + 5 mm past the face (OBJECT_SEEK_PAST_M)
  l.start();
  double t = 10., progress = 0., drawing_t = 0., skipped = 0., csum = 0., cmax = 0., cmin = 1e9, start_s = -1, dropout_until = -1, filtered = baseline;
  bool long_done = false;
  int n = 0;
  for (int i = 0; i < 6000; i++) {
    t += dt;
    const bool done = progress >= stroke_s;
    // surface (m, in offset coordinates) and plant
    const double face = -.003 + sc.error_mm * 1e-3 - sc.drift_mm * 1e-3 * std::min(1., progress / stroke_s);
    actual += (l.offset - actual) * (1 - std::exp(-dt / .08));
    const double d_mm = (face - actual) * 1e3;           // > 0: paper pushes the block in
    if (d_mm > c) c = d_mm; else c = std::max(std::max(d_mm, 0.), std::min(c, sc.stuck_mm > 0 ? std::max(sc.stuck_mm, 1.) : 0.));
    double v = reading(c) + (u(rng) - .5) * .01;
    const bool pressing = l.phase == Phase::acquiring && l.have_touch;
    if ((sc.dropouts == 1 || sc.dropouts == 2) && (l.phase == Phase::drawing || (sc.dropouts == 2 && pressing)) && t > dropout_until && u(rng) < dt / (pressing ? .8 : 2.5))
      dropout_until = t + .1 + .6 * u(rng);
    if (sc.dropouts == 3 && !long_done && l.phase == Phase::drawing && progress > .5) {dropout_until = t + 2.2; long_done = true;}
    if (t < dropout_until && d_mm > 0) v = 3.41;
    filtered += (1 - std::exp(-dt / .04)) * (v - filtered);
    Sample s{t - .01, filtered, v, true, false, false};
    l.step(s, t, dt, done);
    if (l.phase == Phase::fault) return {false, 0, 0, 0, 0, 0, error_name(l.error)};
    if (l.phase == Phase::complete) break;
    if (l.phase == Phase::drawing && start_s < 0) start_s = t - 10.;
    if (l.scale > .5 && !done) {
      progress += l.scale * dt; drawing_t += dt; n++;
      if (d_mm <= .05) skipped += dt;
      csum += std::max(d_mm, 0.); cmax = std::max(cmax, d_mm); cmin = std::min(cmin, d_mm);
    }
  }
  if (progress < stroke_s) return {false, 0, 0, 0, 0, 0, "did not finish"};
  return {true, skipped / std::max(drawing_t, 1e-9), start_s, csum / std::max(n, 1), cmax, cmin, ""};
}

int main() {
  const std::vector<Scenario> scenarios = {
    {"face where calibrated", 0., 0., 0., 0},
    {"face 1.5 mm nearer", 1.5, 0., 0., 0},
    {"face 1.5 mm farther", -1.5, 0., 0., 0},
    {"face drops 2 mm along stroke", 0., 2., 0., 0},
    {"face rises 2 mm along stroke", 0., -2., 0., 0},
    {"stuck block 1 mm at start", 0., 0., 1., 0},
    {"stuck + drop 2 mm + dropouts", 0., 2., 1., 1},
    {"dropouts while dragging", 0., 0., 0., 1},
    {"face drops 3 mm + dropouts", 0., 3., 0., 1},
    {"face 3.5 mm farther (late touch)", -3.5, 0., 0., 0},
    {"dropouts during press + dragging", 0., 0., 0., 2},
    {"one 2.2 s false release", 0., 0., 0., 3},
    {"drop 2 mm + press/drag dropouts", 0., 2., 0., 2},
    {"stuck 0.5 mm + press/drag dropouts", .5, 0., .5, 2},
    {"landed on the paper (4.5 mm nearer)", 4.5, 0., 0., 0},
    {"landed on paper + drag dropouts", 4.5, 0., 0., 1},
  };
  const std::vector<Tuning> tunings = {
    {"before: band 0.22-0.45 V from baseline, 0.3 mm/s", 0., .0003, .006, .001, .003, .5, 0},
    {"after: touch +1.5 mm press, abs. limits, 1 mm/s", .0015, .001, .01, .001, .003, .5, 1},
    {"touch mode: +0.5 mm press, hold, 1 mm/s", .0005, .001, .01, .001, .003, .5, true, 1},
    {"touch mode: no press (hold at touch)", 0., .001, .01, .001, .003, .5, true, 1},
    {"owner band 3.10-3.30 V, no press, gain .003, 0.5 s window", 0., .001, .01, .001, .003, .5, true, false, true},
    {"owner band 3.10-3.30 V, no press, gain .01, 0.3 s window (current)", 0., .001, .01, .001, .01, .3, true, false, true},
  };
  for (const auto &tu : tunings) {
    std::printf("\n== %s\n%-32s %8s %8s %9s %9s %9s\n", tu.name.c_str(), "scenario", "skip %", "start s", "mean mm", "min mm", "max mm");
    for (const auto &sc : scenarios) {
      double skip = 0, start = 0, mean = 0, mn = 1e9, mx = 0; int ok = 0; std::string why;
      for (unsigned seed = 1; seed <= 20; seed++) {
        auto r = run(sc, tu, seed);
        if (!r.ok) {why = r.why; continue;}
        ok++; skip += r.skip; start += r.start_s; mean += r.mean_c; mn = std::min(mn, r.min_c); mx = std::max(mx, r.max_c);
      }
      if (!ok) {std::printf("%-32s FAILED: %s\n", sc.name, why.c_str()); continue;}
      std::printf("%-32s %8.1f %8.1f %9.2f %9.2f %9.2f%s\n", sc.name, 100 * skip / ok, start / ok, mean / ok, mn, mx,
                  ok < 20 ? (" (" + std::to_string(20 - ok) + " failed: " + why + ")").c_str() : "");
    }
  }
}
