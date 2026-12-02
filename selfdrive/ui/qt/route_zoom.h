#pragma once

// When the route map shows the zoomed-in view of a lane change (2026-12-02, on
// request). Plain logic, no Qt, so it can be replayed against recorded drives.
//
// A lane change is needed under a fork / pre-turn instruction that is acting
// ("fork ..." / "atc ...", neither "prepare" nor "canceled"). The view comes up
// once that has stood for HOLD_MS and goes back to the whole route BACK_MS after
// the change finished. Without a change it goes back where none starts any more:
// 100 m before a turn (desire_helper.py ATC_TURN_NO_LANE_CHANGE_M), at the point
// itself for a fork. A change still running there keeps the view to its end, and
// another change under the same instruction brings the view back.

#include <string>

struct RouteZoomTracker {
  static constexpr double HOLD_MS = 500., BACK_MS = 2000., GAP_MS = 1500.;
  static constexpr float BUILD_M = 500.f;      // the picture is made this far out
  static constexpr float TURN_END_M = 100.f;
  static constexpr float NEW_POINT_M = 60.f;   // distance jumping up: another point

  int id = 0;            // one per instruction
  bool show = false;     // zoomed view wanted
  bool build = false;    // picture wanted
  bool changing = false; // the car is moving over to this side now
  bool fork = false, right = false;

  // lc_state: LateralPlan laneChangeState (2 starting, 3 finishing);
  // lc_dir: laneChangeDirection (1 left, 2 right).
  void update(double now_ms, const std::string &atc, float dist, int lc_state, int lc_dir) {
    if (now_ms - last_ms_ > GAP_MS) clear();
    last_ms_ = now_ms;

    const bool is_fork = starts(atc, "fork ");
    const bool is_turn = starts(atc, "atc ") || starts(atc, "turn ");
    const bool is_right = atc.find(" right") != std::string::npos;
    const bool is_left = atc.find(" left") != std::string::npos;
    if (!(is_fork || is_turn) || is_right == is_left || atc.find("canceled") != std::string::npos) {
      clear();
      return;
    }
    if (!known_ || is_fork != fork || is_right != right || dist > last_dist_ + NEW_POINT_M) {
      clear();
      known_ = true;
      fork = is_fork;
      right = is_right;
      id++;
    }
    last_dist_ = dist;

    changing = (lc_state == 2 || lc_state == 3) && lc_dir == (right ? 2 : 1);
    const float end_m = fork ? 0.f : TURN_END_M;
    const bool acting = (is_fork || starts(atc, "atc ")) && atc.find("prepare") == std::string::npos;

    if (!(acting && dist > end_m)) {
      since_ms_ = -1.;
    } else if (since_ms_ < 0.) {
      since_ms_ = now_ms;
    }
    if (!show) {
      const bool first = !done_ && since_ms_ >= 0. && now_ms - since_ms_ >= HOLD_MS;
      if (first || (done_ && changing && dist > 0.f)) {
        show = true;
        changed_ = false;
      }
    }
    if (show) {
      if (changing) {
        changed_ = true;
        change_ms_ = now_ms;
      } else if (changed_ ? now_ms - change_ms_ >= BACK_MS : dist <= end_m) {
        show = false;
        done_ = true;
        changed_ = false;
      }
    }
    build = show || (!done_ && dist > end_m && dist <= BUILD_M);
  }

  bool known() const { return known_; }   // an instruction is on
  bool changed() const { return changed_; }   // a change ran in this view

  void clear() {
    known_ = show = build = changing = done_ = changed_ = false;
    since_ms_ = -1.;
  }

private:
  static bool starts(const std::string &s, const char *p) { return s.rfind(p, 0) == 0; }

  bool known_ = false, done_ = false, changed_ = false;
  double since_ms_ = -1., change_ms_ = 0., last_ms_ = -1e12;
  float last_dist_ = 0.f;
};
