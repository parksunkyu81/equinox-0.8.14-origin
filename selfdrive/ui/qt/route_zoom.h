#pragma once

// When the route map shows the zoomed-in view of a lane change (2026-12-02, on
// request; 2026-12-03 held over the whole approach). Plain logic, no Qt, so it
// can be replayed against recorded drives.
//
// Under a fork / turn instruction on one side ("fork ...", "atc ...", "turn ...",
// "prepare" included, not "canceled") the view comes up once the point is within
// SHOW_M for HOLD_MS, and stays while the car comes up to it: a turn's acting
// stage ("atc ...") is only ~200-60 m long, and the view used to go at 100 m or
// 2 s after the first change, before the turn or the next change. It goes back to
// the whole route BACK_MS after the point is passed (distance <= 0 or the
// instruction over) and the last lane change to that side finished, whichever is
// later. A change still running keeps it to its end.

#include <algorithm>
#include <string>

struct RouteZoomTracker {
  static constexpr double HOLD_MS = 500., BACK_MS = 3000., GAP_MS = 1500.;
  static constexpr float SHOW_M = 500.f;       // shown from this far out
  static constexpr float BUILD_M = 700.f;      // the picture is made from this far out
  static constexpr float NEW_POINT_M = 60.f;   // distance jumping up: another point

  int id = 0;            // one per instruction
  bool show = false;     // zoomed view wanted
  bool build = false;    // picture wanted (made / kept up to date)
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
    if (atc.find("canceled") != std::string::npos) {   // the driver said no
      clear();
      return;
    }
    const bool valid = (is_fork || is_turn) && is_right != is_left;
    const bool same = valid && known_ && is_fork == fork && is_right == right && dist <= last_dist_ + NEW_POINT_M;

    if (!valid || (known_ && !same)) {
      // The instruction is over (the point passed, or another one): the view
      // stays BACK_MS after that and after a change to this side ends.
      if (show && known_) {
        if (gone_ms_ < 0.) gone_ms_ = now_ms;
        track_change(now_ms, lc_state, lc_dir);
        build = false;
        if (changing || now_ms - std::max(gone_ms_, change_ms_) < BACK_MS) return;
      }
      clear();
      if (!valid) return;
    }
    if (!known_) {
      known_ = true;
      fork = is_fork;
      right = is_right;
      id++;
    }
    gone_ms_ = -1.;
    last_dist_ = dist;
    track_change(now_ms, lc_state, lc_dir);

    if (!show) {
      if (dist > 0.f && dist <= SHOW_M) {
        if (since_ms_ < 0.) since_ms_ = now_ms;
        if (now_ms - since_ms_ >= HOLD_MS) show = true;
      } else {
        since_ms_ = -1.;
      }
    } else if (dist <= 0.f) {
      if (passed_ms_ < 0.) passed_ms_ = now_ms;
      if (!changing && now_ms - std::max(passed_ms_, change_ms_) >= BACK_MS) {
        show = false;
        done_ = true;
      }
    }
    build = show || (!done_ && dist > 0.f && dist <= BUILD_M);
  }

  bool known() const { return known_; }       // an instruction is on
  bool changed() const { return changed_; }   // a change ran in this view
  bool lingering() const { return gone_ms_ >= 0.; }   // the instruction is over, the view not yet

  void clear() {
    known_ = show = build = changing = done_ = changed_ = false;
    since_ms_ = passed_ms_ = gone_ms_ = -1.;
    change_ms_ = -1e12;
  }

private:
  static bool starts(const std::string &s, const char *p) { return s.rfind(p, 0) == 0; }

  void track_change(double now_ms, int lc_state, int lc_dir) {
    changing = (lc_state == 2 || lc_state == 3) && lc_dir == (right ? 2 : 1);
    if (changing && show) {
      changed_ = true;
      change_ms_ = now_ms;
    }
  }

  bool known_ = false, done_ = false, changed_ = false;
  double since_ms_ = -1., passed_ms_ = -1., gone_ms_ = -1., change_ms_ = -1e12, last_ms_ = -1e12;
  float last_dist_ = 0.f;
};
