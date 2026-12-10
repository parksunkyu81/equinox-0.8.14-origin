#include "selfdrive/ui/qt/onroad.h"

#include <climits>
#include <cmath>

#include <QDateTime>
#include <QDebug>
#include <QGlyphRun>
#include <QTextLayout>
#include <QSound>
#include <QMouseEvent>
#include <QPainterPath>
#include <QStringList>
#include <algorithm>
#include <deque>

#include "selfdrive/common/timing.h"
#include "selfdrive/ui/qt/paint_profile.h"
#include "selfdrive/ui/qt/util.h"

namespace {

// Laying a string out is the expensive half of drawing it, and the HUD redraws
// the same handful of strings frame after frame -- the repaint is driven by the
// camera (cameraview.cc schedules it on every VisionIPC frame), so at 20 fps.
// drawCenteredText below was paying for three layout passes per string: two
// QFontMetrics::boundingRect calls to find the width, then the draw itself.
//
// Memoise only the measurement. The rectangle handed to QPainter is exactly the
// one the same QFontMetrics call produced before, so nothing moves by a pixel;
// the draw still lays the string out once. Painting happens only on the Qt GUI
// thread, so plain statics need no locking.
constexpr int TEXT_RECT_CACHE_MAX = 4096;

struct FontTextRects {
  QFont font;
  QHash<QString, QRect> rects;
};

// Sub-tables are found by comparing QFont values -- a QFontDef field compare
// that allocates nothing -- rather than by QFont::key(), which rebuilds a
// joined string of every font field on each call and would cost more than it
// saves. A HUD draws with on the order of ten distinct fonts, so the scan is
// shorter than hashing one. std::deque keeps the returned reference valid as
// the list grows.
//
// The caller owns the table as a deliberately leaked static: a QFont destroyed
// after QApplication has torn down releases a font engine that no longer has a
// backend, so these must outlive it rather than run at static-destruction time.
QHash<QString, QRect> &textRectsFor(std::deque<FontTextRects> *tables, const QFont &font) {
  for (FontTextRects &t : *tables) {
    if (t.font == font) return t.rects;
  }
  tables->push_back({font, {}});
  return tables->back().rects;
}

// A HUD cycles through a bounded set of strings. Should something unbounded
// ever be drawn through here, drop the table rather than grow without limit.
template <typename Measure>
QRect cachedTextRect(QHash<QString, QRect> &rects, const QString &text, Measure measure) {
  auto it = rects.find(text);
  if (it == rects.end()) {
    if (rects.size() >= TEXT_RECT_CACHE_MAX) rects.clear();
    it = rects.insert(text, measure());
  }
  return it.value();
}
}

// Blinker stage colours, shared by the screen border and the blinker label:
// 0 sky blue = the car will not move over by itself (핸들 밀기 / 직접 변경 /
// 직접 회전 / N km/h+), 1 orange = 회전 자동 시작 (the turn will start on
// its own; 회전 대기 until 2026-12-08) and hazards, 2 orange = moving over or turning now, told apart by a
// faster blink, 3 red = the change cannot start now: 옆 차 대기 (a car in the
// blind zone on that side) or 공간 없음 (no lane or room seen there), 4 green
// = 자동 대기, it will move over by itself (green and red split out of orange
// and sky blue on request, 2026-12-02). Stage 0 was red until 2026-12-02: on the engaged green border red
// reads as the alert status, so a plain "do it yourself" looked like a fault;
// red is kept for the one case that is a hazard. laneChangeStage (by
// drawTurnSignals) picks the stage.
static int laneChangeStage(const SubMaster &sm, QString *label);
static QColor laneChangeStageColor(int stage) {
  switch (stage) {
    case 2: return QColor(255, 140, 0);   // orange too since 2026-11-28 (on request); it blinks faster
    case 1: return QColor(255, 140, 0);
    case 3: return QColor(255, 40, 40);
    case 4: return QColor(0, 230, 90);    // brighter than the engaged border's dark green
    default: return QColor(0, 180, 255);
  }
}

OnroadWindow::OnroadWindow(QWidget *parent) : QWidget(parent) {
  QVBoxLayout *main_layout  = new QVBoxLayout(this);
  main_layout->setMargin(bdr_s);
  QStackedLayout *stacked_layout = new QStackedLayout;
  stacked_layout->setStackingMode(QStackedLayout::StackAll);
  main_layout->addLayout(stacked_layout);

  QStackedLayout *road_view_layout = new QStackedLayout;
  road_view_layout->setStackingMode(QStackedLayout::StackAll);
  nvg = new NvgWindow(VISION_STREAM_RGB_BACK, this);
  // CameraViewWidget::mouseReleaseEvent accepts every release (emit clicked),
  // so a tap on the HUD never reached OnroadWindow::mouseReleaseEvent: the
  // tile taps and the sidebar toggle all died. The full-size recorder_widget
  // used to sit on top and hide this until e24148e1 removed it. Taps go
  // straight through to OnroadWindow now; its hit tests map into nvg itself.
  nvg->setAttribute(Qt::WA_TransparentForMouseEvents, true);
  road_view_layout->addWidget(nvg);

  QWidget * split_wrapper = new QWidget;
  split = new QHBoxLayout(split_wrapper);
  split->setContentsMargins(0, 0, 0, 0);
  split->setSpacing(0);
  split->addLayout(road_view_layout);

  stacked_layout->addWidget(split_wrapper);

  alerts = new OnroadAlerts(this);
  alerts->setAttribute(Qt::WA_TransparentForMouseEvents, true);
  stacked_layout->addWidget(alerts);

  // setup stacking order
  alerts->raise();

  setAttribute(Qt::WA_OpaquePaintEvent);
  QObject::connect(uiState(), &UIState::uiUpdate, this, &OnroadWindow::updateState);
  QObject::connect(uiState(), &UIState::offroadTransition, this, &OnroadWindow::offroadTransition);

  // screen recoder - neokii

  record_timer = std::make_shared<QTimer>();
	QObject::connect(record_timer.get(), &QTimer::timeout, [=]() {
    if(recorder) {
      recorder->update_screen();
    }
  });
	record_timer->start(1000/UI_FREQ);

  // The record button used to sit in the top-right corner, which the thermal
  // panel now takes (rightColumnLayout). It is a free child now, outside the
  // layouts, parked above the 페달 신호 tile by placeRecorder() each update.
  recorder = new ScreenRecoder(this);
  // Hidden until placeRecorder() has its real spot (2026-12-01, on request):
  // parked top-left until the HUD's first frame, it showed there on load and
  // then jumped to the top right.
  recorder->hide();
  recorder->raise();
  alerts->raise();

}

void OnroadWindow::updateState(const UIState &s) {
  QColor bgColor = bg_colors[s.status];
  Alert alert = Alert::get(*(s.sm), s.scene.started_frame);
  if (s.sm->updated("controlsState") || !alert.equal({})) {
    if (alert.type == "controlsUnresponsive") {
      bgColor = bg_colors[STATUS_ALERT];
    } else if (alert.type == "controlsUnresponsivePermanent") {
      bgColor = bg_colors[STATUS_DISENGAGED];
    }
    alerts->updateAlert(alert, bgColor);
  }

  if (bg != bgColor) {
    // repaint border
    bg = bgColor;
    update();
  }

  // Blinker on the screen border (2026-11-28, on request): the border's left
  // or right side, full height, blinks amber with the driver's blinker, in
  // step with the HUD arrow (drawTurnSignals: lit 55% of an 800 ms period,
  // 460 ms while the car is moving over). Hazards paint both sides. The HUD
  // arrows are gone. Only the bdr_s-wide strips are repainted, and only when their
  // state flips, so it costs a few fills per second.
  {
    const auto cs = (*s.sm)["carState"].getCarState();
    const bool l = cs.getLeftBlinker(), r = cs.getRightBlinker();
    // 3 = hazards: both sides (2026-11-28, on request).
    const int side = l ? (r ? 3 : 1) : (r ? 2 : 0);
    bool lit = false;
    int stage = 0;
    if (side != 0) {
      // The three lane-change stages, one plain colour each (2026-11-28, on
      // request; see laneChangeStageColor), stage 2 blinking faster. Hazards
      // always read orange.
      stage = (side == 3) ? 1 : laneChangeStage(*s.sm, nullptr);
      const double period = stage == 2 ? 460.0 : 800.0;
      lit = fmod(millis_since_boot(), period) / period < 0.55;
    }
    if (side != border_blink_side_ || lit != border_blink_lit_ || stage != border_blink_stage_) {
      const int old_side = border_blink_side_;
      border_blink_side_ = side;
      border_blink_lit_ = lit;
      border_blink_stage_ = stage;
      for (int sd : {old_side, side}) {
        if (sd & 1) update(QRect(0, 0, bdr_s, height()));
        if (sd & 2) update(QRect(width() - bdr_s, 0, bdr_s, height()));
      }
    }
    nvg->setBorderBlink(side, lit, laneChangeStageColor(stage));
  }

  placeRecorder();

}

// Record button at the height it had over the 페달 신호 tile (its bottom the
// tile group's own gap, 19 px, above the tile), but against the HUD's right
// edge, 10 px in (2026-11-26, on request; it used to be centred on the tile).
void OnroadWindow::placeRecorder() {
  if (recorder == nullptr || nvg == nullptr) return;
  const QRect tile = nvg->pedalSignalTileRect();
  if (tile.isEmpty()) return;
  constexpr int EDGE = 10;
  const int bx = nvg->width() - EDGE - recorder->width();
  // The top stays where the 190 px button had it (RECORDER_TOP_REF), so the
  // smaller button frees the space below it for the route map (2026-12-02).
  const int by = std::max(EDGE, tile.top() - RECORDER_GAP - RECORDER_TOP_REF);
  const QPoint target = nvg->mapTo(this, QPoint(bx, by));
  if (recorder->pos() != target || recorder->isHidden()) {
    recorder->move(target);
    recorder->show();
    recorder->raise();
    alerts->raise();
  }
}

bool NvgWindow::hitPedalTile(const QPoint &pos) const {
  // The tile is only drawn while the HUD is; a rect from a frame more than half
  // a second old is no longer on screen.
  return !pedal_tile_rect_.isEmpty() && millis_since_boot() - pedal_tile_drawn_t_ < 500.0 &&
         pedal_tile_rect_.contains(pos);
}

bool NvgWindow::hitAutoLaunchTile(const QPoint &pos) const {
  return !auto_launch_tile_rect_.isEmpty() && millis_since_boot() - auto_launch_tile_drawn_t_ < 500.0 &&
         auto_launch_tile_rect_.contains(pos);
}

bool NvgWindow::hitTrTile(const QPoint &pos) const {
  return !tr_tile_rect_.isEmpty() && millis_since_boot() - tr_tile_drawn_t_ < 500.0 &&
         tr_tile_rect_.contains(pos);
}

// Tapping the TR tile steps FollowGapLevel (Community "TR following distance"):
// the 0-20 km/h floor of dynamic_follow/follow_gap.py, 0.8 / 0.9 / 1.0 s.
static QString nextFollowGapLevel(const QString &cur) {
  if (cur == "sht") return "mid";
  if (cur == "mid") return "long";
  if (cur == "long") return "sht";
  return "long";   // unset reads as MID, so the next level is LONG
}

// Tapping the 페달 강도 tile steps CommaPedalResistance in the settings menu's
// order. controlsd and the planner re-read it on their own, without a restart.
static const char *const PEDAL_PROFILE_CYCLE[] = {"high", "mid", "low", "auto"};

static QString nextPedalProfile(const QString &cur) {
  constexpr int n = sizeof(PEDAL_PROFILE_CYCLE) / sizeof(PEDAL_PROFILE_CYCLE[0]);
  for (int i = 0; i < n; ++i) {
    if (cur == PEDAL_PROFILE_CYCLE[i]) {
      return PEDAL_PROFILE_CYCLE[(i + 1) % n];
    }
  }
  return PEDAL_PROFILE_CYCLE[0];
}

void OnroadWindow::mouseReleaseEvent(QMouseEvent* e) {

  QPoint endPos = e->pos();
  int dx = endPos.x() - startPos.x();
  int dy = endPos.y() - startPos.y();

  // A tap (not a swipe) on the 페달 강도 tile changes the profile, and goes no
  // further: it must not also open the sidebar or toggle the map.
  if (std::abs(dx) < 40 && std::abs(dy) < 40 && nvg->isVisible() &&
      nvg->hitPedalTile(nvg->mapFrom(this, endPos))) {
    Params params;
    const QString next = nextPedalProfile(
      QString::fromStdString(params.get("CommaPedalResistance")).trimmed().toLower());
    params.put("CommaPedalResistance", next.toStdString());
    nvg->refreshPedalProfile();
    return;
  }
  // Same for the 자동 출발 tile: a tap flips ActiveStopAccelBoost. The
  // planner's dynamic follow and controlsd read it live.
  if (std::abs(dx) < 40 && std::abs(dy) < 40 && nvg->isVisible() &&
      nvg->hitAutoLaunchTile(nvg->mapFrom(this, endPos))) {
    Params params;
    params.putBool("ActiveStopAccelBoost", !params.getBool("ActiveStopAccelBoost"));
    nvg->refreshPedalProfile();
    return;
  }
  // And the TR tile: a tap steps FollowGapLevel SHT -> MID -> LONG.
  // plannerd and controlsd re-read it within a second.
  if (std::abs(dx) < 40 && std::abs(dy) < 40 && nvg->isVisible() &&
      nvg->hitTrTile(nvg->mapFrom(this, endPos))) {
    Params params;
    const QString next = nextFollowGapLevel(
      QString::fromStdString(params.get("FollowGapLevel")).trimmed().toLower());
    params.put("FollowGapLevel", next.toStdString());
    nvg->refreshPedalProfile();
    return;
  }
  if(std::abs(dx) > 250 || std::abs(dy) > 200) {

    if(std::abs(dx) < std::abs(dy)) {

      if(dy < 0) { // upward
        Params().remove("CalibrationParams");
        Params().remove("LiveParameters");
        QTimer::singleShot(1500, []() {
          Params().putBool("SoftRestartTriggered", true);
        });

        QSound::play("../assets/sounds/reset_calibration.wav");
      }
      else { // downward
        QTimer::singleShot(500, []() {
          Params().putBool("SoftRestartTriggered", true);
        });
      }
    }
    else if(std::abs(dx) > std::abs(dy)) {
      if(dx < 0) { // right to left
        if(recorder)
          recorder->toggle();
      }
      else { // left to right
        if(recorder)
          recorder->toggle();
      }
    }

    return;
  }

  // propagation event to parent(HomeWindow)
  QWidget::mouseReleaseEvent(e);
}

void OnroadWindow::mousePressEvent(QMouseEvent* e) {
  startPos = e->pos();
  //QWidget::mousePressEvent(e);
}

void OnroadWindow::offroadTransition(bool offroad) {
  alerts->updateAlert({}, bg);

  // update stream type
  bool wide_cam = Hardware::TICI() && Params().getBool("EnableWideCamera");
  nvg->setStreamType(wide_cam ? VISION_STREAM_WIDE_ROAD : VISION_STREAM_RGB_BACK);

  if(offroad && recorder) {
    recorder->stop(false);
  }

}

void OnroadWindow::paintEvent(QPaintEvent *event) {
  QPainter p(this);
  p.fillRect(rect(), QColor(bg.red(), bg.green(), bg.blue(), 255));
  if (border_blink_lit_) {
    const QColor c = laneChangeStageColor(border_blink_stage_);
    if (border_blink_side_ & 1) p.fillRect(QRect(0, 0, bdr_s, height()), c);
    if (border_blink_side_ & 2) p.fillRect(QRect(width() - bdr_s, 0, bdr_s, height()), c);
  }
}

// ***** onroad widgets *****

// Bottom row (speed-limit board, speed panel, wheel / steering bar /
// confidence gauge, turn-info box) sits this much lower than it used to: the
// CPU / LatA line that it kept clear of moved up next to the clock
// (2026-11-24, on request). 43 rather than the line's full 50 px so the
// lowest box, the wheel's angle badge, still ends 10 px off the HUD's bottom.
static constexpr int BOTTOM_ROW_DROP = 43;

// Speed-limit board and the speed panel right of it. The board keeps half its
// old 30 px margin off the left edge and the panel half its old gap to the
// board (2026-11-24, on request). Everything anchored to the panel's right
// edge (wheel, steering bar, confidence gauge) moves with it.
//
// 2026-11-28, on request: the panel and the board swapped places. The panel
// now starts at the left margin and the board sits right of it; the NDA/HDA
// badge (and the pedal tiles stacked above it) stays where it was, at the left.
// speed_panel_right_ is published as the group's right edge (the board's), so
// the wheel and everything else anchored to it keeps its old place (x 472).
//
// 2026-12-04, on request: the NDA/HDA badge, the panel and the board are 15%
// smaller (SPEED_GROUP_K), shrunk toward the group's bottom-left corner (x 15,
// the panel's bottom edge), so the group still sits on the HUD's bottom margin.
// The wheel, the steering bar, the gauge and the pedal tiles above keep their
// places: the wheel anchored to the group's old right edge (x 472; since
// 2026-12-05 it sits beside the board instead, see drawBottomIcons), and
// the tiles to tile_anchor_top_ / tile_anchor_cx_, the badge's old box.
static constexpr qreal SPEED_GROUP_K = 0.85;
static constexpr int SPEED_GROUP_X = 15;
static constexpr int SPEED_BOARD_W = 210;   // before SPEED_GROUP_K
static constexpr int SPEED_BOARD_PANEL_GAP = 15;
// Speed panel width: 220 content * 1.10 * 0.8 (2026-11-22 narrowing) * 1.2 bg.
static constexpr qreal SPEED_PANEL_W_1 = 220.0 * 1.10 * 0.8 * 1.2;
static constexpr qreal SPEED_PANEL_W = SPEED_PANEL_W_1 * SPEED_GROUP_K;
static constexpr int SPEED_BOARD_DRAWN_W = (int)(SPEED_BOARD_W * SPEED_GROUP_K + 0.5);
static constexpr int SPEED_BOARD_X = SPEED_GROUP_X + (int)SPEED_PANEL_W + SPEED_BOARD_PANEL_GAP;
// Gap between the status-tile panel's bottom and the NDA/HDA badge's
// full-size box (tile_anchor_top_), shared by drawBottomIcons and
// drawSpeedLimit.
static constexpr int TILE_BADGE_GAP = 39;
// The NDA/HDA badge keeps its pre-swap column (centred on the old board).
static constexpr int NDA_BADGE_X = SPEED_GROUP_X;

// Turn-signal chevron bands, shared by NvgWindow::drawTurnSignals and the ATC
// lane prompt in OnroadAlerts (both widgets fill the same stacked layout).
// Placed where the old pixmap indicator sat: vertically centred, and inboard
// rather than pinned to the screen edge. Still clear of the speed box on the
// left and the thermal tiles on the right, which both hug the edges. The left
// band sits 130 px further in (2026-11-22, on request), so its outermost
// chevron starts 12 px right of the 자동 출발 tile (338..478 x 498..638 on the
// 1880 x 1040 HUD): chevrons 490..640. The right band is unchanged.
// 2026-11-28: ACC / LKAS joined that group as a fourth column right of
// 자동 출발 (140 disc + 14 gap), so the left band moved in by 154 more.
static constexpr int TURN_BAND_W = 240;
static constexpr int TURN_BAND_GAP = 400;      // inner edge of the band, out from screen centre
static constexpr int TURN_LEFT_BAND_SHIFT = 130 + 154;
// The arrow itself was removed 2026-11-28 (the screen border's side blinks
// instead); its old span, back edge at turnBandInner and tip 150 px out,
// still bounds the lane alert box, and its height places the blinker label.
static constexpr int TURN_ARROW_LEN = 150;     // back edge to tip
static constexpr int TURN_ARROW_H = 64;        // half height of the head

static int turnBandX(int w, bool left) {
  return left ? w / 2 - TURN_BAND_GAP - TURN_BAND_W + TURN_LEFT_BAND_SHIFT : w / 2 + TURN_BAND_GAP;
}

// x of the arrow's back edge (the end nearest the screen centre)
static int turnBandInner(int w, bool left) {
  const int band_x = turnBandX(w, left);
  return left ? band_x + TURN_BAND_W - 30 : band_x + 30;
}


// OnroadAlerts
void OnroadAlerts::updateAlert(const Alert &a, const QColor &color) {
  if (!alert.equal(a) || color != bg) {
    alert = a;
    bg = color;
    update();
  }
}

void OnroadAlerts::paintEvent(QPaintEvent *event) {
  if (alert.size == cereal::ControlsState::AlertSize::NONE) {
    return;
  }

  // Lane alerts between the two turn-signal chevron bands, at their height,
  // the text scaled down to fit the gap (2026-11-23, on request):
  //  - the ATC lane prompt draws the chevrons itself, the instruction's side
  //    lit amber and the other faint; the driver's blinker ends the prompt,
  //    so the live bands never draw over it;
  //  - the lane change lines (preLaneChangeLeft/Right, laneChange) come with
  //    the driver's blinker on, so NvgWindow::drawTurnSignals draws the live
  //    bands around them and only the text is drawn here.
  const bool atc_left = alert.type.startsWith("atcBlinkerLeft/");
  const bool atc_right = alert.type.startsWith("atcBlinkerRight/");
  // "좌회전 중 / 우회전 중" (turningIndicatorOn) sits here too: the turn
  // comes with the driver's blinker as a rule, so the live bands frame it.
  const bool lane_change = alert.type.startsWith("laneChange/") ||
                           alert.type.startsWith("preLaneChangeLeft/") ||
                           alert.type.startsWith("preLaneChangeRight/") ||
                           alert.type.startsWith("turningIndicatorOn/") ||
                           alert.type.startsWith("atcTurnSlowdown/");
  // A car in the blind zone on the change side: red, above the ATC prompt
  // (2026-12-05, on request). It was the bottom band.
  const bool blocked = alert.type.startsWith("laneChangeBlocked/");
  if (atc_left || atc_right || lane_change || blocked) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.setRenderHint(QPainter::TextAntialiasing);
    // The turn arrows are gone (2026-11-28, on request), the ATC prompt's
    // included: the box takes the space they left, centred on the screen.
    // Its left edge stops where the left arrow's tip was (12 px clear of the
    // LKAS tile, x 632 on the 1880 x 1040 HUD), and the right edge mirrors it,
    // so x 644..1236 there (it was 824..1340, off centre).
    const int gap_l = turnBandInner(width(), true) - TURN_ARROW_LEN;
    const int gap_r = width() - gap_l;
    const int gap_w = gap_r - gap_l;
    const int cy = height() / 2;

    auto fitted = [&](const QString &text, int size, const QString &style) {
      for (; size > 28; size -= 2) {
        configFont(p, "Open Sans", size, style);
        if (QFontMetrics(p.font()).horizontalAdvance(text) <= gap_w - 40) break;
      }
      return size;
    };
    const bool two = !alert.text2.isEmpty();
    const int s1 = fitted(alert.text1, 64, "Bold");
    const int s2 = two ? fitted(alert.text2, 38, "Regular") : 0;
    const int h1 = s1 + 26, h2 = two ? s2 + 20 : 0;
    const QRect box(gap_l, cy - (h1 + h2) / 2 - 18, gap_w, h1 + h2 + 36);

    const bool prompt = !blocked && ((atc_left || atc_right) || alert.type.startsWith("atcTurnSlowdown/") ||
                                     alert.status == cereal::ControlsState::AlertStatus::USER_PROMPT);
    // Solid colour boxes, chosen 2026-12-04 from five styles on day / night
    // drive frames (the black box with only a coloured rim did not stand out):
    // navigation prompts amber with black text, turn / lane change green with
    // white text and a drop shadow.
    p.setPen(QPen(QColor(0, 0, 0, 200), 3));
    // ...and the blind-zone wait red (the 옆 차 대기 label's red), white text.
    p.setBrush(blocked ? QColor(210, 30, 30, 245) : prompt ? QColor(255, 196, 0, 245) : QColor(0, 175, 85, 245));
    p.drawRoundedRect(box, 24, 24);
    const QColor c1 = prompt ? QColor(15, 15, 15) : QColor(255, 255, 255);
    const QColor c2 = prompt ? QColor(40, 40, 40) : QColor(255, 255, 255, 230);
    auto boxText = [&](const QRect &r, const QString &t, const QColor &c) {
      if (!prompt) {
        p.setPen(QColor(0, 0, 0, 160));
        p.drawText(r.translated(2, 2), Qt::AlignCenter, t);
      }
      p.setPen(c);
      p.drawText(r, Qt::AlignCenter, t);
    };
    configFont(p, "Open Sans", s1, "Bold");
    boxText(QRect(box.x(), box.y() + 18, box.width(), h1), alert.text1, c1);
    if (two) {
      configFont(p, "Open Sans", s2, "Bold");
      boxText(QRect(box.x(), box.y() + 18 + h1, box.width(), h2), alert.text2, c2);
    }
    return;
  }

  // Every other alert keeps the original bottom band (2026-11-23, on request:
  // the upper / above-the-panel caption of d79d099c and 0e326748 is gone).
  static std::map<cereal::ControlsState::AlertSize, const int> alert_sizes = {
    {cereal::ControlsState::AlertSize::SMALL, 271},
    {cereal::ControlsState::AlertSize::MID, 420},
    {cereal::ControlsState::AlertSize::FULL, height()},
  };
  int h = alert_sizes[alert.size];
  QRect r = QRect(0, height() - h, width(), h);

  QPainter p(this);

  // draw background + gradient
  p.setPen(Qt::NoPen);
  p.setCompositionMode(QPainter::CompositionMode_SourceOver);

  p.setBrush(QBrush(bg));
  p.drawRect(r);

  QLinearGradient g(0, r.y(), 0, r.bottom());
  g.setColorAt(0, QColor::fromRgbF(0, 0, 0, 0.05));
  g.setColorAt(1, QColor::fromRgbF(0, 0, 0, 0.35));

  p.setCompositionMode(QPainter::CompositionMode_DestinationOver);
  p.setBrush(QBrush(g));
  p.fillRect(r, g);
  p.setCompositionMode(QPainter::CompositionMode_SourceOver);

  // text
  const QPoint c = r.center();
  p.setPen(QColor(0xff, 0xff, 0xff));
  p.setRenderHint(QPainter::TextAntialiasing);
  if (alert.size == cereal::ControlsState::AlertSize::SMALL) {
    configFont(p, "Open Sans", 74, "SemiBold");
    p.drawText(r, Qt::AlignCenter, alert.text1);
  } else if (alert.size == cereal::ControlsState::AlertSize::MID) {
    configFont(p, "Open Sans", 88, "Bold");
    p.drawText(QRect(0, c.y() - 125, width(), 150), Qt::AlignHCenter | Qt::AlignTop, alert.text1);
    configFont(p, "Open Sans", 66, "Regular");
    p.drawText(QRect(0, c.y() + 21, width(), 90), Qt::AlignHCenter, alert.text2);
  } else if (alert.size == cereal::ControlsState::AlertSize::FULL) {
    bool l = alert.text1.length() > 15;
    configFont(p, "Open Sans", l ? 132 : 177, "Bold");
    p.drawText(QRect(0, r.y() + (l ? 240 : 270), width(), 600), Qt::AlignHCenter | Qt::TextWordWrap, alert.text1);
    configFont(p, "Open Sans", 88, "Regular");
    p.drawText(QRect(0, r.height() - (l ? 361 : 420), width(), 300), Qt::AlignHCenter | Qt::TextWordWrap, alert.text2);
  }
}

// NvgWindow

NvgWindow::NvgWindow(VisionStreamType type, QWidget* parent) : fps_filter(UI_FREQ, 3, 1. / UI_FREQ), CameraViewWidget("camerad", type, true, parent) {

}

void NvgWindow::initializeGL() {
  CameraViewWidget::initializeGL();
  qInfo() << "OpenGL version:" << QString((const char*)glGetString(GL_VERSION));
  qInfo() << "OpenGL vendor:" << QString((const char*)glGetString(GL_VENDOR));
  qInfo() << "OpenGL renderer:" << QString((const char*)glGetString(GL_RENDERER));
  qInfo() << "OpenGL language version:" << QString((const char*)glGetString(GL_SHADING_LANGUAGE_VERSION));

  prev_draw_t = millis_since_boot();
  setBackgroundColor(bg_colors[STATUS_DISENGAGED]);

  // neokii
  ic_nda = QPixmap("../assets/images/img_nda.png");
  ic_hda = QPixmap("../assets/images/img_hda.png");
  ic_acc = QPixmap("../assets/images/img_lat_icon.png");
  ic_lkas = QPixmap("../assets/images/img_long.png");
  ic_tire_pressure = QPixmap("../assets/images/img_tire_pressure.png");
  ic_turn_signal_l = QPixmap("../assets/images/turn_signal_l.png");
  ic_turn_signal_r = QPixmap("../assets/images/turn_signal_r.png");
  ic_satellite = QPixmap("../assets/images/satellite.png");
  {
    // 0.85 of the wheel tile's own diameter, which is 20% over the shared
    // tile size (see drawBottomIcons' wheel_d), so the icon keeps the same
    // margin inside its disc as before.
    // 2026-11-28, on request: a round photo (assets/images/wheel_face.png,
    // already cut to a circle with a transparent outside) replaces the wheel
    // picture. It fills the disc but for a WHEEL_FACE_RING px rim, so the
    // disc's green / black (hands-off / hands-on) still shows around it.
    // 2026-12-04, on request: a Chevrolet wheel (wheel_chevy.png: shaded
    // leather rim with a red 12 o'clock band, three spokes, gold bowtie hub,
    // transparent between the spokes) replaces it.
    constexpr int WHEEL_FACE_RING = 7;
    // The disc is 10% larger since 2026-12-04 (see wheel_d); the icon follows it.
    const int wheel_icon_size = radius * 6 / 5 * 11 / 10 - 2 * WHEEL_FACE_RING;
    ic_wheel = QPixmap("../assets/images/wheel_chevy.png").scaled(wheel_icon_size, wheel_icon_size, Qt::KeepAspectRatio, Qt::SmoothTransformation);
  }

  // Turn-info box icons (assets/navigation/).
  // Since 2026-12-04 filled orange with a black rim (chosen on request from
  // white, orange, orange + white rim and orange + black rim).
  // carrot draws turn_l / turn_r / lane_change_l / lane_change_r / turn_u.
  {
    constexpr int TURN_ICON = (int)(140 * RIGHT_COLUMN_K + 0.5f);   // 161
    auto nav = [](const char *name) {
      return QPixmap(QString("../assets/navigation/%1.png").arg(name))
               .scaled(TURN_ICON, TURN_ICON, Qt::KeepAspectRatio, Qt::SmoothTransformation);
    };
    ic_nav_turn_l = nav("direction_turn_left");
    ic_nav_turn_r = nav("direction_turn_right");
    ic_nav_fork_l = nav("direction_fork_slight_left");
    ic_nav_fork_r = nav("direction_fork_slight_right");
    ic_nav_uturn = nav("direction_turn_uturn");
    ic_nav_rotary = nav("direction_rotary");   // drawn here 2026-12-04: a ring entered from below, counter-clockwise
    ic_nav_tollgate = nav("direction_tollgate");   // 2026-12-04: a car under the toll canopy, was the text "TG"
  }

}

void NvgWindow::updateFrameMat(int w, int h) {
  CameraViewWidget::updateFrameMat(w, h);

  UIState *s = uiState();
  s->fb_w = w;
  s->fb_h = h;
  auto intrinsic_matrix = s->wide_camera ? ecam_intrinsic_matrix : fcam_intrinsic_matrix;
  float zoom = ZOOM / intrinsic_matrix.v[0];
  if (s->wide_camera) {
    zoom *= 0.5;
  }
  // Apply transformation such that video pixel coordinates match video
  // 1) Put (0, 0) in the middle of the video
  // 2) Apply same scaling as video
  // 3) Put (0, 0) in top left corner of video
  s->car_space_transform.reset();
  s->car_space_transform.translate(w / 2, h / 2 + y_offset)
      .scale(zoom, zoom)
      .translate(-intrinsic_matrix.v[2], -intrinsic_matrix.v[5]);
}

/*
void NvgWindow::drawLaneLines(QPainter &painter, const UIState *s) {
  const UIScene &scene = s->scene;
  // lanelines
  for (int i = 0; i < std::size(scene.lane_line_vertices); ++i) {
    painter.setBrush(QColor::fromRgbF(1.0, 1.0, 1.0, std::clamp<float>(scene.lane_line_probs[i], 0.0, 0.7)));
    painter.drawPolygon(scene.lane_line_vertices[i].v, scene.lane_line_vertices[i].cnt);
  }

  // road edges
  for (int i = 0; i < std::size(scene.road_edge_vertices); ++i) {
    painter.setBrush(QColor::fromRgbF(1.0, 0, 0, std::clamp<float>(1.0 - scene.road_edge_stds[i], 0.0, 1.0)));
    painter.drawPolygon(scene.road_edge_vertices[i].v, scene.road_edge_vertices[i].cnt);
  }

  // paint path
  QLinearGradient bg(0, height(), 0, height() / 4);
  float start_hue, end_hue;
  if (scene.end_to_end_long) {
    const auto &acceleration = (*s->sm)["modelV2"].getModelV2().getAcceleration();
    float acceleration_future = 0;
    if (acceleration.getZ().size() > 16) {
      acceleration_future = acceleration.getX()[16];  // 2.5 seconds
    }
    start_hue = 60;
    // speed up: 120, slow down: 0
    end_hue = fmax(fmin(start_hue + acceleration_future * 30, 120), 0);

    // FIXME: painter.drawPolygon can be slow if hue is not rounded
    end_hue = int(end_hue * 100 + 0.5) / 100;

    bg.setColorAt(0.0, QColor::fromHslF(start_hue / 360., 0.97, 0.56, 0.4));
    bg.setColorAt(0.5, QColor::fromHslF(end_hue / 360., 1.0, 0.68, 0.35));
    bg.setColorAt(1.0, QColor::fromHslF(end_hue / 360., 1.0, 0.68, 0.0));
  } else {
    bg.setColorAt(0, whiteColor(200));
    bg.setColorAt(1, whiteColor(0));
  }
  painter.setBrush(bg);
  painter.drawPolygon(scene.track_vertices.v, scene.track_vertices.cnt);

  painter.restore();
}*/

// 차선은 흰색, 경로 내부는 단색 초록으로 표시한다.
void NvgWindow::drawLaneLines(QPainter &painter, const UIState *s) {
  painter.save();

  const UIScene &scene = s->scene;

  // 1) lanelines: BLUE (alpha = prob, max 0.7)
  // The model always returns four lane lines: 0 = outer-left, 1 = ego-left,
  // 2 = ego-right, 3 = outer-right (see models/README.md "4 lanelines (outer
  // left, left, right, and outer right)"). Indices 0 and 3 are the far sides
  // of the neighbouring lanes, which is why every lane on the road used to be
  // drawn. Draw only 1..2 so just the lane we are in is outlined.
  //
  // Confidence is carried by alpha, which is hard to read at a glance while
  // driving, so a doubtful line turns orange as well. Colour rather than an
  // outline: the band's width is scaled by the same probability, so exactly
  // where an outline would be wanted the band is at its thinnest and a stroke
  // would swallow it -- and past a few metres it narrows below a pixel, where
  // any stroke is the whole line anyway.
  //
  // On the 2026-08-26 city route a quarter of engaged frames sat under 0.5, so
  // orange is meant to be seen regularly: it marks "do not trust this line",
  // not a fault. Below MIN_DRAW nothing is drawn at all -- the line's position
  // is meaningless there, and drawing it would show a lane line that the model
  // is not actually reporting.
  constexpr float LANE_LINE_WEAK_PROB = 0.5f;
  constexpr float LANE_LINE_MIN_DRAW_PROB = 0.05f;
  constexpr float LANE_LINE_WEAK_MIN_ALPHA = 0.45f;
  // Side Blind Zone Alert: the ego line on that side turns red (drawBlindSpot
  // adds the edge glow). 1 = ego-left, 2 = ego-right.
  const auto bsm_cs = (*s->sm)["carState"].getCarState();
  const bool bsm_side[3] = {false, bsm_cs.getLeftBlindspot(), bsm_cs.getRightBlindspot()};
  for (int i = 1; i <= 2; ++i) {
    const float prob = scene.lane_line_probs[i];
    if (prob < LANE_LINE_MIN_DRAW_PROB) {
      continue;
    }
    // Alpha carries confidence, capped at 0.85 rather than the old 0.7 -- at
    // 0.7 even a fully confident line let bright road surface through it.
    float a = std::clamp<float>(prob, 0.0f, 0.85f);
    if (prob < LANE_LINE_WEAK_PROB) {
      // ...but an orange line is a warning, and a warning that fades out is no
      // warning. Straight alpha put prob 0.10 at 10% opacity, which on screen
      // was indistinguishable from the sub-MIN_DRAW case of drawing nothing --
      // so the frames where the car can see least showed the least. Floor it.
      // Width still separates them (15 cm at 0.5 down to 11 cm at 0.1).
      a = std::max(a, LANE_LINE_WEAK_MIN_ALPHA);
      painter.setBrush(QColor::fromRgbF(1.0, 0.55, 0.0, a));   // orange
    } else {
      painter.setBrush(QColor::fromRgbF(0.0, 0.45, 1.0, a));   // blue
    }
    if (bsm_side[i]) {
      painter.setBrush(QColor::fromRgbF(0.92, 0.12, 0.12, std::max(a, 0.85f)));   // red: car in that blind zone
    }
    painter.drawPolygon(scene.lane_line_vertices[i].v, scene.lane_line_vertices[i].cnt);
  }

  // Road edges are hidden so only the lane we are in is outlined. These are
  // the two road *boundaries* (where the road meets kerb/sidewalk), not lane
  // lines, and they run out to the sides at a much wider angle than the ego
  // lane -- they were the pale lines still crossing the view after the lane
  // loop above was narrowed to indices 1..2. They looked white rather than red
  // because alpha is 1.0 - road_edge_stds, so an uncertain edge washes out
  // against a bright road surface.
  //
  // Display only: road edges are still computed in ui.cc and still feed the
  // curve fallback (lane_planner.py's road-edge tier). Restore by
  // un-commenting.
  // for (int i = 0; i < std::size(scene.road_edge_vertices); ++i) {
  //   painter.setBrush(QColor::fromRgbF(1.0, 0.0, 0.0, std::clamp<float>(1.0f - scene.road_edge_stds[i], 0.0f, 1.0f)));
  //   painter.drawPolygon(scene.road_edge_vertices[i].v, scene.road_edge_vertices[i].cnt);
  // }

  // 2) PATH: show a red warning path when the model predicts a deep turn.
  float future_yaw = 0.0f;
  const auto &orientation = (*s->sm)["modelV2"].getModelV2().getOrientation();
  if (orientation.getZ().size() > 16) {
    future_yaw = std::abs(orientation.getZ()[16]);  // roughly 2.5 seconds ahead
  }

  QLinearGradient bg(0, height(), 0, height() / 4);
  if (future_yaw >= 0.12f) {
    bg.setColorAt(0.00, QColor(255, 22, 22, 210));   // sharp-turn warning
    bg.setColorAt(0.55, QColor(255, 48, 25, 185));
    bg.setColorAt(1.00, QColor(255, 92, 30, 0));
  } else {
    bg.setColorAt(0.00, QColor(18, 164, 226, 190));   // bright teal (2026-11-25, on request; was green 55,235,72)
    bg.setColorAt(0.50, QColor(18, 164, 226, 160));
    bg.setColorAt(1.00, QColor(18, 164, 226, 0));     // fade out
  }

  painter.setBrush(bg);
  painter.drawPolygon(scene.track_vertices.v, scene.track_vertices.cnt);

  painter.restore();
}


// Lead marker: a rectangle outline around the lead car with the distance /
// speed / gap readout in a small pill inside the bottom edge (2026-11-24, on
// request; it replaced the red chevron and the big readout box under it).
// The outline colour carries the danger level drawHud works out: cyan safe,
// orange close, red too close, each a little thicker than the last.
void NvgWindow::drawLead(QPainter &painter, const cereal::ModelDataV2::LeadDataV3::Reader &lead_data,
                         const QPointF &vd, const QString &info_text, int danger) {
  // Box sized from the model's own distance and the same focal scale the
  // road is projected with (ZOOM / fx, see updateFrameMat), so it shrinks as
  // the car pulls away: a car is ~1.9 m wide and ~1.5 m tall, plus a margin.
  const float d_rel = std::max(lead_data.getX()[0], 1.0f);
  const float zoom = uiState()->wide_camera ? ZOOM * 0.5f : ZOOM;
  const float bw = std::clamp(zoom * 2.4f / d_rel, 90.0f, 760.0f);
  const float bh = std::clamp(zoom * 1.9f / d_rel, 70.0f, 600.0f);
  // vd is the lead's rear projected a little above the road (ui.cc), where
  // the old chevron's tip sat; the car's wheels are a fifth of the box below.
  const float cx = std::clamp((float)vd.x(), bw / 2, width() - bw / 2);
  const float bottom = std::fmin(height() - 8.0f, (float)vd.y() + bh * 0.2f);
  const float top = bottom - bh;
  const float left = cx - bw / 2, right = cx + bw / 2;

  static const QColor kColors[3] = {QColor(0, 220, 230), QColor(255, 150, 0), QColor(255, 45, 45)};
  // 30% over the first 7 / 8 / 10, which read too thin on the road.
  static const int kWidths[3] = {9, 10, 13};
  danger = std::clamp(danger, 0, 2);

  // A full rectangle outline (2026-11-24, on request; it was four corner
  // brackets), small rounded corners only so the thick stroke's joins stay
  // clean.
  painter.save();
  painter.setBrush(Qt::NoBrush);
  painter.setPen(QPen(kColors[danger], kWidths[danger], Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  painter.drawRoundedRect(QRectF(left, top, right - left, bottom - top), 6, 6);

  if (!info_text.isEmpty()) {
    // Centred on the box, and one fixed size whatever the distance (on
    // request): the font never scales with the box, so near and far leads
    // read the same. A far lead's box can be narrower than the pill; it then
    // stays centred and reaches past both sides equally.
    //
    // Solid dark green under white text: about 5:1 contrast on its own, so it
    // reads over a bright sky, the dark car body or the green path alike. A
    // thin white rim keeps its edge visible where it sits on that green path.
    // 40 px with its padding: 30% over the 31 / 36 / 13 it had (on request).
    configFont(painter, "Open Sans", 40, "Bold");
    QFontMetrics metrics(painter.font());
    const int pill_w = metrics.horizontalAdvance(info_text) + 47;
    const int pill_h = metrics.height() + 17;
    QRect pill(static_cast<int>(cx - pill_w / 2.0f), static_cast<int>((top + bottom) / 2.0f - pill_h / 2.0f),
               pill_w, pill_h);
    pill.moveLeft(std::clamp(pill.left(), 12, std::max(12, width() - pill.width() - 12)));

    painter.setPen(QPen(QColor(255, 255, 255, 200), 2));
    painter.setBrush(QColor(0, 125, 60, 235));
    painter.drawRoundedRect(pill, pill_h / 2.0, pill_h / 2.0);
    painter.setPen(QColor(255, 255, 255));
    painter.drawText(pill, Qt::AlignCenter, info_text);
  }
  painter.restore();
}

void NvgWindow::paintGL() {
}

void NvgWindow::paintEvent(QPaintEvent *event) {
  paint_profile::begin();
  QPainter p;
  p.begin(this);

  p.beginNativePainting();
  CameraViewWidget::paintGL();
  p.endNativePainting();
  paint_profile::mark(paint_profile::CAMERA);

  UIState *s = uiState();
  if (s->worldObjectsVisible()) {
    drawHud(p);
  }

  p.end();
  paint_profile::mark(paint_profile::PAINTER_END);
  paint_profile::paint_done();

  double cur_draw_t = millis_since_boot();
  double dt = cur_draw_t - prev_draw_t;
  double fps = fps_filter.update(1. / dt * 1000);
  if (fps < 15 && cur_draw_t - last_slow_frame_log_t >= 5000.) {
    LOGW("slow frame rate: %.2f fps", fps);
    last_slow_frame_log_t = cur_draw_t;
  }
  prev_draw_t = cur_draw_t;
}

void NvgWindow::showEvent(QShowEvent *event) {
  CameraViewWidget::showEvent(event);

  auto now = millis_since_boot();
  if(now - last_update_params > 1000*5) {
    last_update_params = now;
    ui_update_params(uiState());
  }

  prev_draw_t = millis_since_boot();
}

// Per-font tables for the text caches below, found by QFont compare like
// textRectsFor. Deliberately leaked statics, for the same reason.
template <typename V>
struct FontTable {
  QFont font;
  QHash<QString, V> map;
};

template <typename V>
static QHash<QString, V> &fontTable(std::deque<FontTable<V>> *tables, const QFont &font) {
  for (FontTable<V> &t : *tables) {
    if (t.font == font) return t.map;
  }
  tables->push_back({font, {}});
  return tables->back().map;
}

template <typename V, typename Make>
static const V &cachedFor(std::deque<FontTable<V>> *tables, const QFont &font,
                          const QString &key, Make make) {
  QHash<QString, V> &map = fontTable(tables, font);
  auto it = map.find(key);
  if (it == map.end()) {
    if (map.size() >= TEXT_RECT_CACHE_MAX) map.clear();
    it = map.insert(key, make());
  }
  return it.value();
}

// QPainter::drawText itemises and shapes the string (font fallback for Hangul,
// HarfBuzz) on every call. Shape each (font, text) once into glyph runs whose
// baseline sits at y = 0 and replay them; the glyphs, positions and pen are the
// same ones drawText(QPointF) produces, so nothing moves (0 px difference on
// the EON, every HUD font and string, 2026-11-27).
struct ShapedText {
  QList<QGlyphRun> runs;
  qreal ascent = 0;
};

static const ShapedText &shapedText(QPainter &p, const QString &text) {
  static auto *tables = new std::deque<FontTable<ShapedText>>;
  return cachedFor(tables, p.font(), text, [&] {
    ShapedText s;
    QTextLayout layout(text, p.font(), p.device());
    QTextOption opt;
    opt.setWrapMode(QTextOption::NoWrap);
    layout.setTextOption(opt);
    layout.beginLayout();
    QTextLine line = layout.createLine();
    if (line.isValid()) {
      line.setLineWidth(1e6);
      line.setPosition(QPointF(0, -line.ascent()));
      s.ascent = line.ascent();
    }
    layout.endLayout();
    s.runs = layout.glyphRuns();
    return s;
  });
}

// drawText(QPointF baseline, text), from the cache.
static void drawTextRuns(QPainter &p, const QPointF &baseline, const QString &text) {
  for (const QGlyphRun &run : shapedText(p, text).runs) {
    p.drawGlyphRun(baseline, run);
  }
}

// The live readouts -- the turn-info box (guidance, camera label, ETA,
// distance), the NDA road / event badge and the wheel-angle badge -- change
// value every few frames, so they are measured and drawn fresh each paint
// with plain QPainter / QFontMetrics calls rather than through the caches
// above (2026-11-27, on request).

// QRect::moveCenter rounds to an integer centre, and how far it rounds
// (0 or 0.5 px) depends on the parity of the glyph bounding box's width --
// consistent for any one string, but a single narrow glyph (e.g. "0") and a
// wider one (e.g. "40") drawn at the same x can land on opposite sides of
// that 0.5 px line. Each individually reads as "centred", but stacked next
// to each other (the cruise/current-speed/apply panel) the mismatch shows
// as one number looking off-centre relative to the others. Centring with
// float math instead removes the parity dependency, so every string lands
// on the exact same subpixel point regardless of its own width.
static void drawCenteredText(QPainter &p, int x, int y, const QString &text) {
  static auto *tables = new std::deque<FontTextRects>;
  const QRect real_rect = cachedTextRect(textRectsFor(tables, p.font()), text, [&] {
    QFontMetrics fm(p.font());
    QRect init_rect = fm.boundingRect(text);
    return fm.boundingRect(init_rect, 0, text);
  });
  const qreal draw_x = x - real_rect.width() / 2.0;
  drawTextRuns(p, QPointF(draw_x, y), text);
}

void NvgWindow::drawText(QPainter &p, int x, int y, const QString &text, int alpha) {
  p.setPen(QColor(0xff, 0xff, 0xff, alpha));
  drawCenteredText(p, x, y, text);
}

void NvgWindow::drawTextWithColor(QPainter &p, int x, int y, const QString &text, QColor& color) {
  p.setPen(color);
  drawCenteredText(p, x, y, text);
}

void NvgWindow::drawIcon(QPainter &p, int x, int y, QPixmap &img, QBrush bg, float opacity) {
  p.setPen(Qt::NoPen);
  p.setBrush(bg);
  p.drawEllipse(x - radius / 2, y - radius / 2, radius, radius);
  p.setOpacity(opacity);
  p.drawPixmap(x - img_size / 2, y - img_size / 2, img_size, img_size, img);
}

void NvgWindow::drawText2(QPainter &p, int x, int y, int flags, const QString &text, const QColor& color) {
  static auto *tables = new std::deque<FontTextRects>;
  const QRect rect = cachedTextRect(textRectsFor(tables, p.font()), text, [&] {
    QFontMetrics fm(p.font());
    QRect r = fm.boundingRect(text);
    r.adjust(-1, -1, 1, 1);
    return r;
  });
  p.setPen(color);
  p.drawText(QRect(x, y, rect.width()+1, rect.height()), flags, text);
}

void NvgWindow::drawHud(QPainter &p) {

  p.setRenderHint(QPainter::Antialiasing);
  p.setPen(Qt::NoPen);
  p.setOpacity(1.);

  // Header gradient
  QLinearGradient bg(0, header_h - (header_h / 2.5), 0, header_h);
  bg.setColorAt(0, QColor::fromRgbF(0, 0, 0, 0.45));
  bg.setColorAt(1, QColor::fromRgbF(0, 0, 0, 0));
  p.fillRect(0, 0, width(), header_h, bg);

  // Wall-clock timestamp, top-left -- lets a screenshot be matched back to
  // its exact rlog frame during later log analysis. Fixed at KST (UTC+9)
  // via toOffsetFromUtc() rather than trusting the device's own system
  // timezone setting, so this stays correct even if that's misconfigured.
  // The text only changes once a second, so cache the formatted string and
  // the QFont (configFont() rebuilds a QFont by family-name lookup on every
  // call) instead of paying that cost on every ~20Hz repaint.
  {
    static QFont ts_font = [] {
      QFont f("Open Sans");
      f.setPixelSize(40);
      f.setStyleName("Bold");
      return f;
    }();
    static QString cached_ts;
    static qint64 cached_sec = -1;
    const qint64 sec = QDateTime::currentSecsSinceEpoch();
    if (sec != cached_sec) {
      cached_sec = sec;
      const QDateTime kst = QDateTime::currentDateTimeUtc().toOffsetFromUtc(9 * 3600);
      cached_ts = kst.toString("yyyy-MM-dd HH:mm:ss");
    }
    p.setFont(ts_font);
    p.setPen(QColor(255, 255, 255, 220));
    p.drawText(bdr_s, 55, cached_ts);
  }
  // Where the CPU / LatA line starts: just right of the clock, on its
  // baseline (2026-11-24, on request; it used to run along the bottom edge).
  // Measured from an all-8s template so the line never shifts as the time
  // ticks.
  static const int info_x = [] {
    QFont f("Open Sans");
    f.setPixelSize(40);
    f.setStyleName("Bold");
    return bdr_s + QFontMetrics(f).horizontalAdvance("8888-88-88 88:88:88") + 30;
  }();

  UIState *s = uiState();

  const SubMaster &sm = *(s->sm);
  paint_profile::mark(paint_profile::HUD_HEAD);

  drawLaneLines(p, s);
  paint_profile::mark(paint_profile::LANES);

  auto leads = sm["modelV2"].getModelV2().getLeadsV3();
  const auto lead_one = sm["radarState"].getRadarState().getLeadOne();
  const auto car_state = sm["carState"].getCarState();
  const auto controls_state = sm["controlsState"].getControlsState();
  QString lead_info;
  if (lead_one.getStatus()) {
    const float v_ego = std::max(car_state.getVEgo(), 0.0f);
    const float d_rel = std::max(lead_one.getDRel(), 0.0f);
    const float v_lead = std::max(lead_one.getVLead(), 0.0f);
    if (v_ego > 1.0f) {
      const float time_gap = d_rel / v_ego;
      lead_info.sprintf("%.0f meters | %.0f km/h | %.2f s",
                        d_rel, v_lead * MS_TO_KPH, time_gap);
    } else {
      lead_info.sprintf("%.0f meters | %.0f km/h | -- s",
                        d_rel, v_lead * MS_TO_KPH);
    }
  }
  // Danger level for the lead's corner colour: 0 cyan, 1 orange, 2 red.
  // Two measures, whichever is worse:
  //  - time gap (distance / own speed): under 1.2 s orange, under 0.8 s red.
  //    1.2 rather than the textbook 2 s because the planner itself follows at
  //    about TR 1.45 -- a stricter line would paint normal following orange;
  //  - time to collision while closing in: under 4 s orange, under 2.5 s red,
  //    so a lead braking hard turns the box before the gap itself shrinks.
  // Near standstill (< 1 m/s) queueing close is normal: orange only inside
  // 2 m. A drop to a safer colour must hold 0.5 s, so the colour does not
  // flicker on a threshold; a rise shows at once.
  int lead_danger = 0;
  {
    static int shown_level = 0;
    static double hold_since = 0;
    int raw = 0;
    bool have = false;
    float d = 0.0f, v_lead = 0.0f;
    if (lead_one.getStatus()) {
      d = lead_one.getDRel();
      v_lead = lead_one.getVLead();
      have = true;
    } else if (leads[0].getProb() > .5) {
      d = leads[0].getX()[0];
      v_lead = leads[0].getV()[0];
      have = true;
    }
    if (have) {
      const float v_ego = std::max(car_state.getVEgo(), 0.0f);
      d = std::max(d, 0.0f);
      const float closing = v_ego - v_lead;
      const float ttc = closing > 0.5f ? d / closing : 1e3f;
      if (v_ego > 1.0f) {
        const float gap = d / v_ego;
        if (gap < 0.8f || ttc < 2.5f) raw = 2;
        else if (gap < 1.2f || ttc < 4.0f) raw = 1;
      } else if (d < 2.0f) {
        raw = 1;
      }
    }
    const double now = millis_since_boot();
    if (raw >= shown_level || now - hold_since >= 500.0) {
      shown_level = raw;
      hold_since = now;
    }
    lead_danger = shown_level;
  }

  if (leads[0].getProb() > .5) {
    drawLead(p, leads[0], s->scene.lead_vertices[0], lead_info, lead_danger);
  }
  if (leads[1].getProb() > .5 && (std::abs(leads[1].getX()[0] - leads[0].getX()[0]) > 3.0)) {
    drawLead(p, leads[1], s->scene.lead_vertices[1]);
  }

  paint_profile::mark(paint_profile::LEADS);

  //drawMaxSpeed(p);
  drawSpeed(p);
  paint_profile::mark(paint_profile::SPEED);
  drawSpeedLimit(p);
  paint_profile::mark(paint_profile::SPEED_LIMIT);
  drawTurnSignals(p);
  paint_profile::mark(paint_profile::TURN_SIGNALS);
  drawTurnInfo(p);
  paint_profile::mark(paint_profile::TURN_INFO);
  //drawGpsStatus(p);

  if(s->show_debug && width() > 1200)
    drawDebugText(p);

  const auto device_state = sm["deviceState"].getDeviceState();
  //const auto car_control = sm["carControl"].getCarControl();
  //const auto live_params = sm["liveParameters"].getLiveParameters();
  //const auto live_torque_params = sm["liveTorqueParameters"].getLiveTorqueParameters();
  //const auto torque_state = controls_state.getLateralControlState().getTorqueState();

  //QColor orangeColor = QColor(52, 197, 66, 255);

  // Per core, not an average. One mean number is a value no core actually
  // has here: rtshield spins on the last core at FIFO 1 purely to keep it out
  // of idle, so it reads 100% for every healthy drive while the others sit
  // well below -- and averaging the four hid exactly the imbalance this line
  // is being read for. Cores are numbered from 1 to match how they read on
  // screen. Memory usage is gone with the average; it was never the number
  // anyone came to this line for.
  const auto cpu_usage_list = device_state.getCpuUsagePercent();
  constexpr int MAX_CPUS = 8;
  int cpus[MAX_CPUS] = {};
  const int n_cpus = std::min((int)cpu_usage_list.size(), MAX_CPUS);
  for (int i = 0; i < n_cpus; i++) {
    cpus[i] = cpu_usage_list[i];
  }

  // Nothing on this line moves at repaint rate: the core usages come from
  // deviceState at 2 Hz, and the rest are tuning values that hold still for
  // long stretches. Reformat only when one of them actually changes, keeping
  // the last string otherwise. This does not avoid the layout pass in
  // drawText -- that is unavoidable for a string drawn without measuring --
  // so it saves the formatting alone.
  const float info_values[3] = {
    controls_state.getLatAccelFactor(),
    controls_state.getFriction(),
    controls_state.getSteerRatio(),
  };
  // The clock's own size as the ceiling, so the two read as one header line,
  // and the floor below which it stops being readable at arm's length.
  constexpr int INFO_FONT_MAX = 40;
  constexpr int INFO_FONT_MIN = 24;
  constexpr int INFO_MARGIN = 20;
  static QString infoText;
  static int infoFontSize = INFO_FONT_MAX;
  static float last_values[3] = {};
  static int last_cpus[MAX_CPUS] = {};
  static int last_n_cpus = -1;
  if (infoText.isEmpty() || n_cpus != last_n_cpus ||
      !std::equal(cpus, cpus + n_cpus, last_cpus) ||
      !std::equal(std::begin(info_values), std::end(info_values), std::begin(last_values))) {
    std::copy(std::begin(info_values), std::end(info_values), std::begin(last_values));
    std::copy(cpus, cpus + n_cpus, last_cpus);
    last_n_cpus = n_cpus;

    infoText.clear();
    QString part;
    for (int i = 0; i < n_cpus; i++) {
      part.sprintf("CPU%d(%d%%) ", i + 1, cpus[i]);
      infoText += part;
    }
    // MIN_TR and DF_MOD were dropped from this line on request.
    part.sprintf("(LatA:%.3f,Fri:%.3f) SR(%.2f)",
                    info_values[0],
                    info_values[1],
                    info_values[2]
                    );
    infoText += part;

    // Four cores spelled out is a far longer line than the single average it
    // replaces -- long enough to run off the right edge at INFO_FONT_MAX -- so
    // the size is fitted to the width rather than fixed. Text advance is close
    // enough to linear in pixel size that one measurement at the maximum gives
    // the answer directly, and integer division rounds toward fitting. Done
    // here rather than per repaint: it is only worth measuring when the string
    // it measures has changed.
    configFont(p, "Open Sans", INFO_FONT_MAX, "Regular");
    const int avail = rect().width() - INFO_MARGIN - info_x;
    const int full_w = QFontMetrics(p.font()).horizontalAdvance(infoText);
    infoFontSize = (full_w > avail && full_w > 0)
                     ? std::max(INFO_FONT_MIN, INFO_FONT_MAX * avail / full_w)
                     : INFO_FONT_MAX;
    // The estimate treats advance as linear in pixel size, which is close but
    // not exact -- hinting and integer metrics move it a pixel or two either
    // way, and with three-digit percentages on every core the fit lands within
    // a few pixels of the edge. Confirm it, and step down if it does not fit,
    // which from a linear estimate is one step at most.
    while (infoFontSize > INFO_FONT_MIN) {
      configFont(p, "Open Sans", infoFontSize, "Regular");
      if (QFontMetrics(p.font()).horizontalAdvance(infoText) <= avail) break;
      infoFontSize--;
    }
  }


  // info
  configFont(p, "Open Sans", infoFontSize, "Regular");
  p.setPen(QColor(0, 255, 0, 255));
  p.drawText(info_x, 55, infoText);
  paint_profile::mark(paint_profile::INFO_LINE);


  drawBottomIcons(p);
  paint_profile::mark(paint_profile::BOTTOM_ICONS);
  drawThermal(p);   // after drawBottomIcons: placed off its 페달 신호 tile
  paint_profile::mark(paint_profile::THERMAL);
  drawRouteMap(p);
  // Last, over everything (2026-12-05, on request): drawn before the turn
  // box and the route map, the right side's glow and car marker sat under
  // them and barely showed.
  drawBlindSpot(p);
}

// Shared green -> amber -> red scale for the on-screen gauges. t = 0 is
// green (plenty of headroom), t = 1 red (at the limit). The confidence
// gauge reads the other way round -- more is better there -- so it passes
// 1 - dProb and lands on the same palette.
static QColor gaugeColor(float t) {
  t = std::clamp(t, 0.0f, 1.0f);
  const QColor safe(90, 200, 110), mid(230, 165, 40), danger(230, 55, 55);
  const QColor &a = (t < 0.5f) ? safe : mid;
  const QColor &b = (t < 0.5f) ? mid : danger;
  const float u = (t < 0.5f) ? (t / 0.5f) : ((t - 0.5f) / 0.5f);
  return QColor(a.red() + (b.red() - a.red()) * u,
                a.green() + (b.green() - a.green()) * u,
                a.blue() + (b.blue() - a.blue()) * u);
}

// Steering-effort gauge. The bowed bar is a fixed track; a coloured gauge
// fills out of its centre toward the side openpilot is steering to, its
// length proportional to how much of the available steering command is in
// use and its colour running green -> amber -> red as that approaches
// saturation. So a full-left saturated command reads as a red bar filling
// the entire left half, and the driver sees both direction and how close
// the system is to running out of authority in one glance.
//
// The gauge is driven by carControl.actuators.steer, the same normalized
// command the STEER MAX gauge below scales to 0..300, so the two never
// disagree.
//
// Riding on top is a separate outline-only marker for lane centring: where
// the car actually sits between the model's two lane lines, so a drift left
// or right is visible alongside the steering effort. The two answer
// different questions -- the gauge is what openpilot is DOING, the marker is
// where the car IS -- so they are deliberately kept as distinct shapes
// rather than folded into one indicator, which is what made the previous
// single marker ambiguous.
void NvgWindow::drawSteerGauge(QPainter &p, int cx, int cy, int w) {
  // Every vertical dimension here, and everything drawn inside the track, is
  // 30% over the sizes this gauge started at (12 / 46 / 30 / 40x30 / 32 / 8).
  // Scaled as a set so the gauge, the neutral reference and the lane marker
  // keep their proportions inside the thicker bar rather than one of them
  // being swallowed by it.
  constexpr int BOW = 16;      // how much the bar bows up in the middle
  constexpr int BAR_W = 60;    // track stroke width
  constexpr int GAUGE_W = 39;  // gauge stroke width, inset inside the track
  constexpr int REF_W = 52, REF_H = 39;
  constexpr int MARK = 42;     // lane-centring marker box size
  constexpr int MARK_PEN = 10; // marker outline thickness
  // Mirrors lane_planner.py CAMERA_OFFSET. The camera does not sit on the
  // car's centreline, so raw lane lines carry a constant lateral bias.
  constexpr float CAMERA_OFFSET_UI = -0.070f;

  const SubMaster &sm = *(uiState()->sm);
  const auto car_state = sm["carState"].getCarState();
  const auto car_control = sm["carControl"].getCarControl();

  // Positive = LEFT, matching this fork's steeringAngleDeg convention (see
  // reference-sign-conventions) -- actuators.steer is commanded in the same
  // frame, so positive fills toward the bar's left end.
  const float steer_cmd = std::clamp(car_control.getActuators().getSteer(), -1.0f, 1.0f);
  // Hands on the wheel means the driver is steering, not openpilot, and the
  // command still being published is being overridden. Show nothing rather
  // than an animated gauge implying the system is driving the corner.
  const bool active = car_control.getLatActive() && !car_state.getSteeringPressed();

  // Smooth so the gauge glides instead of chattering frame to frame. Held
  // hard at neutral while inactive, so grabbing the wheel stops all motion
  // immediately instead of animating down.
  static float steer_shown = 0.0f;
  if (active) {
    steer_shown += (steer_cmd - steer_shown) * 0.18f;
  } else {
    steer_shown = 0.0f;
  }

  // Lane centring: -1 = hard left of the lane, +1 = hard right. Read from
  // the model's own lane lines, the same y values lane_planner blends.
  bool lane_valid = false;
  float lane_offset = 0.0f;
  const auto lls = sm["modelV2"].getModelV2().getLaneLines();
  const auto probs = sm["modelV2"].getModelV2().getLaneLineProbs();
  if (lls.size() >= 4 && probs.size() >= 4) {
    const auto ly = lls[1].getY();
    const auto ry = lls[2].getY();
    if (ly.size() > 0 && ry.size() > 0) {
      const float left = ly[0], right = ry[0];
      const float lane_w = right - left;
      if (probs[1] > 0.3f && probs[2] > 0.3f && lane_w > 2.0f && lane_w < 4.5f) {
        // modelV2 y is +right, so a positive lane centre means the lane sits
        // to the right of the car -- the car is left of centre. Flip the sign
        // so the marker travels the way the car does.
        const float centre = (left + right) / 2.0f + CAMERA_OFFSET_UI;
        lane_offset = std::clamp(-centre / (lane_w / 2.0f), -1.0f, 1.0f);
        lane_valid = true;
      }
    }
  }
  static float lane_shown = 0.0f;
  lane_shown += ((lane_valid ? lane_offset : 0.0f) - lane_shown) * 0.18f;

  const int half = w / 2;
  const int x0 = cx - half, x1 = cx + half;
  const int y_end = cy + BOW;

  // The track is a quadratic bezier, so the gauge has to follow it exactly
  // rather than being a straight rectangle. t = 0 is the left end, 1 the
  // right, 0.5 the centre.
  auto bar_point = [&](float t) {
    const float mt = 1.0f - t;
    return QPointF(mt * mt * x0 + 2.0f * mt * t * cx + t * t * x1,
                   mt * mt * y_end + 2.0f * mt * t * (cy - BOW) + t * t * y_end);
  };

  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  p.setOpacity(1.0);

  QPainterPath bar;
  bar.moveTo(x0, y_end);
  bar.quadTo(cx, cy - BOW, x1, y_end);
  p.strokePath(bar, QPen(QColor(255, 255, 255, active ? 210 : 110), BAR_W,
                         Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));

  const float ratio = std::abs(steer_shown);
  if (active && ratio > 0.01f) {
    // Positive (left) walks t down from the centre toward 0, negative
    // (right) up toward 1, reaching the very end at full saturation.
    const float t_end = 0.5f - 0.5f * steer_shown;
    constexpr int STEPS = 24;
    QPainterPath gauge;
    gauge.moveTo(bar_point(0.5f));
    for (int i = 1; i <= STEPS; i++) {
      gauge.lineTo(bar_point(0.5f + (t_end - 0.5f) * (float)i / STEPS));
    }
    p.strokePath(gauge, QPen(gaugeColor(ratio), GAUGE_W,
                             Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  }

  // Neutral reference at the centre, over the gauge so its round cap never
  // bulges past centre.
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(40, 44, 48, active ? 235 : 110));
  p.drawRoundedRect(QRectF(cx - REF_W / 2.0, cy - REF_H / 2.0, REF_W, REF_H), 5, 5);

  // Lane-centring marker, drawn last so it stays readable over the gauge.
  // Outline only -- no fill -- so the gauge colour and the black centre
  // reference both stay visible where it overlaps them, which is exactly
  // where the car is centred and the two shapes sit on top of each other.
  const QPointF mark_pt = bar_point((lane_shown + 1.0f) / 2.0f);
  p.setBrush(Qt::NoBrush);
  p.setPen(QPen(QColor(254, 32, 32, lane_valid ? 255 : 120), MARK_PEN,
                Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  p.drawRoundedRect(QRectF(mark_pt.x() - MARK / 2.0, mark_pt.y() - MARK / 2.0,
                           MARK, MARK), 7, 7);

  p.restore();
}

// Scene-understanding confidence gauge: a vertical white track with a ball
// that rises and shifts red -> amber -> green as lateralPlan.dProb climbs.
// dProb is the model's own published confidence in the lane geometry it is
// currently steering to (see lane_planner.py) -- the same quantity behind
// the dProb-based analysis used to size the fallback thresholds elsewhere
// in this file/repo, reused here as a general "how sure is it right now"
// readout rather than adding a second confidence source.
void NvgWindow::drawConfidenceGauge(QPainter &p, int cx, int top_y, int bottom_y) {
  // Sized 20% up from the original 28 / 44 / 257 so the ball's height reads at
  // a glance from the driver's seat rather than needing a look. The span grows
  // about its own centre, so the gauge stays centred on the same point and
  // still clears the temperature panel beside it (664..972 inside its
  // 652..976). Then 20% shorter (2026-12-04, on request): 0.5 * 1.2 * 0.8,
  // still about the same centre, y 745..991 on the 1880 x 1040 HUD (was
  // 715..1021).
  constexpr int TRACK_W = 41;   // 28 * 1.2 * 1.2
  constexpr int BALL_D = 64;    // 44 * 1.2 * 1.2
  constexpr int BALL_PEN = 10;  // black rim, drawn outside the fill
  const int mid = (top_y + bottom_y) / 2;
  const int half_span = (bottom_y - top_y) * 48 / 100;   // 0.5 * 1.2 * 0.8
  top_y = mid - half_span;
  bottom_y = mid + half_span;
  // Then moved down by a fifth of its own height and back up a tenth
  // (2026-12-04, on request): a tenth down in all, y 770..1015, never past
  // the HUD's bottom edge.
  const int shift = std::min((bottom_y - top_y) / 10, std::max(0, height() - bottom_y));
  top_y += shift;
  bottom_y += shift;

  const SubMaster &sm = *(uiState()->sm);
  const auto lp = sm["lateralPlan"].getLateralPlan();
  const float target = std::clamp(lp.getDProb(), 0.0f, 1.0f);

  // Smooth like the lane-alignment marker so the ball glides rather than
  // jumping every model frame.
  static float shown = 0.0f;
  shown += (target - shown) * 0.15f;

  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  p.setOpacity(1.0);

  // White track, matching the lane-alignment bar's look.
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(255, 255, 255, 90));
  p.drawRoundedRect(QRectF(cx - TRACK_W / 2.0, top_y, TRACK_W, bottom_y - top_y),
                    TRACK_W / 2.0, TRACK_W / 2.0);

  // Red -> amber -> green across the confidence range: the shared gauge
  // scale, inverted because here a high value is the good end.
  const QColor ball_color = gaugeColor(1.0f - shown);

  // Ball travels the track's inner extent so it never pokes past the
  // rounded caps at either end. Measured from the rim, not the fill, or the
  // outline is what pokes out instead.
  const float ball_r = (BALL_D + BALL_PEN) / 2.0f;
  const float travel_top = top_y + ball_r;
  const float travel_bottom = bottom_y - ball_r;
  const float ball_y = travel_bottom - shown * (travel_bottom - travel_top);

  // Black rim so the ball still reads as a distinct object where its colour
  // lands close to the track's own white or to a bright road surface behind.
  p.setPen(QPen(blackColor(255), BALL_PEN));
  p.setBrush(ball_color);
  p.drawEllipse(QPointF(cx, ball_y), BALL_D / 2.0, BALL_D / 2.0);
  p.setPen(Qt::NoPen);

  p.restore();
}

// Label for a TmapNda safety event. The codes are TmapNda's nSdiType scheme,
// passed through road_speed_limiter.py as roadLimitSpeed.camType (TmapNda
// translates Kakao's KNSafetyCode into the same numbers). Note 33 is wildlife,
// not school zone -- school zone is 20.
static constexpr int SPEED_BUMP_CAM_TYPE = 22;
// TmapNda sends a fixed 150 m once a bump's distance reaches 0 (just passed).
// It is not a real bump -- the same rule as SpeedBumpPlanner.PLACEHOLDER_DIST.
static constexpr int BUMP_PLACEHOLDER_DIST = 150;
static constexpr int PARKING_CAM_TYPE = 17;

// Distance (m) of the speed bump to show, or -1 for none. A bump is shown only
// while controlsd's SpeedBumpPlanner is approaching one, so TmapNda's late
// reports of a bump already passed (and its 150 m placeholder) never reach
// the screen. The number is TmapNda's own reported distance; when TmapNda has
// dropped the bump before reaching it, the planner's estimate stands in.
// road_speed_limiter publishes roadLimitSpeed at 20 Hz whether or not the
// phone is linked (a phone link loss clears its fields within 6 s). A message
// older than 1 s means the receiver itself has stopped, and SubMaster keeps
// handing out that last message: every NDA / ATC element checks this so none
// of them freezes on screen.
static bool ndaFresh(const SubMaster &sm) {
  return sm.rcv_frame("roadLimitSpeed") > 0 &&
         nanos_since_boot() - sm.rcv_time("roadLimitSpeed") <= 1000000000ULL;
}

static int shownBumpDist(const SubMaster &sm) {
  if (!ndaFresh(sm)) return -1;
  if (!sm["controlsState"].getControlsState().getSpeedBumpTracking()) return -1;
  auto nda = sm["roadLimitSpeed"].getRoadLimitSpeed();
  if (nda.getActive() <= 0) return -1;
  int d = nda.getBumpLeftDist();
  if (d <= 0 && nda.getCamType() == SPEED_BUMP_CAM_TYPE) d = nda.getCamLimitSpeedLeftDist();
  if (d <= 0 || d == BUMP_PLACEHOLDER_DIST) {
    d = (int)std::lround(sm["controlsState"].getControlsState().getSpeedBumpDist());
  }
  return std::max(0, d);
}

static QString ndaSafetyLabel(int cam_type) {
  switch (cam_type) {
    case 1: case 8: return "단속카메라";
    case 2: case 3: case 4: return "구간단속";
    case 6: return "신호단속";
    case 7: return "이동식카메라";
    case 9: return "버스전용";
    case 11: return "갓길감시";
    case 12: return "끼어들기";
    case 13: return "교통정보수집";
    case 15: return "과적단속";
    case 16: return "적재불량";
    case 17: return "주차단속";
    case 19: return "철길건널목";
    case 20: return "스쿨존";
    case 22: return "방지턱";
    case 25: return "휴게소";
    case 26: return "톨게이트";
    case 27: return "안개주의";
    case 29: return "사고다발";
    case 30: return "급커브";
    case 32: return "급경사";
    case 33: return "야생동물";
    // TmapNda's live incidents (IncidentRepository), not SDI codes.
    case 90: return "사고발생";
    case 91: return "공사중";
    case 92: return "재난발생";
    default: return "안전정보";
  }
}

// Right-hand column, laid out bottom up (2026-11-22, on request):
//   1. the turn-info box in carrot's corner (hud_renderer: right edge 10 px
//      off the screen edge, 300 tall), raised by INFO_CLEAR so the CPU / LatA
//      line along the bottom (baseline h - 15) stays readable. Narrowed from
//      carrot's 790 to 639 (x 1271..1910 on 1920 px) to leave room for the
//      half-length steering bar and the confidence gauge left of it;
//   2. the brake / ACC / auto-hold / LKAS status block above it, with the
//      confidence gauge beside its brake / auto-hold column;
//   3. the temperature panel above that.
// One function so drawRouteMap, drawBottomIcons and drawTurnInfo agree.
//
// 2026-11-24: the box is 699 wide (x 1171..1870 on the 1880 px HUD), taking
// the 60 px the bottom row gave up when the speed panel moved left, and it
// drops by BOTTOM_ROW_DROP now that the CPU line is no longer under it.
//
// Later on 2026-11-24 the thermal strip moved from above the status block to
// between it and the turn-info box (on request), so from the bottom up it is
// now: turn-info box, thermal strip, status block. The strip's height is a
// fixed THERMAL_H rather than measured from its fonts, so this function can
// place the block above it without drawing anything.
//
// 2026-12-02 (on request): the status block is gone, the strip and the traffic
// light moved over the 페달 신호 tile (drawThermal), the route map sits right
// on top of the box (drawRouteMap) and the box took the map's width and edges,
// x 1211..1859 on the 1880 px HUD.
//
// 2026-12-03 (on request): 300 -> 210 tall, the fonts unchanged; drawTurnInfo
// puts its text in three rows beside the turn icon instead of under it.
RightColumnLayout rightColumnLayout(int w, int h) {
  constexpr int BOX_H = (int)(210 * RIGHT_COLUMN_K + 0.5f);   // 242
  constexpr int INFO_CLEAR = 50 - BOTTOM_ROW_DROP;
  RightColumnLayout l;
  l.turn_box = QRect(w - RIGHT_COLUMN_MARGIN - RIGHT_COLUMN_W, h - 10 - BOX_H - INFO_CLEAR,
                     RIGHT_COLUMN_W, BOX_H);
  return l;
}

// 페달 상태 icons (design G, chosen 2026-11-25), standard shapes so they read
// without learning: Google Material Design arrow_upward / arrow_downward /
// keyboard_double_arrow_up outlines (24 x 24 grid, Apache 2.0) for 가속 /
// 감속 / BOOST, and the ISO 2575 brake tell-tale (!) for 브레이크. Vector
// shapes, so no asset files. Each fits a box s wide and tall centred on c.
// Hold is the AUTO HOLD tell-tale, (A): the brake symbol's ring and side arcs
// with an A in place of the (!) (2026-11-26, on request).
enum class PedalIcon { Accel, Decel, Brake, Boost, Hold };

static void drawPedalIcon(QPainter &p, QPointF c, float s, PedalIcon kind, const QColor &color) {
  static const QPointF ARROW_UP[] = {{4, 12}, {5.41, 13.41}, {11, 7.83}, {11, 20}, {13, 20},
                                     {13, 7.83}, {18.58, 13.42}, {20, 12}, {12, 4}};
  static const QPointF ARROW_DOWN[] = {{4, 12}, {5.41, 10.59}, {11, 16.17}, {11, 4}, {13, 4},
                                       {13, 16.17}, {18.58, 10.58}, {20, 12}, {12, 20}};
  static const QPointF DOUBLE_UP_LOW[] = {{6, 17.59}, {7.41, 19}, {12, 14.42}, {16.59, 19},
                                          {18, 17.59}, {12, 11.59}};
  static const QPointF DOUBLE_UP_HIGH[] = {{6, 11}, {7.41, 12.41}, {12, 7.83}, {16.59, 12.41},
                                           {18, 11}, {12, 5}};
  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  p.setOpacity(1.0);
  const float x = c.x(), y = c.y();

  auto material = [&](const QPointF *pts, int n) {
    QPolygonF poly;
    for (int i = 0; i < n; i++) {
      poly << QPointF(x + (pts[i].x() - 12) * s / 24, y + (pts[i].y() - 12) * s / 24);
    }
    p.setPen(Qt::NoPen);
    p.setBrush(color);
    p.drawPolygon(poly);
  };

  switch (kind) {
    case PedalIcon::Accel: material(ARROW_UP, 9); break;
    case PedalIcon::Decel: material(ARROW_DOWN, 9); break;
    case PedalIcon::Boost:
      material(DOUBLE_UP_LOW, 6);
      material(DOUBLE_UP_HIGH, 6);
      break;
    case PedalIcon::Brake:
    case PedalIcon::Hold: {
      // (!) / (A) -- a ring with an exclamation mark or an A between two side
      // arcs, at 0.8 of the box so its arcs sit as wide as the arrows' heads.
      const float h = s * 0.8f, r = h * 0.33f, pen = h * 0.10f;
      p.setPen(QPen(color, pen, Qt::SolidLine, Qt::RoundCap));
      p.setBrush(Qt::NoBrush);
      p.drawEllipse(QPointF(x, y), r, r);
      const float ra = h * 0.50f;
      const QRectF outer(x - ra, y - ra, 2 * ra, 2 * ra);
      p.drawArc(outer, 135 * 16, 90 * 16);    // left arc
      p.drawArc(outer, -45 * 16, 90 * 16);    // right arc
      if (kind == PedalIcon::Hold) {
        // A: two legs from an apex and a crossbar, in the ring's own stroke.
        const float ah = r * 0.58f, aw = r * 0.46f;
        QPainterPath a;
        a.moveTo(x - aw, y + ah);
        a.lineTo(x, y - ah);
        a.lineTo(x + aw, y + ah);
        a.moveTo(x - aw * 0.52f, y + ah * 0.22f);
        a.lineTo(x + aw * 0.52f, y + ah * 0.22f);
        p.setPen(QPen(color, pen * 0.9f, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.drawPath(a);
        break;
      }
      p.setPen(Qt::NoPen);
      p.setBrush(color);
      const float bw = h * 0.10f;
      p.drawRoundedRect(QRectF(x - bw / 2, y - r * 0.62f, bw, r * 0.80f), bw / 2, bw / 2);
      p.drawEllipse(QPointF(x, y + r * 0.50f), bw * 0.62f, bw * 0.62f);
      break;
    }
  }
  p.restore();
}

void NvgWindow::drawBottomIcons(QPainter &p) {
  paint_profile::sub_begin();
  const SubMaster &sm = *(uiState()->sm);
  auto car_state = sm["carState"].getCarState();
  auto car_control = sm["carControl"].getCarControl();
  auto controls_state = sm["controlsState"].getControlsState();
  const bool stop_accel_boost_active = controls_state.getStopAccelBoostActive();

  // 하단 원형 2줄 시작점
  const int icon_start_x = 600;
  const int icon_step = radius + 50;
  const int row_gap = 25;

  // Keep the inter-row gap at half of its former 50 px value.
  int x = icon_start_x;
  const int y1 = rect().bottom() - footer_h / 2 - 10 + BOTTOM_ROW_DROP;
  const int y2 = y1 - radius - row_gap;

  // Wheel then steering bar, both on the upper row. The wheel is placed off
  // the speed panel's real right edge (drawSpeed publishes it, and it runs
  // first in paintGL) rather than off a column index -- at column 0 it
  // overlapped that panel. The bar takes whatever is left up to the row's
  // original right end, so it narrows instead of anything else moving.
  // The wheel and the bar sit two fifths of the row pitch below the upper row
  // -- a further 20% of the pitch down from the one fifth they started at, to
  // clear the tile rows above them. Expressed against the pitch rather than as
  // a pixel count so it keeps its proportion if radius or row_gap change.
  const int row_drop = (y1 - y2) * 2 / 5;
  // The bar alone then drops a further tenth of the pitch (on request); the
  // wheel stays on wheel_row_cy, the line both used to share.
  const int wheel_row_cy = y2 + row_drop;
  // The bar's centre line is the wheel's own centre (wheel_cy below, 865 on
  // 1080 px), so the two read as one unit. It used to sit 7 px higher.
  const int bar_cy = wheel_row_cy + (y1 - y2) * 3 / 20;

  constexpr int WHEEL_GAP = 22;
  // The wheel is the one tile that is not part of a grid of equals -- it sits
  // alone against the steering bar -- so it is sized 20% over the shared tile
  // diameter to read at a glance without disturbing any of the others. Its
  // own diameter, not `radius`, drives the anchors below, so the WHEEL_GAP
  // clearances hold at the new size and only the bar gives up the width.
  // 2026-12-04, on request: the wheel (disc and icon) another 10% larger,
  // 139 -> 152. The angle badge under it keeps its place (wheel_base_d), so it
  // still ends 10 px off the HUD's bottom; the disc comes 7 px nearer to it.
  const int wheel_base_d = radius * 6 / 5;   // 116 -> 139
  const int wheel_d = wheel_base_d * 11 / 10;
  // drawSteerGauge strokes the bar with a round cap, so the ink reaches half
  // the stroke width past the path's endpoint. Measure the gap from that
  // visual edge: at a 16 px gap measured from the endpoint the cap actually
  // overlapped the wheel by 7 px.
  constexpr int BAR_CAP = 60 / 2;   // BAR_W / 2 in drawSteerGauge
  // The bar and the gauge after it keep clear of the turn-info box always, not
  // only while the box shows, so nothing changes length mid-drive.
  constexpr int GAUGE_GAP = 22;
  constexpr int GAUGE_HALF_W = (64 + 10) / 2;   // BALL_D + BALL_PEN in drawConfidenceGauge
  // 20 until the box narrowed by 40 px on its left (2026-12-02): widened by the
  // same 40 so the bar and the gauge keep their place and length.
  constexpr int GAUGE_BOX_GAP = 60;
  // 2026-12-05, on request: the wheel and its angle badge moved left, to
  // WHEEL_GAP right of the speed-limit board (the group's drawn right edge,
  // speed_panel_right_), instead of the group's pre-shrink edge
  // (x 472). The wider of the disc and the badge sets the gap.
  configFont(p, "Open Sans", 43, "Bold");   // the angle badge's font, below
  const int angle_badge_w = QFontMetrics(p.font()).horizontalAdvance("-888°") + 38;
  const int wheel_unit_w = std::max(wheel_d, angle_badge_w);
  const int wheel_cx = (speed_panel_right_ > 0
                        ? speed_panel_right_ + WHEEL_GAP + wheel_unit_w / 2
                        : icon_start_x);
  const int bar_left = wheel_cx + wheel_d / 2 + WHEEL_GAP + BAR_CAP;
  // Half the length the bar had before the turn-info box arrived (on request,
  // 2026-11-22): its right cap centre was at the end of the icon row (1488 on
  // 1920 px), 725 px from bar_left; now 362, ink 733..1155. Still starting
  // WHEEL_GAP right of the wheel. Capped so the gauge after it stays
  // GAUGE_BOX_GAP clear of the turn-info box, which rightColumnLayout narrows
  // to make exactly this room (both land on 1125 at the current sizes).
  const int bar_right_orig = icon_start_x + (icon_step * 5) + radius / 2;
  const int bar_right_max = rightColumnLayout(width(), height()).turn_box.left()
                            - GAUGE_BOX_GAP - 2 * GAUGE_HALF_W - GAUGE_GAP - BAR_CAP;
  const int bar_right = std::min(bar_left + (bar_right_orig - bar_left) / 2, bar_right_max);
  // Both hidden by the Community toggle ShowSteerGauges (2026-11-28, on
  // request); everything else keeps its place either way.
  const bool show_steer_gauges = uiState()->show_steer_gauges;
  if (show_steer_gauges && bar_right > bar_left) {
    drawSteerGauge(p, (bar_left + bar_right) / 2, bar_cy, bar_right - bar_left);
  }

  // Confidence gauge right of the steering bar, centred on the wheel's line,
  // with the extent it had in the bottom icon rows (y2 - radius/2 ..
  // y1 + radius/2, drawn 1.2x about its centre).
  if (show_steer_gauges) {
    const int half = ((y1 + radius / 2) - (y2 - radius / 2)) / 2;
    drawConfidenceGauge(p, bar_right + BAR_CAP + GAUGE_GAP + GAUGE_HALF_W, bar_cy - half, bar_cy + half);
  }
  paint_profile::sub_mark(paint_profile::BI_GAUGES);

  // The old shared str / str2 / textColor / cur_speed scratch locals are gone:
  // every tile now builds its own strings and colour. The commented-out blocks
  // below still reference them, so restoring one means declaring them again.

  /*
  // Previous steering-angle display (kept for easy restoration).
  float steer_angle = car_state.getSteeringAngleDeg();
  float desire_angle = car_control.getActuators().getSteeringAngleDeg();

  p.setPen(Qt::NoPen);
  p.setBrush(blackColor(200));
  p.drawEllipse(x - radius / 2, y1 - radius / 2, radius, radius);

  float textSize = 48.f;
  textColor = QColor(255, 255, 255, 200);

  str.sprintf("%.0f°", steer_angle);
  configFont(p, "Open Sans", textSize, "Bold");
  textColor = QColor(255, 255, 255, 200);
  drawTextWithColor(p, x, y1 - 20, str, textColor);

  str2.sprintf("%.0f°", desire_angle);
  configFont(p, "Open Sans", textSize, "Bold");
  textColor = QColor(155, 255, 155, 200);
  drawTextWithColor(p, x, y1 + 50, str2, textColor);
  p.setOpacity(1.0);
  */

  // 1. PEDAL MAX -- value only; the tile is drawn with the right-hand status
  // block below, left of PEDAL LEVEL and at that block's size.
  // GM CarController clips the command sent to the comma pedal to 0.00..0.85.
  // actuatorsOutput.gas is the post-controller value that matches the CAN output.
  constexpr float comma_pedal_min = 0.0f;
  constexpr float comma_pedal_max = 0.85f;
  const float comma_pedal = std::clamp(car_control.getActuatorsOutput().getGas(),
                                        comma_pedal_min, comma_pedal_max);
  const float comma_pedal_ratio = (comma_pedal - comma_pedal_min) /
                                  (comma_pedal_max - comma_pedal_min);

  // 조향 신호 -- the steering torque actually sent to the EPS, 0..STEER_MAX
  // (300). It is actuatorsOutput, after the driver-override and rate limits,
  // so with a hand on the wheel it can read below the steering bar, which
  // shows the controller's request. Drawn as a ring tile beside 페달 상태.
  constexpr int STEER_MAX_COUNTS = 300;
  const float steer_ratio = std::min(1.0f, std::abs(car_control.getActuatorsOutput().getSteer()));
  const int steer_torque = static_cast<int>(std::lround(steer_ratio * STEER_MAX_COUNTS));

  // 2. VISION DIST -- hidden, kept for easy restoration.
  // The shared textSize local that used to live here is gone with the tiles
  // that read it (TR, PEDAL STATUS); those now size their own text.
  /*
  float textSize = 48.f;
  x = icon_start_x + (icon_step * 4);

  p.setPen(Qt::NoPen);
  p.setBrush(blackColor(200));
  p.drawEllipse(x - radius / 2, y2 - radius / 2, radius, radius);

  textColor = QColor(255, 255, 255, 200);

  auto lead_vision = sm["modelV2"].getModelV2().getLeadsV3()[0];
  float vision_dist = lead_vision.getProb() > .5 ? (lead_vision.getX()[0] - 1.5) : 0;
  //float vision_second = vision_dist / cur_speed;    // [거리 / 속력]

  // Orange Color if less than 15ｍ / Red Color if less than 5ｍ
  if (lead_vision.getProb()) {
    if (vision_dist < 15) {
      textColor = QColor(255, 127, 0, 200);
    } else if (vision_dist < 5) {
      textColor = QColor(255, 0, 0, 200);
    } else {
      textColor = QColor(120, 255, 120, 200);
    }
    str.sprintf("%.1f", vision_dist);
  } else {
    str = "──";
  }

  configFont(p, "Open Sans", 27, "Bold");
  drawText(p, x, y2-14, "DIST", 200);

  configFont(p, "Open Sans", textSize, "Bold");
  drawTextWithColor(p, x, y2+35, str, textColor);
  p.setOpacity(1.0);
  */

  // 3. LKAS (swapped column with WHEEL, per user request)
  // carControl.latActive is the exact flag the GM CarController gates LKAS on
  // (apply_control_activation: steer faults, standstill, angle limit and the
  // SteerSpeedGate -- on at minSteerSpeed + 2 km/h = 12, off below 10).
  // Show it as is. Re-checking the UI speed against a flat 10 km/h here would
  // disagree with that 12-on / 10-off hysteresis.
  const bool lat_active = car_control.getLatActive();

  // Value/colour only -- LKAS itself is drawn in the right-hand status column
  // stacked above the temperature panel, at the end of this function.
  // OFF is amber, not red: in city stop-and-go steering is cut by the speed
  // gate and comes back on its own.
  const QString lkas_str = lat_active ? "ON" : "OFF";
  const QColor lkas_color = lat_active ? QColor(120, 255, 120, 200) : QColor(255, 175, 0, 220);

  // 5. AI driving profiles
  x = icon_start_x + (icon_step * 4);

  /*
  // Previous CURV status display (disabled, kept for easy restoration).
  bool curv = controls_state.getCurvDriving();
  int curvSpeed = (int)controls_state.getCurvSpeed();

  QColor circleColor2;

  if (curv) {
    circleColor2 = QColor(0, 200, 83, 235);
  } else {
    circleColor2 = QColor(0, 0, 0, 235);
    curvSpeed = 0;
  }

  p.setPen(Qt::NoPen);
  p.setBrush(circleColor2);
  p.drawEllipse(x - radius / 2, y1 - radius / 2, radius, radius);

  QString curvText;
  if (curv) {
    curvText = "CURV:ON";
  } else {
    curvText = "CURV:OFF";
  }

  QColor curvColor = QColor(255, 255, 255, 200);
  configFont(p, "Open Sans", 40.f, "Bold");
  drawTextWithColor(p, x, y1 - 20, curvText, curvColor);

  QString strCurvSpeed = QString("%1km/h").arg(curvSpeed);
  configFont(p, "Open Sans", 40.f, "Bold");
  drawTextWithColor(p, x, y1 + 50, strCurvSpeed, curvColor);
  p.setOpacity(1.0);
  */

  // Community menu value:
  //   CommaPedalResistance = high | mid | low | auto
  // Refresh once per second instead of reading Params on every UI frame.
  // In AUTO the tile is relabelled 페달 AUTO and shows what the learner picked
  // (CommaPedalAutoStatus, written by controlsd), or its progress -- "9/15"
  // usable acceleration episodes -- while it is still learning on MID.
  static uint64_t last_ai_profile_update = 0;
  static QString ai_pedal_profile = "MID";
  static bool ai_pedal_auto = false;
  static bool ai_pedal_learning = false;
  const uint64_t ai_profile_now = millis_since_boot();

  if (pedal_profile_refresh_ || last_ai_profile_update == 0 ||
      ai_profile_now - last_ai_profile_update >= 1000) {
    last_ai_profile_update = ai_profile_now;
    pedal_profile_refresh_ = false;

    Params params;
    QString pedal_profile = QString::fromStdString(
      params.get("CommaPedalResistance")).trimmed().toUpper();
    ai_pedal_auto = pedal_profile == "AUTO";
    ai_pedal_learning = false;
    if (ai_pedal_auto) {
      const QString status = QString::fromStdString(
        params.get("CommaPedalAutoStatus")).trimmed();
      if (status.startsWith("learn ")) {
        pedal_profile = status.mid(6);
        ai_pedal_learning = true;
      } else {
        pedal_profile = status.toUpper();
        if (pedal_profile != "HIGH" && pedal_profile != "MID" && pedal_profile != "LOW") {
          pedal_profile = "0/15";
          ai_pedal_learning = true;
        }
      }
    } else if (pedal_profile != "HIGH" && pedal_profile != "MID" &&
               pedal_profile != "LOW") {
      pedal_profile = "MID";
    }
    ai_pedal_profile = pedal_profile;
    // 자동 출발 tile: Community "Activate stop accel boost", same refresh.
    auto_launch_on_ = params.getBool("ActiveStopAccelBoost");
    // TR tile: FollowGapLevel, same refresh.
    const QString gap_level = QString::fromStdString(
      params.get("FollowGapLevel")).trimmed().toUpper();
    follow_gap_level_ = (gap_level == "SHT" || gap_level == "LONG") ? gap_level : "MID";
  }

  // Colour encodes the level so the setting reads at a glance without having
  // to read the word. The tile itself is drawn with the right-hand status
  // block below, above ACC and at that block's size.
  QColor aiProfileColor;
  if (ai_pedal_learning) {
    aiProfileColor = QColor(160, 160, 160, 220);
  } else if (ai_pedal_profile == "HIGH") {
    aiProfileColor = QColor(254, 32, 32, 220);
  } else if (ai_pedal_profile == "MID") {
    aiProfileColor = QColor(255, 185, 15, 220);
  } else {
    aiProfileColor = QColor(255, 255, 255, 200);
  }


  // ================================================================================================================ //
  x = 140;
  x = icon_start_x;

  // 2. TR Value -- values only; the tile is drawn above the speed panel at
  // the end of this function.
  const float tr_value = controls_state.getDynamicTRValue();
  //int cruise_gap = car_state.getCruiseGap();
  // The label carries the FollowGapLevel: TR(SHT), TR(MID), TR(LONG).
  const QString tr_label = QString("TR(%1)").arg(follow_gap_level_);
  QString tr_str;
  tr_str.sprintf("%.2f", tr_value);

  /*
  // 1. SPEED

  p.setPen(Qt::NoPen);
  p.setBrush(blackColor(200));
  p.drawEllipse(x - radius / 2, y2 - radius / 2, radius, radius);

  textColor = QColor(255, 255, 255, 200);

  if(accel > 0) {
    int a = (int)(255.f - (180.f * (accel/2.f)));
    a = std::min(a, 255);
    a = std::max(a, 80);
    textColor = QColor(a, a, 255, 230);
  }
  else {
    int a = (int)(255.f - (255.f * (-accel/3.f)));
    a = std::min(a, 255);
    a = std::max(a, 60);
    textColor = QColor(255, a, a, 230);
  }

  configFont(p, "Open Sans", 38, "Bold");
  drawText(p, x, y2-20, "SPEED", 200);

  str.sprintf("%.0f", cur_speed);
  configFont(p, "Open Sans", textSize, "Bold");
  drawTextWithColor(p, x, y2+50, str, textColor);
  p.setOpacity(1.0);*/

  // 1. PEDAL -- state and colour only; the tile is drawn above the speed
  // panel at the end of this function.
  //
  // Shown as an icon rather than a word (on request, 2026-11-25): 가속 green
  // up arrow, 감속 red down arrow, 브레이크 amber brake symbol (!), BOOST a
  // double up chevron. Shape and colour both differ, so it reads at a glance.
  //
  // It used to follow the planner's actuators.accel: > 0 가속, == 0 브레이크,
  // < 0 감속. On this car accel is never negative -- every decel request is
  // exactly 0 (the comma pedal cannot brake) -- so 감속 never showed and every
  // coast, slowdown and standstill showed 브레이크: 21% of the 11-26 drives
  // with no brake pressed. And the pedal follows the plan through its rise
  // limiter (0.4 s median, 1.5 s p90 behind an accel > 0), so 가속 led the car.
  // Now it shows what the car is doing: the driver's brake, the pedal command
  // actually sent (actuatorsOutput.gas) or the driver's gas, and otherwise
  // 감속 (coasting). 가속 comes on at once; 가속 -> 감속 waits PEDAL_DECEL_HOLD_MS
  // so a brief dip of the pedal does not flash the red arrow.
  constexpr float PEDAL_ON = 0.03f, PEDAL_OFF = 0.015f;
  constexpr double PEDAL_DECEL_HOLD_MS = 500.;
  static PedalIcon pedal_state = PedalIcon::Decel;
  static double pedal_low_since = -1.;
  const double pedal_now = millis_since_boot();
  const float pedal_out = car_control.getActuatorsOutput().getGas();
  if (pedal_out > PEDAL_OFF) {
    pedal_low_since = -1.;
  } else if (pedal_low_since < 0.) {
    pedal_low_since = pedal_now;
  }
  if (car_state.getBrakePressed()) {
    pedal_state = PedalIcon::Brake;
  } else if (stop_accel_boost_active) {
    pedal_state = PedalIcon::Boost;
  } else if (car_state.getGasPressed() || pedal_out > PEDAL_ON) {
    pedal_state = PedalIcon::Accel;
  } else if (pedal_state == PedalIcon::Accel || pedal_state == PedalIcon::Boost) {
    if (pedal_low_since >= 0. && pedal_now - pedal_low_since >= PEDAL_DECEL_HOLD_MS) {
      pedal_state = PedalIcon::Decel;
    }
  } else {
    pedal_state = PedalIcon::Decel;
  }
  // The car's auto hold is holding and nothing is pressed or sent: show it as
  // AUTO HOLD (A) rather than the red 감속 arrow. carState.autoHold is CAN
  // EPBStatus.EPBClosed; on the 11-25/26 drives it came on 0.5 s after the
  // driver lifted off the brake at a standstill in D (and ~2 s after P), so
  // this matches the dashboard lamp rather than every stop. It drops only once
  // the car rolls at 1-5 km/h, but by then the pedal shows 가속. Display only,
  // so the 가속 -> 감속 hold timing above is untouched.
  const bool car_held = car_state.getAutoHold() > 0;
  const PedalIcon pedal_icon = (pedal_state == PedalIcon::Decel && car_held)
                                 ? PedalIcon::Hold : pedal_state;
  QColor pedalStatusColor;
  switch (pedal_icon) {
    case PedalIcon::Accel: pedalStatusColor = QColor(120, 255, 120, 255); break;
    case PedalIcon::Brake: pedalStatusColor = QColor(255, 185, 15, 255); break;
    case PedalIcon::Boost: pedalStatusColor = QColor(225, 255, 239, 255); break;
    case PedalIcon::Hold:
      // Green like the dashboard AUTO HOLD lamp while holding; grey while
      // openpilot is not engaged, as 감속 is.
      pedalStatusColor = controls_state.getEnabled() ? QColor(61, 220, 107, 255)
                                                     : QColor(200, 200, 200, 200);
      break;
    case PedalIcon::Decel:
    default:
      // Grey while openpilot is not engaged: nothing is being asked of the car.
      pedalStatusColor = controls_state.getEnabled() ? QColor(254, 32, 32, 255)
                                                     : QColor(200, 200, 200, 200);
      break;
  }

  // ACC is drawn in the right-hand status column below; only its state is
  // read here.
  const bool acc_bool = car_state.getAdaptiveCruise();

  /*// 5. long control state
  x = icon_start_x + (icon_step * 1);
  int longControlState = (int)controls_state.getLongControlState();
  const char* long_state[] = {"꺼짐", "켜짐", "정지", "출발"};
  p.setPen(Qt::NoPen);
  p.setBrush(blackColor(200));
  p.drawEllipse(x - radius / 2, y1 - radius / 2, radius, radius);

  str = long_state[longControlState];
  textColor = QColor(120, 255, 120, 200);

  configFont(p, "Open Sans", 38, "Bold");
  drawText(p, x, y1-20, "LONG", 200);

  configFont(p, "Open Sans", textSize, "Bold");
  drawTextWithColor(p, x, y1+50, str, textColor);
  p.setOpacity(1.0);*/

  // 5. STEER MAX -- hidden, kept for easy restoration. The same normalized
  // actuators.steer it scaled to 0..300 still drives the steering gauge on
  // the lane bar, so nothing is lost by hiding this tile.
  /*
  x = icon_start_x + (icon_step * 1);
  constexpr float steer_max = 300.0f;
  const float steer_command = std::clamp(std::abs(car_control.getActuators().getSteer()) * steer_max,
                                         0.0f, steer_max);
  const float steer_ratio = steer_command / steer_max;
  const QRectF steer_ring(x - radius / 2 + 7, y1 - radius / 2 + 7,
                          radius - 14, radius - 14);

  p.setPen(QPen(QColor(55, 61, 74, 255), 3));
  p.setBrush(QColor(55, 61, 74, 235));
  p.drawEllipse(x - radius / 2, y1 - radius / 2, radius, radius);

  // Full-scale background ring and clockwise live-command ring.
  p.setBrush(Qt::NoBrush);
  p.setPen(QPen(QColor(118, 126, 139, 180), 9, Qt::SolidLine, Qt::FlatCap));
  p.drawEllipse(steer_ring);
  p.setPen(QPen(QColor(164, 210, 70, 255), 9, Qt::SolidLine, Qt::FlatCap));
  p.drawArc(steer_ring, 90 * 16, -static_cast<int>(steer_ratio * 360.0f * 16.0f));

  str = "STEER MAX";
  configFont(p, "Open Sans", 20, "Bold");
  drawText(p, x, y1 - 17, str, 230);

  str2.sprintf("%.0f", steer_command);
  textColor = QColor(255, 255, 255, 245);
  configFont(p, "Open Sans", 36, "Bold");
  drawTextWithColor(p, x, y1 + 21, str2, textColor);
  p.setOpacity(1.0);
  p.setBrush(Qt::NoBrush);
  p.setPen(Qt::NoPen);
  */

  // 6. STEER / DESIRE -- hidden, kept for easy restoration. A signed dual
  // ring plus the STEER/DESIRE readout; the WHEEL tile below still shows the
  // same live steeringAngleDeg.
  /*
  x = icon_start_x + (icon_step * 2);
  {
    constexpr float steer_desire_max_deg = 120.0f;
    const float steer_angle_deg = car_state.getSteeringAngleDeg();
    const float desire_angle_deg = car_control.getActuators().getSteeringAngleDeg();

    const QRectF steer_outer_ring(x - radius / 2 + 4, y2 - radius / 2 + 4, radius - 8, radius - 8);
    const QRectF steer_inner_ring(x - radius / 2 + 18, y2 - radius / 2 + 18, radius - 36, radius - 36);

    p.setPen(Qt::NoPen);
    p.setBrush(blackColor(200));
    p.drawEllipse(x - radius / 2, y2 - radius / 2, radius, radius);

    // ISO 8855: positive angle = left turn. A physical wheel turning left
    // spins counter-clockwise, so fill the ring CCW (positive Qt span) for
    // positive angles and CW (negative span) for negative/right angles --
    // same sign convention as the WHEEL rotation below.
    auto draw_signed_ring = [&](const QRectF &ring_rect, const QColor &track_color,
                                 const QColor &fill_color, float angle_deg) {
      p.setBrush(Qt::NoBrush);
      p.setPen(QPen(track_color, 7, Qt::SolidLine, Qt::FlatCap));
      p.drawEllipse(ring_rect);
      const float ratio = std::clamp(std::abs(angle_deg) / steer_desire_max_deg, 0.0f, 1.0f);
      const float signed_span = (angle_deg >= 0.0f ? 1.0f : -1.0f) * ratio * 360.0f;
      p.setPen(QPen(fill_color, 7, Qt::SolidLine, Qt::FlatCap));
      p.drawArc(ring_rect, 90 * 16, static_cast<int>(signed_span * 16.0f));
    };

    draw_signed_ring(steer_outer_ring, QColor(255, 0, 0, 40), QColor(255, 0, 0, 255), steer_angle_deg);
    draw_signed_ring(steer_inner_ring, QColor(155, 255, 155, 46), QColor(155, 255, 155, 255), desire_angle_deg);

    p.setBrush(Qt::NoBrush);
    p.setPen(Qt::NoPen);

    str2.sprintf("STEER %.0f°", steer_angle_deg);
    textColor = QColor(120, 255, 120, 200);  // green
    configFont(p, "Open Sans", 32, "Bold");
    drawTextWithColor(p, x, y2 - 5, str2, textColor);

    str2.sprintf("DESIRE %.0f°", desire_angle_deg);
    textColor = QColor(120, 255, 120, 200);  // green
    configFont(p, "Open Sans", 32, "Bold");
    drawTextWithColor(p, x, y2 + 32, str2, textColor);
    p.setOpacity(1.0);
  }
  */

  // 7. WHEEL -- immediately left of the steering bar, on the same line. The
  // live steeringAngleDeg rendered as a physically rotating wheel icon
  // instead of a number, so it reads together with the bar's effort and
  // lane-centring rather than as a separate row. Not present in the original
  // source. The picture is a round photo since 2026-11-28 (see ic_wheel).
  x = wheel_cx;
  {
    const float steer_angle_deg = car_state.getSteeringAngleDeg();
    const bool hands_on_wheel = car_state.getSteeringPressed();
    // The wheel sits three twentieths of the row pitch below the bar -- a
    // further 10% of the pitch down from the one twentieth it started at -- so
    // its centre sits clear of the bar's spine rather than near it.
    const int wheel_cy = wheel_row_cy + (y1 - y2) * 3 / 20;

    p.setPen(Qt::NoPen);
    // Green when hands-off (system driving alone), black when the driver is
    // holding the wheel -- gives an at-a-glance signal matching steeringPressed.
    // Orange over both at the 300 torque cap, like the 조향 신호 tile (2026-12-04).
    p.setBrush(steer_torque >= STEER_MAX_COUNTS ? QColor(255, 140, 0, 230)
               : hands_on_wheel ? blackColor(220) : QColor(23, 134, 68, 220));
    p.drawEllipse(x - wheel_d / 2, wheel_cy - wheel_d / 2, wheel_d, wheel_d);

    p.save();
    p.translate(x, wheel_cy);
    // QPainter::rotate() is clockwise for positive angles, opposite of the
    // drawArc() convention above -- negate so positive (left) still spins CCW.
    p.rotate(-steer_angle_deg);
    p.setOpacity(1.0);
    // The photo turns with the wheel; smooth sampling keeps it from jagging.
    p.setRenderHint(QPainter::SmoothPixmapTransform, true);
    p.drawPixmap(-ic_wheel.width() / 2, -ic_wheel.height() / 2, ic_wheel);
    // No separate top marker: the icon's red 12 o'clock band shows the
    // rotation (the red dot was removed 2026-12-04, on request).
    p.restore();

    // Angle readout, centred under the wheel. The icon shows direction and
    // magnitude at a glance but never the number, so the exact angle goes
    // below it in the same badge as the lead-distance readout on the road --
    // green on a translucent black rounded rect -- so both live numbers read
    // as one kind of thing rather than two unrelated styles.
    //
    // The badge is sized from the widest string the tile can ever show
    // ("-888") rather than from the live text, so a changing angle never
    // resizes the box or shifts it sideways under the wheel.
    // The steering torque used to follow in brackets; it moved to the 조향 신호
    // ring tile beside 페달 상태.
    const QString angle_text = QString("%1°")
                                 .arg(static_cast<int>(std::lround(steer_angle_deg)));

    configFont(p, "Open Sans", 43, "Bold");
    const QFontMetrics angle_fm(p.font());
    const int angle_ref_w = angle_fm.horizontalAdvance("-888°");
    const int angle_font_h = angle_fm.height();
    // The NDA badge above uses the same angle-only width as its minimum.
    const int badge_min_w = angle_ref_w + 38;
    const int angle_w = badge_min_w;
    const int angle_h = angle_font_h + 24;
    // Centred on the wheel, but kept off the speed panel to its left, the same
    // rule as the NDA badge: the torque value makes this box wider than the wheel.
    int angle_left = x - angle_w / 2;
    if (speed_panel_right_ > 0) angle_left = std::max(angle_left, speed_panel_right_ + 10);
    angle_left = std::clamp(angle_left, 12, std::max(12, width() - angle_w - 12));
    QRect angle_rect(angle_left, wheel_cy + wheel_base_d / 2 + 10, angle_w, angle_h);

    p.setPen(Qt::NoPen);
    p.setBrush(QColor(0, 0, 0, 160));
    p.drawRoundedRect(angle_rect, 10, 10);
    p.setPen(QColor(0, 255, 0, 255));
    p.drawText(angle_rect, Qt::AlignCenter, angle_text);
    p.setPen(Qt::NoPen);

    // NDA badge, centred above the wheel in the same style as the angle
    // badge below it. Shown only while TmapNda is connected. With no safety
    // event ahead it names the road (고속도로 / 일반도로; TmapNda sends the
    // road class only with its 자동 길안내 주행 option on, otherwise every road
    // reads 일반도로). With an event ahead it names the event and its
    // distance ("방지턱 85m", no limit), in yellow so it stands apart from the
    // plain road label.
    auto nda = sm["roadLimitSpeed"].getRoadLimitSpeed();
    if (ndaFresh(sm) && nda.getActive() > 0) {
      const int cam_type = nda.getCamType();
      const int cam_limit = nda.getCamLimitSpeed();
      const int cam_dist = nda.getCamLimitSpeedLeftDist();
      const int sec_limit = nda.getSectionLimitSpeed();
      const int sec_dist = nda.getSectionLeftDist();

      auto dist_text = [](int m) {
        return m < 1000 ? QString("%1m").arg(m) : QString::number(m / 1000.0, 'f', 1) + "km";
      };

      QString nda_text;
      bool event = true;
      // Bump first, and only while the planner is approaching one (see
      // shownBumpDist). A bump in the first SDI slot otherwise shows nothing.
      const int bump_dist = shownBumpDist(sm);
      if (bump_dist >= 0) {
        nda_text = ndaSafetyLabel(SPEED_BUMP_CAM_TYPE) + " " + dist_text(bump_dist);
      } else if (cam_dist > 0 && cam_type != SPEED_BUMP_CAM_TYPE && (cam_type != 0 || cam_limit > 0)) {
        nda_text = ndaSafetyLabel(cam_type == 0 ? 1 : cam_type) + " " + dist_text(cam_dist);
      } else if (sec_limit > 0 && sec_dist > 0) {
        nda_text = "구간단속 " + dist_text(sec_dist);
      } else {
        nda_text = nda.getIsHighway() ? "고속도로" : "일반도로";
        event = false;
      }

      const int nda_w = std::max(badge_min_w, angle_fm.horizontalAdvance(nda_text) + 38);
      const int nda_h = angle_h;
      // Above the speed-limit board, centred on it, 10 px over its top
      // (2026-12-04, on request; it sat above the wheel earlier the same day).
      // drawSpeedLimit runs earlier in drawHud and publishes the board's top
      // (speed_board_top_). A long label is kept clear of the NDA/HDA badge
      // to its left: that badge's right edge + 10.
      const int board_cx = SPEED_BOARD_X + SPEED_BOARD_DRAWN_W / 2;
      const int nda_badge_right = NDA_BADGE_X + (SPEED_BOARD_DRAWN_W + (int)std::lround(120 * SPEED_GROUP_K)) / 2;
      int nda_left = std::max(board_cx - nda_w / 2, nda_badge_right + 10);
      nda_left = std::clamp(nda_left, 12, std::max(12, width() - nda_w - 12));
      const int board_top = speed_board_top_ > 0 ? speed_board_top_ : wheel_cy - wheel_d / 2;
      QRect nda_rect(nda_left, board_top - 10 - nda_h, nda_w, nda_h);

      p.setBrush(QColor(0, 0, 0, 160));
      p.drawRoundedRect(nda_rect, 10, 10);
      p.setPen(event ? QColor(255, 200, 0, 255) : QColor(0, 255, 0, 255));
      p.drawText(nda_rect, Qt::AlignCenter, nda_text);
      p.setPen(Qt::NoPen);
    }
  }
  // Includes the value/colour reads and the 1 s Params refresh above.
  paint_profile::sub_mark(paint_profile::BI_WHEEL);

  // 8. Right-hand status block, sitting above the temperature panel and
  // centred on it:
  //
  //     BRAKE   ACC
  //     HOLD    LKAS
  //
  // Laid out 2x2 rather than as one tall column so the block stays short --
  // two circles plus their gap still fit inside the panel's background width.
  // The split also puts the two icon tiles in the left column and the two
  // labelled text tiles in the right, so each column reads consistently.
  // All of it has since moved to the left-hand group below.
  {
    // 2026-12-04, on request (design 3-1 of tile_merged_cases.png): the eight
    // tiles are one panel of square cells, 126 px (the 140 px discs less 10%),
    // with no gaps between them. Each row has a grey title band across its
    // top, each cell its value below the title, and faint lines part the
    // columns. The two signal cells (페달 신호, 조향 신호) show their level
    // as a red bar under the value instead of the old ring. Taps hit the
    // same cells as before (pedal_tile_rect_ and the others are the cells).
    // 2026-12-04, on request: 10% wider and 5% taller than the 126 px
    // squares (139 x 132); the panel's bottom stays, it grows upward.
    // 2026-12-10, on request: the title band 10% taller (44 -> 48) and the
    // cells with it, so the values keep their room.
    constexpr int CELL_W = 139;
    constexpr int CELL_H = 136;     // 132 before 2026-12-10
    constexpr int HEAD_H = 48;      // title band (44 before 2026-12-10, 38 before 12-06)
    constexpr int PANEL_R = 12;     // panel corner radius
    constexpr int PANEL_GAP = 19;   // the old block's clearance, for the badge gap below
    // Title band and title text: blue band, white Noto Sans KR Bold up to
    // 30 px, no line under the band (2026-12-10, on request: white titles on
    // the near-black band were hard to read; before that the 12-06 white band
    // with black titles, and an amber band whose stroked Open Sans titles
    // blurred the Hangul).
    const QColor TITLE_BAND(25, 75, 165, 250);
    const QColor TITLE_COLOR(255, 255, 255);
    const QString TITLE_FONT = "Noto Sans KR";

    // Largest size up to ceiling at which text fits max_w, measured once per
    // key: the paint must not re-measure fonts every frame (see 2026-11-25).
    auto fitPt = [&](const QString &text, int ceiling, int max_w) {
      static auto *fit_cache = new QHash<QString, int>;
      const QString key = text + QChar(0x1f) + QString::number(ceiling) + QChar(0x1f) + QString::number(max_w);
      const auto it = fit_cache->constFind(key);
      if (it != fit_cache->constEnd()) return *it;
      int pt = ceiling;
      for (; pt > 12; pt--) {
        configFont(p, "Open Sans", pt, "Bold");
        if (QFontMetrics(p.font()).width(text) <= max_w) break;
      }
      fit_cache->insert(key, pt);
      return pt;
    };
    // Values as large as their cell allows, like the 페달 상태 icon
    // (2026-12-04, on request; one 52-pt-capped size fitted to "HIGH" before).
    // Each cell's size is fitted to the widest value that cell can show
    // (`widest`), so a change of state never resizes it. The ink is at most
    // the body under the title less VALUE_PAD each side, or above the level
    // bar where the cell has one.
    constexpr int VALUE_PAD = 8;
    constexpr int BAR_ROOM = 19;    // the level bar's band at the cell's bottom (cellBar)
    struct ValueFit { int pt; int ink_h; };
    auto valueFit = [&](const QString &widest, int max_ink_h) -> ValueFit {
      static auto *cache = new QHash<QString, ValueFit>;
      const QString key = widest + QChar(0x1f) + QString::number(max_ink_h);
      const auto it = cache->constFind(key);
      if (it != cache->constEnd()) return *it;
      const int pt_w = fitPt(widest, 140, CELL_W - 2 * VALUE_PAD);
      int pt = pt_w, ink_h = 0;
      for (; pt > 12; pt--) {
        configFont(p, "Open Sans", pt, "Bold");
        ink_h = QFontMetrics(p.font()).tightBoundingRect("8").height();
        if (ink_h <= max_ink_h) break;
      }
      const ValueFit f{pt, ink_h};
      cache->insert(key, f);
      return f;
    };

    // Centred in the title band by the ink of a fixed sample (one per size),
    // through the cached text path rather than a fresh layout every paint.
    auto cellTitle = [&](const QRect &c, const QString &label) {
      static auto *title_fit = new QHash<QString, int>;
      if (!title_fit->contains(label)) {
        // 33 px, 10% more with the band (30 and CELL_W - 12 before 2026-12-10).
        int fit = 33;
        for (; fit > 12; fit--) {
          configFont(p, TITLE_FONT, fit, "Bold");
          if (QFontMetrics(p.font()).horizontalAdvance(label) <= CELL_W - 6) break;
        }
        title_fit->insert(label, fit);
      }
      const int pt = title_fit->value(label);
      configFont(p, TITLE_FONT, pt, "Bold");
      static auto *title_ink = new QHash<int, QRect>;
      if (!title_ink->contains(pt)) {
        title_ink->insert(pt, QFontMetrics(p.font()).tightBoundingRect("페AM"));
      }
      const QRect ink = title_ink->value(pt);
      // Filled from Noto Sans KR Bold itself, with no stroke: the Hangul used
      // to come from the CJK fallback and a stroke thickened it into blots.
      // One path per title and size, built once.
      struct TitlePath { QPainterPath path; int advance; };
      static auto *title_paths = new QHash<QString, TitlePath>;
      const QString key = label + QChar(0x1f) + QString::number(pt);
      auto it = title_paths->constFind(key);
      if (it == title_paths->constEnd()) {
        QPainterPath path;
        path.addText(0, 0, p.font(), label);
        it = title_paths->insert(key, TitlePath{path, QFontMetrics(p.font()).horizontalAdvance(label)});
      }
      p.save();
      p.setRenderHint(QPainter::Antialiasing);
      p.translate(c.center().x() - it->advance / 2.0, c.top() + HEAD_H / 2 - (ink.top() + ink.height() / 2));
      p.setPen(Qt::NoPen);
      p.setBrush(TITLE_COLOR);
      p.drawPath(it->path);
      p.restore();
    };
    // Centred by the ink of "8" in the body below the title band, or in the
    // part of it above the level bar (bar = true).
    auto cellValue = [&](const QRect &c, const QString &value, QColor color, const QString &widest,
                         bool bar = false) {
      const int top = c.top() + HEAD_H + VALUE_PAD;
      const int bottom = c.top() + c.height() - VALUE_PAD - (bar ? BAR_ROOM : 0);
      const ValueFit f = valueFit(widest, bottom - top);
      configFont(p, "Open Sans", f.pt, "Bold");
      drawTextWithColor(p, c.center().x(), (top + bottom) / 2 + f.ink_h / 2, value, color);
    };
    auto cellBar = [&](const QRect &c, float ratio) {
      const QRectF track(c.left() + 16, c.bottom() - 19, c.width() - 32, 8);
      p.setPen(Qt::NoPen);
      p.setBrush(QColor(118, 126, 139, 200));
      p.drawRoundedRect(track, 4, 4);
      p.setBrush(QColor(255, 0, 0, 255));
      p.drawRoundedRect(QRectF(track.left(), track.top(),
                               track.width() * std::clamp(ratio, 0.0f, 1.0f), track.height()), 4, 4);
    };

    paint_profile::sub_mark(paint_profile::BI_STATUS);

    // The panel rides above the NDA/HDA badge's full-size box (tile_anchor_*,
    // published by drawSpeedLimit even when it draws nothing): its bottom
    // where the discs' bottom row ended, its left edge where their left
    // column began (x 30). The thermal strip and the record button follow
    // its top (pedal_signal_tile_rect_).
    if (tile_anchor_top_ > 0) {
      // 20 px more air over the NDA/HDA badge than PANEL_GAP (2026-12-01).
      constexpr int NDA_BADGE_GAP = TILE_BADGE_GAP;   // PANEL_GAP + 20
      static_assert(NDA_BADGE_GAP == PANEL_GAP + 20, "TILE_BADGE_GAP");
      constexpr int EDGE_MARGIN = 30;
      // Then 13% of its own height lower (2026-12-04, on request: 10%, then
      // 3% more), 33 px.
      const int tp_bottom = tile_anchor_top_ - NDA_BADGE_GAP + (2 * 126 * 13 + 50) / 100;   // 33 px, as before the resize
      const int tp_top = tp_bottom - 2 * CELL_H;
      const int tp_left = EDGE_MARGIN;
      auto cell = [&](int col, int row) { return QRect(tp_left + col * CELL_W, tp_top + row * CELL_H, CELL_W, CELL_H); };
      const QRect panel(tp_left, tp_top, 4 * CELL_W, 2 * CELL_H);

      p.save();
      p.setRenderHint(QPainter::Antialiasing);
      QPainterPath panel_path;
      panel_path.addRoundedRect(QRectF(panel), PANEL_R, PANEL_R);
      p.setPen(Qt::NoPen);
      p.setBrush(blackColor(200));
      p.drawPath(panel_path);
      p.setClipPath(panel_path);
      for (int row = 0; row < 2; row++) {
        p.fillRect(QRect(tp_left, tp_top + row * CELL_H, 4 * CELL_W, HEAD_H), TITLE_BAND);
      }
      p.setPen(QPen(QColor(255, 255, 255, 45), 2));
      for (int row = 0; row < 2; row++) {
        for (int col = 1; col < 4; col++) {
          const int line_x = tp_left + col * CELL_W;
          p.drawLine(line_x, tp_top + row * CELL_H + 6, line_x, tp_top + (row + 1) * CELL_H - 6);
        }
      }
      p.setClipping(false);
      p.restore();

      // Row 1: 페달 신호, 페달 상태, 조향 신호, ACC.
      QString pedal_max_str;
      pedal_max_str.sprintf("%.0f", comma_pedal * 100.0f);
      const QRect c_pedal_sig = cell(0, 0);
      cellTitle(c_pedal_sig, "페달 신호");
      cellValue(c_pedal_sig, pedal_max_str, QColor(255, 255, 255, 245), "100", true);
      cellBar(c_pedal_sig, comma_pedal_ratio);
      pedal_signal_tile_rect_ = c_pedal_sig;

      // 페달 상태: the state's standard icon in its colour (design G).
      const QRect c_state = cell(1, 0);
      cellTitle(c_state, "페달 상태");
      // The icon's ink fills the body under the title but for ICON_PAD each
      // side (2026-12-04, on request; it was a fixed 64 px box). Each kind
      // gets the box size that makes its own ink that tall: the arrows' ink
      // is 16/24 of the box, the double chevron's 14/24, the ring and its side arcs ~0.65.
      {
        constexpr int ICON_PAD = 8;
        const float ink_h = (CELL_H - HEAD_H) - 2 * ICON_PAD;
        float box = ink_h * 24.f / 16.f;
        if (pedal_icon == PedalIcon::Boost) box = ink_h * 24.f / 14.f;
        else if (pedal_icon == PedalIcon::Brake || pedal_icon == PedalIcon::Hold) box = ink_h / 0.65f;
        drawPedalIcon(p, QPointF(c_state.center().x(), c_state.top() + HEAD_H + (CELL_H - HEAD_H) / 2.0),
                      box, pedal_icon, pedalStatusColor);
      }

      // 조향 신호: the torque sent to the EPS (0..300), its level as the bar.
      // At the 300 cap the body below the title turns orange (2026-12-04).
      const QRect c_steer = cell(2, 0);
      if (steer_torque >= STEER_MAX_COUNTS) {
        p.fillRect(QRect(c_steer.left() + 1, c_steer.top() + HEAD_H, c_steer.width() - 2, c_steer.height() - HEAD_H),
                   QColor(255, 140, 0, 230));
      }
      cellTitle(c_steer, "조향 신호");
      cellValue(c_steer, QString::number(steer_torque), QColor(255, 255, 255, 245), "300", true);
      cellBar(c_steer, steer_ratio);

      const QRect c_acc = cell(3, 0);
      cellTitle(c_acc, "ACC");
      cellValue(c_acc, acc_bool ? "ON" : "OFF",
                acc_bool ? QColor(120, 255, 120, 200) : QColor(254, 32, 32, 200), "OFF");

      // Row 2: TR, 페달 강도, 자동 출발, LKAS. TR, 페달 강도 and 자동 출발
      // take taps (hitTrTile / hitPedalTile / hitAutoLaunchTile).
      const QRect c_tr = cell(0, 1);
      cellTitle(c_tr, tr_label);
      cellValue(c_tr, tr_str, QColor(120, 255, 120, 200), "8.88");
      tr_tile_rect_ = c_tr;
      tr_tile_drawn_t_ = millis_since_boot();

      const QRect c_profile = cell(1, 1);
      cellTitle(c_profile, ai_pedal_auto ? "페달 AUTO" : "페달 강도");
      cellValue(c_profile, ai_pedal_profile, aiProfileColor, "HIGH");
      pedal_tile_rect_ = c_profile;
      pedal_tile_drawn_t_ = millis_since_boot();

      // 자동 출발: the Community "Activate stop accel boost" toggle
      // (ActiveStopAccelBoost); a tap flips it.
      const QRect c_launch = cell(2, 1);
      cellTitle(c_launch, "자동 출발");
      cellValue(c_launch, auto_launch_on_ ? "ON" : "OFF",
                auto_launch_on_ ? QColor(120, 255, 120, 220) : QColor(254, 32, 32, 220), "OFF");
      auto_launch_tile_rect_ = c_launch;
      auto_launch_tile_drawn_t_ = millis_since_boot();

      const QRect c_lkas = cell(3, 1);
      cellTitle(c_lkas, "LKAS");
      cellValue(c_lkas, lkas_str, lkas_color, "OFF");
      p.setPen(Qt::NoPen);
      p.setBrush(Qt::NoBrush);
      paint_profile::sub_mark(paint_profile::BI_TILES);
    }
  }
}

/*
void NvgWindow::drawSpeed(QPainter &p) {
  p.save();

  UIState *s = uiState();
  const SubMaster &sm = *(s->sm);

  // std::max 타입 에러 방지(전부 float로 통일)
  float v_ego = sm["carState"].getCarState().getVEgo();
  float conv = s->scene.is_metric ? (float)MS_TO_KPH : (float)MS_TO_MPH;
  float cur_speed = std::max(0.0f, v_ego * conv);

  auto car_state = sm["carState"].getCarState();
  float accel = car_state.getAEgo();

  QColor color(255, 255, 255, 230);
  if (accel > 0) {
    int a = (int)(255.f - (180.f * (accel / 2.f)));
    a = std::min(a, 255);
    a = std::max(a, 80);
    color = QColor(a, a, 255, 230);
  } else {
    int a = (int)(255.f - (255.f * (-accel / 3.f)));
    a = std::min(a, 255);
    a = std::max(a, 60);
    color = QColor(255, a, a, 230);
  }

  // 위치(기존과 동일)
  const int x = rect().center().x() - 150;
  const int y_speed = 460;
  const int y_unit  = 540;

  QString speed;
  speed.sprintf("%.0f", cur_speed);
  const QString unit = s->scene.is_metric ? "km/h" : "mph";

  // =========================
  // 고정 배경(템플릿 기준) + 폭 20% 확대
  // =========================
  const QString speed_template = "888";   // 3자리 폭 기준(고정)
  const QString unit_template  = "km/h";  // 둘 중 긴 쪽 기준(고정)

  // 템플릿으로 "기준 배경" 계산
  configFont(p, "Open Sans", 176, "Bold");
  QFontMetricsF fmSpeed(p.font());
  QRectF rSpeedT = fmSpeed.boundingRect(speed_template);
  QRectF speedRectT(x - rSpeedT.width() / 2.0,
                    y_speed - fmSpeed.ascent(),
                    rSpeedT.width(),
                    fmSpeed.height());

  configFont(p, "Open Sans", 66, "Regular");
  QFontMetricsF fmUnit(p.font());
  QRectF rUnitT = fmUnit.boundingRect(unit_template);
  QRectF unitRectT(x - rUnitT.width() / 2.0,
                   y_unit - fmUnit.ascent(),
                   rUnitT.width(),
                   fmUnit.height());

  // 템플릿 두 줄을 감싸는 기본 배경 + 패딩
  QRectF bgBase = speedRectT.united(unitRectT).adjusted(-28, -18, 28, 18);

  // 폭 20% 확대 + (고정) 센터 유지
  const qreal w = bgBase.width() * 1.2;
  const qreal h = bgBase.height();        // 높이도 고정(원하시면 *1.1 같은 조절 가능)
  const QPointF c = bgBase.center();
  QRectF bgFixed(c.x() - w / 2.0, c.y() - h / 2.0, w, h);

  // ---- 2) 반투명 검정 배경(바깥 레이어) ----
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(0, 0, 0, 160));
  p.drawRoundedRect(bgFixed, 22, 22);

  // ---- 3) 텍스트(안쪽 레이어) ----
  configFont(p, "Open Sans", 176, "Bold");
  drawTextWithColor(p, x, y_speed, speed, color);

  configFont(p, "Open Sans", 66, "Regular");
  drawText(p, x, y_unit, unit, 200);

  p.restore();
}*/

void NvgWindow::drawSpeed(QPainter &p) {
  p.save();

  UIState *s = uiState();
  const SubMaster &sm = *(s->sm);

  // -------------------------
  // Current speed value
  // -------------------------
  const auto car_state = sm["carState"].getCarState();
  const float v_ego = car_state.getVEgo();
  // This compact driving panel is always expressed in km/h. carState.vEgo
  // is m/s, while cruiseMaxSpeed/applyMaxSpeed below are already km/h.
  const float cur_speed = std::max(0.0f, v_ego * (float)MS_TO_KPH);

  const float accel = car_state.getAEgo();

  // speedColor (가감속에 따라 변화)
  QColor speedColor(255, 255, 255, 230);
  if (accel > 0) {
    int a = (int)(255.f - (180.f * (accel / 2.f)));
    a = std::min(a, 255);
    a = std::max(a, 80);
    speedColor = QColor(a, a, 255, 230);
  } else {
    int a = (int)(255.f - (255.f * (-accel / 3.f)));
    a = std::min(a, 255);
    a = std::max(a, 60);
    speedColor = QColor(255, a, a, 230);
  }

  // -------------------------
  // Main speed position (기존 동일)
  // -------------------------
  const int x = rect().center().x() - 150;
  const int speed_y_offset = 400;
  const int y_speed = 460 + speed_y_offset;
  const int y_unit  = 540 + speed_y_offset;

  QString speed;
  speed.sprintf("%.0f", cur_speed);

  // -------------------------
  // Speed background (template-based)
  // -------------------------
  const QString speed_template = "888";
  const QString unit_template  = "km/h";

  // Measured from fixed templates and positions, so worked out once per x
  // rather than with two QFontMetricsF on every paint.
  static int bg_for_x = INT_MIN;
  static QRectF bgBase;
  if (x != bg_for_x) {
    bg_for_x = x;
    configFont(p, "Open Sans", 176, "Bold");
    QFontMetricsF fmSpeed(p.font());
    QRectF rSpeedT = fmSpeed.boundingRect(speed_template);
    QRectF speedRectT(x - rSpeedT.width() / 2.0,
                      y_speed - fmSpeed.ascent(),
                      rSpeedT.width(),
                      fmSpeed.height());

    configFont(p, "Open Sans", 66, "Regular");
    QFontMetricsF fmUnit(p.font());
    QRectF rUnitT = fmUnit.boundingRect(unit_template);
    QRectF unitRectT(x - rUnitT.width() / 2.0,
                     y_unit - fmUnit.ascent(),
                     rUnitT.width(),
                     fmUnit.height());

    bgBase = speedRectT.united(unitRectT).adjusted(-28, -18, 28, 18);
  }

  // 폭 20% 확대 + 센터 유지
  const qreal bgW = bgBase.width() * 1.2;
  const qreal bgH = bgBase.height();
  const QPointF bgC = bgBase.center();
  QRectF bgFixed(bgC.x() - bgW / 2.0, bgC.y() - bgH / 2.0, bgW, bgH);

  // -------------------------
  // Background color (30% brighter)
  // -------------------------
  QColor bgBright30(77, 77, 77, 160);

  // ✅ 패널 배경을 10% 더 투명하게 (alpha 160 -> 144)
  QColor panelBgColor(77, 77, 77, 144);

  // -------------------------
  // Cruise/Apply panel (left)
  // -------------------------
  const auto controls_state = sm["controlsState"].getControlsState();
  const float applyMaxSpeed_kph  = controls_state.getApplyMaxSpeed();
  const float cruiseMaxSpeed_kph = controls_state.getCruiseMaxSpeed();
  const bool is_cruise_set = (cruiseMaxSpeed_kph > 0.f && cruiseMaxSpeed_kph < 255.f);

  auto to_display_speed = [](float kph) -> int {
    if (kph <= 0.f) return 0;
    return (int)(kph + 0.5f);
  };

  // ✅ 패널 폭 10% 증가 (콘텐츠 폭 기준으로 같이 확대)
  // 2026-11-22: 20% narrower on request (bg 290 -> 232 px). The right edge
  // stays where it was, so the wheel, the steering bar and everything else
  // anchored to speed_panel_right_ keeps its place; only the left edge moves
  // in (261 -> 319 on 1920 px). The widest text, the current speed at 100 px
  // ("888" 198 px in Inter Bold, from the font's advance widths), still fits
  // with ~17 px each side.
  const qreal panel_bg_w = SPEED_PANEL_W;
  const qreal panel_content_w = panel_bg_w / 1.2;

  // How far below the reference box the panel sits: the bottom row's shared
  // drop (see BOTTOM_ROW_DROP).
  const qreal group_drop = BOTTOM_ROW_DROP;

  // The panel starts at the left margin (see SPEED_GROUP_X); the reference box
  // sets its bottom edge. Since the swap (2026-11-28) the NDA/HDA badge sits
  // above this panel rather than the board, and it overlapped the panel's top
  // by ~30 px (badge 657..711, panel from 681 on the 1880 x 1040 HUD). The
  // top edge now starts NDA_PANEL_CLEAR below the badge; the bottom edge
  // stays, as it is only ~18 px off the HUD's bottom already, so the panel is
  // that much shorter (341 -> ~301) and its three lines close up with it.
  // nda_badge_top_ comes from drawSpeedLimit on the previous paint (it runs
  // after this in drawHud) and is fixed for a given HUD size.
  // Both at SPEED_GROUP_K, as drawSpeedLimit draws them (S(54), S(10)).
  const qreal NDA_BADGE_H = std::lround(54 * SPEED_GROUP_K), NDA_PANEL_CLEAR = std::lround(10 * SPEED_GROUP_K);
  const qreal panel_bottom = bgFixed.bottom() + group_drop;
  qreal panel_top = bgFixed.top() + group_drop;
  if (nda_badge_top_ > 0) {
    panel_top = std::max(panel_top, nda_badge_top_ + NDA_BADGE_H + NDA_PANEL_CLEAR);
  }
  const qreal panel_bg_h = panel_bottom - panel_top;
  const qreal panel_content_h = panel_bg_h;

  QRectF panelBg(SPEED_GROUP_X,
                 panel_top,
                 panel_bg_w,
                 panel_bg_h);

  QRectF panelContent(panelBg.center().x() - panel_content_w / 2.0,
                      panelBg.top(),
                      panel_content_w,
                      panel_content_h);

  // Publish the panel box for the tiles drawBottomIcons stacks above it
  // (see the members' comment in onroad.h).
  speed_panel_top_ = (int)panelBg.top();
  speed_panel_cx_ = (int)panelBg.center().x();
  // The board now sits right of the panel, so the group's right edge is the
  // board's (see SPEED_GROUP_X).
  speed_panel_right_ = SPEED_BOARD_X + SPEED_BOARD_DRAWN_W;
  speed_panel_bottom_ = (int)std::lround(panelBg.top() + panelBg.height());

  // 패널 배경 (✅ 더 투명)
  p.setPen(Qt::NoPen);
  p.setBrush(panelBgColor);
  p.drawRoundedRect(panelBg, 22 * SPEED_GROUP_K, 22 * SPEED_GROUP_K);

  const int panel_cx = (int)panelContent.center().x();

  // 3줄을 패널 세로 중앙 기준으로 균등 배치.
  const int panel_cy = (int)panelContent.center().y();
  const int lineGap = (int)(panelContent.height() * 0.33);

  // 폰트
  // 70 / 100 before SPEED_GROUP_K.
  const int unifiedFont = (int)std::lround(70 * SPEED_GROUP_K);      // Cruise/Apply
  const int unifiedSpdFont = (int)std::lround(100 * SPEED_GROUP_K);  // Current Speed

  // drawTextWithColor 는 y 를 베이스라인으로 쓴다. 숫자를 원하는 높이에
  // "가운데" 놓으려면 자기 글자 높이의 절반만큼 내려야 한다. 높이 기준은
  // 실제 문자열이 아니라 "8" 로 고정해서, 값이 바뀌어도 줄이 흔들리지 않게 한다.
  // The "8" height per font is memoised: two fonts, the same every paint.
  static auto *eight_tables = new std::deque<FontTextRects>;
  auto baselineAt = [&](int center_y) {
    const QRect r8 = cachedTextRect(textRectsFor(eight_tables, p.font()), QStringLiteral("8"),
                                    [&] { return QFontMetrics(p.font()).boundingRect("8"); });
    return center_y + r8.height() / 2;
  };

  // Colors
  QColor cruiseGreen(120, 255, 120, 200);
  QColor naWhite(255, 255, 255, 180);
  QColor applyOrange(255, 127, 0, 200);

  // Cruise
  QString strCruise;
  configFont(p, "Inter", unifiedFont, "Bold");
  const int y_cruise = baselineAt(panel_cy - lineGap);
  if (is_cruise_set) {
    strCruise.sprintf("%d", to_display_speed(cruiseMaxSpeed_kph));
    drawTextWithColor(p, panel_cx, y_cruise, strCruise, cruiseGreen);
  } else {
    strCruise = "N/A";
    drawTextWithColor(p, panel_cx, y_cruise, strCruise, naWhite);
  }

  // Current Speed (숫자만, speedColor 유지)
  QColor curSpeedColor = speedColor;
  QString strCur;
  strCur.sprintf("%d", (int)(cur_speed + 0.5f));
  configFont(p, "Inter", unifiedSpdFont, "Bold");
  // 가운데 줄만 줄 간격의 1/20 만큼 위로. 픽셀 상수가 아니라 간격 비율이라
  // 패널 높이가 바뀌어도 비율이 유지된다.
  const int cur_speed_lift = lineGap / 20;
  drawTextWithColor(p, panel_cx, baselineAt(panel_cy - cur_speed_lift), strCur, curSpeedColor);

  // Apply
  QString strApply;
  if (is_cruise_set && applyMaxSpeed_kph > 0.f) {
    strApply.sprintf("%d", to_display_speed(applyMaxSpeed_kph));
  } else {
    strApply = "MAX";
  }
  configFont(p, "Inter", unifiedFont, "Bold");
  drawTextWithColor(p, panel_cx, baselineAt(panel_cy + lineGap), strApply, applyOrange);

  // Thin dividers between the three numbers so each reads as its own row
  // (2026-12-04, on request). Each sits halfway across the gap between the
  // glyphs above and below it ("8" heights, so the lines never move with the
  // value), 70% of the panel wide.
  {
    // boundingRect("8") above is the font's whole line height, so it only
    // sets the baselines. The glyph itself runs from baseline - cap height up
    // to the baseline; place each line midway between the real ink edges
    // (2026-12-04: the line-height version sat too high and cut into "N/A").
    const int base_cruise = y_cruise;
    const int base_apply = baselineAt(panel_cy + lineGap);   // Apply font still set
    const qreal cap_small = QFontMetrics(p.font()).tightBoundingRect("8").height();
    configFont(p, "Inter", unifiedSpdFont, "Bold");
    const int base_cur = baselineAt(panel_cy - cur_speed_lift);
    const qreal cap_big = QFontMetrics(p.font()).tightBoundingRect("8").height();
    const qreal y_top = (base_cruise + (base_cur - cap_big)) / 2.0;
    const qreal y_bot = (base_cur + (base_apply - cap_small)) / 2.0;
    const qreal half_w = panelBg.width() * 0.35;
    p.setPen(QPen(QColor(255, 255, 255, 110), 2, Qt::SolidLine, Qt::RoundCap));
    p.drawLine(QPointF(panel_cx - half_w, y_top), QPointF(panel_cx + half_w, y_top));
    p.drawLine(QPointF(panel_cx - half_w, y_bot), QPointF(panel_cx + half_w, y_bot));
  }

  p.restore();
}






QRect getRect(QPainter &p, int flags, QString text) {
  QFontMetrics fm(p.font());
  QRect init_rect = fm.boundingRect(text);
  return fm.boundingRect(init_rect, flags, text);
}


// Speed bump warning sign (red rounded triangle, amber face, black bump),
// drawn as vectors so it needs no image asset and stays sharp at any size.
// Coordinates are in a 1920 x 1695 design box (the reference sign's own
// proportions) and are fitted, centred, into `area`.
static void drawSpeedBumpSign(QPainter &p, const QRectF &area) {
  const qreal DW = 1920.0, DH = 1695.0;
  const qreal s = std::min(area.width() / DW, area.height() / DH);
  const QPointF o(area.center().x() - DW * s / 2, area.center().y() - DH * s / 2);
  auto P = [&](qreal x, qreal y) { return QPointF(o.x() + x * s, o.y() + y * s); };

  p.save();
  p.setRenderHint(QPainter::Antialiasing, true);

  // Rounded corners: fill a smaller triangle and stroke it with a thick,
  // round-joined pen of the same colour.
  const QPolygonF red_tri(QVector<QPointF>{P(960, 147), P(120, 1600), P(1800, 1600)});
  auto rounded = [&](const QColor &c, qreal pen_w) {
    QPen pen(c, pen_w * s, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    p.setPen(pen);
    p.setBrush(c);
    p.drawPolygon(red_tri);
  };
  rounded(Qt::white, 230);              // thin white rim
  rounded(QColor(0xD3, 0x1F, 0x25), 180);

  p.setPen(Qt::NoPen);
  p.setBrush(QColor(0xF8, 0xA7, 0x0F));
  p.drawPolygon(QPolygonF(QVector<QPointF>{P(960, 259), P(240, 1505), P(1680, 1505)}));

  // Bump: a base bar with a dome on top.
  QPainterPath bump;
  bump.moveTo(P(452, 1321));
  bump.lineTo(P(590, 1321));
  bump.cubicTo(P(700, 1175), P(830, 1135), P(960, 1135));
  bump.cubicTo(P(1090, 1135), P(1220, 1175), P(1329, 1321));
  bump.lineTo(P(1468, 1321));
  bump.lineTo(P(1468, 1413));
  bump.lineTo(P(452, 1413));
  bump.closeSubpath();
  p.setBrush(Qt::black);
  p.drawPath(bump);

  p.restore();
}

// Parking enforcement sign (red ring and slash over a black "P", the slash
// broken around the letter), drawn as vectors in a 512 x 512 design box
// fitted, centred, into `area`.
static void drawParkingSign(QPainter &p, const QRectF &area) {
  const qreal D = 512.0;
  const qreal s = std::min(area.width(), area.height()) / D;
  const QColor face(0xF8, 0xF8, 0xF8);
  const QColor red(0xFF, 0x2D, 0x2D);

  p.save();
  p.setRenderHint(QPainter::Antialiasing, true);
  p.translate(area.center().x() - D * s / 2, area.center().y() - D * s / 2);
  p.scale(s, s);

  // Face
  p.setPen(Qt::NoPen);
  p.setBrush(face);
  p.drawEllipse(QPointF(256, 256), 226, 226);

  // Slash, upper-left to lower-right. Its ends run under the ring.
  p.setPen(QPen(red, 36, Qt::SolidLine, Qt::FlatCap));
  p.drawLine(QPointF(112, 124), QPointF(388, 400));

  // "P", fitted to its box regardless of the font's metrics. A face-coloured
  // stroke first cuts the slash's gap around the letter.
  QFont font("Inter");
  font.setPixelSize(300);
  font.setBold(true);
  QPainterPath glyph;
  glyph.addText(0, 0, font, "P");
  const QRectF g = glyph.boundingRect();
  const QRectF box(190, 140, 175, 225);
  QTransform fit;
  fit.translate(box.left(), box.top());
  fit.scale(box.width() / g.width(), box.height() / g.height());
  fit.translate(-g.left(), -g.top());
  glyph = fit.map(glyph);

  p.setPen(QPen(face, 56, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  p.setBrush(face);
  p.drawPath(glyph);
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(0x1E, 0x1E, 0x1E));
  p.drawPath(glyph);

  // Ring last, so the slash ends and the gap stroke stay beneath it.
  p.setPen(QPen(red, 36));
  p.setBrush(Qt::NoBrush);
  p.drawEllipse(QPointF(256, 256), 190, 190);

  p.restore();
}

// SpeedLimit만 표시하고, Cruise/Apply(=MaxSpeed 박스)는 완전히 제거
// + 보드 위치20% 아래 이동(클램프)
// + roadLimit_Speed(SPEED LIMIT 박스)일 때 NDA/HDA 아이콘을 박스 위에 표시
// + 표지가 하나도 없으면 NDA/HDA 아이콘만 그 자리에 단독 표시
void NvgWindow::drawSpeedLimit(QPainter &p) {
  p.save();

  const SubMaster &sm = *(uiState()->sm);
  auto roadLimitSpeed = sm["roadLimitSpeed"].getRoadLimitSpeed();

  // A stopped receiver reads as "nothing": no icon, no board (see ndaFresh).
  const bool fresh = ndaFresh(sm);
  const int activeNDA = fresh ? roadLimitSpeed.getActive() : 0;
  const int roadLimit_Speed = fresh ? roadLimitSpeed.getRoadLimitSpeed() : 0;
  const int camType = fresh ? roadLimitSpeed.getCamType() : 0;
  const int camLimitSpeed = fresh ? roadLimitSpeed.getCamLimitSpeed() : 0;
  const int camLimitSpeedLeftDist = fresh ? roadLimitSpeed.getCamLimitSpeedLeftDist() : 0;
  const int sectionLimitSpeed = fresh ? roadLimitSpeed.getSectionLimitSpeed() : 0;
  const int sectionLeftDist = fresh ? roadLimitSpeed.getSectionLeftDist() : 0;

  int limit_speed = 0;
  int left_dist = 0;

  // A bump in the first SDI slot is drawn as the bump sign below, never as a
  // "10" camera board (road_speed_limiter fills its limit with 10).
  const bool cam_is_bump = camType == SPEED_BUMP_CAM_TYPE;

  if (!cam_is_bump && camLimitSpeed > 0 && camLimitSpeedLeftDist > 0) {
    limit_speed = camLimitSpeed;
    left_dist = camLimitSpeedLeftDist;
  } else if (sectionLimitSpeed > 0 && sectionLeftDist > 0) {
    limit_speed = sectionLimitSpeed;
    left_dist = sectionLeftDist;
  }

  // Speed bump ahead, only while the planner is approaching one.
  const int bump_dist = shownBumpDist(sm);
  const bool show_bump = bump_dist >= 0;

  // Parking enforcement camera ahead (first SDI slot). It carries no speed
  // limit, so it never reached the camera board before.
  const bool show_parking = !show_bump && activeNDA > 0 &&
                            camType == PARKING_CAM_TYPE && camLimitSpeedLeftDist > 0;

  // A sign (bump, then parking) takes the board's place; the camera/section
  // board returns once it is gone.
  const bool show_sign = show_bump || show_parking;
  const int sign_dist = show_bump ? bump_dist : camLimitSpeedLeftDist;
  const bool show_cam_or_section = !show_sign && (limit_speed > 0 && left_dist > 0);
  // TmapNda's road limit can stay frozen for kilometres during route guidance
  // (a TmapNda fault, 2026-11-27); the board still shows it as received.
  const bool show_road = (roadLimit_Speed > 0 && roadLimit_Speed < 200);

  // ============================================================
  // ✅ 15% 확대 스케일
  // ============================================================
  const float k = SPEED_GROUP_K;
  auto S = [&](int v) -> int { return (int)std::lround(v * k); };
  // A y laid out at full size, moved as the group shrinks toward the speed
  // panel's bottom edge (drawSpeed runs first and publishes it).
  auto toGroupBottom = [&](int y) -> int {
    return speed_panel_bottom_ > 0 ? (int)std::lround(speed_panel_bottom_ - (speed_panel_bottom_ - y) * k) : y;
  };

  // ---- layout base ----
  const int x_start = SPEED_BOARD_X;
  const int base_y_start = 70;        // 위치는 유지
  const int corner_radius = S(32);
  const QColor bgColor(0, 0, 0, 166);

  // ---- 20% 아래로 이동 (화면 하단 넘어가면 clamp) + 현재 보이던 위치에서 400 더 내리는 것----
  // + BOTTOM_ROW_DROP with the rest of the bottom row.
  const int desired_shift = (int)std::lround(height() * 0.20f) + 400 + BOTTOM_ROW_DROP;

  // Publish where the NDA/HDA badge sits, for the pedal tiles drawBottomIcons
  // stacks above it (see the members' comment in onroad.h). Always measured
  // against the road-limit board's geometry, and published before the early
  // return below, so the tiles hold one position instead of jumping between
  // board types or vanishing on a road with no published limit.
  // Laid out at full size first: the pedal tiles keep anchoring to the
  // badge's full-size box, then the road board and the badge shrink toward
  // the panel's bottom edge.
  int road_y_start = 0;
  {
    const int road_max_shift = std::max(0, height() - (base_y_start + 275) - 20);
    const int road_y_start_1 = base_y_start + std::clamp(desired_shift, 0, road_max_shift);
    tile_anchor_top_ = std::max(0, road_y_start_1 - 54 - 10);
    tile_anchor_cx_ = NDA_BADGE_X + SPEED_BOARD_W / 2;
    road_y_start = toGroupBottom(road_y_start_1);
    nda_badge_top_ = std::max(0, road_y_start - S(54) - S(10));
    // Where the road-type badge (drawBottomIcons) sits above: the road-limit
    // board's top when no board is drawn, the drawn board's top otherwise
    // (set again below).
    speed_board_top_ = road_y_start;
    nda_badge_cx_ = NDA_BADGE_X + S(210) / 2;
  }

  // Where the NDA/HDA badge is drawn: NDA_PANEL_GAP over the speed panel
  // (2026-12-04, on request: 8 px sat too tight, centred between the tiles
  // and the panel too far off it). nda_badge_top_ keeps the old box, which
  // the speed panel's top is laid out from.
  constexpr int NDA_PANEL_GAP = 16;
  auto ndaDrawTop = [&](int h) {
    const int panel_top = speed_panel_top_ > 0 ? speed_panel_top_ : nda_badge_top_ + S(54) + S(10);
    return std::max(0, panel_top - NDA_PANEL_GAP - h);
  };

  if (!show_sign && !show_cam_or_section && !show_road) {
    // No board: the NDA / HDA icon still shows that TmapNda is connected, in
    // the spot it had above the SPEED LIMIT board (nda_badge_top_, published
    // above). A camera / bump board draws it above itself as before.
    if (activeNDA > 0) {
      const int w = S(120);
      const int h = S(54);
      p.setOpacity(1.f);
      p.drawPixmap(NDA_BADGE_X + (S(SPEED_BOARD_W) - w) / 2, ndaDrawTop(h), w, h,
                   (activeNDA == 1) ? ic_nda : ic_hda);
    }
    p.restore();
    return;
  }

  int needed_h = 0;
  if (show_sign) {
    needed_h = S(210) + S(110);
  } else if (show_cam_or_section) {
    const int board_w = S(SPEED_BOARD_W);
    // 원형 표지(보드) + 아래 거리 pill 여유
    needed_h = board_w + S(110);
  } else { // show_road
    needed_h = S(275);
  }

  const int max_shift = std::max(0, height() - (base_y_start + needed_h) - S(20));
  const int y_shift = std::clamp(desired_shift, 0, max_shift);
  int y_start = base_y_start + y_shift;
  if (!show_sign && !show_cam_or_section) y_start = road_y_start;

  // A sign or camera board carries a distance pill under it, and the clamp
  // above left 50 px of empty road below that pill against the speed panel's
  // ~20 beside it. Its pill's bottom now lines up with the panel's bottom
  // edge (2026-11-24, on request), so the two share one bottom margin; the
  // board, and the NDA icon above it, come down with it. drawSpeed runs first
  // in drawHud and publishes the panel's edge. The pill ends board_h + 90
  // below y_start: 15 gap + 55 font + 10 + 10 pad (draw_dist_pill).
  if ((show_sign || show_cam_or_section) && speed_panel_bottom_ > 0) {
    const int board_h = S(SPEED_BOARD_W);
    const int pill_end = board_h + S(15) + S(55) + S(10) + S(10);
    y_start = std::clamp(speed_panel_bottom_ - pill_end, base_y_start, height() - pill_end);
  }
  speed_board_top_ = y_start;

  // ---- NDA/HDA 아이콘 ----
  // 어느 표지가 그려지든 그 표지 바로 위에 중앙 정렬한다. CAM/SECTION 분기는
  // x_icon = 280 으로 고정돼 있었는데, 그 자리가 속도 패널(x 268~558) 안쪽이라
  // 배지가 패널 위에 겹쳐 그려졌다. 아래 폭만 분기하면 두 경우가 같아진다.
  if (activeNDA > 0) {
    const int w = S(120);
    const int h = S(54);
    const int board_width = S(SPEED_BOARD_W);
    const int x_icon = NDA_BADGE_X + (board_width - w) / 2;
    const int y_icon = ndaDrawTop(h);

    p.setOpacity(1.f);
    p.drawPixmap(x_icon, y_icon, w, h, (activeNDA == 1) ? ic_nda : ic_hda);
  }

  p.setOpacity(1.f);

  QString str;

  // Distance pill centred under a board: "85m" / "1.2km".
  auto draw_dist_pill = [&](int board_width, int board_height, int dist) {
    QString s_dist;
    if (dist < 1000) s_dist.sprintf("%dm", dist);
    else s_dist.sprintf("%.1fkm", dist / 1000.f);

    QFont font("Inter");
    font.setPixelSize(S(55));
    font.setStyleName("Bold");
    const int w_txt = QFontMetrics(font).width(s_dist);
    const int pad = S(10);
    const int center_x = x_start + board_width / 2;

    QRect rc(center_x - w_txt / 2, y_start + board_height + S(15), w_txt, font.pixelSize() + S(10));
    rc.adjust(-pad * 2, -pad, pad * 2, pad);

    p.setPen(Qt::NoPen);
    p.setBrush(bgColor);
    p.drawRoundedRect(rc, S(20), S(20));

    configFont(p, "Inter", S(55), "Bold");
    p.setBrush(Qt::NoBrush);
    p.setPen(QColor(255, 255, 255, 230));
    p.drawText(rc, Qt::AlignCenter | Qt::AlignVCenter, s_dist);
  };

  // ------------------------------------------------------------
  // 방지턱 / 주차단속 (표지 + 아래 남은 거리 pill)
  // ------------------------------------------------------------
  if (show_sign) {
    const int board_width = S(210);
    const int board_height = board_width;

    p.setPen(Qt::NoPen);
    p.setBrush(bgColor);
    p.drawRoundedRect(QRectF(x_start, y_start, board_width, board_height), corner_radius, corner_radius);

    const int pad = S(14);
    const QRectF sign_rect(x_start + pad, y_start + pad, board_width - 2 * pad, board_height - 2 * pad);
    if (show_bump) drawSpeedBumpSign(p, sign_rect);
    else drawParkingSign(p, sign_rect);

    draw_dist_pill(board_width, board_height, sign_dist);
  }

  // ------------------------------------------------------------
  // CAM/SECTION 제한속도 (원형 표지 + 아래 거리 pill)
  // ------------------------------------------------------------
  else if (show_cam_or_section) {
    const int board_width = S(SPEED_BOARD_W);
    const int board_height = board_width;

    // background
    p.setPen(Qt::NoPen);
    p.setBrush(bgColor);
    p.drawRoundedRect(QRectF(x_start, y_start, board_width, board_height), corner_radius, corner_radius);

    // inner circle
    QRect board_rect(x_start, y_start, board_width, board_width);

    int padding = S(14);
    board_rect.adjust(padding, padding, -padding, -padding);
    p.setBrush(QBrush(Qt::white));
    p.drawEllipse(board_rect);

    padding = S(18);
    board_rect.adjust(padding, padding, -padding, -padding);
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(Qt::red, S(25)));
    p.drawEllipse(board_rect);

    // speed text
    p.setPen(QPen(Qt::black, padding));
    str.sprintf("%d", limit_speed);
    // The board no longer widens to 230 for a three-digit limit -- the speed
    // panel is only SPEED_BOARD_PANEL_GAP to its right now -- so the number
    // shrinks instead to stay inside the red ring.
    configFont(p, "Inter", S(limit_speed < 100 ? 70 : 58), "Bold");

    QRect text_rect = getRect(p, Qt::AlignCenter, str);
    QRect b_rect = board_rect;
    text_rect.moveCenter({b_rect.center().x(), 0});
    text_rect.moveTop(b_rect.top() + (b_rect.height() - text_rect.height()) / 2);
    p.drawText(text_rect, Qt::AlignCenter, str);

    draw_dist_pill(board_width, board_height, left_dist);
  }

  // ------------------------------------------------------------
  // 일반 도로 제한속도 (SPEED LIMIT 박스)
  // ------------------------------------------------------------
  else if (show_road) {
    const int board_width = S(210);
    const int board_height = S(275);

    // background
    p.setPen(Qt::NoPen);
    p.setBrush(bgColor);
    p.drawRoundedRect(QRectF(x_start, y_start, board_width, board_height), corner_radius, corner_radius);

    QRectF board_rect(x_start, y_start, board_width, board_height);

    int padding = S(14);
    board_rect.adjust(padding, padding, -padding, -padding);
    p.setBrush(QBrush(Qt::white));
    p.drawRoundedRect(board_rect, corner_radius - padding / 2, corner_radius - padding / 2);

    padding = S(10);
    board_rect.adjust(padding, padding, -padding, -padding);
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(Qt::black, padding));
    p.drawRoundedRect(board_rect, corner_radius - S(12), corner_radius - S(12));

    // "SPEED LIMIT"
    {
      str = "SPEED\nLIMIT";
      configFont(p, "Inter", S(35), "Bold");

      QRect text_rect = getRect(p, Qt::AlignCenter, str);
      QRect b_rect(board_rect.x(), board_rect.y(), board_rect.width(), board_rect.height() / 2);
      text_rect.moveCenter({b_rect.center().x(), 0});
      text_rect.moveTop(b_rect.top() + S(20));
      p.setPen(QColor(0, 0, 0, 255));
      p.drawText(text_rect, Qt::AlignCenter, str);
    }

    // road limit number
    {
      str.sprintf("%d", roadLimit_Speed);
      configFont(p, "Inter", S(75), "Bold");

      QRect text_rect = getRect(p, Qt::AlignCenter, str);
      QRect b_rect(board_rect.x(),
                   board_rect.y() + board_rect.height() / 2,
                   board_rect.width(),
                   board_rect.height() / 2);
      text_rect.moveCenter({b_rect.center().x(), 0});
      text_rect.moveTop(b_rect.top() + S(3));
      p.setPen(QColor(0, 0, 0, 255));
      p.drawText(text_rect, Qt::AlignCenter, str);
    }
  }

  p.setOpacity(1.f);
  p.restore();
}



template <class T>
float interp(float x, std::initializer_list<T> x_list, std::initializer_list<T> y_list, bool extrapolate)
{
  std::vector<T> xData(x_list);
  std::vector<T> yData(y_list);
  int size = xData.size();

  int i = 0;
  if(x >= xData[size - 2]) {
    i = size - 2;
  }
  else {
    while ( x > xData[i+1] ) i++;
  }
  T xL = xData[i], yL = yData[i], xR = xData[i+1], yR = yData[i+1];
  if (!extrapolate) {
    if ( x < xL ) yR = yL;
    if ( x > xR ) yL = yR;
  }

  T dydx = ( yR - yL ) / ( xR - xL );
  return yL + dydx * ( x - xL );
}

// LaneChangeLowSpeed [km/h] for the blinker label, read once per blinker episode
// (the setting only changes offroad): -1 = read it on the next blinker.
static int lane_change_low_speed_kph = -1;

// Side Blind Zone Alert from the car (carState.left/rightBlindspot, GM 0x142
// byte 0 bits 6/7), shown on that side so the driver can check it against the
// mirror light: the left/right assignment came from a statistical match on the
// 2026-11-25 drive and is not confirmed yet.
void NvgWindow::drawBlindSpot(QPainter &p) {
  const auto car_state = (*uiState()->sm)["carState"].getCarState();
  const bool sides[2] = {car_state.getLeftBlindspot(), car_state.getRightBlindspot()};
  if (!sides[0] && !sides[1]) return;
  // A red glow fading in from that screen edge, readable from the corner of
  // the eye without reading anything, and a small car marker low on that edge
  // (the radar watches beside and behind the car, not the lane ahead).
  constexpr int GLOW_W = 150;
  constexpr int CAR_W = 44, CAR_H = 70, CAR_MARGIN = 26;
  const int top = header_h;
  const int h = height() - top;
  p.save();
  p.setPen(Qt::NoPen);
  for (int i = 0; i < 2; i++) {
    if (!sides[i]) continue;
    const bool left = i == 0;
    const int x0 = left ? 0 : width() - GLOW_W;
    QLinearGradient glow(left ? 0 : width(), 0, left ? GLOW_W : width() - GLOW_W, 0);
    glow.setColorAt(0.0, QColor(235, 30, 30, 200));
    glow.setColorAt(1.0, QColor(235, 30, 30, 0));
    p.setBrush(glow);
    p.drawRect(x0, top, GLOW_W, h);

    const int cx = left ? CAR_MARGIN : width() - CAR_MARGIN - CAR_W;
    const int cy = height() * 2 / 3 - CAR_H / 2;
    p.setBrush(QColor(255, 255, 255, 235));
    p.drawRoundedRect(cx, cy, CAR_W, CAR_H, 12, 12);
    p.setBrush(QColor(235, 30, 30, 235));
    p.drawRoundedRect(cx + 7, cy + 10, CAR_W - 14, 18, 5, 5);   // windscreen
    p.drawRoundedRect(cx + 7, cy + CAR_H - 22, CAR_W - 14, 12, 4, 4);   // rear window
  }
  p.restore();
}

// The blinker strip is 30 px wide (2026-11-28, on request), wider than the
// 20 px border: OnroadWindow paints the border's 20 px, the HUD the 10 px
// just inside it.
static constexpr int BORDER_BLINK_W = 30;
static constexpr int BORDER_BLINK_EXTRA = BORDER_BLINK_W - bdr_s;

void NvgWindow::drawTurnSignals(QPainter &p) {
  if (border_blink_lit_) {
    p.setOpacity(1.0);
    if (border_blink_side_ & 1) p.fillRect(QRect(0, 0, BORDER_BLINK_EXTRA, height()), border_blink_color_);
    if (border_blink_side_ & 2)
      p.fillRect(QRect(width() - BORDER_BLINK_EXTRA, 0, BORDER_BLINK_EXTRA, height()), border_blink_color_);
  }
  const SubMaster &sm = *(uiState()->sm);
  const auto car_state = sm["carState"].getCarState();
  const bool left_on = car_state.getLeftBlinker();
  const bool right_on = car_state.getRightBlinker();

  // nothing to show with both off, and hazards shouldn't paint both edges
  if (left_on == right_on) {
    lane_change_low_speed_kph = -1;
    p.setOpacity(1.0);
    return;
  }
  QString label;
  const QColor color = laneChangeStageColor(laneChangeStage(sm, &label));
  const int cy = height() / 2;
  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  p.setOpacity(1.0);

  // The HUD arrow is gone (2026-11-28, on request): the blinker now shows as
  // the screen border's side blinking (OnroadWindow::updateState). Only the
  // status label is left, centred on the screen above the lane alert box
  // (OnroadAlerts), at the height the left label had (y 366..426 on the
  // 1880 x 1040 HUD), clear of the tile group (x <= 632) on the left.
  // 2026-12-05, on request: twice the size (40 -> 80 px) in a dark box edged
  // in the stage colour, the text in that colour too, centred where the old
  // label was -- the bare 40 px text was hard to catch at a glance.
  if (!label.isEmpty()) {
    constexpr qreal PAD_X = 40, PAD_Y = 22;
    configFont(p, "Open Sans", 80, "Bold");
    // A long label (회전 자동 시작) gets a smaller font rather than a box that
    // reaches the tile group on the left (x <= 632 on the 1880 px HUD).
    const qreal max_w = width() - 2. * 650;
    const qreal tw80 = QFontMetricsF(p.font()).horizontalAdvance(label);
    if (tw80 + 2 * PAD_X > max_w && tw80 > 0) {
      configFont(p, "Open Sans", std::max(40, int(80 * (max_w - 2 * PAD_X) / tw80)), "Bold");
    }
    const QFontMetricsF fm(p.font());
    const qreal ink = fm.tightBoundingRect("차선변경").height();
    const qreal tw = fm.horizontalAdvance(label);
    const qreal mid_y = cy - TURN_ARROW_H - 30 - 30;   // the old label's centre
    const QRectF box(width() / 2. - tw / 2 - PAD_X, mid_y - ink / 2 - PAD_Y, tw + 2 * PAD_X, ink + 2 * PAD_Y);
    p.setPen(QPen(color, 5));
    p.setBrush(QColor(0, 0, 0, 190));
    p.drawRoundedRect(box, 18, 18);
    p.setPen(color);
    p.drawText(QPointF(width() / 2. - tw / 2, mid_y + ink / 2 - 2), label);
  }

  p.restore();
}

// The blinker's lane-change stage (see laneChangeStageColor) and its label.
// The blinker alone doesn't say whether openpilot will actually move the car
// over; the planner's lane change state, the ATC instruction and the Community
// LaneChangeLowSpeed setting do.
static int laneChangeStage(const SubMaster &sm, QString *label) {
  const auto car_state = sm["carState"].getCarState();
  const auto lp = sm["lateralPlan"].getLateralPlan();
  const auto lc_state = lp.getLaneChangeState();
  const bool changing = lc_state == cereal::LateralPlan::LaneChangeState::LANE_CHANGE_STARTING ||
                        lc_state == cereal::LateralPlan::LaneChangeState::LANE_CHANGE_FINISHING;
  const bool armed = lc_state == cereal::LateralPlan::LaneChangeState::PRE_LANE_CHANGE;

  // With a navigation (ATC) instruction: from 15 km/h the blinker (a tap is
  // enough) moves the car one lane when there is room, under 15 the driver
  // does it by hand (desire_helper.py ATC_TAP_SPEED_MIN). Otherwise: under 30 km/h a nudge starts it
  // (LANE_CHANGE_LOW_SPEED, the LaneChangeLowSpeed param), from there the
  // blinker alone after 1 s.
  const QString atc = ndaFresh(sm)
      ? QString::fromUtf8(sm["roadLimitSpeed"].getRoadLimitSpeed().getAtcType().cStr())
      : QString();
  const bool atc_lane = (atc.startsWith("fork ") || atc.startsWith("atc ") || atc.startsWith("turn ")) &&
                        !atc.contains("prepare");

  if (lane_change_low_speed_kph < 0) {
    const int kph = QString::fromStdString(Params().get("LaneChangeLowSpeed")).toInt();
    lane_change_low_speed_kph = (kph == 40 || kph == 50 || kph == 60) ? kph : 30;
  }

  // The blinker as a turn signal (2026-12-02, on request). Within
  // ATC_TURN_NO_LANE_CHANGE_M (100 m, desire_helper.py) of an ATC turn point,
  // a blinker on the turn's side never starts a lane change: it waits for the
  // turn, which then steers on its own. The lane-change stages read backwards
  // there (12-01 drives: orange 자동 대기 while no change could start, red
  // while the car was turning), so the turn gets its own: 회전 대기 (orange),
  // 회전 중 (orange, fast), and under 10 km/h, where the EPS does not steer,
  // 직접 회전 (red). 회전 중 follows the planner's turn desire, which also
  // covers a blinker-only turn; the desire is re-pulsed (desire_helper.py
  // TURN_REPULSE_GAP_FRAMES, 100 ms gaps), so it is held TURN_DESIRE_HOLD_MS.
  static double turn_desire_t = -1e9;
  constexpr double TURN_DESIRE_HOLD_MS = 600.;
  const bool engaged = uiState()->status == STATUS_ENGAGED;
  const auto desire = lp.getDesire();
  const double now_ms = millis_since_boot();
  if (engaged && (desire == cereal::LateralPlan::Desire::TURN_LEFT ||
                  desire == cereal::LateralPlan::Desire::TURN_RIGHT)) {
    turn_desire_t = now_ms;
  }
  const bool turning = engaged && now_ms - turn_desire_t <= TURN_DESIRE_HOLD_MS;
  bool turn_wait = false;
  if (engaged && !turning && !changing && ndaFresh(sm)) {
    const bool left_on = car_state.getLeftBlinker();
    const float dist = sm["roadLimitSpeed"].getRoadLimitSpeed().getXDistToTurn();
    // ATC_TURN_SIDE_NO_LANE_CHANGE_M (500 m, desire_helper.py, 2026-12-08):
    // the turn-side blinker never starts a lane change there, at any stage.
    turn_wait = ((left_on && (atc.startsWith("atc left") || atc.startsWith("turn left"))) ||
                 (!left_on && (atc.startsWith("atc right") || atc.startsWith("turn right")))) &&
                dist > 0.f && dist <= 500.f;
  }

  QString text;
  int stage = 0;
  if (changing) {
    stage = 2;
    text = "차선변경 중";
  } else if (turning || turn_wait) {
    // LKAS drops under 10 km/h and comes back above 12 (eps-fault hysteresis).
    static bool turn_slow = false;
    if (car_state.getVEgo() < 10 / 3.6f) turn_slow = true;
    else if (car_state.getVEgo() > 12 / 3.6f) turn_slow = false;
    if (turn_slow) {
      stage = 3;   // red, as described above; it read sky blue until 2026-12-05
      text = "직접 회전";
    } else if (turning) {
      stage = 2;
      text = "회전 중";
    } else if (lp.getTurnAutoReady()) {
      // 2026-12-08, on request: say that the car starts the turn by itself at
      // the turn start point (desire_helper.py turn_start_m); 회전 대기 left
      // that unclear.
      stage = 1;
      text = "회전 자동 시작";
    } else {
      // The driver cancelled this turn, or turn desires are off: the car will
      // not turn by itself here.
      stage = 3;
      text = "직접 회전";
    }
  } else if (armed && (lp.getLaneChangeHoldReason() == 1 ||
                       (lp.getLaneChangeDirection() == cereal::LateralPlan::LaneChangeDirection::LEFT
                         ? car_state.getLeftBlindspot()
                         : lp.getLaneChangeDirection() == cereal::LateralPlan::LaneChangeDirection::RIGHT &&
                           car_state.getRightBlindspot()))) {
    // A car in the blind zone on the change side: the planner holds the change
    // (desire_helper.py BSM hold) until it has been clear for a while. The same
    // test as controlsd's laneChangeBlocked event (2026-12-02), or the
    // planner's own hold reason, which also covers the hold after the zone
    // clears.
    stage = 3;
    text = "옆 차 대기";
  } else if (armed && lp.getLaneChangeHoldReason() == 2) {
    // The change would start (an unused ATC tap, the automatic start or a
    // nudge) but the planner sees no lane or room on that side, or a wall
    // right beyond our line (desire_helper.py _hold_reason, 2026-12-02 on
    // request: 자동 대기 read the same whether it was about to go or blocked).
    // Red like 옆 차 대기 (on request): the change cannot start now. It turns
    // back to 자동 대기 the moment the room shows up.
    stage = 3;
    text = "공간 없음";
  } else if (armed) {
    // The planner says whether the wait will still end on its own
    // (autoLaneChangePending, 2026-12-02). Speed alone read orange for a
    // blinker held while the car sped past LaneChangeLowSpeed, or held on
    // after a change: the 1 s automatic window had passed, so a nudge (or,
    // under ATC, a fresh tap) was needed.
    if (lp.getAutoLaneChangePending()) {
      stage = 4;
      text = "자동 대기";
    } else {
      // Near a turn (100 m) or fork (60 m) point no change starts at all, not
      // even on a nudge (desire_helper.py _near_point_no_lane_change), so the
      // driver moves across by hand: never ask for a nudge there.
      bool near_point = false;
      if (ndaFresh(sm)) {
        const float dist = sm["roadLimitSpeed"].getRoadLimitSpeed().getXDistToTurn();
        const bool fork = atc.startsWith("fork left") || atc.startsWith("fork right");
        const bool turn = atc.startsWith("turn left") || atc.startsWith("turn right") ||
                          atc.startsWith("atc left") || atc.startsWith("atc right");
        near_point = dist > 0.f && ((fork && dist <= 60.f) || (turn && dist <= 100.f));
      }
      text = (atc_lane || near_point) ? "직접 변경" : "핸들 밀기";
    }
  } else {
    // planner isn't arming: not engaged, or under LANE_CHANGE_SPEED_MIN
    // (10 = desire_helper.py). The hint names the speed the car moves across
    // by itself from (2026-11-28, on request): ATC_TAP_SPEED_MIN under a
    // navigation instruction, otherwise the Community 차선변경 자동 시작 속도
    // (LaneChangeLowSpeed), or 10 when auto lane change is off.
    if (uiState()->status == STATUS_ENGAGED && car_state.getVEgo() < 10 / 3.6f) {
      const int kph = atc_lane ? 15 : (lp.getAutoLaneChangeEnabled() ? lane_change_low_speed_kph : 10);
      text = QString("%1km/h+").arg(kph);
    }
  }
  if (label) *label = text;
  return stage;
}

// Text with a dark drop shadow (carrot draws its HUD text with a border and a
// shadow). y is the baseline; centre = true centres it on x.
static void drawShadowText(QPainter &p, qreal x, qreal y, const QString &text,
                           const QColor &color, bool centre) {
  if (text.isEmpty()) return;
  const qreal w = centre ? QFontMetricsF(p.font()).horizontalAdvance(text) : 0.;
  const QPointF pos(x - w / 2., y);
  p.setPen(QColor(0, 0, 0, 200));
  p.drawText(pos + QPointF(3, 3), text);
  p.setPen(color);
  p.drawText(pos, text);
}

// AutoTurnControl turn-info box: carrot hud_renderer.py _draw_turn_info_hud()
// (carrot-wip 77dd3335), on carrot's fonts a step up (2026-11-24).
// Data: road_speed_limiter.py -> roadLimitSpeed.
// Differences: the ATC backdrop is drawn only while ATC acts ("none" is
// truthy in carrot and paints it solid green even with ATC off), and a
// cancelled fork is grey. Shown only while a route is being guided, like carrot.
//
// 2026-12-03 (on request): 210 px tall instead of 300, every font the same.
// The turn icon and its distance fill a left column; beside them three rows:
//   1  the guidance text as a 방면, then the turn in words ("초량2동 방면 좌회전")
//   2  "도착: 75분(13:19)" and the distance at the right (since 2026-12-05)
//   3  the camera description (green tag), else the road name; a long
//      description shrinks to fit, then wraps onto rows 2-3, hiding row 2
// Rows are placed on the glyphs' ink, not the font's line height: three
// line heights (68 + 73 + 68) are more than the box.


// Splits text into at most two lines no wider than avail, breaking at a space
// or before '(' where one is in reach, else between any two characters
// (Hangul breaks anywhere). The second line is elided if it still does not fit.
static QStringList wrapTwoLines(const QFontMetricsF &fm, const QString &text, qreal avail) {
  if (fm.horizontalAdvance(text) <= avail) return {text};
  int fit = 1;
  while (fit < text.size() && fm.horizontalAdvance(text.left(fit + 1)) <= avail) fit++;
  int cut = fit;
  for (int i = fit; i > fit / 2; i--) {
    if (i < text.size() && (text[i] == ' ' || text[i] == '(')) { cut = i; break; }
  }
  const QString first = text.left(cut).trimmed();
  const QString rest = text.mid(cut).trimmed();
  return {first, fm.elidedText(rest, Qt::ElideRight, avail)};
}

void NvgWindow::drawTurnInfo(QPainter &p) {
  const SubMaster &sm = *(uiState()->sm);
  if (!ndaFresh(sm)) return;   // road_speed_limiter not publishing: never show a frozen box
  const auto nda = sm["roadLimitSpeed"].getRoadLimitSpeed();
  const int go_dist = nda.getGoPosDist();
  const int go_time = nda.getGoPosTime();
  if (!(go_dist > 0 && go_time > 0)) return;

  if (width() < 1200) return;                   // carrot skips narrow screens too
  // Every size below is the 551 px box's, scaled by RIGHT_COLUMN_K (2026-12-04:
  // the box 15% wider and taller, its fonts 15% larger).
  auto K = [](qreal v) { return v * RIGHT_COLUMN_K; };
  auto KF = [](int px) { return (int)std::lround(px * RIGHT_COLUMN_K); };
  const QRect box = rightColumnLayout(width(), height()).turn_box;
  const qreal x0 = box.left(), y0 = box.top();
  const qreal box_w = box.width(), box_h = box.height();

  // Left column: the ATC backdrop, the icon (TURN_ICON 140) and the distance.
  const qreal COL_PAD = K(8), COL_W = K(160);
  const qreal col_cx = x0 + COL_PAD + COL_W / 2;
  const qreal icon_cy = y0 + K(6) + K(70);      // icon top 6 px inside the box
  const qreal dist_base = y0 + box_h - K(16);
  // Right column: three rows, baselines on the ink (Hangul ~0.82 em above the
  // baseline, digits ~0.72 em).
  const qreal tx = x0 + COL_PAD + COL_W + K(16);
  const qreal tr = x0 + box_w - K(18);             // right end of the text
  const qreal avail = tr - tx;
  const qreal row1_base = y0 + K(54);             // 52 px: ink ~11..58
  const qreal row2_base = y0 + K(118);            // 56 px: ink ~72..123
  const qreal row3_base = y0 + box_h - K(20);     // 50 px: tag ~142..202

  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  p.setOpacity(1.0);

  p.setPen(QPen(QColor(255, 255, 255), 2));
  p.setBrush(QColor(0, 0, 0, 120));
  p.drawRoundedRect(QRectF(x0, y0, box_w, box_h), K(30), K(30));

  const QColor white(255, 255, 255);

  // turn icon, ATC state backdrop, distance
  const int turn_info = nda.getXTurnInfo();
  if (turn_info > 0) {
    const QString atc = QString::fromUtf8(nda.getAtcType().cStr());
    if (!atc.isEmpty() && !atc.startsWith("none")) {
      QColor fill(0, 228, 48);                                       // acting
      if (atc.contains("prepare")) fill = QColor(20, 110, 230);     // not yet in range: blue (was faint green, 2026-12-04)
      else if (atc.contains("canceled")) fill = QColor(150, 150, 150, 170);
      p.setPen(QPen(QColor(0, 0, 0), 1));
      p.setBrush(fill);
      p.drawRoundedRect(QRectF(x0 + COL_PAD, y0 + K(6), COL_W, box_h - K(12)), K(15), K(15));
    }

    const QPixmap *icon = nullptr;
    switch (turn_info) {
      case 1: icon = &ic_nav_turn_l; break;
      case 2: icon = &ic_nav_turn_r; break;
      case 3: icon = &ic_nav_fork_l; break;
      case 4: icon = &ic_nav_fork_r; break;
      case 5: icon = &ic_nav_rotary; break;
      case 6: icon = &ic_nav_tollgate; break;
      case 7: icon = &ic_nav_uturn; break;
      default: break;
    }
    if (icon != nullptr && !icon->isNull()) {
      p.drawPixmap(QPointF(col_cx - icon->width() / 2., icon_cy - icon->height() / 2.), *icon);
    } else {
      const QString t = turn_info == 6 ? QString("TG")
                      : turn_info == 8 ? QString("목적지")
                      : QString("감속:%1").arg(turn_info);
      configFont(p, "Open Sans", KF(42), "Bold");
      drawShadowText(p, col_cx, icon_cy + K(14), t, white, true);
    }

    const int dist = (int)nda.getXDistToTurn();
    if (dist > 0) {
      const QString d = dist < 1000 ? QString("%1 m").arg(dist)
                                    : QString("%1 km").arg(dist / 1000.0, 0, 'f', 1);
      // 52 px, smaller until it fits the column: "31.9 km" (a far fork on a
      // highway) ran 15 px past each side onto the road name (2026-12-03).
      int dist_px = KF(52);
      for (; dist_px > KF(34); dist_px -= 2) {
        configFont(p, "Open Sans", dist_px, "Bold");
        if (QFontMetricsF(p.font()).horizontalAdvance(d) <= COL_W - K(10)) break;
      }
      configFont(p, "Open Sans", dist_px, "Bold");
      drawShadowText(p, col_cx, dist_base, d, white, true);
    }
  }

  // Text column, 2026-12-04 (on request): fonts 15% under the box's scale
  // (TEXT_K), and the rows run edge to edge, all white (rows below).
  constexpr float TEXT_K = 0.85f;
  auto TF = [&](int px) { return (int)std::lround(px * RIGHT_COLUMN_K * TEXT_K); };   // 52 -> 51
  constexpr qreal PAIR_GAP = 16;   // least space between a row's left and right text

  // A row with `left` from tx and `right` ending at tr, both at the largest
  // size from `from` down to `floor` that keeps them PAIR_GAP apart; left is
  // elided if even the floor does not fit. 1 px steps (2026-12-05, on
  // request): 2 px steps left up to ~40 px empty before the right text.
  auto pairRow = [&](qreal base, const QString &left, const QString &right, int from, int floor) {
    int px = from;
    for (; px > floor; px--) {
      configFont(p, "Open Sans", px, "Bold");
      const QFontMetricsF fm(p.font());
      if (fm.horizontalAdvance(left) + PAIR_GAP + fm.horizontalAdvance(right) <= avail) break;
    }
    configFont(p, "Open Sans", px, "Bold");
    const QFontMetricsF fm(p.font());
    const qreal right_w = right.isEmpty() ? 0 : fm.horizontalAdvance(right);
    if (!right.isEmpty()) drawShadowText(p, tr - right_w, base, right, white, false);
    const qreal left_w = avail - (right.isEmpty() ? 0 : right_w + PAIR_GAP);
    drawShadowText(p, tx, base, fm.elidedText(left, Qt::ElideRight, left_w), white, false);
  };

  const QDateTime eta = QDateTime::currentDateTimeUtc().toOffsetFromUtc(9 * 3600).addSecs(go_time);
  // No space before km: row 2 holds the time, the arrival and this in one line.
  const QString km = go_dist < 10000 ? QString("%1km").arg(go_dist / 1000.0, 0, 'f', 1)
                                     : QString("%1km").arg(go_dist / 1000);
  // Minutes only, 75분 rather than 1시간 15분 (2026-12-05, on request).
  const QString dur = QString("%1분").arg((go_time + 59) / 60);
  // Row 1 reads "초량2동 방면 좌회전" (2026-12-05, on request): the guidance
  // text as a 방면, then the turn in words. Not for the destination itself.
  QString tbt = QString::fromUtf8(nda.getTbtMainText().cStr()).trimmed();
  const QString BANGMYEON = QString::fromUtf8("방면");
  if (!tbt.isEmpty() && turn_info != 8 && !tbt.endsWith(BANGMYEON)) tbt += " " + BANGMYEON;
  QString turn_word;
  switch (turn_info) {
    case 1: turn_word = "좌회전"; break;
    case 2: turn_word = "우회전"; break;
    case 3: turn_word = "왼쪽 분기"; break;
    case 4: turn_word = "오른쪽 분기"; break;
    case 5: turn_word = "회전교차로"; break;
    case 6: turn_word = "톨게이트"; break;
    case 7: turn_word = "유턴"; break;
    // 8, the destination: the icon column already says 목적지 (2026-12-05).
    default: break;
  }
  // Row 1: the 방면 (elided if need be), the turn word right after it, and
  // `right` (the time left, when a two-line tag takes its row) at the right
  // end; all at one size, from TF(52) down to TF(40) (1 px steps) until they fit.
  auto row1 = [&](const QString &right) {
    const qreal GAP = 14;
    int px = TF(52);
    for (; px > TF(40); px--) {
      configFont(p, "Open Sans", px, "Bold");
      const QFontMetricsF fm(p.font());
      qreal need = fm.horizontalAdvance(tbt);
      if (!turn_word.isEmpty()) need += (tbt.isEmpty() ? 0 : GAP) + fm.horizontalAdvance(turn_word);
      if (!right.isEmpty()) need += PAIR_GAP + fm.horizontalAdvance(right);
      if (need <= avail) break;
    }
    configFont(p, "Open Sans", px, "Bold");
    const QFontMetricsF fm(p.font());
    qreal end = tr;
    if (!right.isEmpty()) {
      const qreal rw = fm.horizontalAdvance(right);
      drawShadowText(p, tr - rw, row1_base, right, white, false);
      end = tr - rw - PAIR_GAP;
    }
    const qreal turn_w = turn_word.isEmpty() ? 0 : fm.horizontalAdvance(turn_word) + (tbt.isEmpty() ? 0 : GAP);
    const QString shown = fm.elidedText(tbt, Qt::ElideRight, std::max<qreal>(0, end - tx - turn_w));
    if (!shown.isEmpty()) drawShadowText(p, tx, row1_base, shown, white, false);
    if (!turn_word.isEmpty()) {
      const qreal x = tx + (shown.isEmpty() ? 0 : fm.horizontalAdvance(shown) + GAP);
      drawShadowText(p, x, row1_base, turn_word, white, false);
    }
  };
  const QString sdi = QString::fromUtf8(nda.getSdiDescr().cStr());
  const QString road = QString::fromUtf8(nda.getPosRoadName().cStr());

  // Rows (2026-12-05, on request, after the device's 도착: 5.0분(10:16) /
  // 1.0km pair): row 1 the 방면 and the turn word; row 2 one line, the time
  // left with the arrival time, the distance at the right; row 3 the road
  // name, or the camera tag in its place. A tag that does not fit one line
  // down to TF(40) wraps onto rows 2-3 at TF(50), and row 2 is hidden while
  // it shows (on request).
  bool tag_two_lines = false;
  if (sdi.isEmpty()) {
    pairRow(row3_base, road, QString(), TF(50), TF(40));
  } else {
    // The tag pads K(10) a side; its left pad sits left of tx, so its ink may
    // run to K(10) short of tr.
    const qreal tag_avail = avail - K(10);
    int px = TF(50);
    for (; px > TF(40); px--) {
      configFont(p, "Open Sans", px, "Bold");
      if (QFontMetricsF(p.font()).horizontalAdvance(sdi) <= tag_avail) break;
    }
    configFont(p, "Open Sans", px, "Bold");
    QStringList lines{sdi};
    if (QFontMetricsF(p.font()).horizontalAdvance(sdi) > tag_avail) {
      configFont(p, "Open Sans", TF(50), "Bold");
      lines = wrapTwoLines(QFontMetricsF(p.font()), sdi, tag_avail);
    }
    tag_two_lines = lines.size() > 1;
    const QFontMetricsF fm(p.font());
    const qreal LINE = row3_base - row2_base;
    const qreal INK_UP = K(48) * TEXT_K, INK_DOWN = K(12) * TEXT_K;
    const qreal first_base = row3_base - LINE * (lines.size() - 1);
    qreal tw = 0;
    for (const auto &l : lines) tw = std::max(tw, fm.horizontalAdvance(l));
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(0, 228, 48));
    p.drawRoundedRect(QRectF(tx - K(10), first_base - INK_UP, tw + K(20), row3_base + INK_DOWN - (first_base - INK_UP)), K(10), K(10));
    for (int i = 0; i < lines.size(); i++) drawShadowText(p, tx, first_base + LINE * i, lines[i], white, false);
  }
  // A 방면 too long to share row 1 with the turn word even at TF(40) (서울외곽
  // 순환고속도로 방면 오른쪽 분기) gets row 1 to itself and the turn word takes
  // row 2, the 도착 row hidden meanwhile (2026-12-05, on request). Not while a
  // two-line tag holds row 2: row 1 then elides the 방면 as before.
  bool split_turn = false;
  if (!tag_two_lines && !tbt.isEmpty() && !turn_word.isEmpty()) {
    configFont(p, "Open Sans", TF(40), "Bold");
    const QFontMetricsF fm(p.font());
    split_turn = fm.horizontalAdvance(tbt) + 14 + fm.horizontalAdvance(turn_word) > avail;
  }
  if (split_turn) {
    // Down to TF(34) so the 방면 itself shows more often before eliding.
    pairRow(row1_base, tbt, QString(), TF(52), TF(34));
    pairRow(row2_base, turn_word, QString(), TF(52), TF(40));
  } else {
    row1(QString());
    if (!tag_two_lines) {
      // Down to TF(34): "도착: 75분(13:19)" and "132km" need ~390 px at that size.
      pairRow(row2_base, QString("도착: %1(%2)").arg(dur, eta.toString("HH:mm")), km, TF(52), TF(34));
    }
  }

  p.restore();
}

/*
void NvgWindow::drawGpsStatus(QPainter &p) {
  const SubMaster &sm = *(uiState()->sm);
  auto gps = sm["gpsLocationExternal"].getGpsLocationExternal();
  float accuracy = gps.getAccuracy();
  if(accuracy < 0.01f || accuracy > 20.f)
    return;

  int w = 120;
  int h = 100;
  int x = width() - w - 30;
  int y = 30;

  p.setOpacity(0.8);
  p.drawPixmap(x, y, w, h, ic_satellite);

  configFont(p, "Open Sans", 40, "Bold");
  p.setPen(QColor(255, 255, 255, 200));
  p.setRenderHint(QPainter::TextAntialiasing);

  QRect rect = QRect(x, y + h + 10, w, 40);
  rect.adjust(-30, 0, 30, 0);

  QString str;
  str.sprintf("%.1fm", accuracy);
  p.drawText(rect, Qt::AlignHCenter, str);
  p.setOpacity(1.);
}*/

// Traffic light: red / green as guessed from the driving model's plan
// (selfdrive/controls/lib/traffic_light.py), nothing otherwise. Right edge at
// `right`, bottom at `bottom`; drawThermal puts it right of the thermal strip,
// on the strip's row.
// k scales the whole light (264 x 88 at 1).
void NvgWindow::drawTrafficLight(QPainter &p, int right, int bottom, float k) {
  const int light = (*(uiState()->sm))["controlsState"].getControlsState().getTrafficState();
  if (light != 1 && light != 2) return;
  const float w = 264 * k, h = 88 * k, x = right - w, y = bottom - h, r = 31 * k;
  static const QColor off(95, 94, 90);
  static const QColor on[3] = {QColor(226, 75, 74), QColor(239, 159, 39), QColor(99, 153, 34)};
  const int lit = light == 1 ? 0 : 2;
  p.save();
  p.setPen(QPen(QColor(255, 255, 255, 90), 3 * k));
  p.setBrush(QColor(44, 44, 42, 240));
  p.drawRoundedRect(QRectF(x, y, w, h), 14 * k, 14 * k);
  p.setPen(Qt::NoPen);
  for (int i = 0; i < 3; i++) {
    p.setBrush(i == lit ? on[i] : off);
    p.drawEllipse(QPointF(x + w / 2 + (i - 1) * 82 * k, y + h / 2), r, r);
  }
  p.restore();
}

// Whole-route overview map (Community ShowRouteMap, 2026-12-02): right on top of
// the turn-info box, same left and right edges, 12 px clear (x 1211..1859,
// y 291..711 on the 1880 x 1040 HUD). Never above RECORDER_GAP under the record
// button, which is placed off the 페달 신호 tile.
// 2026-12-03 (on request): 510 tall, taking the 90 px the turn-info box gave up
// (y 291..801): the map 406 px over the km strip, which is opaque now.
void NvgWindow::drawRouteMap(QPainter &p) {
  if (!uiState()->show_route_map || pedal_signal_tile_rect_.isEmpty()) return;
  const SubMaster &sm = *(uiState()->sm);
  if (!ndaFresh(sm)) return;
  constexpr int MAP_H = 510, BOX_GAP = 12;
  const QRect turn_box = rightColumnLayout(width(), height()).turn_box;
  const int rec_top = std::max(10, pedal_signal_tile_rect_.top() - RECORDER_GAP - RECORDER_TOP_REF);
  const int bottom = turn_box.top() - BOX_GAP;
  const int top = std::max(rec_top + RECORDER_SIZE + RECORDER_GAP, bottom - MAP_H);
  route_map_.draw(p, QRect(turn_box.left(), top, turn_box.width(), bottom - top), sm["roadLimitSpeed"].getRoadLimitSpeed(),
                  sm["lateralPlan"].getLateralPlan());
}

void NvgWindow::drawThermal(QPainter &p) {
  if (pedal_signal_tile_rect_.isEmpty()) return;
  p.save();
  p.setOpacity(1.0);

  const SubMaster &sm = *(uiState()->sm);
  auto deviceState = sm["deviceState"].getDeviceState();

  const auto cpuTempC = deviceState.getCpuTempC();
  float ambientTemp = deviceState.getAmbientTempC();

  float cpuTemp = 0.f;
  if (std::size(cpuTempC) > 0) {
    for (int i = 0; i < (int)std::size(cpuTempC); i++) {
      cpuTemp += cpuTempC[i];
    }
    cpuTemp = cpuTemp / (float)std::size(cpuTempC);
  }

  // =========================
  // Layout: one horizontal strip of three tiles (2026-11-24, on request; it
  // used to be a 213 x 309 column). Since 2026-12-02 (on request) it sits over
  // the 페달 신호 tile, left edges aligned, with the traffic light right of it.
  // =========================
  constexpr int STRIP_W = THERMAL_W;
  // Padding and gaps tightened with the 2026-12-04 shrink (16 / 12 before),
  // and the side padding again for the 2026-12-10 readings (10 before).
  const int pad = 5;
  const int col_w = (STRIP_W - pad * 2) / 3;
  const int value_label_gap = 10;   // 9 before the 2026-12-10 15% growth

  // Size the value font so the widest reading ("100%") fits its column with a
  // few px to spare; measured from fixed reference strings, never the live
  // values, so a changing reading can never resize the strip. At 338 wide it
  // lands near 38 px (it was 32).
  // The fit and the two ink heights depend only on col_w, so they are worked
  // out once per width: the loop below used to run on every paint, up to 22
  // tightBoundingRect calls (glyph outlines) each time.
  // Both fonts 10% larger with the strip's 10% height, then 5% more
  // (2026-12-07, on request).
  // 15% more with the strip's 15% height (2026-12-10, on request).
  constexpr int LABEL_PT = 28;   // 24 + 15%; 21 + 10% + 5% before
  // The widest reading's ink, a few px under the 85 px column so the three
  // readings sit close but apart (96 in 113 px columns before).
  // 2026-12-10: 15% larger with the strip's 15% height; the strip widened
  // to 324 so the 104 px columns hold them.
  constexpr int VALUE_FIT_W = 102;   // 89 * 1.15; 89 before (33 px readings)
  static int fit_col_w = -1, value_pt = 42, val_ink_h = 0, lab_ink_h = 0;
  if (col_w != fit_col_w) {
    fit_col_w = col_w;
    value_pt = 42;
    for (; value_pt > 20; value_pt--) {
      configFont(p, "Open Sans", value_pt, "Bold");
      // Fitted to 96 px, what the 102 px columns of the 338 px strip allowed:
      // the strip grew 10% (2026-11-27, on request) and the font kept its
      // size, so the extra width is space between the readings.
      if (QFontMetrics(p.font()).tightBoundingRect("100%").width() <= VALUE_FIT_W) break;
    }
    // Ink heights, not line boxes: every string here is digits / caps with no
    // descender (see the note this replaced in git history).
    configFont(p, "Open Sans", value_pt, "Bold");
    val_ink_h = QFontMetrics(p.font()).tightBoundingRect("8°%").height();
    configFont(p, "Open Sans", LABEL_PT, "Bold");
    lab_ink_h = QFontMetrics(p.font()).tightBoundingRect("A").height();
  }

  // The two text lines are centred in the strip's fixed box. On the 1880 x
  // 1040 HUD the tile is x 30..170, y 326..466: the strip is x 30..402 and the
  // light 414..678, y 218..307 (RECORDER_GAP over the tile, like the record
  // button), under the clock line and over the lane alert box (y ~520).
  // The light fills the rest of THERMAL_ROW_W and is scaled to it.
  constexpr int TRAFFIC_LIGHT_GAP = 10;
  constexpr int TRAFFIC_LIGHT_W = THERMAL_ROW_W - THERMAL_W - TRAFFIC_LIGHT_GAP;
  constexpr float TRAFFIC_LIGHT_K = TRAFFIC_LIGHT_W / 264.0f;
  constexpr int TRAFFIC_LIGHT_H = (int)(88 * TRAFFIC_LIGHT_K + 0.5f);
  const int total_h = THERMAL_H;
  const int left = pedal_signal_tile_rect_.left();
  const int right = left + STRIP_W;
  const int top = pedal_signal_tile_rect_.top() - RECORDER_GAP - total_h;
  const int text_top = top + (total_h - (val_ink_h + value_label_gap + lab_ink_h)) / 2;

  p.setPen(Qt::NoPen);
  p.setBrush(QColor(0, 0, 0, 150));
  p.drawRoundedRect(QRect(left, top, STRIP_W, total_h), 13, 13);

  const int value_base = text_top + val_ink_h;
  const int label_base = value_base + value_label_gap + lab_ink_h;
  // Each string centred on its column by its own ink, so digits look optically
  // centred rather than advance-centred.
  // Ink rects memoised per font and string, like drawCenteredText's: the
  // readings take a bounded set of values.
  static auto *ink_tables = new std::deque<FontTextRects>;
  auto inkRect = [&](const QString &text) {
    return cachedTextRect(textRectsFor(ink_tables, p.font()), text,
                          [&] { return QFontMetrics(p.font()).tightBoundingRect(text); });
  };
  auto drawTile = [&](int col, const QString &value, const QString &label, const QColor &valColor) {
    const int cx = left + pad + col_w * col + col_w / 2;
    configFont(p, "Open Sans", value_pt, "Bold");
    const QRect vi = inkRect(value);
    p.setPen(valColor);
    drawTextRuns(p, QPointF(cx - vi.width() / 2 - vi.left(), value_base), value);

    configFont(p, "Open Sans", LABEL_PT, "Bold");
    const QRect li = inkRect(label);
    p.setPen(QColor(0, 255, 0, 220));
    drawTextRuns(p, QPointF(cx - li.width() / 2 - li.left(), label_base), label);
  };

  // BAT (coloured by the CPU temperature, as before)
  QString batStr;
  batStr.sprintf("%d%%", deviceState.getBatteryPercent());
  int r = interp<float>(cpuTemp, {50.f, 90.f}, {200.f, 255.f}, false);
  int g = interp<float>(cpuTemp, {50.f, 90.f}, {255.f, 200.f}, false);
  drawTile(0, batStr, "BAT", QColor(r, g, 200, 220));

  // CPU
  QString cpuStr;
  cpuStr.sprintf("%.0f°C", cpuTemp);
  drawTile(1, cpuStr, "CPU", QColor(r, g, 200, 220));

  // AMB (ambient)
  QString ambStr;
  ambStr.sprintf("%.0f°C", ambientTemp);
  r = interp<float>(ambientTemp, {35.f, 60.f}, {200.f, 255.f}, false);
  g = interp<float>(ambientTemp, {35.f, 60.f}, {255.f, 200.f}, false);
  drawTile(2, ambStr, "AMB", QColor(r, g, 200, 220));

  p.restore();

  drawTrafficLight(p, right + TRAFFIC_LIGHT_GAP + TRAFFIC_LIGHT_W,
                   top + (total_h + TRAFFIC_LIGHT_H) / 2, TRAFFIC_LIGHT_K);
}




/*void NvgWindow::drawDebugText(QPainter &p) {
  const SubMaster &sm = *(uiState()->sm);
  QString str;

  int y = 200;
  //const int height = 60;

  const int text_x = width()/2 + 200;
  //const int text_x = 40;

  auto controls_state = sm["controlsState"].getControlsState();
  //auto car_control = sm["carControl"].getCarControl();
  //auto car_state = sm["carState"].getCarState();

  const char* bucketPointsStr = controls_state.getBucketPoints().cStr();

  configFont(p, "Open Sans", 27, "Bold");
  p.setPen(QColor(0, 255, 0, 255));
  p.setRenderHint(QPainter::TextAntialiasing);

  // |가 아니라 이미 \n로 단락 구분된 문자열을 받는다고 가정
  QString bucketStr(bucketPointsStr);

  // 텍스트 그리기: QRect와 TextWordWrap 사용
  int textWidth = 900;   // 영역 너비, 필요에 따라 조정
  int textHeight = 1000; // 영역 높이, 필요에 따라 조정
  QRect textRect(text_x, y, textWidth, textHeight);

  // Qt::TextWordWrap 옵션으로 \n 단락 반영
  p.drawText(textRect, Qt::AlignLeft | Qt::TextWordWrap, bucketStr);
}*/

void NvgWindow::drawDebugText(QPainter &p) {
  const SubMaster &sm = *(uiState()->sm);
  QString str, temp;

  // Starts under the clock / CPU header line (baseline 55).
  int y = 130;
  const int height = 60;

  const int text_x = width()/2 + 200;

  auto controls_state = sm["controlsState"].getControlsState();
  auto car_control = sm["carControl"].getCarControl();
  auto car_state = sm["carState"].getCarState();

  //float applyAccel = controls_state.getApplyAccel();
  //float aReqValue = controls_state.getAReqValue();
  //float aReqValueMin = controls_state.getAReqValueMin();
  //float aReqValueMax = controls_state.getAReqValueMax();

  //int sccStockCamAct = (int)controls_state.getSccStockCamAct();
  //int sccStockCamStatus = (int)controls_state.getSccStockCamStatus();

  float vEgo = car_state.getVEgo();
  float vEgoRaw = car_state.getVEgoRaw();
  int longControlState = (int)controls_state.getLongControlState();
  float vPid = controls_state.getVPid();
  float upAccelCmd = controls_state.getUpAccelCmd();
  float uiAccelCmd = controls_state.getUiAccelCmd();
  float ufAccelCmd = controls_state.getUfAccelCmd();
  float accel = car_control.getActuators().getAccel();

  const char* long_state[] = {"꺼짐", "켜짐", "정지", "출발"};

  configFont(p, "Open Sans", 50, "Regular");
  p.setPen(QColor(255, 255, 255, 200));
  p.setRenderHint(QPainter::TextAntialiasing);

  str.sprintf("State: %s\n", long_state[longControlState]);
  p.drawText(text_x, y, str);

  y += height;
  str.sprintf("vEgo: %.2f/%.2f\n", vEgo*3.6f, vEgoRaw*3.6f);
  p.drawText(text_x, y, str);

  y += height;
  str.sprintf("vPid: %.2f/%.2f\n", vPid, vPid*3.6f);
  p.drawText(text_x, y, str);

  y += height;
  str.sprintf("P: %.3f\n", upAccelCmd);
  p.drawText(text_x, y, str);

  y += height;
  str.sprintf("I: %.3f\n", uiAccelCmd);
  p.drawText(text_x, y, str);

  y += height;
  str.sprintf("F: %.3f\n", ufAccelCmd);
  p.drawText(text_x, y, str);

  y += height;
  str.sprintf("Accel: %.3f\n", accel);
  p.drawText(text_x, y, str);

  //y += height;
  //str.sprintf("Apply: %.3f, Stock: %.3f\n", applyAccel, aReqValue);
  //p.drawText(text_x, y, str);

  //y += height;
  //str.sprintf("%.3f (%.3f/%.3f)\n", aReqValue, aReqValueMin, aReqValueMax);
  //p.drawText(text_x, y, str);

  //auto lead_radar = sm["radarState"].getRadarState().getLeadOne();
  //auto lead_one = sm["modelV2"].getModelV2().getLeadsV3()[0];

  //float radar_dist = lead_radar.getStatus() && lead_radar.getRadar() ? lead_radar.getDRel() : 0;
  //float vision_dist = lead_one.getProb() > .5 ? (lead_one.getX()[0] - 1.5) : 0;

  //y += height;
  //str.sprintf("Lead: %.1f/%.1f/%.1f\n", radar_dist, vision_dist, (radar_dist - vision_dist));
  //p.drawText(text_x, y, str);
}
