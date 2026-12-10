#pragma once

#include <QStackedLayout>
#include <QWidget>

#include "selfdrive/common/util.h"
#include "selfdrive/ui/qt/widgets/cameraview.h"
#include "selfdrive/ui/ui.h"

#include <QTimer>
#include <QMap>
#include "selfdrive/ui/qt/screenrecorder/screenrecorder.h"
#include "selfdrive/ui/qt/route_map.h"

// Record button (RECORDER_SIZE, screenrecorder.h): its top kept where the
// 190 px button had it, so the route map below it gains the 50 px.
constexpr int RECORDER_TOP_REF = 190;
constexpr int RECORDER_GAP = 19;

// Right-hand onroad column: turn-info box (carrot's spot) with the route map on
// top of it, both this wide and this far off the right edge. Computed in
// onroad.cc.
// 2026-12-04, on request: 648 -> 551 (-15%), then back up 15% to 634 with
// everything inside scaled by RIGHT_COLUMN_K (the turn-info box, its icons and
// fonts; the route map's fonts in route_map.cc). The right edge stays.
constexpr float RIGHT_COLUMN_K = 1.15f;
constexpr int RIGHT_COLUMN_W = 634;   // 551 * 1.15
constexpr int RIGHT_COLUMN_MARGIN = 21;
// Thermal strip, over the 페달 신호 tile.
// 2026-12-04, on request: the thermal strip and the traffic light beside it
// shrink to the status-tile panel's width under them (THERMAL_ROW_W, 4 cells
// of 126), and the strip's readings sit closer together.
// Later the same day both grew 10% with the panel's cells (139 wide).
constexpr int THERMAL_ROW_W = 556;   // 4 cells of 139
constexpr int THERMAL_W = 324;   // 303 + 7% for 15% larger readings (2026-12-10); 275 + 10% before
constexpr int THERMAL_H = 93;    // 81 + 15% (2026-12-10, on request); 74 + 10% on 12-07, 89 before 12-04
struct RightColumnLayout {
  QRect turn_box;
};
RightColumnLayout rightColumnLayout(int w, int h);


// ***** onroad widgets *****

class OnroadAlerts : public QWidget {
  Q_OBJECT

public:
  OnroadAlerts(QWidget *parent = 0) : QWidget(parent) {};
  void updateAlert(const Alert &a, const QColor &color);

protected:
  void paintEvent(QPaintEvent*) override;

private:
  QColor bg;
  Alert alert = {};
};

// container window for the NVG UI
class NvgWindow : public CameraViewWidget {
  Q_OBJECT

public:
  explicit NvgWindow(VisionStreamType type, QWidget* parent = 0);

  // Blinker strip on the screen border, as OnroadWindow paints it this
  // frame (side bits 1 left / 2 right, lit, stage colour). The HUD paints its
  // inner continuation (BORDER_BLINK_EXTRA px) so the strip is wider than
  // the 20 px border.
  void setBorderBlink(int side, bool lit, const QColor &color) {
    border_blink_side_ = side; border_blink_lit_ = lit; border_blink_color_ = color;
  }

  // 페달 강도 tile: tapping it cycles CommaPedalResistance. Returns true when
  // pos (in this widget's coordinates) is inside the tile as it was last
  // drawn, and that drawing is recent enough to still be on screen.
  bool hitPedalTile(const QPoint &pos) const;
  // The tile re-reads CommaPedalResistance once a second; this makes the next
  // frame read it at once.
  void refreshPedalProfile() { pedal_profile_refresh_ = true; update(); }
  // 자동 출발 tile: tapping it flips ActiveStopAccelBoost. Same rules as
  // hitPedalTile; refreshPedalProfile also re-reads this tile's state.
  bool hitAutoLaunchTile(const QPoint &pos) const;
  // TR tile: tapping it cycles FollowGapLevel SHT -> MID -> LONG. Same rules
  // as hitPedalTile; refreshPedalProfile also re-reads this tile's level.
  bool hitTrTile(const QPoint &pos) const;
  // 페달 신호 tile as last drawn (this widget's coordinates; empty until the
  // first HUD frame). OnroadWindow parks the record button above it.
  QRect pedalSignalTileRect() const { return pedal_signal_tile_rect_; }

protected:
  void paintGL() override;
  void initializeGL() override;
  void showEvent(QShowEvent *event) override;
  void updateFrameMat(int w, int h) override;
  void drawLaneLines(QPainter &painter, const UIState *s);
  // danger: 0 safe (cyan corners), 1 close (orange), 2 too close (red).
  void drawLead(QPainter &painter, const cereal::ModelDataV2::LeadDataV3::Reader &lead_data,
                const QPointF &vd, const QString &info_text = {}, int danger = 0);
  inline QColor redColor(int alpha = 255) { return QColor(201, 34, 49, alpha); }
  inline QColor whiteColor(int alpha = 255) { return QColor(255, 255, 255, alpha); }
  inline QColor blackColor(int alpha = 255) { return QColor(0, 0, 0, alpha); }
  double prev_draw_t = 0;
  double last_slow_frame_log_t = 0;
  FirstOrderFilter fps_filter;

  uint64_t last_update_params;

  // neokii
  void drawIcon(QPainter &p, int x, int y, QPixmap &img, QBrush bg, float opacity);
  void drawText(QPainter &p, int x, int y, const QString &text, int alpha = 255);
  void drawText2(QPainter &p, int x, int y, int flags, const QString &text, const QColor& color);
  void drawTextWithColor(QPainter &p, int x, int y, const QString &text, QColor& color);
  void paintEvent(QPaintEvent *event) override;

  // 원형 사이즈
  //const int radius = 192;
  const int radius = 116;
  const int img_size = (radius / 2) * 1.5;

  // neokii
  QPixmap ic_nda;
  QPixmap ic_hda;
  QPixmap ic_tire_pressure;
  QPixmap ic_turn_signal_l;
  QPixmap ic_turn_signal_r;
  QPixmap ic_satellite;
  QPixmap ic_acc;
  QPixmap ic_lkas;
  QPixmap ic_wheel;

  // AutoTurnControl turn-info box (carrot hud_renderer _draw_turn_info_hud).
  QPixmap ic_nav_turn_l;
  QPixmap ic_nav_turn_r;
  QPixmap ic_nav_fork_l;
  QPixmap ic_nav_fork_r;
  QPixmap ic_nav_uturn;
  QPixmap ic_nav_rotary;
  QPixmap ic_nav_tollgate;
  void drawTurnInfo(QPainter &p);

  void drawMaxSpeed(QPainter &p);
  void drawSpeed(QPainter &p);
  void drawTrafficLight(QPainter &p, int right, int bottom, float k = 1.0f);
  void drawBottomIcons(QPainter &p);
  void drawSteerGauge(QPainter &p, int cx, int cy, int w);
  void drawConfidenceGauge(QPainter &p, int cx, int top_y, int bottom_y);

  // Where drawSpeed put the speed panel: it runs before drawBottomIcons in
  // drawHud, so what anchors off it sees its real box rather than re-deriving
  // a font-metric-driven layout. Only the right edge is read now -- the wheel
  // is placed off it; the pedal tiles that used to sit above this panel moved
  // to the NDA badge.
  int speed_panel_top_ = 0;
  int speed_panel_cx_ = 0;
  int speed_panel_right_ = 0;
  // Bottom edge of the speed panel; drawSpeedLimit lines the sign / camera
  // board's distance pill up with it.
  int speed_panel_bottom_ = 0;

  // Where the NDA/HDA badge sits above the speed-limit board. drawSpeedLimit
  // publishes it before its own early return, so the pedal tiles stacked above
  // it keep their place on the roads where no limit is being shown at all.
  int nda_badge_top_ = 0;
  int nda_badge_cx_ = 0;
  // The badge's box before the speed group shrank to SPEED_GROUP_K
  // (2026-12-04): the pedal tiles stacked above it keep this place.
  int tile_anchor_top_ = 0;
  int tile_anchor_cx_ = 0;
  // Top of the speed-limit board as drawSpeedLimit last placed it; the
  // road-type badge (drawBottomIcons) sits above it.
  int speed_board_top_ = 0;

  // Where the 페달 강도 tile was last drawn, and when, for hitPedalTile.
  QRect pedal_tile_rect_;
  QRect pedal_signal_tile_rect_;
  // Whole-route overview map (Community ShowRouteMap), drawn by drawRouteMap.
  RouteMapView route_map_;
  void drawRouteMap(QPainter &p);
  double pedal_tile_drawn_t_ = 0;
  bool pedal_profile_refresh_ = false;
  // Where the 자동 출발 tile was last drawn, and the toggle it shows.
  QRect auto_launch_tile_rect_;
  double auto_launch_tile_drawn_t_ = 0;
  bool auto_launch_on_ = false;
  // Where the TR tile was last drawn, and the FollowGapLevel it shows.
  QRect tr_tile_rect_;
  double tr_tile_drawn_t_ = 0;
  QString follow_gap_level_ = "MID";
  void drawSpeedLimit(QPainter &p);
  void drawSteer(QPainter &p);
  void drawTurnSignals(QPainter &p);
  int border_blink_side_ = 0;
  bool border_blink_lit_ = false;
  QColor border_blink_color_;
  void drawBlindSpot(QPainter &p);
  void drawGpsStatus(QPainter &p);
  void drawDebugText(QPainter &p);
  void drawThermal(QPainter &p);
  void drawHud(QPainter &p);
};

// container for all onroad widgets
class OnroadWindow : public QWidget {
  Q_OBJECT

public:
  OnroadWindow(QWidget* parent = 0);

protected:
  void mousePressEvent(QMouseEvent* e) override;
  void mouseReleaseEvent(QMouseEvent* e) override;

  void paintEvent(QPaintEvent *event) override;

private:
  OnroadAlerts *alerts;
  NvgWindow *nvg;
  QColor bg = bg_colors[STATUS_DISENGAGED];
  // Blinker side painted on the screen border: 0 none, 1 left, 2 right; and
  // whether that side is in the lit half of the blink.
  int border_blink_side_ = 0;
  bool border_blink_lit_ = false;
  int border_blink_stage_ = 0;   // 0 sky blue, 1 orange, 2 orange fast, 3 red (laneChangeStageColor)
  QHBoxLayout* split;

  // neokii
private:
  ScreenRecoder* recorder = nullptr;
  std::shared_ptr<QTimer> record_timer;
  QPoint startPos;
  void placeRecorder();

private slots:
  void offroadTransition(bool offroad);
  void updateState(const UIState &s);
};
