#include "selfdrive/ui/qt/route_map.h"

#include <QFile>
#include <QFont>
#include <QFontMetricsF>
#include <QPainterPath>
#include <QPolygonF>
#include <QVector>
#include <zlib.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <mutex>
#include <map>
#include <set>
#include <thread>
#include <unordered_map>
#include <vector>

#include "selfdrive/common/timing.h"
#include "selfdrive/ui/qt/route_zoom.h"

namespace {

const char *ROUTE_FILE = "/dev/shm/route_map.bin";
const char *MAP_IDX = "/data/media/0/minimap/minimap_kr.idx";
const char *MAP_BIN = "/data/media/0/minimap/minimap_kr.bin";
// OSM place names (city .. neighbourhood), copied there once like the tiles.
const char *PLACES_FILE = "/data/media/0/minimap/places_kr.bin";
// 읍·면·동 boundaries (tools/route_map/build_dongs_db.py), for the start and
// destination tags.
const char *DONGS_FILE = "/data/media/0/minimap/dongs_kr.bin";
// All of Korea, coarse (tools/route_map/build_overview_db.py), under routes too
// long for the tiles (MAX_TILES).
const char *OVERVIEW_FILE = "/data/media/0/minimap/overview_kr.bin";
constexpr double TILE = 0.01;            // degrees, as in build_minimap_db.py
constexpr double M_PER_DEG = 111320.0;   // as selfdrive/route_map.py
constexpr int MAX_TILES = 2500;          // a longer route draws on the overview instead
// Fonts are 15% larger since 2026-12-04 (on request), with the box 15% wider
// (RIGHT_COLUMN_K in onroad.h): label_font scales every size by FONT_K, and the
// bottom strip grows to hold its larger text.
constexpr double FONT_K = 1.15;
constexpr int PAD_L = 26, PAD_R = 26, PAD_T = 24, PAD_B = 130;   // the bottom strip holds the bar
// Bottom strip: km and percent at the size of the 조향 신호 tile's number (49 px,
// what drawTileText fits), over a 30 px bar (on request).
constexpr int STRIP_H = 120;   // 104 before the 15% larger fonts
// The turn view's strip ("좌회전까지 120m", one line, no bar): 15% under
// STRIP_H (2026-12-04, on request).
constexpr int ZOOM_STRIP_H = 102;
constexpr int STRIP_FONT = 56,   // 49 * FONT_K
              BAR_H = 30, BAR_BOTTOM = 12, BAR_TEXT_GAP = 14;
constexpr float RETINT_PX = 3.f;         // re-tint the driven part after this much growth
constexpr int RADIUS = 18;

const QColor BG(18, 22, 28);
const QColor BLD(60, 66, 76, 120);
const QColor LAND(60, 68, 82);           // overview: land over the BG sea
const QColor BORDER(105, 112, 126);      // overview: 시·도 borders
const QColor ROUTE_AHEAD(40, 170, 255);
const QColor ROUTE_DONE(60, 220, 120);
// OSM class (0 motorway .. 6 service) -> colour and width at this overview scale.
const QColor ROAD_COL[7] = {QColor(200, 160, 90), QColor(175, 160, 120), QColor(150, 150, 150),
                            QColor(120, 124, 132), QColor(95, 100, 110), QColor(70, 76, 86),
                            QColor(58, 63, 72)};
constexpr float ROAD_W[7] = {3.f, 3.f, 2.f, 2.f, 1.f, 1.f, 1.f};
// The zoomed-in view (RouteZoomTracker): road widths, the stretch it shows before
// and after the point (at least: further back while the car is further out, so the
// car is on it), and how far it may zoom in.
constexpr float ZOOM_ROAD_W[7] = {16.f, 14.f, 12.f, 10.f, 8.f, 6.f, 4.f};
constexpr float ZOOM_BACK_TURN = 230.f, ZOOM_BACK_FORK = 380.f, ZOOM_FWD = 100.f;
constexpr double ZOOM_MAX_SCALE = 1.2;   // px per metre
constexpr int ZOOM_PAD = 40;
constexpr float ZOOM_OFF_M = 40.f;       // the point moved this far on the route: make it again
constexpr float ZOOM_CAR_M = 60.f;       // the picture starts this far behind the car
constexpr float ZOOM_CLOSER = 0.6f;      // made again closer in once the car is this far into it
const QColor ZOOM_ORANGE(255, 140, 0);
constexpr float ZOOM_DONG_STEP = 20.f;   // the car's 동 is looked up along the route this often
const char *ZOOM_BADGE_TEXTS[4] = {"차선변경 중", "차선변경 끝", "오른쪽 차로로 ▶", "◀ 왼쪽 차로로"};

bool inflate_blob(const uint8_t *src, size_t n, std::vector<uint8_t> &out) {
  out.resize(std::max<size_t>(n * 6, 4096));
  while (true) {
    uLongf len = out.size();
    const int r = uncompress(out.data(), &len, src, n);
    if (r == Z_OK) { out.resize(len); return true; }
    if (r != Z_BUF_ERROR || out.size() > (64u << 20)) return false;
    out.resize(out.size() * 2);
  }
}

// One delta-encoded point list (build_minimap_db.py encode_pts), as lon/lat.
bool read_pts(const std::vector<uint8_t> &b, size_t &p, int tx, int ty, std::vector<QPointF> &out) {
  if (p + 2 > b.size()) return false;
  uint16_t n;
  memcpy(&n, &b[p], 2);
  p += 2;
  if (p + 4u * n > b.size()) return false;
  out.clear();
  out.reserve(n);
  int x = 0, y = 0;
  for (int i = 0; i < n; i++) {
    int16_t dx, dy;
    memcpy(&dx, &b[p], 2);
    memcpy(&dy, &b[p + 2], 2);
    p += 4;
    x = (x + dx) & 0xffff;
    y = (y + dy) & 0xffff;
    out.emplace_back(tx * TILE + x / 65535.0 * TILE, ty * TILE + y / 65535.0 * TILE);
  }
  return true;
}

struct RouteData {
  uint32_t version = 0;
  double lat0 = 0., lon0 = 0., kx = M_PER_DEG;
  float length = 0.f;
  std::vector<QPointF> xy;   // metres east / north of (lat0, lon0)
  std::vector<float> cum;    // metres along the route
};

bool load_route(RouteData &r) {
  FILE *f = fopen(ROUTE_FILE, "rb");
  if (!f) return false;
  char magic[4];
  uint32_t version = 0, n = 0;
  double lat0 = 0., lon0 = 0.;
  float kx = 0.f, length = 0.f;
  bool ok = fread(magic, 1, 4, f) == 4 && memcmp(magic, "RMAP", 4) == 0 &&
            fread(&version, 4, 1, f) == 1 && fread(&n, 4, 1, f) == 1 &&
            fread(&lat0, 8, 1, f) == 1 && fread(&lon0, 8, 1, f) == 1 &&
            fread(&kx, 4, 1, f) == 1 && fread(&length, 4, 1, f) == 1 &&
            n >= 2 && n < 200000 && kx > 0.f;
  std::vector<float> buf;
  if (ok) {
    buf.resize(3 * (size_t)n);
    ok = fread(buf.data(), 4, buf.size(), f) == buf.size();
  }
  fclose(f);
  if (!ok) return false;
  r.version = version;
  r.lat0 = lat0;
  r.lon0 = lon0;
  r.kx = kx;
  r.length = length;
  r.xy.resize(n);
  r.cum.resize(n);
  for (uint32_t i = 0; i < n; i++) {
    r.xy[i] = QPointF(buf[2 * i], buf[2 * i + 1]);
    r.cum[i] = buf[2 * n + i];
  }
  return true;
}

// Box-local pixel of a point in the route's metre frame.
struct View {
  double scale = 1.;    // px per metre
  double cx = 0., cy = 0.;   // metre centre
  double px = 0., py = 0.;   // pixel centre
  double ca = 1., sa = 0.;   // turned by this angle (the zoomed view is heading up)
  QPointF m2px(const QPointF &m) const {
    const double dx = m.x() - cx, dy = m.y() - cy;
    return QPointF(px + (dx * ca - dy * sa) * scale, py - (dx * sa + dy * ca) * scale);
  }
  QPointF px2m(const QPointF &q) const {
    const double x = (q.x() - px) / scale, y = (py - q.y()) / scale;
    return QPointF(cx + x * ca + y * sa, cy - x * sa + y * ca);
  }
};

// The map file's index entries for a block of tiles.
struct TileIndex {
  int tx0 = 0, tx1 = -1, ty0 = 0, ty1 = -1;
  std::unordered_map<int64_t, std::array<uint32_t, 3>> entries;
  bool covers(int ax0, int ax1, int ay0, int ay1) const {
    return tx0 <= ax0 && ax1 <= tx1 && ty0 <= ay0 && ay1 <= ty1;
  }
};

// The zoomed-in picture and the route stretch on it.
struct Zoom {
  QImage base;
  int id = -1;
  uint32_t version = 0;
  float s_pt = 0.f;
  float back = 0.f;          // metres of route shown before the point
  std::vector<QPointF> px;   // box-local pixels
  std::vector<float> cum;    // metres along the route
  // Position info (2026-12-03): the names on the picture take these boxes; the
  // car's tag beside the arrow keeps off them and off the route line.
  std::vector<QRectF> label_rects;
  std::vector<QPointF> line_samples;   // the route drawn on the picture, every 6 px
  float dong_s0 = 0.f;                 // the 동 under the route from dong_s0, every ZOOM_DONG_STEP m
  std::vector<QString> dongs;
};

}  // namespace

struct RouteMapView::State {
  std::mutex m;
  // Set by the worker, read by the GUI thread under m.
  QImage layer;              // background + whole route in blue, box-sized
  RouteData route;
  View view;
  QSize layer_size;
  uint32_t layer_version = 0;
  uint32_t layer_serial = 0;   // one per build: a new route, box size or destination name
  std::atomic<bool> busy{false};
  // GUI-only.
  uint32_t wanted_version = 0;
  QSize wanted_size;
  QString wanted_goal;
  // Destination name, as TmapNda sends it (see goal_name()).
  uint32_t goal_version = 0;
  QString goal, goal_seen;
  double goal_seen_ms = 0.;
  double attempt_ms = -1e12;
  std::vector<QPointF> route_xy;   // copies of route.xy / cum for the paint
  std::vector<float> route_cum;
  QImage composite;          // layer + the driven part re-tinted
  float composite_s = -1e9f;
  QString composite_km;
  QImage mask;               // the rounded box, alpha only
  uint32_t composite_serial = 0;
  // Zoomed-in view. tiles is the worker's own (one worker at a time: busy).
  TileIndex tiles;
  Zoom zoom_new;             // worker -> GUI, under m
  bool zoom_ready = false;   // under m
  RouteZoomTracker tracker;
  Zoom zoom;
  QImage zoom_composite;
  int zoom_bucket = -1;
  bool zoom_changing = false, zoom_changed = false;
  double zoom_attempt_ms = -1e12;
  // The car's road · 동 tag on the zoomed view, drawn once per text.
  QImage pill;
  QString pill_text;
  int pill_pick = 0;   // the spot it took last paint, tried first
};

namespace {

// A named road piece, box-local pixels (class 0 motorway .. 4 tertiary).
struct NamedRoad {
  int cls;
  QString name;
  QPolygonF poly;
  QRectF box;
};

// ---- All of Korea for routes too long for the tiles (2026-12-03: a Seoul ->
// Busan route sat on a bare dark box). OVERVIEW_FILE, from
// tools/route_map/build_overview_db.py: land rings from the OSM coastlines, the
// 시·도 borders and the motorway / trunk / primary roads, lon/lat f32. Read once.
struct Overview {
  struct Item {
    QRectF bounds;              // lon/lat
    std::vector<QPointF> pts;   // lon/lat
  };
  std::vector<Item> kinds[5];   // land, borders, motorway, trunk, primary
  bool ok = false;
};

const Overview &overview() {
  static const Overview ov = [] {
    Overview o;
    QFile f(OVERVIEW_FILE);
    if (!f.open(QIODevice::ReadOnly)) return o;
    const QByteArray b = f.readAll();
    const char *d = b.constData();
    const size_t n = b.size();
    if (n < 8 || memcmp(d, "OVW1", 4) != 0) return o;
    uint32_t sections;
    memcpy(&sections, d + 4, 4);
    size_t pos = 8;
    for (uint32_t s = 0; s < sections && pos + 5 <= n; s++) {
      const uint8_t kind = (uint8_t)d[pos];
      uint32_t count;
      memcpy(&count, d + pos + 1, 4);
      pos += 5;
      for (uint32_t i = 0; i < count && pos + 4 <= n; i++) {
        uint32_t m;
        memcpy(&m, d + pos, 4);
        pos += 4;
        if (pos + 8ull * m > n) return Overview();
        Overview::Item it;
        it.pts.resize(m);
        float x0 = 1e9f, x1 = -1e9f, y0 = 1e9f, y1 = -1e9f;
        for (uint32_t k = 0; k < m; k++) {
          float xy[2];
          memcpy(xy, d + pos + 8ull * k, 8);
          it.pts[k] = QPointF(xy[0], xy[1]);
          x0 = std::min(x0, xy[0]); x1 = std::max(x1, xy[0]);
          y0 = std::min(y0, xy[1]); y1 = std::max(y1, xy[1]);
        }
        pos += 8ull * m;
        it.bounds = QRectF(QPointF(x0, y0), QPointF(x1, y1));
        if (kind < 5) o.kinds[kind].push_back(std::move(it));
      }
    }
    o.ok = true;
    return o;
  }();
  return ov;
}

// North-up only (the overview view), the box's lon/lat extent given.
void render_overview(QPainter &p, const RouteData &r, const View &v, const QRectF &extent) {
  const Overview &ov = overview();
  if (!ov.ok) return;
  auto to_px = [&](const QPointF &ll) {
    return v.m2px(QPointF((ll.x() - r.lon0) * r.kx, (ll.y() - r.lat0) * M_PER_DEG));
  };
  auto visible = [&](const Overview::Item &it) {
    return it.bounds.right() >= extent.left() && it.bounds.left() <= extent.right() &&
           it.bounds.bottom() >= extent.top() && it.bounds.top() <= extent.bottom();
  };
  auto poly_of = [&](const Overview::Item &it) {
    QPolygonF poly;
    poly.reserve((int)it.pts.size());
    for (const auto &ll : it.pts) poly << to_px(ll);
    return poly;
  };
  QPainterPath land;
  land.setFillRule(Qt::OddEvenFill);
  for (const auto &it : ov.kinds[0]) {
    if (visible(it)) land.addPolygon(poly_of(it));
  }
  p.fillPath(land, LAND);
  p.setBrush(Qt::NoBrush);
  p.setPen(QPen(BORDER, 1.5, Qt::DashLine));
  for (const auto &it : ov.kinds[1]) {
    if (visible(it)) p.drawPolyline(poly_of(it));
  }
  // Primary roads only while they are not a tangle: under ~250 m a pixel.
  const bool primary = 1.0 / v.scale < 250.0;
  for (int cls = primary ? 2 : 1; cls >= 0; cls--) {
    p.setPen(QPen(ROAD_COL[cls], cls == 0 ? 2.5 : cls == 1 ? 1.8 : 1.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    for (const auto &it : ov.kinds[2 + cls]) {
      if (visible(it)) p.drawPolyline(poly_of(it));
    }
  }
}

// zoom: wide roads only, no buildings; the names are collected but drawn by
// zoom_labels.
void render_background(QPainter &p, const RouteData &r, const View &v, const QSize &size,
                       std::vector<NamedRoad> &named, TileIndex &tiles, bool zoom = false) {
  // The box's extent in degrees, then the tiles under it.
  double half_w = size.width() / 2.0 / v.scale, half_h = size.height() / 2.0 / v.scale;
  if (zoom) half_w = half_h = std::hypot(half_w, half_h);   // turned box
  const double lon_a = r.lon0 + (v.cx - half_w) / r.kx, lon_b = r.lon0 + (v.cx + half_w) / r.kx;
  const double lat_a = r.lat0 + (v.cy - half_h) / M_PER_DEG, lat_b = r.lat0 + (v.cy + half_h) / M_PER_DEG;
  const int tx0 = (int)std::floor(lon_a / TILE), tx1 = (int)std::floor(lon_b / TILE);
  const int ty0 = (int)std::floor(lat_a / TILE), ty1 = (int)std::floor(lat_b / TILE);
  if ((tx1 - tx0 + 1) * (ty1 - ty0 + 1) > MAX_TILES) {
    if (!zoom) render_overview(p, r, v, QRectF(QPointF(lon_a, lat_a), QPointF(lon_b, lat_b)));
    return;
  }

  // Kept for the zoomed views of the same route: the whole index is 1.3 MB.
  if (!tiles.covers(tx0, tx1, ty0, ty1)) {
    QFile idx_file(MAP_IDX);
    if (!idx_file.open(QIODevice::ReadOnly)) return;
    const QByteArray idx = idx_file.readAll();
    tiles.entries.clear();
    for (int i = 0; i + 16 <= idx.size(); i += 16) {
      int16_t tx, ty;
      uint32_t off, rl, bl;
      memcpy(&tx, idx.constData() + i, 2);
      memcpy(&ty, idx.constData() + i + 2, 2);
      memcpy(&off, idx.constData() + i + 4, 4);
      memcpy(&rl, idx.constData() + i + 8, 4);
      memcpy(&bl, idx.constData() + i + 12, 4);
      const int x = tx + 12000, y = ty + 3000;
      if (x >= tx0 && x <= tx1 && y >= ty0 && y <= ty1) tiles.entries[(int64_t)x * 100000 + y] = {off, rl, bl};
    }
    tiles.tx0 = tx0; tiles.tx1 = tx1; tiles.ty0 = ty0; tiles.ty1 = ty1;
  }
  FILE *bin = fopen(MAP_BIN, "rb");
  if (!bin) return;

  // Detail by scale: at a few metres per pixel everything, zoomed far out only
  // the bigger roads (buildings are under a pixel there and are not even inflated).
  const double m_per_px = 1.0 / v.scale;
  const int max_cls = m_per_px < 5 ? 6 : m_per_px < 15 ? 5 : m_per_px < 40 ? 4 : m_per_px < 100 ? 3 : 2;
  const bool buildings = !zoom && m_per_px < 30;
  const QRectF box_px = QRectF(0, 0, size.width(), size.height()).adjusted(-20, -20, 20, 20);

  auto to_px = [&](const QPointF &ll) {
    return v.m2px(QPointF((ll.x() - r.lon0) * r.kx, (ll.y() - r.lat0) * M_PER_DEG));
  };
  std::vector<std::vector<QPolygonF>> roads(7);
  std::vector<uint8_t> raw, rb, bb;
  std::vector<QPointF> pts;
  p.setPen(Qt::NoPen);
  p.setBrush(BLD);
  for (const auto &kv : tiles.entries) {
    const int tx = (int)(kv.first / 100000), ty = (int)(kv.first % 100000);
    if (tx < tx0 || tx > tx1 || ty < ty0 || ty > ty1) continue;
    const uint32_t off = kv.second[0], rl = kv.second[1], bl = kv.second[2];
    raw.resize(buildings ? rl + bl : rl);
    if (fseek(bin, off, SEEK_SET) != 0 || fread(raw.data(), 1, raw.size(), bin) != raw.size()) continue;
    if (inflate_blob(raw.data(), rl, rb) && rb.size() >= 8) {
      uint32_t nlen, nroads;
      memcpy(&nlen, &rb[0], 4);
      memcpy(&nroads, &rb[4], 4);
      size_t pos = 8 + (size_t)nlen;
      if (pos > rb.size()) continue;
      const QList<QByteArray> names = QByteArray::fromRawData((const char *)&rb[8], (int)nlen).split('\n');
      for (uint32_t i = 0; i < nroads && pos + 3 <= rb.size(); i++) {
        const int cls = std::min<int>(rb[pos], 6);
        uint16_t name_i;
        memcpy(&name_i, &rb[pos + 1], 2);
        pos += 3;
        if (!read_pts(rb, pos, tx, ty, pts)) break;
        const bool has_name = cls <= 4 && name_i < names.size() && !names[name_i].isEmpty() && pts.size() > 1;
        if (cls > max_cls && !has_name) continue;
        QPolygonF poly;
        poly.reserve((int)pts.size());
        for (const auto &ll : pts) poly << to_px(ll);
        if (has_name) {
          const QRectF extent = poly.boundingRect().adjusted(-3, -3, 3, 3);
          if (extent.intersects(QRectF(0, 0, size.width(), size.height()))) {
            named.push_back({cls, QString::fromUtf8(names[name_i]), poly, extent});
          }
        }
        if (zoom && !poly.boundingRect().adjusted(-1, -1, 1, 1).intersects(box_px)) continue;
        if (cls <= max_cls) roads[cls].push_back(std::move(poly));
      }
    }
    if (buildings && inflate_blob(raw.data() + rl, bl, bb) && bb.size() >= 4) {
      uint32_t nb;
      memcpy(&nb, &bb[0], 4);
      size_t pos = 4;
      for (uint32_t i = 0; i < nb; i++) {
        if (!read_pts(bb, pos, tx, ty, pts)) break;
        QPolygonF poly;
        poly.reserve((int)pts.size());
        for (const auto &ll : pts) poly << to_px(ll);
        p.drawPolygon(poly);
      }
    }
  }
  fclose(bin);
  p.setBrush(Qt::NoBrush);
  for (int cls = 6; cls >= 0; cls--) {
    p.setPen(QPen(ROAD_COL[cls], zoom ? ZOOM_ROAD_W[cls] : ROAD_W[cls], Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    for (const auto &poly : roads[cls]) p.drawPolyline(poly);
  }
}

// ---- Names on the map (2026-12-02, on request: a bare map did not say where it
// was). Start / destination tags, the roads the route runs on (amber) and the
// places around it (white), all in the layer: they are laid out once per route
// (and when the destination's name arrives), never per paint.

struct Place {
  int rank;        // 0 city, 1 borough, 2 town, 3 suburb, 4 quarter, 5 village, 6 neighbourhood
  QString name;
  QPointF m;       // metres in the route's frame
};

std::vector<Place> load_places(const RouteData &r, const QRectF &area) {
  std::vector<Place> out;
  QFile file(PLACES_FILE);
  if (!file.open(QIODevice::ReadOnly)) return out;
  const QByteArray b = file.readAll();
  if (b.size() < 8 || memcmp(b.constData(), "PLC1", 4) != 0) return out;
  uint32_t n;
  memcpy(&n, b.constData() + 4, 4);
  int pos = 8;
  for (uint32_t i = 0; i < n && pos + 10 <= b.size(); i++) {
    float lon, lat;
    memcpy(&lon, b.constData() + pos, 4);
    memcpy(&lat, b.constData() + pos + 4, 4);
    const int rank = (uint8_t)b[pos + 8], len = (uint8_t)b[pos + 9];
    pos += 10;
    if (pos + len > b.size()) break;
    const QPointF m((lon - r.lon0) * r.kx, (lat - r.lat0) * M_PER_DEG);
    if (area.contains(m)) out.push_back({rank, QString::fromUtf8(b.constData() + pos, len), m});
    pos += len;
  }
  return out;
}

// The nearest town / quarter / village to a point, within 5 km.
QString nearest_place(const std::vector<Place> &places, const QPointF &m) {
  double best = 5000.;
  QString name;
  for (const auto &pl : places) {
    const double d = std::hypot(pl.m.x() - m.x(), pl.m.y() - m.y());
    if (pl.rank >= 2 && d < best) {
      best = d;
      name = pl.name;
    }
  }
  return name;
}

// The 읍·면·동 whose boundary holds each point, from DONGS_FILE; empty where none
// does or without the file. The nearest place node (above) is often the next
// 동 near a boundary (2026-12-03: a start in 가정동 tagged 신현동).
std::vector<QString> dongs_at(const std::vector<QPointF> &lonlat) {
  std::vector<QString> out(lonlat.size());
  QFile file(DONGS_FILE);
  if (!file.open(QIODevice::ReadOnly)) return out;
  const QByteArray b = file.readAll();
  const char *d = b.constData();
  const int size = b.size();
  if (size < 8 || memcmp(d, "DNG1", 4) != 0) return out;
  uint32_t n;
  memcpy(&n, d + 4, 4);
  int pos = 8;
  for (uint32_t i = 0; i < n && pos + 2 <= size; i++) {
    const int len = (uint8_t)d[pos + 1];
    const int name_at = pos + 2;
    pos = name_at + len;
    if (pos + 18 > size) break;
    float bb[4];
    uint16_t nrings;
    memcpy(bb, d + pos, 16);
    memcpy(&nrings, d + pos + 16, 2);
    pos += 18;
    std::vector<bool> inside(lonlat.size(), false);
    bool any = false;
    for (size_t k = 0; k < lonlat.size(); k++) {
      const QPointF &q = lonlat[k];
      if (out[k].isEmpty() && q.x() >= bb[0] && q.x() <= bb[2] && q.y() >= bb[1] && q.y() <= bb[3]) any = true;
    }
    for (int r = 0; r < nrings && pos + 4 <= size; r++) {
      uint32_t np;
      memcpy(&np, d + pos, 4);
      pos += 4;
      if (pos + 8 * (int64_t)np > size) return out;
      if (any) {
        const float *pts = reinterpret_cast<const float *>(d + pos);
        for (size_t k = 0; k < lonlat.size(); k++) {
          const double x = lonlat[k].x(), y = lonlat[k].y();
          bool c = false;
          for (uint32_t a = 0, z = np - 1; a < np; z = a++) {
            float ax, ay, zx, zy;
            memcpy(&ax, pts + 2 * a, 4); memcpy(&ay, pts + 2 * a + 1, 4);
            memcpy(&zx, pts + 2 * z, 4); memcpy(&zy, pts + 2 * z + 1, 4);
            if ((ay > y) != (zy > y) && x < (zx - ax) * (y - ay) / (zy - ay) + ax) c = !c;
          }
          if (c) inside[k] = !inside[k];
        }
      }
      pos += 8 * np;
    }
    for (size_t k = 0; k < lonlat.size(); k++) {
      if (any && inside[k] && out[k].isEmpty()) out[k] = QString::fromUtf8(d + name_at, len);
    }
  }
  return out;
}

// The 읍·면·동 areas whose bounds meet ll (x lon, y lat), rings in lon/lat.
struct DongArea {
  QString name;
  std::vector<QPolygonF> rings;
  bool contains(const QPointF &q) const {
    int n = 0;
    for (const auto &r : rings) n += r.containsPoint(q, Qt::OddEvenFill);
    return n % 2 == 1;
  }
};
std::vector<DongArea> dong_areas(const QRectF &ll) {
  std::vector<DongArea> out;
  QFile file(DONGS_FILE);
  if (!file.open(QIODevice::ReadOnly)) return out;
  const QByteArray b = file.readAll();
  const char *d = b.constData();
  const int size = b.size();
  if (size < 8 || memcmp(d, "DNG1", 4) != 0) return out;
  uint32_t n;
  memcpy(&n, d + 4, 4);
  int pos = 8;
  for (uint32_t i = 0; i < n && pos + 2 <= size; i++) {
    const int len = (uint8_t)d[pos + 1];
    const int name_at = pos + 2;
    pos = name_at + len;
    if (pos + 18 > size) break;
    float bb[4];
    uint16_t nrings;
    memcpy(bb, d + pos, 16);
    memcpy(&nrings, d + pos + 16, 2);
    pos += 18;
    const bool meets = bb[2] >= ll.left() && bb[0] <= ll.right() && bb[3] >= ll.top() && bb[1] <= ll.bottom();
    DongArea a;
    for (int r = 0; r < nrings && pos + 4 <= size; r++) {
      uint32_t np;
      memcpy(&np, d + pos, 4);
      pos += 4;
      if (pos + 8 * (int64_t)np > size) return out;
      if (meets) {
        QPolygonF ring;
        ring.reserve((int)np);
        for (uint32_t k = 0; k < np; k++) {
          float xy[2];
          memcpy(xy, d + pos + 8 * k, 8);
          ring << QPointF(xy[0], xy[1]);
        }
        a.rings.push_back(std::move(ring));
      }
      pos += 8 * np;
    }
    if (meets && !a.rings.empty()) {
      a.name = QString::fromUtf8(d + name_at, len);
      out.push_back(std::move(a));
    }
  }
  return out;
}

double dist_to_polyline(const QPointF &q, const QPolygonF &poly) {
  double best = 1e9;
  for (int i = 0; i + 1 < poly.size(); i++) {
    const QPointF a = poly[i], d = poly[i + 1] - a;
    const double l2 = std::max(d.x() * d.x() + d.y() * d.y(), 1e-9);
    const double t = std::clamp(((q.x() - a.x()) * d.x() + (q.y() - a.y()) * d.y()) / l2, 0., 1.);
    best = std::min(best, std::hypot(a.x() + t * d.x() - q.x(), a.y() + t * d.y() - q.y()));
  }
  return best;
}

QFont label_font(int px) {
  QFont f("Open Sans");
  f.setPixelSize((int)std::lround(px * FONT_K));
  f.setStyleName("Bold");
  return f;
}

class Labels {
public:
  Labels(QPainter &painter, const QSize &size, const QPolygonF &line, int strip_h = STRIP_H)
      : p(painter), w(size.width()), h(size.height()), strip(strip_h) {
    for (int i = 0; i + 1 < line.size(); i++) {
      const QPointF d = line[i + 1] - line[i];
      const int n = std::max(1, (int)(std::hypot(d.x(), d.y()) / 4.));
      for (int k = 0; k < n; k++) samples.push_back(line[i] + d * ((double)k / n));
    }
    samples.push_back(line.last());
    for (const QPointF &q : {line.first(), line.last()}) taken.push_back(QRectF(q.x() - 13, q.y() - 13, 26, 26));
  }

  // Inside the map part of the box, off the route (the car arrow is 14 px
  // either side of it) and off every other label.
  bool free(const QRectF &b, double pad) const {
    if (b.left() < 8 || b.top() < 8 || b.right() > w - 8 || b.bottom() > h - strip - 4) return false;
    const QRectF grown = b.adjusted(-pad, -pad, pad, pad);
    for (const auto &t : taken) {
      if (grown.intersects(t)) return false;
    }
    const QRectF band = b.adjusted(-10, -10, 10, 10);
    for (const auto &q : samples) {
      if (band.contains(q)) return false;
    }
    return true;
  }

  void tag(const QPointF &pt, const QString &kind, const QString &name, const QColor &color) {
    const QFont fk = label_font(24), fn = label_font(32);
    const QFontMetricsF mk(fk), mn(fn);
    const QString shown = mn.elidedText(name, Qt::ElideRight, TAG_NAME_W);
    const double w1 = mk.horizontalAdvance(kind) + 20;
    const double w2 = shown.isEmpty() ? 0. : mn.horizontalAdvance(shown) + 22;
    const QSizeF size(w1 + w2, 46);
    // The free spot nearest the point; none within 220 px: no tag.
    double best = 220.;
    QRectF spot;
    QPointF near;
    for (int x = 9; x + size.width() <= w - 9; x += 6) {
      for (int y = 9; y + size.height() <= h - strip - 4; y += 6) {
        const QPointF q(std::clamp(pt.x(), (double)x, x + size.width()), std::clamp(pt.y(), (double)y, y + size.height()));
        const double d = std::hypot(q.x() - pt.x(), q.y() - pt.y());
        if (d >= best) continue;
        const QRectF b(QPointF(x, y), size);
        if (!free(b, 2)) continue;
        best = d;
        spot = b;
        near = q;
      }
    }
    if (spot.isNull()) return;
    taken.push_back(spot);
    p.setBrush(Qt::NoBrush);
    if (best > 34.) {
      p.setPen(QPen(color, 3));
      p.drawLine(near, pt);
    }
    p.setPen(QPen(color, 3));
    p.setBrush(QColor(12, 15, 20, 235));
    p.drawRoundedRect(spot, 12, 12);
    p.setPen(Qt::NoPen);
    p.setBrush(color);
    const QRectF head(spot.left(), spot.top(), w1, spot.height());
    p.drawRoundedRect(head, 12, 12);
    p.setPen(Qt::white);
    p.setFont(fk);
    p.drawText(head, Qt::AlignCenter, kind);
    if (w2 > 0.) {
      p.setFont(fn);
      p.drawText(QRectF(head.right(), spot.top(), w2, spot.height()), Qt::AlignCenter, shown);
    }
  }

  // Up to three of the roads the route runs on, the longest first.
  void roads(const std::vector<NamedRoad> &named) {
    std::vector<QString> hit(samples.size());
    std::map<QString, int> count;
    for (size_t i = 0; i < samples.size(); i++) {
      double best = 2.2;
      int best_cls = 9;
      for (const auto &nr : named) {
        if (!nr.box.contains(samples[i])) continue;
        const double d = dist_to_polyline(samples[i], nr.poly);
        // within a pixel the bigger road wins
        if (d < 2.2 && (std::lround(d) < std::lround(best) || (std::lround(d) == std::lround(best) && nr.cls < best_cls))) {
          best = d;
          best_cls = nr.cls;
          hit[i] = nr.name;
        }
      }
      if (!hit[i].isEmpty()) count[hit[i]]++;
    }
    std::vector<std::pair<int, QString>> order;
    for (const auto &c : count) order.emplace_back(c.second, c.first);
    std::sort(order.begin(), order.end(), [](const std::pair<int, QString> &a, const std::pair<int, QString> &b) { return a.first > b.first; });
    const QFont f = label_font(28);
    const QFontMetricsF fm(f);
    int used = 0;
    for (const auto &o : order) {
      if (used >= 3 || o.first < 14) break;   // 14 samples: 56 px of the route
      std::vector<int> at;
      for (size_t i = 0; i < hit.size(); i++) {
        if (hit[i] == o.second) at.push_back((int)i);
      }
      const int mid = at[at.size() / 2];
      std::sort(at.begin(), at.end(), [mid](int a, int b) { return std::abs(a - mid) < std::abs(b - mid); });
      const double lw = fm.horizontalAdvance(o.second) + 2, lh = 36;
      const QPointF shift[4] = {{-lw / 2, 16}, {-lw / 2, -16 - lh}, {18, -lh / 2}, {-lw - 18, -lh / 2}};
      bool done = false;
      for (int i : at) {
        for (const auto &sh : shift) {
          const QRectF b(samples[i] + sh, QSizeF(lw, lh));
          if (!free(b, 4)) continue;
          text(b, o.second, f, QColor(255, 214, 120));
          done = true;
          used++;
          break;
        }
        if (done) break;
      }
    }
  }

  // Up to six places within 90 px of the route, the bigger first.
  void places(const std::vector<Place> &all, const View &v, std::set<QString> seen) {
    struct Cand { int rank; double d; QString name; QPointF q; };
    std::vector<Cand> cands;
    for (const auto &pl : all) {
      const QPointF q = v.m2px(pl.m);
      double d = 90.;
      for (const auto &s : samples) d = std::min(d, std::hypot(s.x() - q.x(), s.y() - q.y()));
      if (d < 90.) cands.push_back({pl.rank, d, pl.name, q});
    }
    std::sort(cands.begin(), cands.end(), [](const Cand &a, const Cand &b) { return a.rank != b.rank ? a.rank < b.rank : a.d < b.d; });
    std::vector<QPointF> shown;
    for (const auto &c : cands) {
      if (shown.size() >= 6) break;
      if (seen.count(c.name)) continue;
      if (std::any_of(shown.begin(), shown.end(), [&](const QPointF &u) { return std::hypot(u.x() - c.q.x(), u.y() - c.q.y()) < 85.; })) continue;
      const QFont f = label_font(c.rank <= 1 ? 33 : 29);
      const double lw = QFontMetricsF(f).horizontalAdvance(c.name) + 2, lh = 40;
      const QPointF shift[5] = {{0, 0}, {0, -22}, {0, 22}, {-40, 0}, {40, 0}};
      for (const auto &sh : shift) {
        const QRectF b(c.q + sh - QPointF(lw / 2, lh / 2), QSizeF(lw, lh));
        if (!free(b, 8)) continue;
        text(b, c.name, f, QColor(235, 240, 246));
        shown.push_back(c.q);
        seen.insert(c.name);
        break;
      }
    }
  }

  // ---- The zoomed-in view's names (2026-12-03, on request: where the car is
  // and what is around it, none overlapping). Order of claim: the badge, the
  // roads, the 동, the places; whatever finds no free spot is left out.
  void reserve(const QRectF &b) { taken.push_back(b); }
  const std::vector<QRectF> &rects() const { return taken; }

  // Up to four named roads, the car's own left to its tag: on the road or just
  // beside it, about 170 px from the point (on the junction they cover it).
  void zoom_roads(const std::vector<NamedRoad> &named, const QString &own, const QPointF &point) {
    std::map<QString, std::pair<int, std::vector<QPointF>>> by_name;   // best class, sample points
    for (const auto &nr : named) {
      if (nr.name == own) continue;
      auto &e = by_name.emplace(nr.name, std::make_pair(9, std::vector<QPointF>())).first->second;
      e.first = std::min(e.first, nr.cls);
      for (int i = 0; i + 1 < nr.poly.size(); i++) {
        const QPointF a = nr.poly[i], d = nr.poly[i + 1] - a;
        const int k = std::max(1, (int)(std::hypot(d.x(), d.y()) / 10.));
        for (int j = 0; j < k; j++) e.second.push_back(a + d * ((double)j / k));
      }
    }
    std::vector<std::pair<int, QString>> order;
    for (const auto &e : by_name) order.emplace_back(e.second.first, e.first);
    std::sort(order.begin(), order.end());
    const QFont f = label_font(31);
    const QFontMetricsF fm(f);
    int used = 0;
    for (const auto &o : order) {
      if (used >= 4) break;
      std::vector<QPointF> at = by_name[o.second].second;
      std::sort(at.begin(), at.end(), [&](const QPointF &a, const QPointF &b) {
        return std::abs(std::hypot(a.x() - point.x(), a.y() - point.y()) - 170.) <
               std::abs(std::hypot(b.x() - point.x(), b.y() - point.y()) - 170.);
      });
      const double lw = fm.horizontalAdvance(o.second) + 2, lh = 40;
      bool done = false;
      for (const auto &q : at) {
        for (double dy : {0., -40., 40.}) {
          const QRectF b(q.x() - lw / 2, q.y() + dy - lh / 2, lw, lh);
          if (!free(b, 4)) continue;
          text(b, o.second, f, QColor(255, 214, 120));
          done = true;
          break;
        }
        if (done) break;
      }
      used += done;
    }
  }

  // Up to four 동, each inside its own boundary, the most of it in view first.
  void zoom_dongs(const std::vector<DongArea> &areas, const std::function<QPointF(const QPointF &)> &ll2px,
                  std::set<QString> &seen) {
    struct In { size_t n; QString name; std::vector<QPointF> pts; };
    std::vector<In> ins;
    for (const auto &a : areas) {
      DongArea px;
      for (const auto &r : a.rings) {
        QPolygonF q;
        q.reserve(r.size());
        for (const auto &pt : r) q << ll2px(pt);
        px.rings.push_back(std::move(q));
      }
      In in{0, a.name, {}};
      for (int x = 20; x < w - 20; x += 12) {
        for (int y = 20; y < h - strip - 16; y += 12) {
          if (px.contains(QPointF(x, y))) in.pts.emplace_back(x, y);
        }
      }
      in.n = in.pts.size();
      if (in.n >= 30) ins.push_back(std::move(in));   // a sliver of it: no name
    }
    std::sort(ins.begin(), ins.end(), [](const In &a, const In &b) { return a.n > b.n; });
    const QFont f = label_font(31);
    const QFontMetricsF fm(f);
    int used = 0;
    for (auto &in : ins) {
      if (used >= 4) break;
      QPointF mid(0, 0);
      for (const auto &q : in.pts) mid += q;
      mid /= (double)in.n;
      std::sort(in.pts.begin(), in.pts.end(), [&](const QPointF &a, const QPointF &b) {
        return std::hypot(a.x() - mid.x(), a.y() - mid.y()) < std::hypot(b.x() - mid.x(), b.y() - mid.y());
      });
      const double lw = fm.horizontalAdvance(in.name) + 2, lh = 42;
      for (const auto &q : in.pts) {
        const QRectF b(q.x() - lw / 2, q.y() - lh / 2, lw, lh);
        if (!free(b, 6)) continue;
        text(b, in.name, f, QColor(190, 196, 206));
        seen.insert(in.name);
        used++;
        break;
      }
    }
  }

  // Up to three places in view that no 동 name already says (역삼동 beside 역삼1동).
  void zoom_places(const std::vector<Place> &all, const View &v, const std::set<QString> &seen) {
    std::vector<const Place *> cands;
    for (const auto &pl : all) {
      const QPointF q = v.m2px(pl.m);
      if (q.x() < 0 || q.x() > w || q.y() < 0 || q.y() > h - strip) continue;
      QString base = pl.name;
      if (base.endsWith(QString::fromUtf8("동")) && base.size() > 2) base.chop(1);
      if (std::any_of(seen.begin(), seen.end(), [&](const QString &s) { return s.startsWith(base); })) continue;
      cands.push_back(&pl);
    }
    std::sort(cands.begin(), cands.end(), [](const Place *a, const Place *b) { return a->rank < b->rank; });
    const QFont f = label_font(29);
    const QFontMetricsF fm(f);
    int used = 0;
    for (const Place *pl : cands) {
      if (used >= 3) break;
      const QPointF q = v.m2px(pl->m);
      const double lw = fm.horizontalAdvance(pl->name) + 2, lh = 40;
      for (double dy : {0., -29., 29., -57., 57.}) {
        const QRectF b(q.x() - lw / 2, q.y() + dy - lh / 2, lw, lh);
        if (!free(b, 6)) continue;
        text(b, pl->name, f, QColor(235, 240, 246));
        used++;
        break;
      }
    }
  }

private:
  static constexpr double TAG_NAME_W = 300.;

  // Text with a dark outline, centred in b, which is then taken.
  void text(const QRectF &b, const QString &t, const QFont &f, const QColor &color) {
    taken.push_back(b);
    const QFontMetricsF fm(f);
    QPainterPath path;
    path.addText(QPointF(b.center().x() - fm.horizontalAdvance(t) / 2, b.center().y() + (fm.ascent() - fm.descent()) / 2), f, t);
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor(12, 15, 20), 6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPath(path);
    p.setPen(Qt::NoPen);
    p.setBrush(color);
    p.drawPath(path);
  }

  QPainter &p;
  const int w, h, strip;   // strip: the bottom strip labels keep off
  std::vector<QPointF> samples;   // the route every 4 px
  std::vector<QRectF> taken;
};

void draw_labels(QPainter &p, const RouteData &r, const View &v, const QSize &size, const QPolygonF &line,
                 const std::vector<NamedRoad> &named, const QString &goal) {
  // The box's area plus 5 km for the places nearest its ends.
  const double half_w = size.width() / v.scale + 5000., half_h = size.height() / v.scale + 5000.;
  const std::vector<Place> pl = load_places(r, QRectF(v.cx - half_w, v.cy - half_h, 2 * half_w, 2 * half_h));
  auto lonlat = [&](const QPointF &m) { return QPointF(r.lon0 + m.x() / r.kx, r.lat0 + m.y() / M_PER_DEG); };
  const std::vector<QString> dong = dongs_at({lonlat(r.xy.front()), lonlat(r.xy.back())});
  const QString from = dong[0].isEmpty() ? nearest_place(pl, r.xy.front()) : dong[0];
  const QString to = dong[1].isEmpty() ? nearest_place(pl, r.xy.back()) : dong[1];
  Labels labels(p, size, line);
  labels.tag(line.last(), QString::fromUtf8("도착"), goal.isEmpty() ? to : goal, QColor(230, 60, 60));
  labels.tag(line.first(), QString::fromUtf8("출발"), from, QColor(0, 150, 70));
  labels.roads(named);
  labels.places(pl, v, {from, to});
}

// The destination's name from TmapNda. It comes in tbtMainText, where TmapNda
// puts it first during a Kakao guidance, but the same field carries its own
// words without one and a turn's name while it does not know the destination.
// So: only while a destination distance that fits this route is sent, never
// TmapNda's own words, and only once the same text has stood for 3 s. A later
// name replaces it: TmapNda keeps the destination's name once it has it, so a
// wrong one can only come first.
void update_goal(RouteMapView::State &st, uint32_t version, const cereal::RoadLimitSpeed::Reader &nda, double now_ms) {
  static const std::set<QString> OWN_WORDS = {
    QString::fromUtf8("안심주행"), QString::fromUtf8("단속구간"), QString::fromUtf8("방지턱"),
    QString::fromUtf8("스쿨존"), QString::fromUtf8("주의구간"), QString::fromUtf8("카카오안내"),
    QString::fromUtf8("목적지")};
  if (version != st.goal_version) {
    st.goal_version = version;
    st.goal_seen.clear();
    st.goal.clear();
  }
  const float dist = nda.getGoPosDist();
  const QString text = QString::fromUtf8(nda.getTbtMainText().cStr()).trimmed();
  if (dist <= 0.f || nda.getGoPosTime() <= 0 || dist > nda.getRouteMapLength() * 1.02f + 500.f ||
      text.isEmpty() || OWN_WORDS.count(text)) {
    st.goal_seen.clear();
    return;
  }
  if (text != st.goal_seen) {
    st.goal_seen = text;
    st.goal_seen_ms = now_ms;
  } else if (text != st.goal && now_ms - st.goal_seen_ms >= 3000.) {
    st.goal = text;
  }
}

void build_layer(std::shared_ptr<RouteMapView::State> st, QSize size, QString goal) {
  RouteData r;
  if (!load_route(r)) {
    st->busy = false;
    return;
  }
  // Fit the whole route into the box above the bottom strip, north up.
  double x0 = 1e18, x1 = -1e18, y0 = 1e18, y1 = -1e18;
  for (const auto &q : r.xy) {
    x0 = std::min(x0, q.x()); x1 = std::max(x1, q.x());
    y0 = std::min(y0, q.y()); y1 = std::max(y1, q.y());
  }
  const double aw = size.width() - PAD_L - PAD_R, ah = size.height() - PAD_T - PAD_B;
  View v;
  v.scale = std::min(aw / std::max(x1 - x0, 50.0), ah / std::max(y1 - y0, 50.0));
  v.cx = (x0 + x1) / 2;
  v.cy = (y0 + y1) / 2;
  v.px = PAD_L + aw / 2;
  v.py = PAD_T + ah / 2;

  QImage img(size, QImage::Format_ARGB32_Premultiplied);
  img.fill(BG);
  {
    QPainter p(&img);
    p.setRenderHint(QPainter::Antialiasing);
    std::vector<NamedRoad> named;
    render_background(p, r, v, size, named, st->tiles);
    QPolygonF line;
    line.reserve((int)r.xy.size());
    for (const auto &q : r.xy) line << v.m2px(q);
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor(0, 0, 0, 170), 12, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPolyline(line);
    p.setPen(QPen(ROUTE_AHEAD, 8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPolyline(line);
    draw_labels(p, r, v, size, line, named, goal);
    // destination (the start dot goes over the driven part, see draw())
    const QPointF e = line.last();
    p.setPen(QPen(Qt::white, 3));
    p.setBrush(QColor(230, 60, 60));
    p.drawEllipse(e, 11, 11);
  }
  std::lock_guard<std::mutex> lk(st->m);
  st->layer = img;
  st->route = std::move(r);
  st->view = v;
  st->layer_size = size;
  st->layer_version = st->route.version;
  st->layer_serial++;
  st->busy = false;
}

int index_at(const std::vector<float> &cum, float s) {
  const int n = (int)cum.size();
  const int k = (int)(std::upper_bound(cum.begin(), cum.end(), s) - cum.begin()) - 1;
  return std::clamp(k, 0, n - 2);
}

QPointF point_at(const std::vector<QPointF> &xy, const std::vector<float> &cum, float s) {
  const int k = index_at(cum, s);
  const float seg = cum[k + 1] - cum[k];
  const double t = seg > 0.f ? std::clamp((s - cum[k]) / seg, 0.f, 1.f) : 0.;
  return xy[k] + (xy[k + 1] - xy[k]) * t;
}

void round_corners(QImage &img, QImage &mask) {
  const int w = img.width(), h = img.height();
  if (mask.size() != img.size()) {
    mask = QImage(w, h, QImage::Format_ARGB32_Premultiplied);
    mask.fill(Qt::transparent);
    QPainter mp(&mask);
    mp.setRenderHint(QPainter::Antialiasing);
    mp.setPen(Qt::NoPen);
    mp.setBrush(Qt::black);
    mp.drawRoundedRect(QRectF(0, 0, w, h), RADIUS, RADIUS);
  }
  QPainter p(&img);
  p.setRenderHint(QPainter::Antialiasing);
  p.setCompositionMode(QPainter::CompositionMode_DestinationIn);
  p.drawImage(0, 0, mask);
  p.setCompositionMode(QPainter::CompositionMode_SourceOver);
  p.setPen(QPen(QColor(255, 255, 255, 80), 2));
  p.setBrush(Qt::NoBrush);
  p.drawRoundedRect(QRectF(1, 1, w - 2, h - 2), RADIUS, RADIUS);
}

// Worker: the zoomed-in picture of one instruction, heading up, fitted to the
// route from back before the point to ZOOM_FWD after it. It does not follow the
// car: made again only a few times, closer in, as the car comes up to the point.
void build_zoom(std::shared_ptr<RouteMapView::State> st, QSize size, int id, uint32_t version, float s_pt,
                float back, bool fork, bool right, QString own_road) {
  const RouteData &r = st->route;   // written only by build_layer, which busy keeps out
  if (r.version != version || r.xy.size() < 2) {
    st->busy = false;
    return;
  }
  const float s0 = std::clamp(s_pt - back, 0.f, r.length), s1 = std::clamp(s_pt + ZOOM_FWD, 0.f, r.length);
  Zoom z;
  z.id = id;
  z.version = version;
  z.s_pt = s_pt;
  z.back = back;
  std::vector<QPointF> m{point_at(r.xy, r.cum, s0)};
  z.cum.push_back(s0);
  for (size_t i = 0; i < r.cum.size(); i++) {
    if (r.cum[i] > s0 && r.cum[i] < s1) {
      m.push_back(r.xy[i]);
      z.cum.push_back(r.cum[i]);
    }
  }
  m.push_back(point_at(r.xy, r.cum, s1));
  z.cum.push_back(s1);

  // Up: the way the car comes to the point.
  const QPointF pt = point_at(r.xy, r.cum, s_pt);
  const QPointF d = point_at(r.xy, r.cum, std::max(s0, s_pt - 20.f)) - m.front();
  View v;
  const double ang = std::atan2(d.x(), d.y());
  v.ca = std::cos(ang);
  v.sa = std::sin(ang);
  double x0 = 1e18, x1 = -1e18, y0 = 1e18, y1 = -1e18;
  for (const auto &q : m) {
    const double x = q.x() * v.ca - q.y() * v.sa, y = q.x() * v.sa + q.y() * v.ca;
    x0 = std::min(x0, x); x1 = std::max(x1, x);
    y0 = std::min(y0, y); y1 = std::max(y1, y);
  }
  const double aw = size.width() - 2 * ZOOM_PAD, ah = size.height() - ZOOM_STRIP_H - 2 * ZOOM_PAD;
  v.scale = std::min({aw / std::max(x1 - x0, 50.), ah / std::max(y1 - y0, 50.), ZOOM_MAX_SCALE});
  const double mx = (x0 + x1) / 2, my = (y0 + y1) / 2;
  v.cx = mx * v.ca + my * v.sa;
  v.cy = -mx * v.sa + my * v.ca;
  v.px = size.width() / 2.;
  v.py = ZOOM_PAD + ah / 2;

  QImage img(size, QImage::Format_ARGB32_Premultiplied);
  img.fill(BG);
  {
    QPainter p(&img);
    p.setRenderHint(QPainter::Antialiasing);
    std::vector<NamedRoad> named;
    // Tiles under the whole picture, the strip included.
    View bv = v;
    render_background(p, r, bv, QSize(size.width(), size.height() + ZOOM_STRIP_H), named, st->tiles, true);
    // The whole route, so it runs off the picture rather than ending in it.
    QPolygonF line;
    const int a = std::max(0, index_at(r.cum, s0) - 40), b = std::min((int)r.xy.size() - 1, index_at(r.cum, s1) + 40);
    for (int i = a; i <= b; i++) line << v.m2px(r.xy[i]);
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor(0, 0, 0, 170), 22, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPolyline(line);
    p.setPen(QPen(ROUTE_AHEAD, 16, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPolyline(line);
    // Behind the stretch: driven already whenever this is on screen.
    QPolygonF driven;
    for (int i = a; i <= index_at(r.cum, s0); i++) driven << v.m2px(r.xy[i]);
    driven << v.m2px(m.front());
    p.setPen(QPen(ROUTE_DONE, 16, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPolyline(driven);
    p.setPen(QPen(Qt::white, 3));
    p.setBrush(ZOOM_ORANGE);
    p.drawEllipse(v.m2px(pt), 15, 15);

    // Position info: the roads, 동 and places around, none overlapping
    // (draw_zoom puts the car's own road · 동 beside the arrow).
    {
      const QPointF pt_px = v.m2px(pt);
      Labels labels(p, size, line, ZOOM_STRIP_H);
      labels.reserve(QRectF(pt_px.x() - 18, pt_px.y() - 18, 36, 36));
      // The badge's corner (draw_zoom), at its widest text.
      double bw = 0;
      const QFontMetricsF bfm(label_font(30));
      for (const char *t : ZOOM_BADGE_TEXTS) bw = std::max(bw, bfm.horizontalAdvance(QString::fromUtf8(t)) + 44);
      QRectF badge(14, 14, bw, 52);
      for (const auto &q : m) {
        if (badge.adjusted(-20, -20, 20, 20).contains(v.m2px(q))) {
          badge.moveRight(size.width() - 14);
          break;
        }
      }
      labels.reserve(badge.adjusted(-4, -4, 4, 4));
      labels.zoom_roads(named, own_road, pt_px);
      // The picture's extent, in metres and in lon/lat.
      QRectF mbox;
      for (const QPointF &c : {QPointF(0, 0), QPointF(size.width(), 0), QPointF(0, size.height()),
                               QPointF(size.width(), size.height())}) {
        const QPointF q = v.px2m(c);
        mbox = mbox.isNull() ? QRectF(q, QSizeF(1e-6, 1e-6)) : mbox.united(QRectF(q, QSizeF(1e-6, 1e-6)));
      }
      auto m2ll = [&](const QPointF &q) { return QPointF(r.lon0 + q.x() / r.kx, r.lat0 + q.y() / M_PER_DEG); };
      const std::vector<DongArea> areas = dong_areas(QRectF(m2ll(mbox.topLeft()), m2ll(mbox.bottomRight())).normalized());
      std::set<QString> seen;
      labels.zoom_dongs(areas, [&](const QPointF &ll) {
        return v.m2px(QPointF((ll.x() - r.lon0) * r.kx, (ll.y() - r.lat0) * M_PER_DEG));
      }, seen);
      labels.zoom_places(load_places(r, mbox), v, seen);
      z.label_rects = labels.rects();
      // The car's 동 along the stretch, for its tag.
      z.dong_s0 = s0;
      for (float s = s0; s <= s1 + ZOOM_DONG_STEP; s += ZOOM_DONG_STEP) {
        const QPointF ll = m2ll(point_at(r.xy, r.cum, std::min(s, s1)));
        QString name;
        for (const auto &area : areas) {
          if (area.contains(ll)) {
            name = area.name;
            break;
          }
        }
        z.dongs.push_back(name);
      }
      for (int i = 0; i + 1 < line.size(); i++) {
        const QPointF seg = line[i + 1] - line[i];
        const int k = std::max(1, (int)(std::hypot(seg.x(), seg.y()) / 6.));
        for (int j = 0; j < k; j++) z.line_samples.push_back(line[i] + seg * ((double)j / k));
      }
    }

    const int w = size.width(), h = size.height();
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(10, 12, 16));
    p.drawRect(QRect(0, h - ZOOM_STRIP_H, w, ZOOM_STRIP_H));
    p.setFont(label_font(44));
    p.setPen(Qt::white);
    const char *what = fork ? (right ? "오른쪽 분기까지" : "왼쪽 분기까지") : (right ? "우회전까지" : "좌회전까지");
    p.drawText(QRect(28, h - ZOOM_STRIP_H, w - 56, ZOOM_STRIP_H), Qt::AlignLeft | Qt::AlignVCenter, QString::fromUtf8(what));
  }
  QImage mask;
  round_corners(img, mask);
  z.base = img;
  z.px.reserve(m.size());
  for (const auto &q : m) z.px.push_back(v.m2px(q));
  std::lock_guard<std::mutex> lk(st->m);
  st->zoom_new = std::move(z);
  st->zoom_ready = true;
  st->busy = false;
}

// The zoomed-in view, from its one picture: the driven part, the badge and the
// distance are redrawn every 10 m, the arrow every paint. False: not ready.
bool draw_zoom(QPainter &p, const QRect &box, RouteMapView::State &st, uint32_t version, float s, float dist,
               const QString &road) {
  const RouteZoomTracker &tr = st.tracker;
  Zoom &z = st.zoom;
  if (z.base.isNull() || z.id != tr.id || z.version != version || z.base.size() != box.size()) return false;
  const int bucket = std::max(0, (int)std::lround(dist / 10.f));
  if (st.zoom_composite.isNull() || bucket != st.zoom_bucket || tr.changing != st.zoom_changing ||
      tr.changed() != st.zoom_changed) {
    st.zoom_bucket = bucket;
    st.zoom_changing = tr.changing;
    st.zoom_changed = tr.changed();
    st.zoom_composite = z.base.copy();
    QPainter cp(&st.zoom_composite);
    cp.setRenderHint(QPainter::Antialiasing);
    const int w = box.width(), h = box.height();
    if (s > z.cum.front()) {
      QPolygonF done;
      const int k = index_at(z.cum, s);
      for (int i = 0; i <= k; i++) done << z.px[i];
      done << point_at(z.px, z.cum, s);
      cp.save();
      cp.setClipRect(QRect(2, 2, w - 4, h - ZOOM_STRIP_H - 2));
      cp.setBrush(Qt::NoBrush);
      cp.setPen(QPen(ROUTE_DONE, 16, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      cp.drawPolyline(done);
      cp.restore();
    }
    cp.setFont(label_font(30));
    const QString text = QString::fromUtf8(tr.changing ? "차선변경 중" : tr.changed() ? "차선변경 끝" : tr.right ? "오른쪽 차로로 ▶" : "◀ 왼쪽 차로로");
    const double tw = cp.fontMetrics().horizontalAdvance(text) + 44;
    QRectF badge(14, 14, tw, 52);
    // The other corner when the route runs under this one.
    for (const auto &q : z.px) {
      if (badge.adjusted(-20, -20, 20, 20).contains(q)) {
        badge.moveRight(w - 14);
        break;
      }
    }
    cp.setPen(QPen(ZOOM_ORANGE, 3));
    cp.setBrush(QColor(12, 15, 20, 235));
    cp.drawRoundedRect(badge, 14, 14);
    cp.setPen(Qt::white);
    cp.drawText(badge, Qt::AlignCenter, text);
    cp.setFont(label_font(52));
    cp.setPen(QColor(255, 170, 60));
    cp.drawText(QRect(28, h - ZOOM_STRIP_H, w - 56, ZOOM_STRIP_H), Qt::AlignRight | Qt::AlignVCenter,
                QString("%1 m").arg(bucket * 10));
  }
  p.drawImage(box.topLeft(), st.zoom_composite);

  const float sc = std::clamp(s, z.cum.front(), z.cum.back());
  const int k = index_at(z.cum, sc);
  const QPointF c = point_at(z.px, z.cum, sc) + QPointF(box.topLeft()), d = z.px[k + 1] - z.px[k];
  const double ang = std::atan2(d.x(), -d.y()), ca = std::cos(ang), sa = std::sin(ang);

  // Where the car is: road · 동 beside the arrow, in the first spot off the
  // route, the names and the box edges (the last paint's spot first, so it does
  // not hop sides); no such spot: the first one anyway.
  {
    const int di = z.dongs.empty() ? -1
                 : std::clamp((int)std::lround((sc - z.dong_s0) / ZOOM_DONG_STEP), 0, (int)z.dongs.size() - 1);
    const QString dong = di < 0 ? QString() : z.dongs[di];
    const QString here = road.isEmpty() ? dong : dong.isEmpty() ? road : road + QString::fromUtf8(" · ") + dong;
    if (here.isEmpty()) {
      st.pill_text.clear();
    } else {
      if (here != st.pill_text || st.pill.isNull()) {
        st.pill_text = here;
        const QFont f = label_font(31);
        const QFontMetricsF fm(f);
        const QString shown = fm.elidedText(here, Qt::ElideRight, box.width() / 2. - 70);
        st.pill = QImage(QSize((int)std::ceil(fm.horizontalAdvance(shown)) + 35, 50), QImage::Format_ARGB32_Premultiplied);
        st.pill.fill(Qt::transparent);
        QPainter pp(&st.pill);
        pp.setRenderHint(QPainter::Antialiasing);
        pp.setPen(QPen(QColor(255, 210, 0), 3));
        pp.setBrush(QColor(12, 15, 20, 235));
        pp.drawRoundedRect(QRectF(1.5, 1.5, st.pill.width() - 3, st.pill.height() - 3), 12, 12);
        pp.setFont(f);
        pp.setPen(Qt::white);
        pp.drawText(QRectF(0, 0, st.pill.width(), st.pill.height()), Qt::AlignCenter, shown);
      }
      const QPointF cl = c - QPointF(box.topLeft());
      const double pw = st.pill.width(), ph = st.pill.height();
      static constexpr double DY[5] = {0., -48., 48., -96., 96.};
      auto spot = [&](int i) {
        const double side = i % 2 == 0 ? 1. : -1., dy = DY[i / 2];
        return QRectF(side > 0 ? cl.x() + 42 : cl.x() - 42 - pw, cl.y() - ph / 2 + dy, pw, ph);
      };
      auto clear_at = [&](const QRectF &b) {
        if (b.left() < 6 || b.top() < 6 || b.right() > box.width() - 6 || b.bottom() > box.height() - ZOOM_STRIP_H - 4) return false;
        const QRectF g = b.adjusted(-4, -4, 4, 4);
        for (const auto &t : z.label_rects) {
          if (g.intersects(t)) return false;
        }
        const QRectF band = b.adjusted(-10, -10, 10, 10);
        for (const auto &q : z.line_samples) {
          if (band.contains(q)) return false;
        }
        return true;
      };
      int pick = -1;
      if (st.pill_pick >= 0 && st.pill_pick < 10 && clear_at(spot(st.pill_pick))) pick = st.pill_pick;
      for (int i = 0; i < 10 && pick < 0; i++) {
        if (clear_at(spot(i))) pick = i;
      }
      if (pick >= 0) st.pill_pick = pick;
      p.drawImage(spot(pick < 0 ? 0 : pick).topLeft() + QPointF(box.topLeft()), st.pill);
    }
  }

  const QPointF tri[4] = {{0, -30}, {19.5, 21}, {0, 10.5}, {-19.5, 21}};
  QPolygonF arrow;
  for (const auto &q : tri) arrow << c + QPointF(q.x() * ca - q.y() * sa, q.x() * sa + q.y() * ca);
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(255, 210, 0, 70));
  p.drawEllipse(c, 32, 32);
  p.setPen(QPen(Qt::black, 2));
  p.setBrush(QColor(255, 210, 0));
  p.drawPolygon(arrow);
  return true;
}

}  // namespace

RouteMapView::RouteMapView() : st_(std::make_shared<State>()) {}
RouteMapView::~RouteMapView() {}

void RouteMapView::draw(QPainter &p, const QRect &box, const cereal::RoadLimitSpeed::Reader &nda,
                        const cereal::LateralPlan::Reader &lp) {
  if (box.width() < 100 || box.height() < 100) return;
  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  const bool valid = nda.getMiniMapValid();
  if (!valid) {
    st_->tracker.clear();
    // Guidance running but no route from the phone: say so, so a missing
    // TmapNda setting shows on the screen instead of an empty corner.
    if (nda.getGoPosDist() > 0 && nda.getGoPosTime() > 0) {
      const QRect card(box.left(), box.bottom() - 90, box.width(), 90);
      p.setPen(Qt::NoPen);
      p.setBrush(QColor(0, 0, 0, 160));
      p.drawRoundedRect(card, RADIUS, RADIUS);
      QFont f("Open Sans");
      f.setPixelSize((int)std::lround(26 * FONT_K));
      p.setFont(f);
      p.setPen(QColor(220, 220, 220));
      p.drawText(card.adjusted(16, 0, -16, 0), Qt::AlignCenter | Qt::TextWordWrap,
                 "경로 수신 대기 · TmapNda '경로선 콤마 표시'");
    }
    p.restore();
    return;
  }

  State &st = *st_;
  const uint32_t version = nda.getRouteMapVersion();
  // A new route, box size or destination name starts a layer build; a failed one
  // (the file was being replaced) is retried after a second.
  const double now_ms = millis_since_boot();
  update_goal(st, version, nda, now_ms);
  const bool stale = version != st.wanted_version || box.size() != st.wanted_size || st.goal != st.wanted_goal;
  uint32_t built;
  {
    std::lock_guard<std::mutex> lk(st.m);
    built = st.layer_version;
  }
  const bool failed = built != version && now_ms - st.attempt_ms > 1000.;
  if ((stale || failed) && !st.busy) {
    st.attempt_ms = now_ms;
    st.wanted_version = version;
    st.wanted_size = box.size();
    st.wanted_goal = st.goal;
    st.busy = true;
    std::thread(build_layer, st_, box.size(), st.goal).detach();
  }

  // Not yet placed on the route (progress -1, route_map.py): the whole route
  // without the car, the driven part or a zoom.
  const float car_s = nda.getRouteMapProgress(), dist = nda.getXDistToTurn();
  const bool placed = car_s >= 0.f;
  RouteZoomTracker &tr = st.tracker;
  if (!placed) {
    tr.clear();
    if (!st.zoom.base.isNull()) {
      st.zoom = Zoom();
      st.zoom_composite = QImage();
    }
  } else {
  // Zoomed in on the stretch ahead while a lane change is needed.
  tr.update(now_ms, nda.getAtcType().cStr(), dist, (int)lp.getLaneChangeState(), (int)lp.getLaneChangeDirection());
  {
    std::lock_guard<std::mutex> lk(st.m);
    if (st.zoom_ready) {
      st.zoom = std::move(st.zoom_new);
      st.zoom_new = Zoom();
      st.zoom_ready = false;
      st.zoom_composite = QImage();
    }
  }
  if (tr.build) {
    const float s_pt = std::min(car_s + std::max(dist, 0.f), nda.getRouteMapLength());
    // From where the car is now, in closer steps as it comes up to the point.
    const float min_back = tr.fork ? ZOOM_BACK_FORK : ZOOM_BACK_TURN;
    const float back = std::max(min_back, dist + ZOOM_CAR_M);
    const Zoom &z = st.zoom;
    const bool mine = !z.base.isNull() && z.id == tr.id && z.version == version && z.base.size() == box.size();
    const bool car_off = mine && dist > 0.f && dist + 20.f > z.back;
    const bool have = mine && (dist <= 0.f || (std::fabs(z.s_pt - s_pt) <= ZOOM_OFF_M && !car_off &&
                                               (z.back <= min_back || back >= z.back * ZOOM_CLOSER)));
    const double wait_ms = car_off ? 500. : 3000.;   // quicker while the car is off the picture
    if (!have && built == version && !st.busy && now_ms - st.zoom_attempt_ms > wait_ms) {
      st.zoom_attempt_ms = now_ms;
      st.busy = true;
      std::thread(build_zoom, st_, box.size(), tr.id, version, s_pt, back, tr.fork, tr.right,
                  QString::fromUtf8(nda.getPosRoadName().cStr()).trimmed()).detach();
    }
  } else if (!tr.show && !st.zoom.base.isNull() && (st.zoom.id != tr.id || !tr.known())) {
    st.zoom = Zoom();   // the instruction is over: give the memory back
    st.zoom_composite = QImage();
  }
  // Past the point, or the instruction over (dist is then the next one's): 0 m.
  if (tr.show && draw_zoom(p, box, st, version, car_s, tr.lingering() ? 0.f : std::max(dist, 0.f),
                          QString::fromUtf8(nda.getPosRoadName().cStr()).trimmed())) {
    p.restore();
    return;
  }
  }

  QImage layer;
  View v;
  std::vector<QPointF> xy;
  std::vector<float> cum;
  uint32_t layer_serial;
  {
    std::lock_guard<std::mutex> lk(st.m);
    layer_serial = st.layer_serial;
    if (!st.layer.isNull() && st.layer_size == box.size() && st.layer_version == version) {
      layer = st.layer;
      v = st.view;
      if (st.composite_serial != layer_serial || st.composite.isNull()) {
        xy = st.route.xy;
        cum = st.route.cum;
      }
    }
  }
  if (layer.isNull()) {
    p.setPen(Qt::NoPen);
    p.setBrush(BG);   // the layer is being built (well under a second)
    p.drawRoundedRect(box, RADIUS, RADIUS);
    p.restore();
    return;
  }

  const float s = std::max(car_s, 0.f);
  const float total = std::max(nda.getRouteMapLength(), 1.f);
  const float frac = placed ? std::clamp(s / total, 0.f, 1.f) : 0.f;
  const QString km = placed ? QString::asprintf("%.1f / %.1f km", s / 1000.f, total / 1000.f)
                            : QString::asprintf("위치 확인 중 · %.1f km", total / 1000.f);
  const QString pct = placed ? QString::asprintf("%d%%", (int)std::lround(frac * 100.f)) : QString();
  if (!xy.empty()) {
    st.composite_serial = layer_serial;
    st.composite = QImage();
    st.composite_s = -1e9f;
    st.route_xy = std::move(xy);
    st.route_cum = std::move(cum);
  }
  // Everything but the car arrow lives in one box-sized image, rebuilt only
  // when the driven part has grown by RETINT_PX or the distance text changes
  // (every 100 m): the driven part re-tinted, the bottom strip, the rounded
  // corners and the border. A paint is then one image blit (a cached texture
  // on the GL painter) and the arrow.
  if (st.composite.isNull() || std::fabs(s - st.composite_s) * v.scale >= RETINT_PX || km != st.composite_km) {
    st.composite = layer.copy();
    st.composite_s = s;
    st.composite_km = km;
    QPainter cp(&st.composite);
    cp.setRenderHint(QPainter::Antialiasing);
    if (st.route_xy.size() >= 2 && placed) {
      const int k = index_at(st.route_cum, s);
      QPolygonF done;
      for (int i = 0; i <= k; i++) done << v.m2px(st.route_xy[i]);
      const float seg = st.route_cum[k + 1] - st.route_cum[k];
      const double t = seg > 0.f ? std::clamp((s - st.route_cum[k]) / seg, 0.f, 1.f) : 0.;
      const QPointF a = st.route_xy[k], b = st.route_xy[k + 1];
      done << v.m2px(a + (b - a) * t);
      cp.setBrush(Qt::NoBrush);
      cp.setPen(QPen(QColor(0, 0, 0, 170), 12, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      cp.drawPolyline(done);
      cp.setPen(QPen(ROUTE_DONE, 8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      cp.drawPolyline(done);
    }
    if (st.route_xy.size() >= 2) {
      // Start dot, the destination's size, over the driven part that used to
      // cover it.
      cp.setPen(QPen(Qt::white, 3));
      cp.setBrush(QColor(0, 150, 70));
      cp.drawEllipse(v.m2px(st.route_xy.front()), 11, 11);
    }
    const int w = st.composite.width(), h = st.composite.height();
    cp.setPen(Qt::NoPen);
    cp.setBrush(QColor(10, 12, 16));
    cp.drawRect(QRect(0, h - STRIP_H, w, STRIP_H));
    const int bx0 = 28, bx1 = w - 28, by = h - BAR_BOTTOM - BAR_H;   // by: the bar's top
    cp.setBrush(QColor(255, 255, 255, 50));
    cp.drawRoundedRect(QRectF(bx0, by, bx1 - bx0, BAR_H), BAR_H / 2, BAR_H / 2);
    cp.setBrush(ROUTE_AHEAD);
    cp.drawRoundedRect(QRectF(bx0, by, (bx1 - bx0) * frac, BAR_H), BAR_H / 2, BAR_H / 2);
    QFont f("Open Sans");
    f.setPixelSize(STRIP_FONT);
    f.setStyleName("Bold");
    cp.setFont(f);
    cp.setPen(Qt::white);
    cp.drawText(QPointF(bx0, by - BAR_TEXT_GAP), km);
    cp.setPen(ROUTE_AHEAD);
    cp.drawText(QPointF(bx1 - cp.fontMetrics().horizontalAdvance(pct), by - BAR_TEXT_GAP), pct);
    // Rounded corners: keep only what lies inside the rounded box, then the border.
    cp.end();
    round_corners(st.composite, st.mask);
  }
  p.drawImage(box.topLeft(), st.composite);

  // Car: an arrow along the route at the progress point.
  if (st.route_xy.size() >= 2 && placed) {
    const int k = index_at(st.route_cum, s);
    const float seg = st.route_cum[k + 1] - st.route_cum[k];
    const double t = seg > 0.f ? std::clamp((s - st.route_cum[k]) / seg, 0.f, 1.f) : 0.;
    const QPointF a = st.route_xy[k], b = st.route_xy[k + 1];
    const QPointF c = v.m2px(a + (b - a) * t) + QPointF(box.topLeft());
    const double ang = std::atan2(b.x() - a.x(), b.y() - a.y());   // 0 = north, clockwise
    const double ca = std::cos(ang), sa = std::sin(ang);
    const QPointF tri[4] = {{0, -20}, {13, 14}, {0, 7}, {-13, 14}};
    QPolygonF arrow;
    for (const auto &q : tri) arrow << c + QPointF(q.x() * ca - q.y() * sa, q.x() * sa + q.y() * ca);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(255, 210, 0, 70));
    p.drawEllipse(c, 22, 22);
    p.setPen(QPen(Qt::black, 2));
    p.setBrush(QColor(255, 210, 0));
    p.drawPolygon(arrow);
  }
  p.restore();
}
