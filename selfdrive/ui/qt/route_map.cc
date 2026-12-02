#include "selfdrive/ui/qt/route_map.h"

#include <QFile>
#include <QFont>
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
#include <mutex>
#include <thread>
#include <unordered_map>
#include <vector>

#include "selfdrive/common/timing.h"

namespace {

const char *ROUTE_FILE = "/dev/shm/route_map.bin";
const char *MAP_IDX = "/data/media/0/minimap/minimap_kr.idx";
const char *MAP_BIN = "/data/media/0/minimap/minimap_kr.bin";
constexpr double TILE = 0.01;            // degrees, as in build_minimap_db.py
constexpr double M_PER_DEG = 111320.0;   // as selfdrive/route_map.py
constexpr int MAX_TILES = 2500;          // a longer route draws without the map
constexpr int PAD_L = 26, PAD_R = 26, PAD_T = 24, PAD_B = 104;   // the bottom strip holds the bar
// Bottom strip: km and percent at the size of the 조향 신호 tile's number (49 px,
// what drawTileText fits), the bar scaled with them (10 px had gone with 24).
constexpr int STRIP_H = 94;
constexpr int STRIP_FONT = 49, BAR_H = 20, BAR_BOTTOM = 12, BAR_TEXT_GAP = 14;
constexpr float RETINT_PX = 3.f;         // re-tint the driven part after this much growth
constexpr int RADIUS = 18;

const QColor BG(18, 22, 28);
const QColor BLD(60, 66, 76, 120);
const QColor ROUTE_AHEAD(40, 170, 255);
const QColor ROUTE_DONE(60, 220, 120);
// OSM class (0 motorway .. 6 service) -> colour and width at this overview scale.
const QColor ROAD_COL[7] = {QColor(200, 160, 90), QColor(175, 160, 120), QColor(150, 150, 150),
                            QColor(120, 124, 132), QColor(95, 100, 110), QColor(70, 76, 86),
                            QColor(58, 63, 72)};
constexpr float ROAD_W[7] = {3.f, 3.f, 2.f, 2.f, 1.f, 1.f, 1.f};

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
  QPointF m2px(const QPointF &m) const { return QPointF(px + (m.x() - cx) * scale, py - (m.y() - cy) * scale); }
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
  std::atomic<bool> busy{false};
  // GUI-only.
  uint32_t wanted_version = 0;
  QSize wanted_size;
  double attempt_ms = -1e12;
  std::vector<QPointF> route_xy;   // copies of route.xy / cum for the paint
  std::vector<float> route_cum;
  QImage composite;          // layer + the driven part re-tinted
  float composite_s = -1e9f;
  QString composite_km;
  QImage mask;               // the rounded box, alpha only
  uint32_t composite_version = 0;
};

namespace {

void render_background(QPainter &p, const RouteData &r, const View &v, const QSize &size) {
  // The box's extent in degrees, then the tiles under it.
  const double half_w = size.width() / 2.0 / v.scale, half_h = size.height() / 2.0 / v.scale;
  const double lon_a = r.lon0 + (v.cx - half_w) / r.kx, lon_b = r.lon0 + (v.cx + half_w) / r.kx;
  const double lat_a = r.lat0 + (v.cy - half_h) / M_PER_DEG, lat_b = r.lat0 + (v.cy + half_h) / M_PER_DEG;
  const int tx0 = (int)std::floor(lon_a / TILE), tx1 = (int)std::floor(lon_b / TILE);
  const int ty0 = (int)std::floor(lat_a / TILE), ty1 = (int)std::floor(lat_b / TILE);
  if ((tx1 - tx0 + 1) * (ty1 - ty0 + 1) > MAX_TILES) return;

  QFile idx_file(MAP_IDX);
  if (!idx_file.open(QIODevice::ReadOnly)) return;
  const QByteArray idx = idx_file.readAll();
  std::unordered_map<int64_t, std::array<uint32_t, 3>> index;
  for (int i = 0; i + 16 <= idx.size(); i += 16) {
    int16_t tx, ty;
    uint32_t off, rl, bl;
    memcpy(&tx, idx.constData() + i, 2);
    memcpy(&ty, idx.constData() + i + 2, 2);
    memcpy(&off, idx.constData() + i + 4, 4);
    memcpy(&rl, idx.constData() + i + 8, 4);
    memcpy(&bl, idx.constData() + i + 12, 4);
    const int x = tx + 12000, y = ty + 3000;
    if (x >= tx0 && x <= tx1 && y >= ty0 && y <= ty1) index[(int64_t)x * 100000 + y] = {off, rl, bl};
  }
  FILE *bin = fopen(MAP_BIN, "rb");
  if (!bin) return;

  // Detail by scale: at a few metres per pixel everything, zoomed far out only
  // the bigger roads (buildings are under a pixel there and are not even inflated).
  const double m_per_px = 1.0 / v.scale;
  const int max_cls = m_per_px < 5 ? 6 : m_per_px < 15 ? 5 : m_per_px < 40 ? 4 : m_per_px < 100 ? 3 : 2;
  const bool buildings = m_per_px < 30;

  auto to_px = [&](const QPointF &ll) {
    return v.m2px(QPointF((ll.x() - r.lon0) * r.kx, (ll.y() - r.lat0) * M_PER_DEG));
  };
  std::vector<std::vector<QPolygonF>> roads(7);
  std::vector<uint8_t> raw, rb, bb;
  std::vector<QPointF> pts;
  p.setPen(Qt::NoPen);
  p.setBrush(BLD);
  for (const auto &kv : index) {
    const int tx = (int)(kv.first / 100000), ty = (int)(kv.first % 100000);
    const uint32_t off = kv.second[0], rl = kv.second[1], bl = kv.second[2];
    raw.resize(buildings ? rl + bl : rl);
    if (fseek(bin, off, SEEK_SET) != 0 || fread(raw.data(), 1, raw.size(), bin) != raw.size()) continue;
    if (inflate_blob(raw.data(), rl, rb) && rb.size() >= 8) {
      uint32_t nlen, nroads;
      memcpy(&nlen, &rb[0], 4);
      memcpy(&nroads, &rb[4], 4);
      size_t pos = 8 + (size_t)nlen;
      for (uint32_t i = 0; i < nroads && pos + 3 <= rb.size(); i++) {
        const int cls = std::min<int>(rb[pos], 6);
        pos += 3;
        if (!read_pts(rb, pos, tx, ty, pts)) break;
        if (cls > max_cls) continue;
        QPolygonF poly;
        poly.reserve((int)pts.size());
        for (const auto &ll : pts) poly << to_px(ll);
        roads[cls].push_back(std::move(poly));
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
    p.setPen(QPen(ROAD_COL[cls], ROAD_W[cls], Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    for (const auto &poly : roads[cls]) p.drawPolyline(poly);
  }
}

void build_layer(std::shared_ptr<RouteMapView::State> st, QSize size) {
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
    render_background(p, r, v, size);
    QPolygonF line;
    line.reserve((int)r.xy.size());
    for (const auto &q : r.xy) line << v.m2px(q);
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor(0, 0, 0, 170), 12, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPolyline(line);
    p.setPen(QPen(ROUTE_AHEAD, 8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPolyline(line);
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
  st->busy = false;
}

int index_at(const std::vector<float> &cum, float s) {
  const int n = (int)cum.size();
  const int k = (int)(std::upper_bound(cum.begin(), cum.end(), s) - cum.begin()) - 1;
  return std::clamp(k, 0, n - 2);
}

}  // namespace

RouteMapView::RouteMapView() : st_(std::make_shared<State>()) {}
RouteMapView::~RouteMapView() {}

void RouteMapView::draw(QPainter &p, const QRect &box, const cereal::RoadLimitSpeed::Reader &nda) {
  if (box.width() < 100 || box.height() < 100) return;
  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  const bool valid = nda.getMiniMapValid();
  if (!valid) {
    // Guidance running but no route from the phone: say so, so a missing
    // TmapNda setting shows on the screen instead of an empty corner.
    if (nda.getGoPosDist() > 0 && nda.getGoPosTime() > 0) {
      const QRect card(box.left(), box.bottom() - 90, box.width(), 90);
      p.setPen(Qt::NoPen);
      p.setBrush(QColor(0, 0, 0, 160));
      p.drawRoundedRect(card, RADIUS, RADIUS);
      QFont f("Open Sans");
      f.setPixelSize(26);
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
  // A new route or box size starts a layer build; a failed one (the file was
  // being replaced) is retried after a second.
  const double now_ms = millis_since_boot();
  const bool stale = version != st.wanted_version || box.size() != st.wanted_size;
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
    st.busy = true;
    std::thread(build_layer, st_, box.size()).detach();
  }

  QImage layer;
  View v;
  std::vector<QPointF> xy;
  std::vector<float> cum;
  uint32_t layer_version;
  {
    std::lock_guard<std::mutex> lk(st.m);
    layer_version = st.layer_version;
    if (!st.layer.isNull() && st.layer_size == box.size() && layer_version == version) {
      layer = st.layer;
      v = st.view;
      if (st.composite_version != layer_version || st.composite.isNull()) {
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

  const float s = nda.getRouteMapProgress();
  const float total = std::max(nda.getRouteMapLength(), 1.f);
  const float frac = std::clamp(s / total, 0.f, 1.f);
  const QString km = QString::asprintf("%.1f / %.1f km", s / 1000.f, total / 1000.f);
  const QString pct = QString::asprintf("%d%%", (int)std::lround(frac * 100.f));
  if (!xy.empty()) {
    st.composite_version = layer_version;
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
    if (st.route_xy.size() >= 2) {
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
      // Start dot, the destination's size, over the driven part that used to
      // cover it.
      cp.setPen(QPen(Qt::white, 3));
      cp.setBrush(QColor(0, 150, 70));
      cp.drawEllipse(v.m2px(st.route_xy.front()), 11, 11);
    }
    const int w = st.composite.width(), h = st.composite.height();
    cp.setPen(Qt::NoPen);
    cp.setBrush(QColor(10, 12, 16, 200));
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
    if (st.mask.size() != st.composite.size()) {
      st.mask = QImage(w, h, QImage::Format_ARGB32_Premultiplied);
      st.mask.fill(Qt::transparent);
      QPainter mp(&st.mask);
      mp.setRenderHint(QPainter::Antialiasing);
      mp.setPen(Qt::NoPen);
      mp.setBrush(Qt::black);
      mp.drawRoundedRect(QRectF(0, 0, w, h), RADIUS, RADIUS);
    }
    cp.setCompositionMode(QPainter::CompositionMode_DestinationIn);
    cp.drawImage(0, 0, st.mask);
    cp.setCompositionMode(QPainter::CompositionMode_SourceOver);
    cp.setPen(QPen(QColor(255, 255, 255, 80), 2));
    cp.setBrush(Qt::NoBrush);
    cp.drawRoundedRect(QRectF(1, 1, w - 2, h - 2), RADIUS, RADIUS);
  }
  p.drawImage(box.topLeft(), st.composite);

  // Car: an arrow along the route at the progress point.
  if (st.route_xy.size() >= 2) {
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
