"""Whole-route overview map (Community toggle "ShowRouteMap", 2026-12-02).

Route: TmapNda's "경로선 콤마 표시" POSTs {"rgdata": ..., "vrtx": [{"x": lon,
"y": lat}, ...]} to HTTP 7713 once a second, the whole Kakao route every time.
Only the route part's CRC is taken per POST; the JSON is parsed when it
changes (a new route or a re-route). The route is then put in a local metre
frame, thinned (Douglas-Peucker, ROUTE_SIMPLIFY_M) and written once to
ROUTE_FILE for the UI, which renders its map layer from it once per route.

Progress (metres along the route, published in roadLimitSpeed at 20 Hz):
  * the phone's fix (apilot latitude / longitude) matched to the route, when
    it lies within FIX_OFF_ROUTE_M of it and agrees with
  * Kakao's own distance left (apilot nGoPosDist): length - distance left.
    That is the fallback whenever the fix is missing, off the route or stale
    (getLastKnownLocation has no timestamp), so the map does not depend on
    the phone sending a fix. The 11-25 mini-map did, and never showed.
  * between packets the car is advanced by vEgo.

Cost (EON): the CRC of a 200 KB POST ~1 ms/s; the parse only per route; the
match looks at the segments within FIX_WINDOW_M of the last position.
"""
import json
import math
import os
import struct
import threading
import time
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

from common.params import Params
from common.realtime import sec_since_boot

HTTP_PORT = 7713
ROUTE_FILE = os.getenv("ROUTE_MAP_FILE", "/dev/shm/route_map.bin")
LOG_PATH = os.getenv("ROUTE_MAP_LOG_PATH", "/data/log/route_map.jsonl")
LOG_MAX_BYTES = 1024 * 1024
LOG_INTERVAL_S = 30.
PARAM_INTERVAL_S = 1.
ROUTE_STALE_S = 10.       # no POST with a route for this long: hide the map
ROUTE_SIMPLIFY_M = 2.0
FIX_OFF_ROUTE_M = 40.     # a fix farther than this from the route is not used
FIX_AGREE_M = 200.        # nor one this far from Kakao's distance left
FIX_WINDOW_M = 400.       # match only segments this far either side of the car
SNAP_M = 60.              # a bigger correction jumps instead of blending
BLEND = 0.5
M_PER_DEG = 111320.
MAGIC = b'RMAP'


def route_from_body(body):
  """[(lon, lat)] from a POST body, or None when it carries no usable route."""
  obj = json.loads(body.decode('utf-8'))
  v = obj.get('vrtx') if isinstance(obj, dict) else None
  if not isinstance(v, list):
    return None
  pts = []
  for p in v:
    try:
      x, y = float(p['x']), float(p['y'])
    except (KeyError, TypeError, ValueError):
      continue
    if 120. < x < 135. and 30. < y < 45. and (not pts or (x, y) != pts[-1]):
      pts.append((x, y))
  return pts if len(pts) >= 2 else None


def simplify(xy, tol):
  """Douglas-Peucker on an (N, 2) array; returns the kept indices (sorted)."""
  n = len(xy)
  if n <= 2:
    return np.arange(n)
  keep = np.zeros(n, dtype=bool)
  keep[0] = keep[-1] = True
  stack = [(0, n - 1)]
  while stack:
    a, b = stack.pop()
    if b - a < 2:
      continue
    p, q = xy[a], xy[b]
    seg = xy[a + 1:b]
    d = q - p
    L = math.hypot(d[0], d[1])
    if L < 1e-6:
      dist = np.hypot(seg[:, 0] - p[0], seg[:, 1] - p[1])
    else:
      dist = np.abs(d[0] * (seg[:, 1] - p[1]) - d[1] * (seg[:, 0] - p[0])) / L
    k = int(np.argmax(dist))
    if dist[k] > tol:
      m = a + 1 + k
      keep[m] = True
      stack.append((a, m))
      stack.append((m, b))
  return np.nonzero(keep)[0]


class Route:
  def __init__(self, ll):
    ll = np.asarray(ll, dtype=np.float64)
    self.lat0 = float(ll[:, 1].mean())
    self.lon0 = float(ll[:, 0].mean())
    self.kx = M_PER_DEG * math.cos(math.radians(self.lat0))
    xy = np.stack([(ll[:, 0] - self.lon0) * self.kx, (ll[:, 1] - self.lat0) * M_PER_DEG], axis=1)
    self.raw_n = len(xy)
    self.xy = xy[simplify(xy, ROUTE_SIMPLIFY_M)]
    self.cum = np.concatenate([[0.], np.cumsum(np.hypot(*np.diff(self.xy, axis=0).T))])
    self.length = float(self.cum[-1])

  def to_xy(self, lat, lon):
    return (lon - self.lon0) * self.kx, (lat - self.lat0) * M_PER_DEG

  def match(self, x, y, s_near=None):
    """(s along the route, distance off it) of a point, near s_near when given."""
    a, b = self.xy[:-1], self.xy[1:]
    c0 = self.cum[:-1]
    if s_near is not None:
      sel = np.nonzero((self.cum[1:] >= s_near - FIX_WINDOW_M) & (c0 <= s_near + FIX_WINDOW_M))[0]
      if len(sel):
        a, b, c0 = a[sel], b[sel], c0[sel]
    ab = b - a
    ll = np.maximum((ab * ab).sum(1), 1e-9)
    t = np.clip(((x - a[:, 0]) * ab[:, 0] + (y - a[:, 1]) * ab[:, 1]) / ll, 0., 1.)
    d = np.hypot(a[:, 0] + t * ab[:, 0] - x, a[:, 1] + t * ab[:, 1] - y)
    k = int(np.argmin(d))
    return float(c0[k] + t[k] * math.sqrt(ll[k])), float(d[k])

  def heading_at(self, s):
    k = int(np.clip(np.searchsorted(self.cum, s, side='right') - 1, 0, len(self.cum) - 2))
    dx, dy = self.xy[k + 1] - self.xy[k]
    return math.degrees(math.atan2(dx, dy)) % 360.

  def point_at(self, s):
    k = int(np.clip(np.searchsorted(self.cum, s, side='right') - 1, 0, len(self.cum) - 2))
    seg = self.cum[k + 1] - self.cum[k]
    t = 0. if seg <= 0 else (s - self.cum[k]) / seg
    p = self.xy[k] + t * (self.xy[k + 1] - self.xy[k])
    return float(p[1] / M_PER_DEG + self.lat0), float(p[0] / self.kx + self.lon0)

  def write(self, path, version):
    n = len(self.xy)
    head = MAGIC + struct.pack('<IIddff', version, n, self.lat0, self.lon0, self.kx, self.length)
    body = self.xy.astype('<f4').tobytes() + self.cum.astype('<f4').tobytes()
    tmp = path + '.tmp'
    with open(tmp, 'wb') as f:
      f.write(head + body)
    os.replace(tmp, path)


class _Handler(BaseHTTPRequestHandler):
  owner = None

  def do_POST(self):  # noqa: N802 (http.server API)
    try:
      n = int(self.headers.get('Content-Length', 0))
      body = self.rfile.read(n) if 0 < n < 8 * 1024 * 1024 else b''
      self.send_response(200)
      self.send_header('Content-Type', 'application/json')
      self.end_headers()
      self.wfile.write(b'{"ok":true}')
      if body:
        self.owner.on_post(body)
    except Exception:
      pass

  def log_message(self, *args):
    pass


class RouteMap:
  def __init__(self, port=HTTP_PORT, start_server=True, route_file=ROUTE_FILE, log_path=LOG_PATH):
    self.lock = threading.Lock()
    self.route_file = route_file
    self.log_path = log_path
    self.params = Params()
    self.enabled = self.params.get_bool("ShowRouteMap")
    self.param_t = -1e9
    self.crc = None
    self.route = None          # Route, swapped in by the HTTP thread
    self.version = 0
    self.route_t = -1e9        # last POST that carried a route
    self.stats = {'posts': 0, 'posts_route': 0, 'routes': 0, 'parse_ms': 0., 'raw_pts': 0, 'pts': 0,
                  'src_fix': 0, 'src_left': 0, 'src_none': 0, 'err': ''}
    self.log_t = -1e9
    self.s = None
    self.last_fix = None
    self.last_left = None
    self.last_t = None
    self.cur = None            # the Route the progress belongs to
    self.server = None
    try:
      os.remove(self.route_file)
    except OSError:
      pass
    if start_server:
      try:
        _Handler.owner = self
        self.server = ThreadingHTTPServer(('0.0.0.0', port), _Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
      except OSError as e:
        self.stats['err'] = 'http %d: %s' % (port, str(e)[:60])
        print('route_map: HTTP %d unavailable: %s' % (port, e))

  # --- HTTP thread ---
  def on_post(self, body, now=None):
    now = sec_since_boot() if now is None else now
    with self.lock:
      self.stats['posts'] += 1
      if not self.enabled:
        return
    i = body.find(b'"vrtx"')
    if i < 0:
      return
    crc = zlib.crc32(memoryview(body)[i:])
    with self.lock:
      self.stats['posts_route'] += 1
      self.route_t = now
      if crc == self.crc:
        return
    t0 = time.perf_counter()
    try:
      pts = route_from_body(body)
      if pts is None:
        return
      route = Route(pts)
      with self.lock:
        self.version += 1
        version = self.version
      route.write(self.route_file, version)
    except Exception as e:
      with self.lock:
        self.stats['err'] = 'parse: %s' % str(e)[:80]
      return
    with self.lock:
      self.crc = crc
      self.route = route
      self.stats['routes'] += 1
      self.stats['parse_ms'] = round((time.perf_counter() - t0) * 1000., 1)
      self.stats['raw_pts'] = route.raw_n
      self.stats['pts'] = len(route.xy)
    self._log(now, 'route', length_m=round(route.length))

  # --- main loop (20 Hz) ---
  def update(self, now, apilot, v_ego):
    if now - self.param_t >= PARAM_INTERVAL_S:
      self.param_t = now
      try:
        self.enabled = self.params.get_bool("ShowRouteMap")
      except Exception:
        pass
    with self.lock:
      route = self.route
    dt = 0. if self.last_t is None else min(max(now - self.last_t, 0.), 0.5)
    self.last_t = now
    if route is not self.cur:
      self.cur, self.s, self.last_fix, self.last_left = route, None, None, None
    if route is None or not self.enabled:
      return
    if self.s is not None:
      self.s += max(v_ego, 0.) * dt

    s_left = None
    fix = None
    if isinstance(apilot, dict):
      try:
        left = int(apilot.get('nGoPosDist', 0) or 0)
      except (TypeError, ValueError):
        left = 0
      if left > 0 and left != self.last_left:
        self.last_left = left
        s_left = route.length - left
      try:
        lat, lon = float(apilot['latitude']), float(apilot['longitude'])
        if (lat, lon) != self.last_fix and 30. < lat < 45. and 120. < lon < 135.:
          self.last_fix = (lat, lon)
          fix = (lat, lon)
      except (KeyError, TypeError, ValueError):
        pass

    target = None
    if fix is not None:
      ref = s_left if s_left is not None else self.s
      s_fix, off = route.match(*route.to_xy(*fix), s_near=ref)
      if off <= FIX_OFF_ROUTE_M and (ref is None or abs(s_fix - ref) <= FIX_AGREE_M):
        target = s_fix
        self.stats['src_fix'] += 1
    if target is None and s_left is not None:
      target = s_left
      self.stats['src_left'] += 1
    if target is not None:
      if self.s is None or abs(target - self.s) > SNAP_M:
        self.s = target
      else:
        self.s += (target - self.s) * BLEND
    elif self.s is None and (fix is not None or s_left is not None):
      self.stats['src_none'] += 1
    if self.s is not None:
      self.s = min(max(self.s, 0.), route.length)
    if now - self.log_t >= LOG_INTERVAL_S:
      self._log(now, 'tick', valid=self.valid(now), held=self.held(now), s=None if self.s is None else round(self.s),
                length_m=round(route.length))

  def held(self, now):
    with self.lock:
      fresh = now - self.route_t < ROUTE_STALE_S
    return self.enabled and fresh and self.cur is not None

  def valid(self, now):
    return self.held(now) and self.s is not None

  # The route is shown as soon as it is held, before the car is placed on it:
  # the phone can post the route minutes before it sends a distance left or a
  # moving fix (12-03: 3.4 min after the destination was set). Until then
  # routeMapProgress is -1 and the UI draws the route without the car.
  def fill(self, msg, now):
    ok = self.held(now)
    msg.miniMapValid = bool(ok)
    if not ok:
      return
    route = self.cur
    msg.routeMapVersion = int(self.version)
    msg.routeMapLength = float(route.length)
    if self.s is None:
      msg.routeMapProgress = -1.
      return
    msg.routeMapProgress = float(self.s)
    lat, lon = route.point_at(self.s)
    msg.carLat, msg.carLon = lat, lon
    msg.carHeading = float(route.heading_at(self.s))

  def _log(self, now, event, **kw):
    self.log_t = now
    with self.lock:
      rec = dict(self.stats, t=round(now, 1), wall=time.strftime('%Y-%m-%dT%H:%M:%S'), event=event,
                 enabled=self.enabled)
      rec.update(kw)
      self.stats['posts'] = self.stats['posts_route'] = 0
      self.stats['src_fix'] = self.stats['src_left'] = self.stats['src_none'] = 0
    line = json.dumps(rec, ensure_ascii=False) + '\n'

    def write():
      try:
        if os.path.exists(self.log_path) and os.path.getsize(self.log_path) > LOG_MAX_BYTES:
          os.replace(self.log_path, self.log_path + '.1')
        with open(self.log_path, 'a') as f:
          f.write(line)
      except Exception:
        pass
    threading.Thread(target=write, daemon=True).start()
