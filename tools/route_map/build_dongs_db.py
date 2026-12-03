#!/usr/bin/env python3
"""Build dongs_kr.bin: the boundaries of Korea's 읍·면·동 for the route map's
start / destination tags (selfdrive/ui/qt/route_map.cc).

The map used to name a point by the nearest OSM place node, which near a
boundary is often the neighbouring 동 (2026-12-03: a start in 가정동 tagged
신현동, whose node was 187 m away against 가정동's 948 m). With this file the UI
takes the 동 whose boundary holds the point.

  pip install osmium shapely
  python build_dongs_db.py south-korea-latest.osm.pbf dongs_kr.bin

Input: Geofabrik's south-korea-latest.osm.pbf. Copy the output beside the
tiles: /data/media/0/minimap/dongs_kr.bin.

Format (little endian):
  b'DNG1', u32 count
  per area: u8 admin_level, u8 name_len, name (UTF-8),
            f32 min_lon, min_lat, max_lon, max_lat,
            u16 ring_count, per ring: u32 point_count, point_count x (f32 lon, f32 lat)
Outer and inner rings alike: a point is inside when it is inside an odd number
of the area's rings.
"""
import struct
import sys

import osmium
from shapely.geometry import Polygon

LEVELS = {'8'}             # 읍·면·동 in Korea's OSM tagging
SIMPLIFY_DEG = 0.00008     # ~8 m


class Handler(osmium.SimpleHandler):
  def __init__(self):
    super().__init__()
    self.areas = []

  def area(self, a):
    tags = a.tags
    if tags.get('boundary') != 'administrative' or tags.get('admin_level') not in LEVELS:
      return
    name = tags.get('name:ko') or tags.get('name')
    if not name:
      return
    rings = []
    try:
      for outer in a.outer_rings():
        rings.append([(n.lon, n.lat) for n in outer])
        for inner in a.inner_rings(outer):
          rings.append([(n.lon, n.lat) for n in inner])
    except osmium.InvalidLocationError:
      return
    out = []
    for ring in rings:
      if len(ring) < 4:
        continue
      simple = Polygon(ring).exterior.simplify(SIMPLIFY_DEG, preserve_topology=False)
      pts = list(simple.coords)
      if len(pts) >= 4:
        out.append(pts)
    if out:
      self.areas.append((int(tags.get('admin_level')), name, out))


def main(src, dst):
  h = Handler()
  h.apply_file(src, locations=True)
  blob = bytearray(b'DNG1' + struct.pack('<I', len(h.areas)))
  n_pts = 0
  for level, name, rings in h.areas:
    nb = name.encode('utf-8')[:255]
    xs = [p[0] for r in rings for p in r]
    ys = [p[1] for r in rings for p in r]
    blob += struct.pack('<BB', level, len(nb)) + nb
    blob += struct.pack('<ffffH', min(xs), min(ys), max(xs), max(ys), len(rings))
    for r in rings:
      blob += struct.pack('<I', len(r))
      blob += struct.pack('<%df' % (2 * len(r)), *[c for p in r for c in p])
      n_pts += len(r)
  with open(dst, 'wb') as f:
    f.write(blob)
  print('%d areas, %d points, %.1f MB -> %s' % (len(h.areas), n_pts, len(blob) / 1e6, dst))


if __name__ == '__main__':
  if len(sys.argv) != 3:
    sys.exit(__doc__)
  main(sys.argv[1], sys.argv[2])
