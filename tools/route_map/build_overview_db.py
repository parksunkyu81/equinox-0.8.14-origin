#!/usr/bin/env python3
"""Build overview_kr.bin: a coarse map of all of Korea for the route map
(selfdrive/ui/qt/route_map.cc) when a route is too long for the ~1 km tiles.

A Seoul -> Busan route covers ~50,000 tiles; the UI reads at most MAX_TILES of
them, so a long route used to sit on a bare dark box (2026-12-03). This file is
drawn instead: the land (OSM coastlines), the 시·도 borders on it and the
motorways / trunk / primary roads, simplified for a few hundred metres a pixel.

Land: the coastline ways are merged into rings (land on their left). All but
the mainland close on their own; the mainland runs from the Han estuary round
the south to the east coast at the DMZ and is closed through the north
(NORTH_LAT), so North Korea reads as land, not sea. The 시·도 areas cannot
be the land: their borders run far out to sea.

  pip install osmium shapely
  python build_overview_db.py south-korea-latest.osm.pbf overview_kr.bin

Input: Geofabrik's south-korea-latest.osm.pbf. Copy the output beside the
tiles: /data/media/0/minimap/overview_kr.bin.

Format (little endian), all points f32 lon, f32 lat:
  b'OVW1', u32 section_count
  per section: u8 kind, u32 item_count,
    per item: u32 point_count, point_count x (lon, lat)
  kind 0: land rings (outer and inner alike, even-odd fill)
  kind 1: 시·도 borders (lines)
  kind 2..4: roads, OSM class 0 motorway, 1 trunk, 2 primary (lines)
"""
import struct
import sys
from collections import defaultdict

import osmium
from shapely.geometry import LineString, MultiPolygon, Polygon
from shapely.ops import linemerge, unary_union

LAND_SIMPLIFY_DEG = 0.0015     # ~150 m
BORDER_SIMPLIFY_DEG = 0.0015
ROAD_SIMPLIFY_DEG = {0: 0.0006, 1: 0.0008, 2: 0.0010}
MIN_ISLAND_DEG2 = 0.001 ** 2   # drop islands smaller than ~100 m across
NORTH_LAT = 39.0               # the mainland coastline is closed through here
# and west of the Han estuary along the North's south coast, so that coast is not a
# straight cut at the estuary's longitude
WEST_CLOSE = [(126.30, 37.93), (125.60, 38.05)]
ROAD_CLASS = {'motorway': 0, 'trunk': 1, 'primary': 2}


class Handler(osmium.SimpleHandler):
  def __init__(self):
    super().__init__()
    self.provinces = []
    self.roads = defaultdict(list)
    self.coast = []

  def way(self, w):
    if w.tags.get('natural') == 'coastline':
      try:
        self.coast.append([(n.location.lon, n.location.lat) for n in w.nodes])
      except osmium.InvalidLocationError:
        pass
      return
    cls = ROAD_CLASS.get(w.tags.get('highway'))
    if cls is None:
      return
    try:
      pts = [(n.location.lon, n.location.lat) for n in w.nodes]
    except osmium.InvalidLocationError:
      return
    if len(pts) >= 2:
      self.roads[cls].append(pts)

  def area(self, a):
    tags = a.tags
    if tags.get('boundary') != 'administrative' or tags.get('admin_level') != '4':
      return
    try:
      polys = []
      for outer in a.outer_rings():
        holes = [[(n.lon, n.lat) for n in inner] for inner in a.inner_rings(outer)]
        polys.append(Polygon([(n.lon, n.lat) for n in outer], holes))
    except osmium.InvalidLocationError:
      return
    geom = unary_union([p.buffer(0) for p in polys if len(p.exterior.coords) >= 4])
    if not geom.is_empty:
      self.provinces.append((tags.get('name:ko') or tags.get('name') or '', geom))


def rings_of(geom):
  polys = geom.geoms if isinstance(geom, MultiPolygon) else [geom]
  for p in polys:
    if p.area < MIN_ISLAND_DEG2:
      continue
    yield list(p.exterior.coords)
    for r in p.interiors:
      yield list(r.coords)


def lines_of(geom):
  if geom.is_empty:
    return []
  if isinstance(geom, LineString):
    return [list(geom.coords)]
  return [list(g.coords) for g in getattr(geom, 'geoms', []) if isinstance(g, LineString)]


def land_of(coast):
  merged = linemerge([LineString(p) for p in coast if len(p) >= 2])
  lines = list(merged.geoms) if hasattr(merged, 'geoms') else [merged]
  polys = [Polygon(l.coords) for l in lines if l.is_ring]
  mainland = max((l for l in lines if not l.is_ring), key=lambda l: l.length)
  a, b = mainland.coords[0], mainland.coords[-1]
  west = WEST_CLOSE[-1][0]
  ring = (list(mainland.coords) + [(b[0], NORTH_LAT), (west, NORTH_LAT)] +
          WEST_CLOSE[::-1] + [a])
  polys.append(Polygon(ring))
  print('coast lines', len(lines), 'rings', len(polys) - 1, 'mainland', a, b)
  return unary_union([p.buffer(0) for p in polys if p.area >= MIN_ISLAND_DEG2])


def main():
  pbf, out = sys.argv[1], sys.argv[2]
  h = Handler()
  h.apply_file(pbf, locations=True, idx='flex_mem')
  print('provinces', len(h.provinces), [n for n, _ in h.provinces])

  land_full = land_of(h.coast)
  land = land_full.simplify(LAND_SIMPLIFY_DEG, preserve_topology=True)
  land_rings = [r for r in rings_of(land) if len(r) >= 4]
  borders = unary_union([g.boundary for _, g in h.provinces])
  inner_borders = borders.difference(unary_union([g for _, g in h.provinces]).boundary.buffer(0.0005))
  inner_borders = inner_borders.intersection(land_full)
  border_lines = lines_of(linemerge(inner_borders) if not inner_borders.is_empty else inner_borders)
  border_lines = [list(LineString(b).simplify(BORDER_SIMPLIFY_DEG).coords) for b in border_lines if len(b) >= 2]

  sections = [(0, land_rings), (1, border_lines)]
  for cls in (0, 1, 2):
    merged = linemerge([LineString(p) for p in h.roads[cls]])
    lines = [list(LineString(l).simplify(ROAD_SIMPLIFY_DEG[cls]).coords) for l in lines_of(merged)]
    sections.append((2 + cls, [l for l in lines if len(l) >= 2]))

  blob = bytearray(b'OVW1' + struct.pack('<I', len(sections)))
  for kind, items in sections:
    blob += struct.pack('<BI', kind, len(items))
    for pts in items:
      blob += struct.pack('<I', len(pts))
      blob += b''.join(struct.pack('<ff', x, y) for x, y in pts)
    print('kind', kind, 'items', len(items), 'points', sum(len(p) for p in items))
  with open(out, 'wb') as f:
    f.write(blob)
  print('wrote', out, len(blob), 'bytes')


if __name__ == '__main__':
  main()
