#pragma once

// Whole-route overview map on top of the turn-info box
// (Community toggle ShowRouteMap, 2026-12-02).
//
// The route comes from selfdrive/route_map.py (the Kakao route TmapNda posts on
// HTTP 7713), written to ROUTE_FILE once per route; roadLimitSpeed carries its
// version and the car's progress along it. The whole route is fitted to the box
// north-up, so the view never moves: the OSM background (84 MB of 0.01 deg zlib
// tiles in /data/media/0/minimap) and the route line are rendered once per
// route on a worker thread. A paint then blits that image, re-tints the driven
// part only when it has grown by a few pixels, and draws the car arrow and the
// progress bar. Without the map files the route is drawn on a plain background.
// A route too long for the tiles (MAX_TILES) is drawn on overview_kr.bin
// instead: Korea's land, 시·도 borders and main roads (2026-12-03).
//
// Names (2026-12-02): start / destination tags, the route's roads and the places
// around it are part of the layer. Place names come from places_kr.bin beside
// the tiles (OSM; without it the tags fall back to a bare 출발 / 도착), the
// destination's name from TmapNda's tbtMainText once it sends one.

#include <QImage>
#include <QPainter>
#include <QRect>

#include <memory>

#include "cereal/gen/cpp/log.capnp.h"

class RouteMapView {
public:
  RouteMapView();
  ~RouteMapView();
  // Draws into box: the map when nda carries a placed route, a short "waiting
  // for the route" card while a guidance is running without one, else nothing.
  // While a navigation lane change is needed (route_zoom.h) the stretch ahead is
  // shown zoomed in instead; lp tells when the change is over.
  void draw(QPainter &p, const QRect &box, const cereal::RoadLimitSpeed::Reader &nda,
            const cereal::LateralPlan::Reader &lp);

  struct State;   // shared with the worker thread

private:
  std::shared_ptr<State> st_;
};
