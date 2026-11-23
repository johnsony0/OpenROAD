// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2019-2025, The OpenROAD Authors

#include "dr/FlexGridGraph.h"

#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <string>
#include <vector>

#include "db/infra/frPoint.h"
#include "db/obj/frTrackPattern.h"
#include "db/tech/frViaDef.h"
#include "dr/AstarHwTrial.h"
#include "dr/FlexDR.h"
#include "frBaseTypes.h"
#include "frDesign.h"
#include "odb/dbTypes.h"
#include "odb/geom.h"

using odb::dbTechLayerDir;
using odb::dbTechLayerType;

namespace drt {
void FlexGridGraph::addAccessPointLocation(frLayerNum layer_num,
                                           frCoord x_coord,
                                           frCoord y_coord)
{
  ap_locs_[layer_num].insert(odb::Point(x_coord, y_coord));
}

void initCoords(const frLayerCoordTrackPatternMap& map,
                std::vector<frCoord>& coords)
{
  coords.clear();
  for (auto& [l, m] : map) {
    coords.reserve(m.size());
    if (coords.empty()) {
      std::ranges::transform(m, std::back_inserter(coords), [](const auto& kv) {
        return kv.first;
      });
    } else {
      auto it = coords.begin();
      for (auto& [k, _] : m) {
        it = std::lower_bound(it, coords.end(), k);
        if (it == coords.end() || *it != k) {
          it = coords.insert(it, k);
        }
      }
    }
  }
}

bool FlexGridGraph::isAccessPointLocation(frLayerNum layer_num,
                                          frCoord x_coord,
                                          frCoord y_coord) const
{
  if (ap_locs_.size() <= layer_num) {
    return false;
  }
  const auto& layer_maze_locs = ap_locs_[layer_num];
  return layer_maze_locs.find(odb::Point(x_coord, y_coord))
         != layer_maze_locs.end();
}
void FlexGridGraph::initGrids(const frLayerCoordTrackPatternMap& xMap,
                              const frLayerCoordTrackPatternMap& yMap,
                              const frLayerDirMap& zMap,
                              bool followGuide)
{
  // initialize coord vectors
  initCoords(xMap, xCoords_);
  initCoords(yMap, yCoords_);
  zCoords_.clear();
  zHeights_.clear();
  layerRouteDirections_.clear();

  frCoord zHeight = 0;
  // std::vector<frCoord> via2viaMinLenTmp(4, 0);
  zCoords_.reserve(zMap.size());
  for (auto& [k, v] : zMap) {
    zCoords_.push_back(k);
    zHeight += getTech()->getLayer(k)->getPitch() * router_cfg_->VIACOST;
    zHeights_.push_back(zHeight);
    layerRouteDirections_.push_back(v);
  }
  // initialize all grids
  frMIdx xDim, yDim, zDim;
  getDim(xDim, yDim, zDim);
  const int capacity = xDim * yDim * zDim;

  nodes_.clear();
  nodes_.resize(capacity, Node());
  // new
  prevDirs_.clear();
  srcs_.clear();
  dsts_.clear();

  prevDirs_.resize(static_cast<std::size_t>(capacity) * 3, false);
  srcs_.resize(capacity, false);
  dsts_.resize(capacity, false);
  guides_.clear();
  if (followGuide) {
    guides_.resize(capacity, false);
  } else {
    guides_.resize(capacity, true);
  }
}

bool FlexGridGraph::outOfDieVia(frMIdx x,
                                frMIdx y,
                                frMIdx z,
                                const odb::Rect& dieBox)
{
  frLayerNum lNum = getLayerNum(z) + 1;
  if (lNum > getTech()->getTopLayerNum()) {
    return false;
  }
  const frViaDef* via = getTech()->getLayer(lNum)->getDefaultViaDef();
  if (!via) {
    return true;
  }
  odb::Rect viaBox(via->getLayer1ShapeBox());
  viaBox.merge(via->getLayer2ShapeBox());
  viaBox.moveDelta(xCoords_[x], yCoords_[y]);
  return !dieBox.contains(viaBox);
}
bool FlexGridGraph::hasOutOfDieViol(frMIdx x, frMIdx y, frMIdx z)
{
  const frLayerNum lNum = getLayerNum(z);
  if (!getTech()->getLayer(lNum)->isUnidirectional()) {
    return false;
  }
  odb::Rect testBoxUp;
  if (lNum + 1 <= getTech()->getTopLayerNum()) {
    const frViaDef* via = getTech()->getLayer(lNum + 1)->getDefaultViaDef();
    if (via) {
      testBoxUp = via->getLayer1ShapeBox();
      testBoxUp.merge(via->getLayer2ShapeBox());
      testBoxUp.moveDelta(xCoords_[x], yCoords_[y]);
    } else {
      // artificial value to indicate no via in test below
      dieBox_.bloat(1, testBoxUp);
    }
  }
  odb::Rect testBoxDown;
  if (lNum - 1 >= getTech()->getBottomLayerNum()) {
    const frViaDef* via = getTech()->getLayer(lNum - 1)->getDefaultViaDef();
    if (via) {
      testBoxDown = via->getLayer1ShapeBox();
      testBoxDown.merge(via->getLayer2ShapeBox());
      testBoxDown.moveDelta(xCoords_[x], yCoords_[y]);
    } else {
      // artificial value to indicate no via in test below
      dieBox_.bloat(1, testBoxDown);
    }
  }
  if (getTech()->getLayer(lNum)->isVertical()) {
    return (testBoxUp.xMax() > dieBox_.xMax()
            || testBoxUp.xMin() < dieBox_.xMin())
           && (testBoxDown.xMax() > dieBox_.xMax()
               || testBoxDown.xMin() < dieBox_.xMin());
  }
  // layer is horizontal
  return (testBoxUp.yMax() > dieBox_.yMax()
          || testBoxUp.yMin() < dieBox_.yMin())
         && (testBoxDown.yMax() > dieBox_.yMax()
             || testBoxDown.yMin() < dieBox_.yMin());
}

bool FlexGridGraph::isWorkerBorder(frMIdx v, bool isVert)
{
  if (isVert) {
    return xCoords_[v] == drWorker_->getRouteBox().xMin()
           || xCoords_[v] == drWorker_->getRouteBox().xMax();
  }
  return yCoords_[v] == drWorker_->getRouteBox().yMin()
         || yCoords_[v] == drWorker_->getRouteBox().yMax();
}
bool FlexGridGraph::hasAlignedUpDefTrack(
    frLayerNum layerNum,
    const std::map<frLayerNum, frTrackPattern*>& xSubMap,
    const std::map<frLayerNum, frTrackPattern*>& ySubMap) const
{
  for (frLayerNum lNum = layerNum + 2;
       lNum < (int) getTech()->getLayers().size();
       lNum += 2) {
    auto it = xSubMap.find(lNum);
    if (it != xSubMap.end()) {  // has x track in lNum
      if (it->second) {         // has track pattern, i.e., the track is default
        return true;
      }
    }
    it = ySubMap.find(lNum);
    if (it != ySubMap.end()) {  // has y track in lNum
      if (it->second) {         // has track pattern, i.e., the track is default
        return true;
      }
    }
  }
  return false;
}

void FlexGridGraph::initEdges(const frDesign* design,
                              frLayerCoordTrackPatternMap& xMap,
                              frLayerCoordTrackPatternMap& yMap,
                              const frLayerDirMap& zMap,
                              const odb::Rect& bbox,
                              bool initDR)
{
  frMIdx xDim, yDim, zDim;
  getDim(xDim, yDim, zDim);
  // initialize grid graph
  frMIdx zIdx = 0;
  dieBox_ = design->getTopBlock()->getDieBox();
  for (const auto& [layerNum, dir] : zMap) {
    frLayerNum nonPrefLayerNum;
    const auto layer = getTech()->getLayer(layerNum);
    if (layerNum + 2 <= getTech()->getTopLayerNum()) {
      nonPrefLayerNum = layerNum + 2;
    } else if (layerNum - 2 >= getTech()->getBottomLayerNum()) {
      nonPrefLayerNum = layerNum - 2;
    } else {
      nonPrefLayerNum = layerNum;
    }
    auto& yLayerMap = yMap[layerNum];
    auto& yLayer2Map = yMap[layerNum + 2];
    auto& yNonPrefLayerMap = yMap[nonPrefLayerNum];
    auto& xLayerMap = xMap[layerNum];
    auto& xLayer2Map = xMap[layerNum + 2];
    auto& xNonPrefLayerMap = xMap[nonPrefLayerNum];
    if (dir == dbTechLayerDir::HORIZONTAL) {
      for (frMIdx yIdx = 0; yIdx < yCoords_.size(); yIdx++) {
        auto yCoord = yCoords_[yIdx];
        auto yIt = yLayerMap.find(yCoord);
        if (yIt == yLayerMap.end()) {
          continue;
        }
        for (frMIdx xIdx = 0; xIdx < xCoords_.size(); xIdx++) {
          // add cost to out-of-die edge
          bool isOutOfDieVia = outOfDieVia(xIdx, yIdx, zIdx, dieBox_);
          // add edge for preferred direction
          if (layerNum >= router_cfg_->BOTTOM_ROUTING_LAYER
              && layerNum <= router_cfg_->TOP_ROUTING_LAYER) {
            if ((!isOutOfDieVia || !hasOutOfDieViol(xIdx, yIdx, zIdx))
                && (layer->getLef58RightWayOnGridOnlyConstraint() == nullptr
                    || yIt->second != nullptr)) {
              addEdge(xIdx, yIdx, zIdx, frDirEnum::E, bbox, initDR);
              if (yIt->second == nullptr || isWorkerBorder(yIdx, false)) {
                setGridCostE(xIdx, yIdx, zIdx);
              }
            }
          }
          if (isOutOfDieVia) {
            continue;
          }
          auto xCoord = xCoords_[xIdx];
          auto xIt2 = xLayer2Map.find(xCoord);
          if (xIt2 == xLayer2Map.end()) {
            continue;
          }
          // via to upper layer
          const bool is_on_grid
              = yIt->second != nullptr && xIt2->second != nullptr;
          const bool allow_off_grid
              = layer->getLef58RightWayOnGridOnlyConstraint() == nullptr
                || isAccessPointLocation(layerNum, xCoord, yCoord);
          if (is_on_grid || allow_off_grid) {
            addEdge(xIdx, yIdx, zIdx, frDirEnum::U, bbox, initDR);
            if (!is_on_grid) {
              setGridCostU(xIdx, yIdx, zIdx);
            }
          }
        }
      }
      // get non pref track layer --> use upper layer pref dir track if
      // possible
      if (router_cfg_->USENONPREFTRACKS && !layer->isUnidirectional()) {
        for (frMIdx xIdx = 0; xIdx < xCoords_.size(); xIdx++) {
          auto xCoord = xCoords_[xIdx];
          auto xIt3 = xNonPrefLayerMap.find(xCoord);
          if (xIt3 == xNonPrefLayerMap.end()) {
            continue;
          }
          for (frMIdx yIdx = 0; yIdx < yCoords_.size(); yIdx++) {
            // add edge for non-preferred direction
            // vertical non-pref track
            if (layerNum >= router_cfg_->BOTTOM_ROUTING_LAYER
                && layerNum <= router_cfg_->TOP_ROUTING_LAYER) {
              addEdge(xIdx, yIdx, zIdx, frDirEnum::N, bbox, initDR);
              setGridCostN(xIdx, yIdx, zIdx);
            }
            // horizontal non-pref track
          }
        }
      }
    } else if (dir == dbTechLayerDir::VERTICAL) {
      for (frMIdx xIdx = 0; xIdx < xCoords_.size(); xIdx++) {
        auto xCoord = xCoords_[xIdx];
        auto xIt = xLayerMap.find(xCoord);
        if (xIt == xLayerMap.end()) {
          continue;
        }
        for (frMIdx yIdx = 0; yIdx < yCoords_.size(); yIdx++) {
          // add cost to out-of-die edge
          bool isOutOfDieVia = outOfDieVia(xIdx, yIdx, zIdx, dieBox_);
          // add edge for preferred direction
          if (layerNum >= router_cfg_->BOTTOM_ROUTING_LAYER
              && layerNum <= router_cfg_->TOP_ROUTING_LAYER) {
            if ((!isOutOfDieVia || !hasOutOfDieViol(xIdx, yIdx, zIdx))
                && (layer->getLef58RightWayOnGridOnlyConstraint() == nullptr
                    || xIt->second != nullptr)) {
              addEdge(xIdx, yIdx, zIdx, frDirEnum::N, bbox, initDR);
              if (xIt->second == nullptr || isWorkerBorder(xIdx, true)) {
                setGridCostN(xIdx, yIdx, zIdx);
              }
            }
          }
          if (isOutOfDieVia) {
            continue;
          }
          auto yCoord = yCoords_[yIdx];
          auto yIt2 = yLayer2Map.find(yCoord);
          if (yIt2 == yLayer2Map.end()) {
            continue;
          }
          // via to upper layer
          const bool is_on_grid
              = xIt->second != nullptr && yIt2->second != nullptr;
          const bool allow_off_grid
              = layer->getLef58RightWayOnGridOnlyConstraint() == nullptr
                || isAccessPointLocation(layerNum, xCoord, yCoord);

          if (is_on_grid || allow_off_grid) {
            addEdge(xIdx, yIdx, zIdx, frDirEnum::U, bbox, initDR);
            if (!is_on_grid) {
              setGridCostU(xIdx, yIdx, zIdx);
            }
          }
        }
      }
      // get non pref track layer --> use upper layer pref dir track if
      // possible
      if (router_cfg_->USENONPREFTRACKS && !layer->isUnidirectional()) {
        for (frMIdx yIdx = 0; yIdx < yCoords_.size(); yIdx++) {
          auto yCoord = yCoords_[yIdx];
          auto yIt3 = yNonPrefLayerMap.find(yCoord);
          if (yIt3 == yNonPrefLayerMap.end()) {
            continue;
          }
          for (frMIdx xIdx = 0; xIdx < xCoords_.size(); xIdx++) {
            // add edge for non-preferred direction
            // vertical non-pref track
            if (layerNum >= router_cfg_->BOTTOM_ROUTING_LAYER
                && layerNum <= router_cfg_->TOP_ROUTING_LAYER) {
              addEdge(xIdx, yIdx, zIdx, frDirEnum::E, bbox, initDR);
              setGridCostE(xIdx, yIdx, zIdx);
            }
          }
        }
      }
    }
    ++zIdx;
  }
  // this creates via edges over each ap until reaching a default track or a
  // layer with normal routing; in this case it creates jogs connections to the
  // neighboring tracks
  for (const Point3D& apPt : drWorker_->getSpecialAccessAPs()) {
    for (int i = 0; i < 2; i++) {  // down and up
      bool up = (bool) i;
      int inc = up ? 1 : -1;
      frMIdx startZ = getMazeZIdx(apPt.z());
      frLayerNum nextLNum = getLayerNum(startZ) + 2 * inc;
      if (!up) {
        startZ--;
      }
      frMIdx xIdx = getMazeXIdx(apPt.x());
      frMIdx yIdx = getMazeYIdx(apPt.y());
      // create the edges
      for (int zIdx = startZ; zIdx >= 0 && zIdx < (int) zCoords_.size() - 1;
           zIdx += inc, nextLNum += inc * 2) {
        addEdge(xIdx, yIdx, zIdx, frDirEnum::U, bbox, initDR);
        frLayer* nextLayer = getTech()->getLayer(nextLNum);
        const bool restrictedRouting
            = nextLayer->isUnidirectional()
              || nextLNum < router_cfg_->BOTTOM_ROUTING_LAYER
              || nextLNum > router_cfg_->TOP_ROUTING_LAYER;
        if (!restrictedRouting || nextLayer->isVertical()) {
          auto& xSubMap = xMap[nextLNum];
          auto xTrack = xSubMap.find(apPt.x());
          if (xTrack != xSubMap.end() && xTrack->second != nullptr) {
            break;
          }
        }
        if (!restrictedRouting || nextLayer->isHorizontal()) {
          auto& ySubMap = yMap[nextLNum];
          auto yTrack = ySubMap.find(apPt.y());
          if (yTrack != ySubMap.end() && yTrack->second != nullptr) {
            break;
          }
        }
        // didn't find default track, then create tracks if possible
        if (!restrictedRouting
            && nextLNum >= router_cfg_->VIA_ACCESS_LAYERNUM) {
          dbTechLayerDir prefDir
              = design->getTech()->getLayer(nextLNum)->getDir();
          xMap[nextLNum][apPt.x()] = nullptr;  // to keep coherence
          yMap[nextLNum][apPt.y()] = nullptr;
          frMIdx nextZ = up ? zIdx + 1 : zIdx;
          // This is a value to make sure the edges we are adding will
          // reach a track on the layer of interest.  It is simpler to
          // be conservative than trying to figure out how many edges
          // to add to hit it precisely.  I intend to obviate the need
          // for this whole approach next.  Note that addEdge checks
          // for bounds so I don't.
          const int max_offset = 20;
          if (prefDir == dbTechLayerDir::HORIZONTAL) {
            for (int offset = 0; offset < max_offset; ++offset) {
              addEdge(xIdx, yIdx + offset, nextZ, frDirEnum::N, bbox, initDR);
              addEdge(xIdx, yIdx - offset, nextZ, frDirEnum::S, bbox, initDR);
            }
          } else {
            for (int offset = 0; offset < max_offset; ++offset) {
              addEdge(xIdx + offset, yIdx, nextZ, frDirEnum::E, bbox, initDR);
              addEdge(xIdx - offset, yIdx, nextZ, frDirEnum::W, bbox, initDR);
            }
          }
          break;
        }
      }
    }
  }
}

static bool dumpIterAllowed(const int iter)
{
  const char* only_iter = std::getenv("DRT_DUMP_ITER");
  if (only_iter == nullptr || only_iter[0] == '\0') {
    only_iter = std::getenv("DRT_DUMP_EXP_ITER");
  }
  if (only_iter != nullptr && only_iter[0] != '\0'
      && std::atoi(only_iter) != iter) {
    return false;
  }
  const char* min_iter = std::getenv("DRT_DUMP_MIN_ITER");
  if (min_iter != nullptr && min_iter[0] != '\0'
      && iter < std::atoi(min_iter)) {
    return false;
  }
  return true;
}

// initialization: update grid graph topology, does not assign edge cost
void FlexGridGraph::init(const frDesign* design,
                         const odb::Rect& routeBBox,
                         const odb::Rect& extBBox,
                         frLayerCoordTrackPatternMap& xMap,
                         frLayerCoordTrackPatternMap& yMap,
                         bool initDR,
                         bool followGuide)
{
  auto* via_data = getDRWorker()->getViaData();
  halfViaEncArea_ = &via_data->halfViaEncArea;

  // get tracks intersecting with the Maze bbox
  frLayerDirMap zMap;
  size_t layerCount = design->getTech()->getLayers().size();
  zMap.reserve(layerCount);

  initTracks(design, xMap, yMap, zMap, extBBox);
  initGrids(xMap, yMap, zMap, followGuide);  // buildGridGraph
  initEdges(
      design, xMap, yMap, zMap, routeBBox, initDR);  // add edges and edgeCost
  ap_locs_.clear();
  const int iter = drWorker_->getDRIter();
  if ((astar_hw::trialEnabled(iter) || astar_hw::commitEnabled(iter))
      && astar_hw::config().writeDumps) {
    // Shared static half of every A* hardware trial job in this box.
    const std::string dir = astar_hw::boxDir(iter, drWorker_->getRouteBox());
    std::filesystem::create_directories(dir);
    writeGridGraph(dir + "/gg.txt");
  }
  if (!dumpIterAllowed(iter) || !boxDumpActive()) {
    return;
  }
  dumpGridGraph();
}

// Dumps the full initialized grid-graph state for one route box to a text file.
// No-op unless the environment variable DRT_DUMP_GG_DIR points to an existing
// directory. One file per route box per DR iteration:
//   <DRT_DUMP_GG_DIR>/gg_iter<iter>_x<xMin>_y<yMin>.txt
// This is the *pre-routing* snapshot (right after the graph is built). srcs_,
// dsts_ and prevDirs_ are routing-time state (all false here) and are omitted.
// Note: during route_queue() the routeShapeCost*/markerCost* node fields mutate
// as nets are routed and ripped up, so successive search() calls in a
// multi-net worker see later states than this snapshot; add a dump inside
// search() if you need the exact per-search graph.
void FlexGridGraph::dumpGridGraph() const
{
  const char* timingDir = std::getenv("DRT_DUMP_GG_TIMING_DIR");
  if (timingDir != nullptr && timingDir[0] != '\0') {
    return;
  }
  const char* dir = std::getenv("DRT_DUMP_GG_DATA_DIR");
  if (dir == nullptr || dir[0] == '\0') {
    return;
  }
  if (xCoords_.empty() || yCoords_.empty() || zCoords_.empty()) {
    return;
  }
  const odb::Rect& rb = drWorker_->getRouteBox();
  const int iter = drWorker_->getDRIter();
  writeGridGraph(std::string(dir) + "/gg_iter" + std::to_string(iter) + "_x"
                 + std::to_string(rb.xMin()) + "_y" + std::to_string(rb.yMin())
                 + ".txt");
}

void FlexGridGraph::writeGridGraph(const std::string& path) const
{
  if (xCoords_.empty() || yCoords_.empty() || zCoords_.empty()) {
    return;
  }
  const odb::Rect& rb = drWorker_->getRouteBox();
  const int iter = drWorker_->getDRIter();
  std::ofstream os(path.c_str());
  if (!os.is_open()) {
    logger_->warn(utl::DRT, 617, "Could not open grid-graph dump file {}", path);
    return;
  }

  frMIdx xDim, yDim, zDim;
  getDim(xDim, yDim, zDim);

  // --- header ---
  os << "version 1\n";
  os << "iter " << iter << "\n";
  os << "routeBox " << rb.xMin() << " " << rb.yMin() << " " << rb.xMax() << " "
     << rb.yMax() << "\n";
  os << "ggDRCCost " << ggDRCCost_ << "\n";
  os << "ggMarkerCost " << ggMarkerCost_ << "\n";
  os << "ggFixedShapeCost " << ggFixedShapeCost_ << "\n";
  // Global cost scalars from RouterConfiguration (used by getCosts()).
  os << "GRIDCOST " << router_cfg_->GRIDCOST << "\n";
  os << "BLOCKCOST " << router_cfg_->BLOCKCOST << "\n";
  os << "GUIDECOST " << router_cfg_->GUIDECOST << "\n";
  os << "dim " << xDim << " " << yDim << " " << zDim << "\n";

  os << "xCoords";
  for (const auto c : xCoords_) {
    os << " " << c;
  }
  os << "\n";
  os << "yCoords";
  for (const auto c : yCoords_) {
    os << " " << c;
  }
  os << "\n";
  os << "zCoords(layerNum)";
  for (const auto c : zCoords_) {
    os << " " << c;
  }
  os << "\n";
  os << "zHeights";
  for (const auto h : zHeights_) {
    os << " " << h;
  }
  os << "\n";
  os << "layerDir(0=H,1=V,2=NONE)";
  for (frMIdx z = 0; z < zDim; ++z) {
    os << " " << static_cast<int>(getZDir(z).getValue());
  }
  os << "\n";
  // Per-layer minWidth, needed for the blockCost term
  // (BLOCKCOST * layer.getMinWidth() * 20).
  os << "layerMinWidth";
  for (frMIdx z = 0; z < zDim; ++z) {
    os << " " << getTech()->getLayer(getLayerNum(z))->getMinWidth();
  }
  os << "\n";

  // --- per-node table ---
  // Columns (all costs are the raw stored bitfield values):
  os << "# node x y z eE eN eU bE bN bU sVia gcE gcN gcU apE apN apU "
        "rsPlanar rsVia mkPlanar mkVia fxVia fxPlanarH fxPlanarV "
        "rsPlanarNDR rsViaNDR fxViaNDR fxPlanarHNDR fxPlanarVNDR guide\n";
  for (frMIdx z = 0; z < zDim; ++z) {
    for (frMIdx y = 0; y < yDim; ++y) {
      for (frMIdx x = 0; x < xDim; ++x) {
        const auto idx = getIdx(x, y, z);
        const Node& n = nodes_[idx];
        os << "node " << x << " " << y << " " << z << " " << n.hasEastEdge << " "
           << n.hasNorthEdge << " " << n.hasUpEdge << " " << n.isBlockedEast
           << " " << n.isBlockedNorth << " " << n.isBlockedUp << " "
           << n.hasSpecialVia << " " << n.hasGridCostEast << " "
           << n.hasGridCostNorth << " " << n.hasGridCostUp << " "
           << n.hasApCostEast << " " << n.hasApCostNorth << " " << n.hasApCostUp
           << " " << n.routeShapeCostPlanar << " " << n.routeShapeCostVia << " "
           << n.markerCostPlanar << " " << n.markerCostVia << " "
           << n.fixedShapeCostVia << " " << n.fixedShapeCostPlanarHorz << " "
           << n.fixedShapeCostPlanarVert << " " << n.routeShapeCostPlanarNDR
           << " " << n.routeShapeCostViaNDR << " " << n.fixedShapeCostViaNDR
           << " " << n.fixedShapeCostPlanarHorzNDR << " "
           << n.fixedShapeCostPlanarVertNDR << " "
           << static_cast<int>(guides_[idx]) << "\n";
      }
    }
  }
  os.close();
}

// initialization helpers
// get all tracks intersecting with the Maze bbox, left/bottom are inclusive
void FlexGridGraph::initTracks(
    const frDesign* design,
    frLayerCoordTrackPatternMap& horLoc2TrackPatterns,
    frLayerCoordTrackPatternMap& vertLoc2TrackPatterns,
    frLayerDirMap& layerNum2PreRouteDir,
    const odb::Rect& bbox)
{
  for (auto& layer : getTech()->getLayers()) {
    if (layer->getType() != dbTechLayerType::ROUTING) {
      continue;
    }
    frLayerNum currLayerNum = layer->getLayerNum();
    dbTechLayerDir currPrefRouteDir = layer->getDir();
    for (auto& tp : design->getTopBlock()->getTrackPatterns(currLayerNum)) {
      // allow wrongway if global variable and design rule allow
      bool flag
          = (router_cfg_->USENONPREFTRACKS && !layer->isUnidirectional())
                ? (tp->isHorizontal()
                   && currPrefRouteDir == dbTechLayerDir::VERTICAL)
                      || (!tp->isHorizontal()
                          && currPrefRouteDir == dbTechLayerDir::HORIZONTAL)
                : true;
      if (flag) {
        int trackNum = ((tp->isHorizontal() ? bbox.xMin() : bbox.yMin())
                        - tp->getStartCoord())
                       / (int) tp->getTrackSpacing();
        trackNum = std::max(trackNum, 0);
        if (trackNum * (int) tp->getTrackSpacing() + tp->getStartCoord()
            < (tp->isHorizontal() ? bbox.xMin() : bbox.yMin())) {
          ++trackNum;
        }
        for (; trackNum < (int) tp->getNumTracks()
               && trackNum * (int) tp->getTrackSpacing() + tp->getStartCoord()
                      < (tp->isHorizontal() ? bbox.xMax() : bbox.yMax());
             ++trackNum) {
          frCoord trackLoc
              = trackNum * tp->getTrackSpacing() + tp->getStartCoord();
          if (tp->isHorizontal()) {
            horLoc2TrackPatterns[currLayerNum][trackLoc] = tp.get();
          } else {
            vertLoc2TrackPatterns[currLayerNum][trackLoc] = tp.get();
          }
        }
      }
    }
    layerNum2PreRouteDir[currLayerNum] = currPrefRouteDir;
  }
}

void FlexGridGraph::saveState(SavedState& state) const
{
  state.nodes = nodes_;
  state.prevDirs = prevDirs_;
  state.srcs = srcs_;
  state.dsts = dsts_;
  state.guides = guides_;
  state.ndr = ndr_;
  state.dstTaperBox = dstTaperBox_;
}

uint64_t FlexGridGraph::stateHash() const
{
  // FNV-1a over the raw node records (Node() zero-fills its padding) and the
  // routing-time bit vectors.
  uint64_t h = 1469598103934665603ULL;
  auto mix = [&h](const unsigned char* p, size_t n) {
    for (size_t i = 0; i < n; ++i) {
      h = (h ^ p[i]) * 1099511628211ULL;
    }
  };
  mix(reinterpret_cast<const unsigned char*>(nodes_.data()),
      nodes_.size() * sizeof(Node));
  for (const auto* bits : {&prevDirs_, &srcs_, &dsts_, &guides_}) {
    for (const bool b : *bits) {
      const unsigned char c = b;
      mix(&c, 1);
    }
  }
  return h;
}

void FlexGridGraph::restoreState(const SavedState& state)
{
  nodes_ = state.nodes;
  prevDirs_ = state.prevDirs;
  srcs_ = state.srcs;
  dsts_ = state.dsts;
  guides_ = state.guides;
  ndr_ = state.ndr;
  dstTaperBox_ = state.dstTaperBox;
}

void FlexGridGraph::resetStatus()
{
  resetSrc();
  resetDst();
  resetPrevNodeDir();
}

void FlexGridGraph::resetSrc()
{
  srcs_.assign(srcs_.size(), false);
}

void FlexGridGraph::resetDst()
{
  dsts_.assign(dsts_.size(), false);
}

void FlexGridGraph::resetPrevNodeDir()
{
  prevDirs_.assign(prevDirs_.size(), false);
}

// print the grid graph with edge and vertex for debug purpose
void FlexGridGraph::print() const
{
  std::ofstream mazeLog(router_cfg_->OUT_MAZE_FILE.c_str());
  if (mazeLog.is_open()) {
    // print edges
    odb::Rect gridBBox;
    getBBox(gridBBox);
    mazeLog << "printing Maze grid (" << gridBBox.xMin() << ", "
            << gridBBox.yMin() << ") -- (" << gridBBox.xMax() << ", "
            << gridBBox.yMax() << ")\n";
    frMIdx xDim, yDim, zDim;
    getDim(xDim, yDim, zDim);

    if (xDim == 0 || yDim == 0 || zDim == 0) {
      std::cout << "Error: dimension == 0\n";
      return;
    }
    std::cout << "extBBox (xDim, yDim, zDim) = (" << xDim << ", " << yDim
              << ", " << zDim << ")\n";

    odb::Point p;
    for (frMIdx xIdx = 0; xIdx < xDim; ++xIdx) {
      for (frMIdx yIdx = 0; yIdx < yDim; ++yIdx) {
        for (frMIdx zIdx = 0; zIdx < zDim; ++zIdx) {
          if (hasEdge(xIdx, yIdx, zIdx, frDirEnum::N)) {
            if (yIdx + 1 >= yDim) {
              std::cout << "Error: no edge (" << xIdx << ", " << yIdx << ", "
                        << zIdx << ", N) " << yDim << '\n';
              continue;
            }
            mazeLog << "Edge: " << getPoint(p, xIdx, yIdx).x() << " "
                    << getPoint(p, xIdx, yIdx).y() << " " << zIdx << " "
                    << getPoint(p, xIdx, yIdx + 1).x() << " "
                    << getPoint(p, xIdx, yIdx + 1).y() << " " << zIdx << "\n";
          }
          if (hasEdge(xIdx, yIdx, zIdx, frDirEnum::E)) {
            if (xIdx + 1 >= xDim) {
              std::cout << "Error: no edge (" << xIdx << ", " << yIdx << ", "
                        << zIdx << ", E) " << xDim << '\n';
              continue;
            }
            mazeLog << "Edge: " << getPoint(p, xIdx, yIdx).x() << " "
                    << getPoint(p, xIdx, yIdx).y() << " " << zIdx << " "
                    << getPoint(p, xIdx + 1, yIdx).x() << " "
                    << getPoint(p, xIdx + 1, yIdx).y() << " " << zIdx << "\n";
          }
          if (hasEdge(xIdx, yIdx, zIdx, frDirEnum::U)) {
            if (zIdx + 1 >= zDim) {
              std::cout << "Error: no edge (" << xIdx << ", " << yIdx << ", "
                        << zIdx << ", U) " << zDim << '\n';
              continue;
            }
            mazeLog << "Edge: " << getPoint(p, xIdx, yIdx).x() << " "
                    << getPoint(p, xIdx, yIdx).y() << " " << zIdx << " "
                    << getPoint(p, xIdx, yIdx).x() << " "
                    << getPoint(p, xIdx, yIdx).y() << " " << zIdx + 1 << "\n";
          }
        }
      }
    }
  } else {
    std::cout << "Error: Fail to open maze log\n";
  }
}

}  // namespace drt