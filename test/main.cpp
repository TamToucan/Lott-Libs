// LottLibsTest: build a cave, print it, build its distance-map graph.
// The navigator walk this test used to drive (NavigatorGraph, Router::RouteCtx)
// moved out of Lott-Libs into CuteLott's src/navigators, so it is not tested
// here any more (CuteLott specs/tools/linux_build.md LB-08).
#include <iostream>
#include <vector>

#include "GridToGraph.hpp"
#include "GridTypes.hpp"
// #define USE_CUTE_CAVE
#ifndef USE_CUTE_CAVE
#include "core/Cave.h"
#else
#include "cute/CuteCave.hpp"
#endif

Cave::TileMap makeCave() {
  // Generate the cave
  Cave::TileMap tileMap;
#ifndef USE_CUTE_CAVE
  Cave::CaveInfo info;
  Cave::GenerationParams params;
  // Generation parameters
  params.seed = 424242;
  params.cellular.mOctaves = 1;
  params.cellular.mPerlin = false;
  params.cellular.mWallChance = 0.65;
  params.cellular.mFreq = 13.7;
  params.mCaveType = Cave::CaveType::CELLULAR;

  Cave::GenerationStep step;
  step.b3_min = 3;
  step.b3_max = 4;
  step.b5_min = 12;
  step.b5_max = 16;
  step.s3_min = 2;
  step.s3_max = 5;
  step.s5_min = 10;
  step.s5_max = 14;
  step.reps = 2;
  params.cellular.mGenerations.push_back(step);

  // CaveInfo parameters
  info.mCaveWidth = 32;
  info.mCaveHeight = 32;
  info.mBorderWidth = 1;
  info.mBorderHeight = 1;
  info.mCellWidth = 8;  // NOT actually needed, GDCave thing
  info.mCellHeight = 8; // NOT actually needed, GDCave thing
  Cave::Cave cave(info, params);
  tileMap = cave.generate();

#else

  // Cave generation params
  Cave::GenerationStep step;
  step.b3_min = 3;
  step.b3_max = 4;
  step.b5_min = 12;
  step.b5_max = 16;
  step.s3_min = 2;
  step.s3_max = 5;
  step.s5_min = 10;
  step.s5_max = 14;
  step.reps = 2;
  std::vector<Cave::GenerationStep> gens;
  gens.push_back(step);

  // Setup Params
  CuteCave::CuteCave cave;
  cave.setCaveSize(50, 50)
      .setSmoothing(true)
      .setSmoothCorners(true)
      .setSmoothPoints(true)
      .setBorderCellSize(1, 1)
      .setCellSize(1, 1)
      .setAmp(1.0f)
      .setOctaves(1)
      .setPerlin(false)
      .setWallChance(0.65f)
      .setFreq(13.7f)
      .setGenerations(gens);
  tileMap = cave.make_cave(4242);
#endif

  // Print the tile map to the console
  for (int y = 0; y < tileMap.size(); ++y) {
    for (int x = 0; x < tileMap[0].size(); ++x) {
      std::cout << ((tileMap[y][x] == Cave::FLOOR) ? ' ' : '#');
    }
    std::cout << std::endl;
  }

  return tileMap;
}

int main() {
  auto tileMap = makeCave();

  // Convert to DistanceMap format (0=WALL, 1=PATH)
  auto grid = tileMap;
  for (auto &row : grid) {
    for (auto &cell : row) {
      cell = (cell == Cave::FLOOR) ? 1 : 0;
    }
  }

  const auto graph = DistanceMap::GridToGraph::makeGraph(grid);
  std::cerr << "GRAPH nodes=" << graph.baseNodes.size()
            << " edges=" << graph.baseEdges.size()
            << " deadEnds=" << graph.deadEnds.size()
            << " levels=" << graph.abstractLevels.size() << std::endl;

  if (graph.baseNodes.empty()) {
    std::cerr << "ERROR: EMPTY GRAPH" << std::endl;
    return 1;
  }
  std::cerr << "OK: GRAPH BUILT" << std::endl;
  return 0;
}
