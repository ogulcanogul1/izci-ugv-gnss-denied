#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "izci_navigation/grid_search_planner.hpp"

using izci_navigation::GridPlannerParams;
using izci_navigation::GridSearchOutput;
using izci_navigation::runCostmapGridSearch;

TEST(GridSearchPlannerTest, AStarMatchesDijkstraOptimalCostWithFewerExpansions)
{
  const unsigned int W = 60;
  const unsigned int H = 60;
  std::vector<unsigned char> costmap(W * H, 0);

  // U-şekilli engel duvarı (x = 30, y = 15..45 ve yatay kollar)
  for (unsigned int y = 15; y <= 45; ++y) {
    costmap[y * W + 30] = 254;
  }
  for (unsigned int x = 20; x <= 30; ++x) {
    costmap[15 * W + x] = 254;
    costmap[45 * W + x] = 254;
  }

  GridPlannerParams dijkstra_params;
  dijkstra_params.algorithm = "dijkstra";
  dijkstra_params.cost_penalty_weight = 0.0;

  GridPlannerParams astar_params;
  astar_params.algorithm = "astar";
  astar_params.heuristic_weight = 1.0;
  astar_params.cost_penalty_weight = 0.0;

  const GridSearchOutput out_dijk = runCostmapGridSearch(
    costmap.data(), W, H, 10, 30, 50, 30, dijkstra_params);
  const GridSearchOutput out_astar = runCostmapGridSearch(
    costmap.data(), W, H, 10, 30, 50, 30, astar_params);

  ASSERT_TRUE(out_dijk.found);
  ASSERT_TRUE(out_astar.found);
  EXPECT_NEAR(out_astar.total_path_cost, out_dijk.total_path_cost, 1e-6);
  EXPECT_LT(
    static_cast<double>(out_astar.expanded_nodes),
    0.65 * static_cast<double>(out_dijk.expanded_nodes));
}

TEST(GridSearchPlannerTest, CostPenaltyCentersPathInCorridor)
{
  const unsigned int W = 30;
  const unsigned int H = 11;
  std::vector<unsigned char> costmap(W * H, 180);

  // y = 0 ve y = 10 duvar; orta eksen y = 5 tamamen boş (cost = 0)
  for (unsigned int x = 0; x < W; ++x) {
    costmap[0 * W + x] = 254;
    costmap[10 * W + x] = 254;
    costmap[5 * W + x] = 0;
  }

  GridPlannerParams params;
  params.algorithm = "astar";
  params.cost_penalty_weight = 2.5;

  const GridSearchOutput out = runCostmapGridSearch(
    costmap.data(), W, H, 2, 5, 27, 5, params);

  ASSERT_TRUE(out.found);
  for (const auto & cell : out.grid_path) {
    EXPECT_EQ(cell.second, 5);
  }
}

TEST(GridSearchPlannerTest, RejectsInscribedAndNoCornerCutting)
{
  const unsigned int W = 10;
  const unsigned int H = 10;
  std::vector<unsigned char> costmap(W * H, 0);

  // (4, 5) ve (5, 4) hücreleri inscribed (253) -> (4, 4)'ten (5, 5)'e çapraz köşe kesilemez!
  // Ayrıca tüm çıkışları kapatarak gerçekten köşe kesme olmadığını test et
  for (unsigned int i = 0; i < W; ++i) {
    costmap[i * W + 5] = 253;
    costmap[5 * W + i] = 253;
  }
  costmap[5 * W + 5] = 0;  // Çaprazdaki hedef boş ama ortogonal komşuları 253

  GridPlannerParams params;
  params.algorithm = "astar";
  const GridSearchOutput out = runCostmapGridSearch(
    costmap.data(), W, H, 4, 4, 5, 5, params);

  EXPECT_FALSE(out.found);
}

TEST(GridSearchPlannerTest, RespectsCancelCheckerCallback)
{
  const unsigned int W = 100;
  const unsigned int H = 100;
  std::vector<unsigned char> costmap(W * H, 0);

  GridPlannerParams params;
  params.algorithm = "dijkstra";

  int checks = 0;
  const GridSearchOutput out = runCostmapGridSearch(
    costmap.data(), W, H, 0, 0, 99, 99, params,
    [&checks]() {
      ++checks;
      return checks >= 2;
    });

  EXPECT_FALSE(out.found);
  EXPECT_LT(out.expanded_nodes, 600u);
}
