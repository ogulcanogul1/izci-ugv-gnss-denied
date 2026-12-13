#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "izci_mapping/occupancy_grid_mapper.hpp"

using izci_mapping::LogOddsGridCore;

TEST(OccupancyMapperTest, WorldToGridAndRowMajorIndex)
{
  LogOddsGridCore grid(0.05, 480, 400, -12.0, -10.0);

  int gx = -1;
  int gy = -1;
  EXPECT_TRUE(grid.worldToGrid(-12.0, -10.0, gx, gy));
  EXPECT_EQ(gx, 0);
  EXPECT_EQ(gy, 0);

  EXPECT_TRUE(grid.worldToGrid(0.0, 0.0, gx, gy));
  EXPECT_EQ(gx, 240);
  EXPECT_EQ(gy, 200);

  EXPECT_FALSE(grid.worldToGrid(-12.5, 0.0, gx, gy));
  EXPECT_FALSE(grid.worldToGrid(12.5, 0.0, gx, gy));
}

TEST(OccupancyMapperTest, BresenhamAllOctants)
{
  // Yatay (+x)
  const auto horiz = LogOddsGridCore::bresenhamLine(0, 0, 4, 0);
  ASSERT_EQ(horiz.size(), 5u);
  EXPECT_EQ(horiz.back().first, 4);

  // Dikey (+y)
  const auto vert = LogOddsGridCore::bresenhamLine(2, 1, 2, 5);
  ASSERT_EQ(vert.size(), 5u);
  EXPECT_EQ(vert.back().second, 5);

  // +45 derece çapraz
  const auto diag = LogOddsGridCore::bresenhamLine(0, 0, 3, 3);
  ASSERT_EQ(diag.size(), 4u);
  for (size_t i = 0; i < diag.size(); ++i) {
    EXPECT_EQ(diag[i].first, static_cast<int>(i));
    EXPECT_EQ(diag[i].second, static_cast<int>(i));
  }

  // Negatif eğimli oktant (-x, -y)
  const auto neg = LogOddsGridCore::bresenhamLine(5, 5, 1, 3);
  ASSERT_GE(neg.size(), 5u);
  EXPECT_EQ(neg.front().first, 5);
  EXPECT_EQ(neg.back().first, 1);
  EXPECT_EQ(neg.back().second, 3);
}

TEST(OccupancyMapperTest, LogOddsUpdateAndClamping)
{
  LogOddsGridCore grid(0.05, 480, 400, -12.0, -10.0);

  // Başlangıçta tüm hücreler -1 (Unknown) olmalı
  auto data = grid.toOccupancyGridData();
  EXPECT_EQ(data[0], -1);

  // (0.0, 0.0) -> (1.0, 0.0) boyunca 1 kez engel vuruşu
  grid.traceLaserRay(0.0, 0.0, 1.0, 0.0, true);
  data = grid.toOccupancyGridData();

  int sx = 0, sy = 0, mid_x = 0, mid_y = 0, hx = 0, hy = 0;
  ASSERT_TRUE(grid.worldToGrid(0.0, 0.0, sx, sy));
  ASSERT_TRUE(grid.worldToGrid(0.5, 0.0, mid_x, mid_y));
  ASSERT_TRUE(grid.worldToGrid(1.0, 0.0, hx, hy));

  const int mid_val = data[static_cast<size_t>(mid_y) * 480u + static_cast<size_t>(mid_x)];
  const int hit_val = data[static_cast<size_t>(hy) * 480u + static_cast<size_t>(hx)];
  EXPECT_GE(mid_val, 0);
  EXPECT_LT(mid_val, 50);
  EXPECT_GT(hit_val, 50);

  // 20 ardışık vuruşta l_max = +4.0 değerinde doymalı (~98)
  for (int i = 0; i < 20; ++i) {
    grid.traceLaserRay(0.0, 0.0, 1.0, 0.0, true);
  }
  EXPECT_NEAR(grid.logOddsAt(hx, hy), 4.0, 1e-9);
  data = grid.toOccupancyGridData();
  const int sat_val = data[static_cast<size_t>(hy) * 480u + static_cast<size_t>(hx)];
  EXPECT_EQ(sat_val, 98);
}
