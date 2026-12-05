// SPDX-License-Identifier: BSD-3-Clause
// Copyright (C) 2026, Jose Luis Blanco-Claraco
// See LICENSES/BSD-3-Clause.txt and THIRD_PARTY_NOTICES.md.

// Time span of a scan converted for Fast-LIO2: it must be that of the valid
// returns, since the estimator waits for IMU data up to its end.

#include <gtest/gtest.h>
#include <mrpt/maps/CGenericPointsMap.h>

#include "Adapters.h"

using fast_lio2_mrpt::toFastLio2Cloud;

namespace
{
constexpr double kObsTime = 1000.0;  // [s]
constexpr float kSweep = 0.09375f;   // [s], exact in binary
constexpr float kStaleTime = 3.5f;   // [s], far outside the sweep

// Four returns at 5 m spread over one sweep, then two missing returns (all
// zeros) with `strayTime`.
mrpt::obs::CObservationPointCloud makeScan(float strayTime)
{
  auto pc = mrpt::maps::CGenericPointsMap::Create();
  pc->registerField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);
  auto add = [&](float x, float y, float z, float t) {
    pc->insertPointFast(x, y, z);
    pc->insertPointField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP, t);
  };
  add(5.0f, 0.0f, 0.0f, 0.0f);
  add(0.0f, 5.0f, 0.0f, 0.03125f);
  add(-5.0f, 0.0f, 0.0f, 0.0625f);
  add(0.0f, -5.0f, 0.0f, kSweep);
  add(0.0f, 0.0f, 0.0f, strayTime);
  add(0.0f, 0.0f, 0.0f, strayTime);

  mrpt::obs::CObservationPointCloud obs;
  obs.timestamp = mrpt::Clock::fromDouble(kObsTime);
  obs.pointcloud = pc;
  return obs;
}

}  // namespace

TEST(Adapters, TimeSpanIsThatOfTheValidReturns)
{
  for (const float strayTime : {kStaleTime, -kStaleTime}) {
    double tBeg = 0;
    double tEnd = 0;
    const auto cloud = toFastLio2Cloud(makeScan(strayTime), 0.1, tBeg, tEnd, 1.0);

    EXPECT_EQ(tBeg, kObsTime);
    EXPECT_EQ(tEnd, kObsTime + static_cast<double>(kSweep));
    ASSERT_EQ(cloud.size(), 4u);
    EXPECT_EQ(cloud.front().t_offset_sec, 0.0);
    EXPECT_EQ(cloud.back().t_offset_sec, static_cast<double>(kSweep));
  }
}

TEST(Adapters, OtherPointsGetTheirTimeClampedIntoTheSpan)
{
  for (const float strayTime : {kStaleTime, -kStaleTime}) {
    double tBeg = 0;
    double tEnd = 0;
    const auto cloud = toFastLio2Cloud(makeScan(strayTime), 0.1, tBeg, tEnd, 0.0);

    EXPECT_EQ(tBeg, kObsTime);
    EXPECT_EQ(tEnd, kObsTime + static_cast<double>(kSweep));
    // No blind range: the missing returns pass.
    ASSERT_EQ(cloud.size(), 6u);
    for (const auto & p : cloud) {
      EXPECT_GE(p.t_offset_sec, 0.0);
      EXPECT_LE(p.t_offset_sec, static_cast<double>(kSweep));
    }
  }
}

TEST(Adapters, PointsInsideTheBlindRangeDoNotSetTheTimeSpan)
{
  auto obs = makeScan(0.0f);
  obs.pointcloud->insertPointFast(0.2f, 0.0f, 0.0f);
  obs.pointcloud->insertPointField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP, kStaleTime);

  double tBeg = 0;
  double tEnd = 0;
  const auto cloud = toFastLio2Cloud(obs, 0.1, tBeg, tEnd, 1.0);

  EXPECT_EQ(tEnd, kObsTime + static_cast<double>(kSweep));
  EXPECT_EQ(cloud.size(), 4u);
}

TEST(Adapters, ScanWithoutValidReturnsIsEmptyAtTheObservationTime)
{
  double tBeg = 0;
  double tEnd = 0;
  const auto cloud = toFastLio2Cloud(makeScan(kStaleTime), 0.1, tBeg, tEnd, 10.0);

  EXPECT_TRUE(cloud.empty());
  EXPECT_EQ(tBeg, kObsTime);
  EXPECT_EQ(tEnd, kObsTime);
}
