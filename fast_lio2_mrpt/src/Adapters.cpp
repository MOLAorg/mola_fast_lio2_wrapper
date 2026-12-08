// SPDX-License-Identifier: BSD-3-Clause
// Copyright (C) 2026, Jose Luis Blanco-Claraco
// See LICENSES/BSD-3-Clause.txt and THIRD_PARTY_NOTICES.md.

/**
 * @file   Adapters.cpp
 * @brief  Conversions between MRPT and fast_lio2_core plain types
 */
#include "Adapters.h"

#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CPointsMap.h>

#include <algorithm>
#include <cmath>

namespace fast_lio2_mrpt
{
using fast_lio2_core::LidarPoint;
using fast_lio2_core::LidarPointVector;

namespace
{
/// Squared range of a point from the sensor.
double squaredRange(float x, float y, float z)
{
  return static_cast<double>(x) * x + static_cast<double>(y) * y + static_cast<double>(z) * z;
}

/// True for an actual return that the estimator will use: finite coordinates,
/// not the all-zero placeholder that LiDAR drivers write for a missing return,
/// and not inside the blind range.
bool isValidReturn(double r2, double blind2)
{
  return std::isfinite(r2) && r2 > 0.0 && r2 >= blind2;
}
}  // namespace

/** Converts an incoming LiDAR observation into Fast-LIO2 points, and
 * computes the scan's absolute [t_beg, t_end] time span.
 *
 * If the point cloud carries a per-point relative-time channel
 * (`CPointsMap::POINT_FIELD_TIMESTAMP`, seconds, any convention -- centered
 * on the observation timestamp, start-relative, etc.), it is used directly:
 * each point's `t_offset_sec` (relative to scan start) is computed by
 * re-normalizing relative to this scan's own min/max, so no assumption
 * about the specific dataset's time convention is needed. That min/max is
 * taken over the valid returns only: any other point (a missing return,
 * typically) may carry a time from outside the sweep, and the estimator
 * would wait for IMU data up to it. Such a point, if it is passed on at all,
 * gets its time clamped into the span.
 *
 * Otherwise (no per-point timestamps, e.g. a point cloud converted from a
 * plain `PointCloud2` with no `t`/`time` field), falls back to Fast-LIO2's
 * own strategy for such LiDARs: synthesize an offset from each point's
 * azimuth angle, assuming constant angular velocity across
 * `fallback_scan_period` seconds and that the observation's timestamp marks
 * the scan's end (last, forward-facing point).
 */
LidarPointVector toFastLio2Cloud(
  const mrpt::obs::CObservationPointCloud & obs, double fallback_scan_period, double & t_beg,
  double & t_end, double blind, bool ignorePointTimestamps)
{
  LidarPointVector out;
  const double blind2 = blind * blind;

  const auto & pts = obs.pointcloud;
  if (!pts) {
    t_beg = t_end = mrpt::Clock::toDouble(obs.timestamp);
    return out;
  }

  const auto & xs = pts->getPointsBufferRef_x();
  const auto & ys = pts->getPointsBufferRef_y();
  const auto & zs = pts->getPointsBufferRef_z();
  const auto n = xs.size();

  const auto * is =
    pts->getPointsBufferRef_float_field(mrpt::maps::CPointsMap::POINT_FIELD_INTENSITY);
  const auto * ts =
    pts->getPointsBufferRef_float_field(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);

  out.resize(n);

  const double obsTime = mrpt::Clock::toDouble(obs.timestamp);

  if (ignorePointTimestamps) {
    // Already motion-compensated input: every point at the observation time.
    t_beg = t_end = obsTime;
    size_t k = 0;
    for (size_t i = 0; i < n; i++) {
      const double r2 = static_cast<double>(xs[i]) * xs[i] + static_cast<double>(ys[i]) * ys[i] +
                        static_cast<double>(zs[i]) * zs[i];
      if (r2 < blind2) {
        continue;
      }
      LidarPoint & p = out[k++];
      p.x = xs[i];
      p.y = ys[i];
      p.z = zs[i];
      p.intensity = is && i < is->size() ? (*is)[i] : 0.f;
      p.t_offset_sec = 0.0;
    }
    out.resize(k);
    return out;
  }

  if (ts && ts->size() == n && n > 0) {
    bool anyValid = false;
    float tMin = 0.0f;
    float tMax = 0.0f;
    for (size_t i = 0; i < n; i++) {
      if (!isValidReturn(squaredRange(xs[i], ys[i], zs[i]), blind2)) {
        continue;
      }
      const float t = (*ts)[i];
      tMin = anyValid ? std::min(tMin, t) : t;
      tMax = anyValid ? std::max(tMax, t) : t;
      anyValid = true;
    }
    t_beg = obsTime + tMin;
    t_end = obsTime + tMax;

    size_t k = 0;
    for (size_t i = 0; i < n; i++) {
      if (squaredRange(xs[i], ys[i], zs[i]) < blind2) {
        continue;
      }
      LidarPoint & p = out[k++];
      p.x = xs[i];
      p.y = ys[i];
      p.z = zs[i];
      p.intensity = is && i < is->size() ? (*is)[i] : 0.f;
      p.t_offset_sec = static_cast<double>(std::clamp((*ts)[i], tMin, tMax) - tMin);
    }
    out.resize(k);
  } else {
    // Fallback: assume `obsTime` is the scan's end (forward-facing point),
    // and synthesize each point's offset from its azimuth angle.
    t_beg = obsTime - fallback_scan_period;
    t_end = obsTime;

    size_t k = 0;
    for (size_t i = 0; i < n; i++) {
      const double r2 = static_cast<double>(xs[i]) * xs[i] + static_cast<double>(ys[i]) * ys[i] +
                        static_cast<double>(zs[i]) * zs[i];
      if (r2 < blind2) {
        continue;
      }
      LidarPoint & p = out[k++];
      p.x = xs[i];
      p.y = ys[i];
      p.z = zs[i];
      p.intensity = is && i < is->size() ? (*is)[i] : 0.f;

      // Azimuth in [0, 2*pi), 0 at the scan start (fallback_scan_period ago).
      const double azimuth = std::atan2(static_cast<double>(ys[i]), static_cast<double>(xs[i]));
      const double azimuth01 = (azimuth + M_PI) / (2.0 * M_PI);
      p.t_offset_sec = azimuth01 * fallback_scan_period;
    }
    out.resize(k);
  }

  return out;
}

/** Converts a Livox scan as upstream Fast-LIO2's Livox input does
 * (`Preprocess::avia_handler()` in its `preprocess.cpp`, with feature
 * extraction off), point by point:
 *
 * - the first point of the scan is skipped;
 * - only points on a line below `scanLine` count (when the cloud has a ring
 *   channel);
 * - of those, one in every `pointFilterNum` is taken;
 * - a taken point is kept if it differs from upstream's `pl_full[i-1]` (the
 *   previous point if it was taken too, the origin otherwise), and if its
 *   range is above `blind`.
 *
 * Upstream also keeps only first and second returns, by the Livox `tag`
 * field. MOLA's Livox input has no such channel, so that filter is not
 * applied here.
 *
 * Point times are the per-point channel (`POINT_FIELD_TIMESTAMP`, seconds
 * since the observation timestamp, i.e. Livox `offset_time`), used as they
 * are. As upstream: the scan begins at the observation timestamp and ends at
 * the time of the last kept point.
 */
LidarPointVector toFastLio2CloudLivox(
  const mrpt::obs::CObservationPointCloud & obs, int scanLine, int pointFilterNum, double blind,
  double & t_beg, double & t_end)
{
  LidarPointVector out;
  t_beg = mrpt::Clock::toDouble(obs.timestamp);
  t_end = t_beg;

  const auto & pts = obs.pointcloud;
  if (!pts) {
    return out;
  }

  const auto & xs = pts->getPointsBufferRef_x();
  const auto & ys = pts->getPointsBufferRef_y();
  const auto & zs = pts->getPointsBufferRef_z();
  const auto n = xs.size();

  const auto * is =
    pts->getPointsBufferRef_float_field(mrpt::maps::CPointsMap::POINT_FIELD_INTENSITY);
  const auto * ts =
    pts->getPointsBufferRef_float_field(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);
  const auto * lines =
    pts->getPointsBufferRef_uint16_field(mrpt::maps::CPointsMap::POINT_FIELD_RING_ID);

  ASSERTMSG_(ts && ts->size() == n, "lidar_type 'livox' needs a per-point time channel");
  ASSERT_GE_(pointFilterNum, 1);

  const double blind2 = blind * blind;
  out.reserve(n / static_cast<size_t>(pointFilterNum) + 1);

  size_t validNum = 0;
  bool prevTaken = false;
  for (size_t i = 1; i < n; i++) {
    if (lines && lines->size() == n && (*lines)[i] >= scanLine) {
      prevTaken = false;
      continue;
    }
    validNum++;
    if (validNum % static_cast<size_t>(pointFilterNum) != 0) {
      prevTaken = false;
      continue;
    }

    const float x = xs[i];
    const float y = ys[i];
    const float z = zs[i];
    const float px = prevTaken ? xs[i - 1] : 0.f;
    const float py = prevTaken ? ys[i - 1] : 0.f;
    const float pz = prevTaken ? zs[i - 1] : 0.f;
    prevTaken = true;

    const bool isNew =
      std::abs(x - px) > 1e-7 || std::abs(y - py) > 1e-7 || std::abs(z - pz) > 1e-7;
    if (!isNew || !(x * x + y * y + z * z > blind2)) {
      continue;
    }

    LidarPoint p;
    p.x = x;
    p.y = y;
    p.z = z;
    p.intensity = is && i < is->size() ? (*is)[i] : 0.f;
    p.t_offset_sec = static_cast<double>((*ts)[i]);
    out.push_back(p);
  }

  if (!out.empty()) {
    t_end = t_beg + out.back().t_offset_sec;
  }
  return out;
}

fast_lio2_core::ImuSample toFastLio2Imu(const mrpt::obs::CObservationIMU & obs)
{
  fast_lio2_core::ImuSample s;
  s.t = mrpt::Clock::toDouble(obs.timestamp);
  s.acc = Eigen::Vector3d(
    obs.get(mrpt::obs::IMU_X_ACC), obs.get(mrpt::obs::IMU_Y_ACC), obs.get(mrpt::obs::IMU_Z_ACC));
  s.gyro = Eigen::Vector3d(
    obs.get(mrpt::obs::IMU_WX), obs.get(mrpt::obs::IMU_WY), obs.get(mrpt::obs::IMU_WZ));
  return s;
}

}  // namespace fast_lio2_mrpt
