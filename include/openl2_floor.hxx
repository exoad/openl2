// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

// The mount from the floor: a plane fitted to a still lidar's sweep gives its height, pitch and roll, and the IMU's
// gravity should agree with the plane's up. Frames are the lidar's; +pitch is nose down, roll is about +X.
#pragma once

#include "openl2.hxx"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

namespace openl2
{
  using P3 = Array<Float64, 3>;
  using P2 = Array<Float64, 2>;

  namespace detail
  {
    inline constexpr Float64 FLOOR_DEG = 3.14159265358979323846 / 180.0;

    [[nodiscard]] inline P3 sub3(const P3& a, const P3& b)
    {
        return { a[0] - b[0], a[1] - b[1], a[2] - b[2] };
    }

    [[nodiscard]] inline P3 cross3(const P3& a, const P3& b)
    {
        return { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
    }

    [[nodiscard]] inline Float64 dot3(const P3& a, const P3& b)
    {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    [[nodiscard]] inline P3 unit3(const P3& a)
    {
        const Float64 n = std::sqrt(dot3(a, a));
        return n > 0.0 ? P3{ a[0] / n, a[1] / n, a[2] / n } : P3{ 0.0, 0.0, 1.0 };
    }

    // A plane is scored on at most this many points; the fit uses them all.
    inline constexpr Size SCORE_POINTS = 50000;
  }

  // n.p + d = 0, n of unit length.
  struct Plane
  {
      P3 n = { 0.0, 0.0, 1.0 };
      Float64 d = 0.0;
  };

  // A candidate floor: its normal within upTolDeg of up, its points within tolM, the best of tries (RANSAC).
  struct FloorSearch
  {
      P3 up = { 0.0, 0.0, 1.0 };
      Float64 upTolDeg = 6.0;
      Float64 tolM = 0.015;
      UInt32 tries = 4000;
      UInt32 seed = 7;
  };

  // The floor's height below the lidar, the pitch and roll that level it, the inliers' rms, and how far its up is
  // from the search's.
  struct FloorFit
  {
      Bool ok = false;
      Float64 heightM = 0.0;
      Float64 pitchDeg = 0.0;
      Float64 rollDeg = 0.0;
      Float64 rmsM = 0.0;
      Float64 offUpDeg = 0.0;
      Size inliers = 0;
  };

  // The eigenvector of a symmetric 3x3's smallest eigenvalue, by Jacobi rotations.
  [[nodiscard]] inline P3 smallestAxis(Array<Array<Float64, 3>, 3> m)
  {
      Array<Array<Float64, 3>, 3> v = { { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } } };
      for(Int32 sweep = 0; sweep < 50; ++sweep)
      {
          for(Size p = 0; p < 2; ++p)
          {
              for(Size q = p + 1; q < 3; ++q)
              {
                  if(std::fabs(m[p][q]) < 1e-15)
                  {
                      continue;
                  }
                  const Float64 th = 0.5 * std::atan2(2.0 * m[p][q], m[q][q] - m[p][p]);
                  const Float64 c = std::cos(th);
                  const Float64 s = std::sin(th);
                  for(Size k = 0; k < 3; ++k)
                  {
                      const Float64 kp = m[k][p];
                      m[k][p] = c * kp - s * m[k][q];
                      m[k][q] = s * kp + c * m[k][q];
                  }
                  for(Size k = 0; k < 3; ++k)
                  {
                      const Float64 pk = m[p][k];
                      m[p][k] = c * pk - s * m[q][k];
                      m[q][k] = s * pk + c * m[q][k];
                  }
                  for(Size k = 0; k < 3; ++k)
                  {
                      const Float64 kp = v[k][p];
                      v[k][p] = c * kp - s * v[k][q];
                      v[k][q] = s * kp + c * v[k][q];
                  }
              }
          }
      }
      Size best = 0;
      for(Size i = 1; i < 3; ++i)
      {
          best = m[i][i] < m[best][best] ? i : best;
      }
      return { v[0][best], v[1][best], v[2][best] };
  }

  // The points within tol of a plane, fitted by least squares, the normal turned to face up.
  [[nodiscard]] inline FloorFit refineFloor(const Vec<P3>& pts, const Plane& pl, Float64 tol, const P3& up)
  {
      using namespace detail;
      FloorFit out;
      P3 c = { 0.0, 0.0, 0.0 };
      Vec<P3> in;
      for(const P3& p : pts)
      {
          if(std::fabs(dot3(pl.n, p) + pl.d) < tol)
          {
              in.push_back(p);
              c = { c[0] + p[0], c[1] + p[1], c[2] + p[2] };
          }
      }
      if(in.size() < 3)
      {
          return out;
      }
      const Float64 k = static_cast<Float64>(in.size());
      c = { c[0] / k, c[1] / k, c[2] / k };
      Array<Array<Float64, 3>, 3> m = {};
      for(const P3& p : in)
      {
          const P3 e = sub3(p, c);
          for(Size i = 0; i < 3; ++i)
          {
              for(Size j = 0; j < 3; ++j)
              {
                  m[i][j] += e[i] * e[j];
              }
          }
      }
      P3 n = smallestAxis(m);
      n = dot3(n, up) < 0.0 ? P3{ -n[0], -n[1], -n[2] } : n;
      const Float64 d = -dot3(n, c);
      Float64 ss = 0.0;
      for(const P3& p : in)
      {
          ss += (dot3(n, p) + d) * (dot3(n, p) + d);
      }
      out.ok = true;
      out.heightM = d;
      out.pitchDeg = std::asin(-n[0]) / FLOOR_DEG;
      out.rollDeg = std::atan2(n[1], n[2]) / FLOOR_DEG;
      out.rmsM = std::sqrt(ss / k);
      out.offUpDeg = std::acos(std::min(1.0, dot3(n, up))) / FLOOR_DEG;
      out.inliers = in.size();
      return out;
  }

  // The floor in a still sweep: the plane with the most points within tolM, its up inside the search's cone and at
  // least 5 cm below the lidar, refined by least squares. Seeded, so one input gives one answer.
  [[nodiscard]] inline FloorFit fitFloor(const Vec<P3>& pts, const FloorSearch& s)
  {
      using namespace detail;
      if(pts.size() < 3)
      {
          return FloorFit();
      }
      const P3 up = unit3(s.up);
      const Float64 cosTol = std::cos(s.upTolDeg * FLOOR_DEG);
      const Size stride = std::max<Size>(1, pts.size() / SCORE_POINTS);
      std::mt19937 rng(s.seed);
      std::uniform_int_distribution<Size> pick(0, pts.size() - 1);
      P3 bestN = up;
      Float64 bestD = 0.0;
      Size bestIn = 0;
      for(UInt32 t = 0; t < s.tries; ++t)
      {
          const P3& a = pts[pick(rng)];
          const P3& b = pts[pick(rng)];
          const P3& c = pts[pick(rng)];
          P3 n = cross3(sub3(b, a), sub3(c, a));
          if(dot3(n, n) < 1e-12)
          {
              continue;
          }
          n = unit3(n);
          n = dot3(n, up) < 0.0 ? P3{ -n[0], -n[1], -n[2] } : n;
          const Float64 d = -dot3(n, a);
          if(dot3(n, up) < cosTol || d < 0.05)
          {
              continue;
          }
          Size in = 0;
          for(Size i = 0; i < pts.size(); i += stride)
          {
              in += std::fabs(dot3(n, pts[i]) + d) < s.tolM ? 1u : 0u;
          }
          if(in > bestIn)
          {
              bestIn = in;
              bestN = n;
              bestD = d;
          }
      }
      return bestIn < 3 ? FloorFit() : refineFloor(pts, Plane{ bestN, bestD }, s.tolM, up);
  }

  // The pitch and roll a still IMU's mean acceleration (+g up) says the lidar has, in degrees.
  [[nodiscard]] inline P2 tiltOf(const P3& meanAccel)
  {
      using namespace detail;
      const P3 u = unit3(meanAccel);
      return { std::asin(-u[0]) / FLOOR_DEG, std::atan2(u[1], u[2]) / FLOOR_DEG };
  }

  // The floor and gravity side by side. A disagreement is an IMU mounted off the lidar's axes, a floor that is not
  // level, or a lidar that moved during the sample.
  inline constexpr Float64 MOUNT_AGREES_DEG = 2.0;

  struct MountCheck
  {
      FloorFit floor;
      P2 imuTiltDeg = { 0.0, 0.0 };
      Float64 disagreeDeg = 0.0;   // the floor's up against gravity
      Bool agrees = false;
      Size points = 0;
      Str words;                   // never empty: the numbers, or why there are none
  };

  // The floor searched about gravity (meanAccel, +g up), from at least minPoints points.
  [[nodiscard]] inline MountCheck checkMount(
      const Vec<P3>& pts,
      const P3& meanAccel,
      Size minPoints = 1000,
      Float64 agreeDeg = MOUNT_AGREES_DEG
  )
  {
      using namespace detail;
      MountCheck out;
      out.points = pts.size();
      if(dot3(meanAccel, meanAccel) < 1e-12)
      {
          out.words = "no IMU sample: gravity is unknown, so the floor is not searched";
          return out;
      }
      if(pts.size() < minPoints)
      {
          out.words = "too few points: " + std::to_string(pts.size()) + " of the " + std::to_string(minPoints)
                      + " a fit needs";
          return out;
      }
      out.imuTiltDeg = tiltOf(meanAccel);
      FloorSearch s;
      s.up = meanAccel;
      out.floor = fitFloor(pts, s);
      Array<Char, 256> t = {};
      if(!out.floor.ok)
      {
          std::snprintf(
              t.data(),
              t.size(),
              "no floor within %.0f deg of gravity (pitch %.1f deg, roll %.1f deg) in %zu points",
              s.upTolDeg,
              out.imuTiltDeg[0],
              out.imuTiltDeg[1],
              pts.size()
          );
          out.words = t.data();
          return out;
      }
      const FloorFit& f = out.floor;
      out.disagreeDeg = f.offUpDeg;
      out.agrees = f.offUpDeg <= agreeDeg;
      std::snprintf(
          t.data(),
          t.size(),
          "%s, floor %.3f m below, pitch %.1f deg, roll %.1f deg, rms %.0f mm, %zu of %zu points; gravity %s by %.1f deg "
          "(pitch %.1f deg, roll %.1f deg)",
          out.agrees ? "ok" : "DISAGREES",
          f.heightM,
          f.pitchDeg,
          f.rollDeg,
          f.rmsM * 1000.0,
          f.inliers,
          pts.size(),
          out.agrees ? "agrees" : "is off",
          f.offUpDeg,
          out.imuTiltDeg[0],
          out.imuTiltDeg[1]
      );
      out.words = t.data();
      return out;
  }

  // Points and IMU samples gathered from datagrams while the lidar stands still: points minM..maxM out, the
  // acceleration summed.
  class FloorSampler
  {
  public:
      Float64 minM = 0.25;
      Float64 maxM = 1.5;

      Void add(const UInt8* bytes, Size len)
      {
          eachPacket(bytes, len, [&](const UInt8* p, Size n) {
              Imu u;
              if(readImu(p, n, u))
              {
                  accel = { accel[0] + u.accel[0], accel[1] + u.accel[1], accel[2] + u.accel[2] };
                  ++imu;
                  return;
              }
              if(readPoints(p, n, dec))
              {
                  for(Size i = 0; i < dec.kept; ++i)
                  {
                      const Point& q = dec.points[i];
                      if(q.rangeM >= minM && q.rangeM <= maxM)
                      {
                          pts.push_back({ q.x, q.y, q.z });
                      }
                  }
              }
          });
      }

      [[nodiscard]] const Vec<P3>& points() const
      {
          return pts;
      }

      [[nodiscard]] Size imuSamples() const
      {
          return imu;
      }

      // The mean acceleration, or zero with no sample.
      [[nodiscard]] P3 meanAccel() const
      {
          if(imu == 0u)
          {
              return { 0.0, 0.0, 0.0 };
          }
          const Float64 k = static_cast<Float64>(imu);
          return { accel[0] / k, accel[1] / k, accel[2] / k };
      }

      [[nodiscard]] MountCheck check(Size minPoints = 1000, Float64 agreeDeg = MOUNT_AGREES_DEG) const
      {
          return checkMount(pts, meanAccel(), minPoints, agreeDeg);
      }

      Void clear()
      {
          pts.clear();
          accel = { 0.0, 0.0, 0.0 };
          imu = 0;
      }

  private:
      Vec<P3> pts;
      P3 accel = { 0.0, 0.0, 0.0 };
      Size imu = 0;
      Decoded dec;
  };
}
