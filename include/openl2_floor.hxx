// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

// The mount from the floor: a plane fitted to a still lidar's sweep gives its height, pitch and roll, and the IMU's
// gravity should agree with the plane's up. Frames are the lidar's; +pitch is nose down, roll is about +X.
#pragma once

#include "openl2.hxx"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>

#if defined(__AVX2__)
#include <immintrin.h>
#elif defined(__SSE2__) || defined(_M_X64)
#include <emmintrin.h>
#elif defined(__ARM_NEON) || defined(__aarch64__)
#include <arm_neon.h>
#endif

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

    // Points as three columns, every stride-th of them, so a plane's distance runs several points a step.
    struct Columns
    {
        Vec<Float64> x;
        Vec<Float64> y;
        Vec<Float64> z;
    };

    [[nodiscard]] inline Columns columnsOf(const Vec<P3>& pts, Size stride)
    {
        Columns c;
        const Size n = pts.empty() ? 0 : (pts.size() - 1) / stride + 1;
        c.x.reserve(n);
        c.y.reserve(n);
        c.z.reserve(n);
        for(Size i = 0; i < pts.size(); i += stride)
        {
            c.x.push_back(pts[i][0]);
            c.y.push_back(pts[i][1]);
            c.z.push_back(pts[i][2]);
        }
        return c;
    }

    // How many points from `from` on lie strictly within tol of n.p + d = 0, one at a time: the reference. A NaN
    // point is within nothing.
    [[nodiscard]] inline Size countNearScalar(const Columns& c, const P3& n, Float64 d, Float64 tol, Size from = 0)
    {
        Size in = 0;
        for(Size i = from; i < c.x.size(); ++i)
        {
            const Float64 e = n[0] * c.x[i] + n[1] * c.y[i] + n[2] * c.z[i] + d;
            in += std::fabs(e) < tol ? 1u : 0u;
        }
        return in;
    }

    // The same count several points a step (AVX2, SSE2 or NEON, whichever the build targets), each lane doing the
    // reference's operations in its order, so the count is the reference's exactly. That holds while the build does
    // not contract a * b + c into a fused multiply-add (-ffp-contract=off), which would change the reference alone.
    [[nodiscard]] inline Size countNear(const Columns& c, const P3& n, Float64 d, Float64 tol)
    {
        const Size len = c.x.size();
        const Float64* xs = c.x.data();
        const Float64* ys = c.y.data();
        const Float64* zs = c.z.data();
        Size i = 0;
        Size in = 0;
#if defined(__AVX2__)
        const __m256d n0 = _mm256_set1_pd(n[0]);
        const __m256d n1 = _mm256_set1_pd(n[1]);
        const __m256d n2 = _mm256_set1_pd(n[2]);
        const __m256d dv = _mm256_set1_pd(d);
        const __m256d tv = _mm256_set1_pd(tol);
        const __m256d sign = _mm256_set1_pd(-0.0);
        // A lane inside is all ones, minus one as an integer: the count stays in lanes until the end.
        __m256i acc = _mm256_setzero_si256();
        for(; i + 4 <= len; i += 4)
        {
            const __m256d e = _mm256_add_pd(
                _mm256_add_pd(
                    _mm256_add_pd(_mm256_mul_pd(n0, _mm256_loadu_pd(xs + i)), _mm256_mul_pd(n1, _mm256_loadu_pd(ys + i))),
                    _mm256_mul_pd(n2, _mm256_loadu_pd(zs + i))
                ),
                dv
            );
            const __m256d inside = _mm256_cmp_pd(_mm256_andnot_pd(sign, e), tv, _CMP_LT_OQ);
            acc = _mm256_sub_epi64(acc, _mm256_castpd_si256(inside));
        }
        Array<Int64, 4> lanes = {};
        _mm256_storeu_si256(reinterpret_cast<__m256i*>(lanes.data()), acc);
        in += static_cast<Size>(lanes[0] + lanes[1] + lanes[2] + lanes[3]);
#elif defined(__SSE2__) || defined(_M_X64)
        const __m128d n0 = _mm_set1_pd(n[0]);
        const __m128d n1 = _mm_set1_pd(n[1]);
        const __m128d n2 = _mm_set1_pd(n[2]);
        const __m128d dv = _mm_set1_pd(d);
        const __m128d tv = _mm_set1_pd(tol);
        const __m128d sign = _mm_set1_pd(-0.0);
        __m128i acc = _mm_setzero_si128();
        for(; i + 2 <= len; i += 2)
        {
            const __m128d e = _mm_add_pd(
                _mm_add_pd(_mm_add_pd(_mm_mul_pd(n0, _mm_loadu_pd(xs + i)), _mm_mul_pd(n1, _mm_loadu_pd(ys + i))), _mm_mul_pd(n2, _mm_loadu_pd(zs + i))),
                dv
            );
            const __m128d inside = _mm_cmplt_pd(_mm_andnot_pd(sign, e), tv);
            acc = _mm_sub_epi64(acc, _mm_castpd_si128(inside));
        }
        Array<Int64, 2> lanes = {};
        _mm_storeu_si128(reinterpret_cast<__m128i*>(lanes.data()), acc);
        in += static_cast<Size>(lanes[0] + lanes[1]);
#elif defined(__ARM_NEON) || defined(__aarch64__)
        const float64x2_t n0 = vdupq_n_f64(n[0]);
        const float64x2_t n1 = vdupq_n_f64(n[1]);
        const float64x2_t n2 = vdupq_n_f64(n[2]);
        const float64x2_t dv = vdupq_n_f64(d);
        const float64x2_t tv = vdupq_n_f64(tol);
        // A lane inside is all ones, minus one as an integer: the count stays in lanes until the end.
        uint64x2_t acc = vdupq_n_u64(0);
        for(; i + 2 <= len; i += 2)
        {
            const float64x2_t e = vaddq_f64(
                vaddq_f64(vaddq_f64(vmulq_f64(n0, vld1q_f64(xs + i)), vmulq_f64(n1, vld1q_f64(ys + i))), vmulq_f64(n2, vld1q_f64(zs + i))),
                dv
            );
            acc = vsubq_u64(acc, vcltq_f64(vabsq_f64(e), tv));
        }
        in += static_cast<Size>(vgetq_lane_u64(acc, 0) + vgetq_lane_u64(acc, 1));
#endif
        return in + countNearScalar(c, n, d, tol, i);
    }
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

  namespace detail
  {
    using M3 = Array<Array<Float64, 3>, 3>;

    // The axis of a diagonal matrix's smallest entry, the first on a tie.
    [[nodiscard]] inline P3 diagonalAxis(const M3& m)
    {
        Size best = 0;
        for(Size i = 1; i < 3; ++i)
        {
            best = m[i][i] < m[best][best] ? i : best;
        }
        P3 out = { 0.0, 0.0, 0.0 };
        out[best] = 1.0;
        return out;
    }

    // Jacobi rotations until the off-diagonal is gone: slow but sure for any symmetric input, so the closed form
    // hands it the rare matrix whose two smallest eigenvalues nearly coincide.
    [[nodiscard]] inline P3 jacobiAxis(M3 m)
    {
        M3 v = { { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } } };
        for(Int32 sweep = 0; sweep < 50 && (m[0][1] != 0.0 || m[0][2] != 0.0 || m[1][2] != 0.0); ++sweep)
        {
            for(Size p = 0; p < 2; ++p)
            {
                for(Size q = p + 1; q < 3; ++q)
                {
                    if(m[p][q] == 0.0)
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
        const P3 at = diagonalAxis(m);
        const Size best = at[0] == 1.0 ? 0 : (at[1] == 1.0 ? 1 : 2);
        return unit3({ v[0][best], v[1][best], v[2][best] });
    }

    // The null vector of a - l I: the longest of its rows crossed pairwise, and how sharp it is, that length over
    // the longest row's squared (about the gap to the next eigenvalue over the gap to the far one; 0 when l is a
    // repeated eigenvalue and the null space is a plane).
    struct NullVec
    {
        P3 v = { 0.0, 0.0, 1.0 };
        Float64 sharp = 0.0;
    };

    [[nodiscard]] inline NullVec nullOf(const M3& a, Float64 l)
    {
        const Array<P3, 3> r = { P3{ a[0][0] - l, a[0][1], a[0][2] }, P3{ a[1][0], a[1][1] - l, a[1][2] },
                                 P3{ a[2][0], a[2][1], a[2][2] - l } };
        const Array<P3, 3> c = { cross3(r[0], r[1]), cross3(r[0], r[2]), cross3(r[1], r[2]) };
        Size best = 0;
        Float64 most = dot3(c[0], c[0]);
        for(Size i = 1; i < 3; ++i)
        {
            const Float64 n = dot3(c[i], c[i]);
            best = n > most ? i : best;
            most = std::max(most, n);
        }
        const Float64 row = std::max({ dot3(r[0], r[0]), dot3(r[1], r[1]), dot3(r[2], r[2]) });
        NullVec out;
        if(!(most > 0.0) || !(row > 0.0))
        {
            return out;
        }
        const Float64 len = std::sqrt(most);
        out.v = { c[best][0] / len, c[best][1] / len, c[best][2] / len };
        out.sharp = len / row;
        return out;
    }

    // Below this sharpness the two smallest eigenvalues are too close for a cross product to pick their axis.
    inline constexpr Float64 AXIS_SHARP_MIN = 1e-6;
  }

  // The eigenvector of a symmetric 3x3's smallest eigenvalue, in closed form: the eigenvalue from the characteristic
  // cubic's trigonometric roots, its axis as the null vector of A - l I, then one Rayleigh step (the quotient's error
  // is the square of the axis's) and the null vector again. Any scale: the matrix is divided by its largest entry
  // first. A matrix whose two smallest eigenvalues nearly coincide goes to Jacobi; one with a NaN has no axis.
  [[nodiscard]] inline P3 smallestAxis(const Array<Array<Float64, 3>, 3>& m)
  {
      using namespace detail;
      Float64 scale = 0.0;
      Bool finite = true;
      for(const auto& row : m)
      {
          for(const Float64 x : row)
          {
              finite = finite && std::isfinite(x);
              scale = std::max(scale, std::fabs(x));
          }
      }
      if(!finite)
      {
          const Float64 nan = std::numeric_limits<Float64>::quiet_NaN();
          return { nan, nan, nan };
      }
      if(scale == 0.0)
      {
          return { 1.0, 0.0, 0.0 };
      }
      M3 a = {};
      for(Size i = 0; i < 3; ++i)
      {
          for(Size j = 0; j < 3; ++j)
          {
              a[i][j] = m[i][j] / scale;
          }
      }
      const Float64 p1 = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
      if(p1 == 0.0)
      {
          return diagonalAxis(a);
      }
      const Float64 q = (a[0][0] + a[1][1] + a[2][2]) / 3.0;
      const Float64 b0 = a[0][0] - q;
      const Float64 b1 = a[1][1] - q;
      const Float64 b2 = a[2][2] - q;
      const Float64 p = std::sqrt((b0 * b0 + b1 * b1 + b2 * b2 + 2.0 * p1) / 6.0);
      const Float64 det = b0 * (b1 * b2 - a[1][2] * a[1][2]) - a[0][1] * (a[0][1] * b2 - a[1][2] * a[0][2])
                          + a[0][2] * (a[0][1] * a[1][2] - b1 * a[0][2]);
      const Float64 r = std::clamp(det / (2.0 * p * p * p), -1.0, 1.0);
      const Float64 phi = std::acos(r) / 3.0;
      const Float64 largest = q + 2.0 * p * std::cos(phi);
      const Float64 smallest = q + 2.0 * p * std::cos(phi + 2.0 * 3.14159265358979323846 / 3.0);
      if(!(largest - smallest > AXIS_SHARP_MIN))
      {
          return jacobiAxis(a);
      }
      const NullVec first = nullOf(a, smallest);
      if(!(first.sharp > AXIS_SHARP_MIN))
      {
          return jacobiAxis(a);
      }
      const P3& v = first.v;
      const Float64 l = dot3(v, { dot3(a[0], v), dot3(a[1], v), dot3(a[2], v) });
      const NullVec second = nullOf(a, l);
      return second.sharp > AXIS_SHARP_MIN ? second.v : v;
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
      const Columns scored = columnsOf(pts, stride);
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
          const Size in = countNear(scored, n, d, s.tolM);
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
