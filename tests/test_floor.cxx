// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#include "testkit.hxx"

#include "openl2_floor.hxx"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

using namespace openl2;
using testkit::check;
using testkit::checkSays;

namespace
{
  constexpr Float64 DEG = 3.14159265358979323846 / 180.0;

  // The floor's up in the lidar's frame for a lidar pitched (nose down +) and rolled by these.
  [[nodiscard]] P3 upFor(Float64 pitchDeg, Float64 rollDeg)
  {
      const Float64 p = pitchDeg * DEG;
      const Float64 r = rollDeg * DEG;
      return { -std::sin(p), std::sin(r) * std::cos(p), std::cos(r) * std::cos(p) };
  }

  // A floor heightM below a lidar so tilted, sampled over 3 m, with a wall and a box standing on it.
  [[nodiscard]] Vec<P3> room(Float64 heightM, Float64 pitchDeg, Float64 rollDeg, Float64 noiseM)
  {
      const P3 n = upFor(pitchDeg, rollDeg);
      const P3 ex = { n[2], 0.0, -n[0] };
      const P3 ey = { n[1] * ex[2] - n[2] * ex[1], n[2] * ex[0] - n[0] * ex[2], n[0] * ex[1] - n[1] * ex[0] };
      std::mt19937 rng(11);
      std::normal_distribution<Float64> noise(0.0, noiseM);
      std::uniform_real_distribution<Float64> span(-1.5, 1.5);
      Vec<P3> out;
      auto at = [&](Float64 u, Float64 v, Float64 h) {
          const Float64 e = noiseM > 0.0 ? noise(rng) : 0.0;
          out.push_back({ u * ex[0] + v * ey[0] + (h - heightM + e) * n[0],
                          u * ex[1] + v * ey[1] + (h - heightM + e) * n[1],
                          u * ex[2] + v * ey[2] + (h - heightM + e) * n[2] });
      };
      for(Int32 i = 0; i < 6000; ++i)
      {
          at(span(rng), span(rng), 0.0);
      }
      for(Int32 i = 0; i < 2500; ++i)
      {
          at(1.4, span(rng), (span(rng) + 1.5) * 0.4);
      }
      for(Int32 i = 0; i < 800; ++i)
      {
          at(0.6 + 0.1 * span(rng), -0.5 + 0.1 * span(rng), 0.2);
      }
      return out;
  }

  Void testFit()
  {
      std::printf("-- the floor fitted from a sweep --\n");
      const Vec<P3> pts = room(0.31, 8.0, -3.0, 0.004);
      FloorSearch s;
      s.up = upFor(6.0, -2.0);
      const FloorFit f = fitFloor(pts, s);
      check(f.ok, "found");
      check(std::fabs(f.heightM - 0.31) < 0.003, "its height, to 3 mm");
      check(std::fabs(f.pitchDeg - 8.0) < 0.2 && std::fabs(f.rollDeg + 3.0) < 0.2, "its pitch and roll, to 0.2 deg");
      check(f.rmsM < 0.006 && f.inliers > 5000 && f.inliers < 6900, "the floor's points, not the wall's");
      check(std::fabs(f.offUpDeg - 2.2) < 0.3, "how far it is from the up it was searched about");

      FloorSearch tight = s;
      tight.up = upFor(30.0, 0.0);
      tight.upTolDeg = 5.0;
      check(!fitFloor(pts, tight).ok || std::fabs(fitFloor(pts, tight).pitchDeg - 8.0) > 1.0, "never a plane outside the up's cone");
      check(!fitFloor(Vec<P3>{ { 0, 0, -1 }, { 1, 0, -1 } }, s).ok, "two points: no floor");
  }

  Void testAxisAndTilt()
  {
      std::printf("\n-- the smallest axis and the IMU's tilt --\n");
      const Array<Array<Float64, 3>, 3> m = { { { 4.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 9.0 } } };
      const P3 a = smallestAxis(m);
      check(std::fabs(std::fabs(a[1]) - 1.0) < 1e-9, "a diagonal's smallest is its own axis");
      const P2 t = tiltOf({ 9.8 * upFor(5.0, 2.0)[0], 9.8 * upFor(5.0, 2.0)[1], 9.8 * upFor(5.0, 2.0)[2] });
      check(std::fabs(t[0] - 5.0) < 1e-9 && std::fabs(t[1] - 2.0) < 1e-9, "gravity read as the pitch and roll the floor's are");
  }

  using M3 = Array<Array<Float64, 3>, 3>;

  // The reference the closed form is held to: Jacobi rotations to convergence, the eigenvalues ascending and the
  // smallest one's axis.
  struct Jacobi
  {
      P3 values = { 0.0, 0.0, 0.0 };
      P3 axis = { 0.0, 0.0, 1.0 };
  };

  [[nodiscard]] Jacobi jacobi(M3 m)
  {
      M3 v = { { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } } };
      for(Int32 sweep = 0; sweep < 50; ++sweep)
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
      Jacobi out;
      out.values = { m[0][0], m[1][1], m[2][2] };
      Size best = 0;
      for(Size i = 1; i < 3; ++i)
      {
          best = m[i][i] < m[best][best] ? i : best;
      }
      out.axis = { v[0][best], v[1][best], v[2][best] };
      std::sort(out.values.begin(), out.values.end());
      return out;
  }

  [[nodiscard]] Float64 normOf(const M3& m)
  {
      Float64 s = 0.0;
      for(const auto& row : m)
      {
          for(const Float64 x : row)
          {
              s += x * x;
          }
      }
      return std::sqrt(s);
  }

  // R diag(l) R^T for a random rotation R: a symmetric matrix with exactly these eigenvalues.
  [[nodiscard]] M3 withValues(const P3& l, std::mt19937& rng)
  {
      std::normal_distribution<Float64> g(0.0, 1.0);
      P3 a = { g(rng), g(rng), g(rng) };
      a = detail::unit3(a);
      P3 b = { g(rng), g(rng), g(rng) };
      const Float64 ab = detail::dot3(a, b);
      b = detail::unit3(detail::sub3(b, { a[0] * ab, a[1] * ab, a[2] * ab }));
      const P3 c = detail::cross3(a, b);
      const Array<P3, 3> r = { a, b, c };
      M3 m = {};
      for(Size i = 0; i < 3; ++i)
      {
          for(Size j = i; j < 3; ++j)
          {
              for(Size k = 0; k < 3; ++k)
              {
                  m[i][j] += r[k][i] * l[k] * r[k][j];
              }
              m[j][i] = m[i][j];
          }
      }
      return m;
  }

  // |A v - (v.Av) v| over |A|: how far v is from being an eigenvector, scaled so any matrix size reads alike.
  [[nodiscard]] Float64 residualOf(const M3& m, const P3& v)
  {
      const P3 av = { detail::dot3(m[0], v), detail::dot3(m[1], v), detail::dot3(m[2], v) };
      const Float64 l = detail::dot3(v, av);
      const P3 r = { av[0] - l * v[0], av[1] - l * v[1], av[2] - l * v[2] };
      const Float64 n = normOf(m);
      return std::sqrt(detail::dot3(r, r)) / (n > 0.0 ? n : 1.0);
  }

  // The smallest axis of every kind of symmetric 3x3, at every scale, against a Jacobi that skips only exact zeros.
  // Tolerances are scaled by |A|, as rounding is: 1e-12 |A| is about ten thousand ulps of the largest entry, far
  // inside what a floor's normal needs and far outside rounding noise. An axis is compared by direction only where
  // the two smallest eigenvalues are 1e-4 |A| apart, since a narrower gap leaves the axis itself ill-defined (there
  // its residual and its eigenvalue are held).
  Void testClosedFormAxis()
  {
      std::printf("\n-- the smallest axis in closed form, against Jacobi --\n");
      std::mt19937 rng(23);
      std::uniform_real_distribution<Float64> u(-1.0, 1.0);
      std::uniform_real_distribution<Float64> expo(-6.0, 6.0);
      Int32 badResidual = 0;
      Int32 badDirection = 0;
      Int32 notUnit = 0;
      Int32 notSmallest = 0;
      Int32 cases = 0;
      // The judging runs on the matrix divided by its largest entry, where 1e300 squared does not overflow; the
      // axis judged is the one the original gave.
      const auto judge = [&](const M3& original) {
          ++cases;
          const P3 a = smallestAxis(original);
          Float64 big = 0.0;
          for(const auto& row : original)
          {
              for(const Float64 x : row)
              {
                  big = std::max(big, std::fabs(x));
              }
          }
          M3 m = original;
          for(auto& row : m)
          {
              for(Float64& x : row)
              {
                  x = big > 0.0 ? x / big : x;
              }
          }
          const Jacobi j = jacobi(m);
          const Float64 n = std::max(normOf(m), 1e-300);
          badResidual += residualOf(m, a) <= 1e-12 ? 0 : 1;
          notUnit += std::fabs(detail::dot3(a, a) - 1.0) <= 1e-12 ? 0 : 1;
          const P3 av = { detail::dot3(m[0], a), detail::dot3(m[1], a), detail::dot3(m[2], a) };
          notSmallest += std::fabs(detail::dot3(a, av) - j.values[0]) <= 1e-12 * n ? 0 : 1;
          if(j.values[1] - j.values[0] > 1e-4 * n)
          {
              badDirection += std::fabs(detail::dot3(a, j.axis)) >= 1.0 - 1e-9 ? 0 : 1;
          }
      };
      for(Int32 i = 0; i < 3000; ++i)
      {
          M3 m = {};
          for(Size r = 0; r < 3; ++r)
          {
              for(Size c = r; c < 3; ++c)
              {
                  m[r][c] = u(rng);
                  m[c][r] = m[r][c];
              }
          }
          judge(m);
      }
      for(Int32 i = 0; i < 3000; ++i)
      {
          const Float64 s = std::pow(10.0, expo(rng));
          P3 l = { s * u(rng), s * u(rng), s * u(rng) };
          const Int32 kind = i % 6;
          l = kind == 1 ? P3{ l[0], l[0], l[2] } : kind == 2 ? P3{ l[0], l[2], l[2] } : kind == 3 ? P3{ l[0], l[0], l[0] } : l;
          l = kind == 4 ? P3{ s, s * 0.3, s * 1e-7 } : kind == 5 ? P3{ s, s * (1.0 + 1e-9), 0.0 } : l;
          judge(withValues(l, rng));
      }
      for(Int32 i = 0; i < 200; ++i)
      {
          // Floor-like scatter: a plane's points with millimeters of noise, summed as refineFloor sums them.
          const Vec<P3> pts = room(0.3, 10.0 * u(rng), 10.0 * u(rng), 0.002 + 0.01 * std::fabs(u(rng)));
          M3 m = {};
          for(Size k = 0; k < 6000; ++k)
          {
              for(Size r = 0; r < 3; ++r)
              {
                  for(Size c = 0; c < 3; ++c)
                  {
                      m[r][c] += pts[k][r] * pts[k][c];
                  }
              }
          }
          judge(m);
      }
      judge(M3{});
      judge(M3{ { { 2.0, 0.0, 0.0 }, { 0.0, 2.0, 0.0 }, { 0.0, 0.0, 2.0 } } });
      judge(M3{ { { 1.0, 1.0, 1.0 }, { 1.0, 1.0, 1.0 }, { 1.0, 1.0, 1.0 } } });
      judge(M3{ { { 1e-300, 0.0, 0.0 }, { 0.0, 3e-300, 1e-300 }, { 0.0, 1e-300, 2e-300 } } });
      judge(M3{ { { 1e300, 1e299, 0.0 }, { 1e299, 3e300, 0.0 }, { 0.0, 0.0, 2e300 } } });
      for(Int32 i = 0; i < 300; ++i)
      {
          // Tiny entries: a covariance in large units. Its axis is as defined as any other's.
          const Float64 s = std::pow(10.0, -12.0 - 6.0 * std::fabs(u(rng)));
          judge(withValues({ 2.0 * s, 4.0 * s, 5.0 * s }, rng));
      }
      std::printf("  %d matrices\n", cases);
      check(badResidual == 0, "every axis an eigenvector to 1e-12 |A|");
      check(notUnit == 0, "every axis of unit length");
      check(notSmallest == 0, "every axis's eigenvalue Jacobi's smallest to 1e-12 |A|, repeated ones included");
      check(badDirection == 0, "the same direction as Jacobi's wherever the axis is well defined");
      const M3 diag = { { { 4.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 1.0 } } };
      check(smallestAxis(diag) == P3{ 0.0, 1.0, 0.0 }, "a diagonal's tie goes to the first axis, as Jacobi's did");
      const Float64 nan = std::numeric_limits<Float64>::quiet_NaN();
      const P3 none = smallestAxis(M3{ { { 1.0, nan, 0.0 }, { nan, 1.0, 0.0 }, { 0.0, 0.0, 1.0 } } });
      check(!std::isfinite(none[0]) && !std::isfinite(none[1]) && !std::isfinite(none[2]), "a matrix with a NaN has no axis: NaN, never a plausible one");
  }

  // The RANSAC count several points a step against one at a time: an exact count, so equal, not near.
  Void testCountNear()
  {
      std::printf("\n-- the plane count, several points a step --\n");
      std::mt19937 rng(5);
      std::uniform_real_distribution<Float64> u(-2.0, 2.0);
      Int32 differ = 0;
      Int32 runs = 0;
      const auto both = [&](const Vec<P3>& pts, const P3& n, Float64 d, Float64 tol) {
          for(const Size stride : { Size{ 1 }, Size{ 3 } })
          {
              const detail::Columns c = detail::columnsOf(pts, stride);
              differ += detail::countNear(c, n, d, tol) == detail::countNearScalar(c, n, d, tol) ? 0 : 1;
              ++runs;
          }
      };
      for(Size len = 0; len < 40; ++len)
      {
          Vec<P3> pts;
          for(Size i = 0; i < len; ++i)
          {
              pts.push_back({ u(rng), u(rng), u(rng) * 0.01 - 0.3 });
          }
          both(pts, detail::unit3({ 0.01, -0.02, 1.0 }), 0.3, 0.015);
      }
      const Vec<P3> floor = room(0.31, 8.0, -3.0, 0.004);
      for(Int32 t = 0; t < 200; ++t)
      {
          both(floor, detail::unit3({ 0.2 * u(rng), 0.2 * u(rng), 1.0 }), 0.31 + 0.02 * u(rng), 0.015);
      }
      // NaN and infinite rows count as nowhere; a point exactly tol off is outside, as < says. The numbers are
      // binary fractions so "exactly" is exact.
      Vec<P3> odd = floor;
      odd.insert(odd.begin() + 5, { std::numeric_limits<Float64>::quiet_NaN(), 0.0, 0.0 });
      odd.insert(odd.begin() + 9, { 0.0, std::numeric_limits<Float64>::infinity(), 0.0 });
      odd.push_back({ 0.0, 0.0, -0.25 });
      odd.push_back({ 0.0, 0.0, -0.375 });
      odd.push_back({ 0.0, 0.0, -0.3125 });
      const detail::Columns c = detail::columnsOf(odd, 1);
      const P3 up = { 0.0, 0.0, 1.0 };
      const Size base = detail::countNearScalar(detail::columnsOf(floor, 1), up, 0.3125, 0.0625);
      check(detail::countNearScalar(c, up, 0.3125, 0.0625) == base + 1u && detail::countNear(c, up, 0.3125, 0.0625) == base + 1u,
            "NaN rows, infinite rows and points exactly at the tolerance count as outside, in both");
      std::printf("  %d counts compared\n", runs);
      check(differ == 0, "every count equal, every tail length from 0 to 39 points");
      check(detail::countNear(detail::columnsOf(Vec<P3>{}, 1), up, 0.0, 1.0) == 0u, "no points count none");
  }

  Void testMountCheck()
  {
      std::printf("\n-- the mount check: floor against gravity --\n");
      const Vec<P3> pts = room(0.31, 8.0, -3.0, 0.004);
      const P3 g = upFor(8.3, -3.1);
      const MountCheck ok = checkMount(pts, { 9.8 * g[0], 9.8 * g[1], 9.8 * g[2] }, 500);
      check(ok.floor.ok && ok.agrees, "a floor gravity agrees with");
      check(ok.disagreeDeg < 0.5, "  by under half a degree");
      check(ok.words.rfind("ok, floor 0.310 m below, pitch 8.0 deg, roll -3.0 deg", 0) == 0, "  said with its numbers");

      const P3 off = upFor(12.0, -3.0);
      const MountCheck bad = checkMount(pts, { 9.8 * off[0], 9.8 * off[1], 9.8 * off[2] }, 500);
      check(bad.floor.ok && !bad.agrees && std::fabs(bad.disagreeDeg - 4.0) < 0.4, "gravity 4 deg off the floor disagrees");
      check(bad.words.find("DISAGREES") != Str::npos, "  and says so");

      checkSays(
          checkMount(pts, { 0.0, 0.0, 0.0 }, 500).words,
          "no IMU sample: gravity is unknown, so the floor is not searched",
          "no IMU: said, not guessed"
      );
      checkSays(
          checkMount(Vec<P3>(pts.begin(), pts.begin() + 20), { 0.0, 0.0, 9.8 }, 500).words,
          "too few points: 20 of the 500 a fit needs",
          "too few points: said"
      );
  }

  Void testSampler()
  {
      std::printf("\n-- sampling a still lidar's datagrams --\n");
      const Vec<Vec<UInt8>> grams = testkit::datagramsOf(testkit::readFixture("l2_turns.l2cap"));
      FloorSampler fs;
      for(const Vec<UInt8>& g : grams)
      {
          fs.add(g.data(), g.size());
      }
      check(fs.imuSamples() == 125, "every IMU packet's acceleration");
      const P3 a = fs.meanAccel();
      const Float64 norm = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
      check(norm > 9.0 && norm < 11.0, "  whose mean is about one g");
      check(fs.points().size() > 1000, "the points within its range window");
      Bool inWindow = true;
      for(const P3& p : fs.points())
      {
          const Float64 r = std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
          inWindow = inWindow && r >= fs.minM - 0.05 && r <= fs.maxM + 0.05;
      }
      check(inWindow, "  and none outside it (the window is the L2's range, the offsets a few cm off |p|)");
      fs.clear();
      check(fs.points().empty() && fs.imuSamples() == 0, "clear() starts again");
  }
}

Int32 main()
{
    testFit();
    testAxisAndTilt();
    testClosedFormAxis();
    testCountNear();
    testMountCheck();
    testSampler();
    return testkit::finish();
}
