// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#include "testkit.hxx"

#include "openl2_floor.hxx"

#include <cmath>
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
    testMountCheck();
    testSampler();
    return testkit::finish();
}
