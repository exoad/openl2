// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#include "testkit.hxx"

#include "openl2_health.hxx"

using namespace openl2;
using testkit::check;
using testkit::checkSays;

namespace
{
  [[nodiscard]] Sweep settled()
  {
      Sweep s;
      s.downRotationUs = 229000;
      s.upRotationUs = 4632;
      s.dirty = 1.2f;
      s.apdVoltageV = 151.2f;
      s.laserVoltageV = 49.8f;
      s.apdTempC = 40.0f;
      s.imuTempC = 41.0f;
      return s;
  }

  constexpr CharSeq SETTLED_VALUES = "down 229 ms, up 4632 us, dirty 1.2 %, apd 151.2 V, laser 49.8 V, apd 40 C, imu 41 C";

  Void reseal(Vec<UInt8>& p)
  {
      writeU32(p.data() + p.size() - TAIL_BYTES, crc32(p.data() + HEADER_BYTES, p.size() - HEADER_BYTES - TAIL_BYTES));
  }

  [[nodiscard]] Vec<UInt8> firstOfType(const Vec<Vec<UInt8>>& grams, UInt32 type)
  {
      Vec<UInt8> out;
      for(const Vec<UInt8>& g : grams)
      {
          eachPacket(g.data(), g.size(), [&](const UInt8* p, Size n) {
              if(out.empty() && readU32(p + 4) == type)
              {
                  out.assign(p, p + n);
              }
          });
      }
      return out;
  }

  Void testInsideAbsences()
  {
      std::printf("-- the inside state says every absence --\n");
      Inside in;
      checkSays(in.words(0.0), "no point packet yet", "before any packet: none yet");
      check(in.silentS(5.0) < 0.0, "  and silentS says never, not a silence");
      check(in.alarms(5.0).empty(), "  nothing is judged");
      Float64 v = 0.0;
      check(!in.value(Field::FIELD_DOWN, v), "  no value is made up");

      Sweep spin = settled();
      spin.downRotationUs = 0;
      in.sweep(spin, 1.0);
      Sweep dirty = settled();
      dirty.dirty = 100.0f;
      dirty.downRotationUs = 120000;
      in.sweep(dirty, 1.1);
      checkSays(
          in.words(1.2),
          "spinning up (2 packets, bands wait for the motor)",
          "a turn of 0, or dirty 100 off the band: spin-up, not a fault"
      );
      check(in.spinUpPackets() == 2 && in.settledPackets() == 0, "  counted as spin-up");

      in.sweep(settled(), 2.0);
      checkSays(in.words(2.1), Str("ok, ") + SETTLED_VALUES, "a settled packet reads ok, every value in its unit");
      checkSays(in.words(9.5), "SILENT, no point packet for 7 s", "7.5 s later: silent, said in whole seconds");
      check(in.alarms(9.5).empty(), "  a stale value is not judged");

      in.begin();
      checkSays(in.words(9.6), "no point packet yet", "begin(): the old run's values are forgotten");
  }

  Void testInsideCoveredDome()
  {
      std::printf("\n-- a covered dome reads dirty 100 at its normal turn: a fault --\n");
      Inside in;
      Sweep s = settled();
      s.dirty = 100.0f;
      in.sweep(s, 1.0);
      check(in.settledPackets() == 1, "settled, not spin-up");
      checkSays(
          in.words(1.0),
          "ALARM dirty 100.0 % (band 0.0 % to 40.0 %) | down 229 ms, up 4632 us, dirty 100.0 %, apd 151.2 V, laser 49.8 V, apd 40 C, imu 41 C",
          "the alarm says the value and the band"
      );
  }

  Void testInsideBands()
  {
      std::printf("\n-- the bands --\n");
      Inside in;
      Sweep s = settled();
      s.downRotationUs = 305000;
      in.sweep(s, 1.0);
      const Vec<Alarm> a = in.alarms(1.0);
      check(a.size() == 1 && a[0].field == Field::FIELD_DOWN, "a slow turn alarms on down alone");
      checkSays(a.empty() ? Str() : a[0].words, "down 305 ms (band 205 ms to 255 ms)", "  in words");

      Inside apd;
      Sweep high = settled();
      high.apdVoltageV = 160.0f;
      apd.sweep(high, 1.0);
      const Vec<Alarm> b = apd.alarms(1.0);
      check(b.size() == 1 && b[0].field == Field::FIELD_APD_V, "an APD bias off its temperature's line alarms");
      checkSays(
          b.empty() ? Str() : b[0].words,
          "apd 160.0 V is 8.8 V above the 151.2 V its 40 C gives (tolerance 3 V)",
          "  in words, with the line's value"
      );
      check(std::fabs(apdVoltsAt(49.0) - 165.3) < 0.1, "the line: 165.3 V at 49 C");

      Bands narrow;
      narrow.down = Band{ 225000.0, 226000.0 };
      Inside mine(narrow);
      mine.sweep(settled(), 1.0);
      check(mine.alarms(1.0).size() == 1, "a band of the caller's own is the one judged");
      check(Inside().alarms(1.0).empty(), "  the defaults are untouched");

      Inside off;
      Sweep noImu = settled();
      noImu.imuTempC = 0.0f;
      off.sweep(noImu, 1.0);
      Float64 v = 0.0;
      check(!off.value(Field::FIELD_IMU_C, v), "an IMU temperature of exactly 0 is the IMU off, no reading");
  }

  Void testInsideRate()
  {
      std::printf("\n-- the packet rate --\n");
      Inside in;
      for(Int32 k = 0; k <= 300; ++k)
      {
          in.sweep(settled(), 1.0 + k / 216.0);
      }
      Float64 hz = 0.0;
      check(in.value(Field::FIELD_RATE, hz) && std::fabs(hz - 216.0) < 0.5, "216 packets a second read as 216");
      checkSays(
          in.words(2.4),
          Str("ok, ") + SETTLED_VALUES + ", 216 pkt/s",
          "and said last"
      );
  }

  Void testWarmup()
  {
      std::printf("\n-- warm-up at the APD --\n");
      Inside none;
      checkSays(none.warmupWords(0.0), "no point packet yet", "before any packet: none yet");
      check(!none.warm(45.0), "  not warm");

      Inside spin;
      Sweep starting = settled();
      starting.downRotationUs = 0;
      spin.sweep(starting, 1.0);
      checkSays(spin.warmupWords(1.0), "no apd temperature yet", "spin-up: no APD reading yet");

      Inside cold;
      Sweep cool = settled();
      cool.apdTempC = 40.0f;
      cold.sweep(cool, 1.0);
      checkSays(cold.warmupWords(1.0), "warming up, apd 40.0 C of 45.0 C (5.0 C to go)", "40 C is 5 to go");
      check(!cold.warm(45.0), "  not warm at 45");
      check(cold.warm(40.0), "  warm for a 40 C target");
      checkSays(cold.warmupWords(9.0), "SILENT, no point packet for 8 s", "  a stale reading is not called warm");

      Inside hot;
      Sweep good = settled();
      good.apdTempC = 45.2f;
      hot.sweep(good, 1.0);
      check(hot.warm(45.0), "45.2 C reaches 45");
      checkSays(hot.warmupWords(1.0), "warm, apd 45.2 C (target 45.0 C)", "  said");
      checkSays(hot.warmupWords(1.0, 46.0), "warming up, apd 45.2 C of 46.0 C (0.8 C to go)",
                "  a caller's target is the one used");
  }

  Void testReadSweep(const Vec<Vec<UInt8>>& grams)
  {
      std::printf("\n-- a point packet's header without its points --\n");
      Vec<UInt8> p = firstOfType(grams, TYPE_POINT);
      check(!p.empty(), "the capture has a point packet");
      Sweep s;
      Kind why = Kind::KIND_IMU;
      check(readSweep(p.data(), p.size(), s, &why), "it reads");
      Sweep viaSpan;
      check(readSweep(ByteSpan(p), viaSpan) && viaSpan.seq == s.seq, "  and through a std::span");
      Decoded full;
      check(readPoints(p.data(), p.size(), full), "  as readPoints does");
      check(s.seq == full.sweep.seq && s.downRotationUs == full.sweep.downRotationUs, "  to the same header");
      check(s.pointNum == full.sweep.pointNum && s.apdTempC == full.sweep.apdTempC, "  every field");

      Vec<UInt8> flipped = p;
      flipped[HEADER_BYTES + 200] ^= 0x10u;
      check(!readSweep(flipped.data(), flipped.size(), s, &why) && why == Kind::KIND_POINT_CRC, "a flipped byte: crc");
      check(!readSweep(p.data(), p.size() - 1, s, &why) && why == Kind::KIND_POINT_SHAPE, "a short packet: shape");
      Vec<UInt8> many = p;
      writeU32(many.data() + HEADER_BYTES + 116, 301);
      reseal(many);
      check(!readSweep(many.data(), many.size(), s, &why) && why == Kind::KIND_POINT_SHAPE, "301 slots of 300: shape");
      check(!readSweep(flipped.data(), flipped.size(), s), "  and refused with no why asked for");
  }

  [[nodiscard]] Vec<UInt8> point2D(UInt32 seq)
  {
      Vec<UInt8> p(POINT_2D_PACKET_BYTES, 0);
      for(Size i = 0; i < MAGIC.size(); ++i)
      {
          p[i] = MAGIC[i];
      }
      writeU32(p.data() + 4, TYPE_POINT_2D);
      writeU32(p.data() + 8, static_cast<UInt32>(POINT_2D_PACKET_BYTES));
      writeU32(p.data() + HEADER_BYTES, seq);
      writeU32(p.data() + HEADER_BYTES + 20, 229000);
      writeU32(p.data() + HEADER_BYTES + 108, 1800);
      p[p.size() - 2] = TAIL[0];
      p[p.size() - 1] = TAIL[1];
      reseal(p);
      return p;
  }

  Void testReadSweep2D()
  {
      std::printf("\n-- a 2D packet's header --\n");
      Vec<UInt8> p = point2D(9);
      Sweep s;
      check(readSweep(p.data(), p.size(), s) && s.seq == 9 && s.pointNum == 1800, "reads, all 1800 slots");
      check(s.downRotationUs == 229000 && s.hAngleStepRad == 0.0f, "  no horizontal angles");
      writeU32(p.data() + HEADER_BYTES + 108, 1801);
      reseal(p);
      Kind why = Kind::KIND_IMU;
      check(!readSweep(p.data(), p.size(), s, &why) && why == Kind::KIND_POINT_SHAPE, "1801 slots: shape");
  }

  Void testHealthReal(const Vec<Vec<UInt8>>& grams)
  {
      std::printf("\n-- stream health over the real capture --\n");
      Health h;
      Size sweeps = 0;
      Float64 at = 100.0;
      for(const Vec<UInt8>& g : grams)
      {
          h.datagram(g.data(), g.size(), at, [&](const Sweep&) { ++sweeps; });
          at += 0.002;
      }
      check(sweeps == 110 && h.pointPackets() == 110, "110 point packets, each handed on");
      check(h.imuPackets() == 125, "125 IMU packets");
      check(h.badTotal() == 0 && h.imuGaps() == 0 && h.staleStamps() == 0, "nothing bad, no gap, no stale stamp");
      checkSays(h.words(at), "ok, 110 point and 125 IMU packets", "said");
      checkSays(h.badWords(), "", "  with no bad words");
  }

  Void testHealthFaults(const Vec<Vec<UInt8>>& grams)
  {
      std::printf("\n-- stream health says why --\n");
      Health none;
      checkSays(none.words(3.0), "no packet yet", "before any packet: none yet");
      check(none.silentS(3.0) < 0.0, "  not a silence");

      Vec<UInt8> point = firstOfType(grams, TYPE_POINT);
      Vec<UInt8> imu = firstOfType(grams, TYPE_IMU);
      Health h;
      h.datagram(point.data(), point.size(), 1.0);
      Vec<UInt8> bad = point;
      bad[HEADER_BYTES + 300] ^= 0x01u;
      h.datagram(bad.data(), bad.size(), 1.01);
      check(h.bad(Kind::KIND_POINT_CRC) == 1 && h.pointPackets() == 1, "a corrupt point packet: point crc, not taken");
      checkSays(
          h.words(1.02),
          "FAULTS, 1 point and 0 IMU packets: point crc 1",
          "the words name it"
      );

      Health stale;
      stale.datagram(point.data(), point.size(), 1.0);
      stale.datagram(point.data(), point.size(), 1.1);
      check(stale.staleStamps() == 1, "the same stamp twice: stale");
      checkSays(
          stale.words(1.2),
          "FAULTS, 2 point and 0 IMU packets: stale stamps 1 (the lidar's clock did not advance)",
          "  said with its meaning"
      );

      Health gaps;
      Vec<UInt8> a = imu;
      Vec<UInt8> b = imu;
      writeU32(b.data() + HEADER_BYTES, (readU32(a.data() + HEADER_BYTES) + 4u) % IMU_SEQ_MODULUS);
      writeU32(b.data() + HEADER_BYTES + 12, readU32(a.data() + HEADER_BYTES + 12) + 1000000u);
      reseal(b);
      gaps.datagram(a.data(), a.size(), 1.0);
      gaps.datagram(b.data(), b.size(), 1.01);
      check(gaps.imuGaps() == 1 && gaps.imuLost() == 3, "an IMU sequence step of 4: one gap, 3 lost");
      checkSays(
          gaps.words(1.02),
          "FAULTS, 0 point and 2 IMU packets: IMU sequence gaps 1 (3 lost)",
          "  said"
      );

      Health junk;
      const Array<UInt8, 5> garbage = { 1, 2, 3, 4, 5 };
      junk.datagram(garbage.data(), garbage.size(), 1.0);
      Vec<UInt8> tailed = point;
      tailed.push_back(7);
      junk.datagram(tailed.data(), tailed.size(), 1.1);
      Vec<UInt8> badImu = imu;
      badImu[HEADER_BYTES + 20] ^= 0x01u;
      junk.datagram(badImu.data(), badImu.size(), 1.2);
      check(junk.bad(Kind::KIND_NOT_A_PACKET) == 1, "a datagram that is no packet is counted");
      check(junk.bad(Kind::KIND_TRAILING) == 1, "bytes after the last packet are counted");
      check(junk.bad(Kind::KIND_IMU) == 1, "a corrupt IMU packet is counted");
      checkSays(junk.badWords(), "imu 1, trailing bytes 1, not a packet 1", "bad words in the kinds' order");

      checkSays(h.words(4.5), "SILENT, no packet for 3 s: point crc 1", "silent 3.5 s, the fault still said");
      h.reset();
      checkSays(h.words(5.0), "no packet yet", "reset() forgets all");
      check(kindName(Kind::KIND_UNKNOWN) == Str("unknown type"), "kind names");
  }
}

Int32 main()
{
    const Vec<Vec<UInt8>> grams = testkit::datagramsOf(testkit::readFixture("l2_turns.l2cap"));
    check(grams.size() == 230, "the capture's 230 datagrams");
    testInsideAbsences();
    testInsideCoveredDome();
    testInsideBands();
    testInsideRate();
    testWarmup();
    testReadSweep(grams);
    testReadSweep2D();
    testHealthReal(grams);
    testHealthFaults(grams);
    return testkit::finish();
}
