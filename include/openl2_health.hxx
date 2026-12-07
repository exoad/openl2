// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

// What the L2 says about itself, and whether its stream is whole. Pure: the caller's clock (any monotonic seconds),
// no socket. Every absence is said in words: no packet yet, a silence and its length, a motor still spinning up.
#pragma once

#include "openl2.hxx"

#include <cmath>
#include <cstdio>

namespace openl2
{
  // A band a settled reading must stay inside, inclusive.
  struct Band
  {
      Float64 lo = 0.0;
      Float64 hi = 0.0;
  };

  // The default bands, measured on two units at rest and driving. Wide on purpose: they name a stalling motor, a dirty
  // dome or an overheating unit, and do not flap on a healthy unit's wobble.
  inline constexpr Band DOWN_US = { 205000.0, 255000.0 };   // the slow turn, ~229 ms; a held dome reads 280 to 323
  inline constexpr Band UP_US = { 4400.0, 4900.0 };         // the fast mirror, ~4632 us
  inline constexpr Band DIRTY_PCT = { 0.0, 40.0 };          // the no-return share of a packet
  inline constexpr Band APD_V = { 100.0, 200.0 };           // a sanity band; the line below is the real check
  inline constexpr Band LASER_V = { 45.0, 55.0 };
  inline constexpr Band APD_C = { -10.0, 70.0 };
  inline constexpr Band IMU_C = { -10.0, 75.0 };
  inline constexpr Band RATE_HZ = { 150.0, 270.0 };         // point packets a second, ~216

  // The APD bias follows the APD's temperature on a line (141.8 V at 34 C, 165.3 V at 49 C), so a fixed band would
  // alarm on a cold healthy unit and miss a bad supply at the middle.
  inline constexpr Float64 APD_V_AT_REF = 151.2;
  inline constexpr Float64 APD_REF_C = 40.0;
  inline constexpr Float64 APD_V_PER_C = 1.567;
  inline constexpr Float64 APD_V_TOL = 3.0;

  // The L2's APD warms to about 45 C, its usual good working point; this is not a fault limit.
  inline constexpr Float64 WARM_C = 45.0;

  inline constexpr Float64 SILENT_S = 2.0;
  inline constexpr Float64 SPINUP_DIRTY_PCT = 100.0;   // the dirty index reads exactly this while the motor comes up
  inline constexpr Float64 SMOOTH_S = 1.0;
  inline constexpr Float64 PACKETS_PER_S = 216.0;
  inline constexpr Float64 RATE_WINDOW_S = 1.0;

  [[nodiscard]] constexpr Float64 apdVoltsAt(Float64 apdC)
  {
      return APD_V_AT_REF + APD_V_PER_C * (apdC - APD_REF_C);
  }

  enum class Field : UInt8
  {
      FIELD_DOWN,
      FIELD_UP,
      FIELD_DIRTY,
      FIELD_APD_V,
      FIELD_LASER_V,
      FIELD_APD_C,
      FIELD_IMU_C,
      FIELD_RATE
  };

  inline constexpr Size FIELDS = 8;

  struct Bands
  {
      Band down = DOWN_US;
      Band up = UP_US;
      Band dirty = DIRTY_PCT;
      Band apdV = APD_V;
      Band laserV = LASER_V;
      Band apdC = APD_C;
      Band imuC = IMU_C;
      Band rate = RATE_HZ;
      Float64 apdVTol = APD_V_TOL;

      [[nodiscard]] constexpr Band of(Field f) const
      {
          switch(f)
          {
          case Field::FIELD_DOWN:
              return down;
          case Field::FIELD_UP:
              return up;
          case Field::FIELD_DIRTY:
              return dirty;
          case Field::FIELD_APD_V:
              return apdV;
          case Field::FIELD_LASER_V:
              return laserV;
          case Field::FIELD_APD_C:
              return apdC;
          case Field::FIELD_IMU_C:
              return imuC;
          case Field::FIELD_RATE:
              return rate;
          }
          return Band{};
      }
  };

  [[nodiscard]] constexpr Band bandOf(Field f)
  {
      return Bands().of(f);
  }

  [[nodiscard]] constexpr CharSeq fieldName(Field f)
  {
      switch(f)
      {
      case Field::FIELD_DOWN:
          return "down";
      case Field::FIELD_UP:
          return "up";
      case Field::FIELD_DIRTY:
          return "dirty";
      case Field::FIELD_APD_V:
          return "apd V";
      case Field::FIELD_LASER_V:
          return "laser V";
      case Field::FIELD_APD_C:
          return "apd C";
      case Field::FIELD_IMU_C:
          return "imu C";
      case Field::FIELD_RATE:
          return "rate";
      }
      return "?";
  }

  struct Alarm
  {
      Field field = Field::FIELD_DOWN;
      Float64 value = 0.0;
      Str words;
  };

  // What went wrong with a packet or a datagram.
  enum class Kind : UInt8
  {
      KIND_POINT_CRC,
      KIND_POINT_SHAPE,    // not whole, or more slots than it holds
      KIND_IMU,            // checksum or shape
      KIND_UNKNOWN,        // a whole packet of a type the lidar is not known to send
      KIND_TRAILING,       // bytes after a datagram's last whole packet
      KIND_NOT_A_PACKET
  };

  inline constexpr Size KINDS = 6;

  [[nodiscard]] constexpr CharSeq kindName(Kind k)
  {
      switch(k)
      {
      case Kind::KIND_POINT_CRC:
          return "point crc";
      case Kind::KIND_POINT_SHAPE:
          return "point shape";
      case Kind::KIND_IMU:
          return "imu";
      case Kind::KIND_UNKNOWN:
          return "unknown type";
      case Kind::KIND_TRAILING:
          return "trailing bytes";
      case Kind::KIND_NOT_A_PACKET:
          return "not a packet";
      }
      return "?";
  }

  namespace detail
  {
    [[nodiscard]] inline Str num(Float64 v, Int32 decimals)
    {
        Array<Char, 48> buf = {};
        std::snprintf(buf.data(), buf.size(), "%.*f", decimals, v);
        return buf.data();
    }

    [[nodiscard]] inline Str say(Field f, Float64 v)
    {
        switch(f)
        {
        case Field::FIELD_DOWN:
            return num(v / 1000.0, 0) + " ms";
        case Field::FIELD_UP:
            return num(v, 0) + " us";
        case Field::FIELD_DIRTY:
            return num(v, 1) + " %";
        case Field::FIELD_APD_V:
        case Field::FIELD_LASER_V:
            return num(v, 1) + " V";
        case Field::FIELD_APD_C:
        case Field::FIELD_IMU_C:
            return num(v, 0) + " C";
        case Field::FIELD_RATE:
            return num(v, 0) + " pkt/s";
        }
        return "?";
    }

    [[nodiscard]] inline Str label(Field f)
    {
        switch(f)
        {
        case Field::FIELD_APD_V:
        case Field::FIELD_APD_C:
            return "apd";
        case Field::FIELD_LASER_V:
            return "laser";
        case Field::FIELD_IMU_C:
            return "imu";
        case Field::FIELD_RATE:
            return "";
        default:
            return fieldName(f);
        }
    }

    inline constexpr Array<Field, FIELDS> ORDER = { Field::FIELD_DOWN,    Field::FIELD_UP,    Field::FIELD_DIRTY,
                                                    Field::FIELD_APD_V,   Field::FIELD_LASER_V, Field::FIELD_APD_C,
                                                    Field::FIELD_IMU_C,   Field::FIELD_RATE };
  }

  // A whole point packet's header (3D or 2D) with no points decoded; false for anything else, with why when asked.
  [[nodiscard]] inline Bool readSweep(const UInt8* p, Size n, Sweep& out, Kind* why = nullptr)
  {
      auto fail = [&](Kind k) {
          if(why != nullptr)
          {
              *why = k;
          }
          return false;
      };
      Header h;
      if(!readHeader(p, n, h) || !tailClosed(p, n))
      {
          return fail(Kind::KIND_POINT_SHAPE);
      }
      const Bool d3 = h.type == TYPE_POINT && n == POINT_PACKET_BYTES;
      const Bool d2 = h.type == TYPE_POINT_2D && n == POINT_2D_PACKET_BYTES;
      if(!d3 && !d2)
      {
          return fail(Kind::KIND_POINT_SHAPE);
      }
      if(!dataCrcOk(p, n))
      {
          return fail(Kind::KIND_POINT_CRC);
      }
      const UInt8* d = p + HEADER_BYTES;
      Sweep s;
      readSweepHead(d, s);
      if(d3)
      {
          s.hAngleStartRad = readF32(d + 84);
          s.hAngleStepRad = readF32(d + 88);
          s.scanPeriodS = readF32(d + 92);
          s.rangeMinM = readF32(d + 96);
          s.rangeMaxM = readF32(d + 100);
          s.angleMinRad = readF32(d + 104);
          s.angleIncrementRad = readF32(d + 108);
          s.timeIncrementS = readF32(d + 112);
          s.pointNum = readU32(d + 116);
      }
      else
      {
          s.scanPeriodS = readF32(d + 84);
          s.rangeMinM = readF32(d + 88);
          s.rangeMaxM = readF32(d + 92);
          s.angleMinRad = readF32(d + 96);
          s.angleIncrementRad = readF32(d + 100);
          s.timeIncrementS = readF32(d + 104);
          s.pointNum = readU32(d + 108);
      }
      if(s.pointNum > (d3 ? POINTS_PER_PACKET : POINTS_2D_PER_PACKET))
      {
          return fail(Kind::KIND_POINT_SHAPE);
      }
      out = s;
      return true;
  }

  [[nodiscard]] inline Bool readSweep(ByteSpan bytes, Sweep& out, Kind* why = nullptr)
  {
      return readSweep(bytes.data(), bytes.size(), out, why);
  }

  // The inside state every point packet carries: motor periods, dirty index, voltages, temperatures, and the rate.
  // A reading is a running mean over about SMOOTH_S of settled packets; spin-up packets are counted, never judged.
  class Inside
  {
  public:
      Inside() = default;

      explicit Inside(const Bands& b) : bands(b)
      {
      }

      // A turn of 0, or a dirty index of 100 with the turn off its band, is the spin-up's. A covered dome also reads
      // dirty 100, but at its normal turn: that is a fault to say, not a spin-up.
      [[nodiscard]] static Bool spinningUp(const Sweep& s, const Band& down = DOWN_US)
      {
          const Float64 turn = static_cast<Float64>(s.downRotationUs);
          const Bool turnOk = s.downRotationUs != 0u && turn >= down.lo && turn <= down.hi;
          return s.downRotationUs == 0u || (static_cast<Float64>(s.dirty) >= SPINUP_DIRTY_PCT && !turnOk);
      }

      Void sweep(const Sweep& s, Float64 atS)
      {
          ++total;
          lastAtS = atS;
          if(spinningUp(s, bands.down))
          {
              ++spinUp;
              windowStartS = -1.0;
              return;
          }
          ++settled;
          note(Field::FIELD_DOWN, static_cast<Float64>(s.downRotationUs));
          note(Field::FIELD_UP, static_cast<Float64>(s.upRotationUs));
          note(Field::FIELD_DIRTY, static_cast<Float64>(s.dirty));
          note(Field::FIELD_APD_V, static_cast<Float64>(s.apdVoltageV));
          note(Field::FIELD_LASER_V, static_cast<Float64>(s.laserVoltageV));
          note(Field::FIELD_APD_C, static_cast<Float64>(s.apdTempC));
          // 0 exactly is the IMU off (the factory default), not a reading.
          if(s.imuTempC != 0.0f)
          {
              note(Field::FIELD_IMU_C, static_cast<Float64>(s.imuTempC));
          }
          rate(atS);
      }

      // A new run: the readings and the run's counts are forgotten, so an old run's silence is never this one's.
      Void begin()
      {
          settled = 0;
          spinUp = 0;
          lastAtS = -1.0;
          mean = {};
          have = {};
          windowStartS = -1.0;
          windowCount = 0;
      }

      [[nodiscard]] UInt64 packets() const
      {
          return total;
      }

      [[nodiscard]] UInt64 settledPackets() const
      {
          return settled;
      }

      [[nodiscard]] UInt64 spinUpPackets() const
      {
          return spinUp;
      }

      [[nodiscard]] Bool heard() const
      {
          return lastAtS >= 0.0;
      }

      [[nodiscard]] Bool value(Field f, Float64& out) const
      {
          const Size i = static_cast<Size>(f);
          if(!have[i])
          {
              return false;
          }
          out = mean[i];
          return true;
      }

      // Silent for how long at nowS: 0 when a packet came inside SILENT_S, -1 when none ever came.
      [[nodiscard]] Float64 silentS(Float64 nowS) const
      {
          if(lastAtS < 0.0)
          {
              return -1.0;
          }
          const Float64 quiet = nowS - lastAtS;
          return quiet > SILENT_S ? quiet : 0.0;
      }

      [[nodiscard]] Vec<Alarm> alarms(Float64 nowS) const
      {
          Vec<Alarm> out;
          if(silentS(nowS) != 0.0)
          {
              return out;
          }
          for(Field f : detail::ORDER)
          {
              Float64 v = 0.0;
              if(!value(f, v))
              {
                  continue;
              }
              const Band b = bands.of(f);
              if(v < b.lo || v > b.hi)
              {
                  const Str band = "band " + detail::say(f, b.lo) + " to " + detail::say(f, b.hi);
                  out.push_back(Alarm{ f, v, Str(fieldName(f)) + " " + detail::say(f, v) + " (" + band + ")" });
                  continue;
              }
              Float64 c = 0.0;
              if(f != Field::FIELD_APD_V || !value(Field::FIELD_APD_C, c))
              {
                  continue;
              }
              const Float64 want = apdVoltsAt(c);
              const Float64 off = std::fabs(v - want);
              if(off > bands.apdVTol)
              {
                  out.push_back(Alarm{ f, v,
                                       "apd " + detail::say(f, v) + " is " + detail::num(off, 1) + " V "
                                           + (v > want ? "above" : "below") + " the " + detail::num(want, 1)
                                           + " V its " + detail::num(c, 0) + " C gives (tolerance "
                                           + detail::num(bands.apdVTol, 0) + " V)" });
              }
          }
          return out;
      }

      // Never empty: "no point packet yet", "SILENT, no point packet for 7 s", "spinning up (N packets, ...)",
      // "ok, down 229 ms, up 4632 us, ..." or "ALARM down 305 ms (band 205 ms to 255 ms) | down 305 ms, ...".
      [[nodiscard]] Str words(Float64 nowS) const
      {
          const Float64 quiet = silentS(nowS);
          if(quiet < 0.0)
          {
              return "no point packet yet";
          }
          if(quiet > 0.0)
          {
              return "SILENT, no point packet for " + std::to_string(static_cast<Int64>(quiet)) + " s";
          }
          if(settled == 0u)
          {
              return "spinning up (" + std::to_string(spinUp) + " packets, bands wait for the motor)";
          }
          Str values;
          for(Field f : detail::ORDER)
          {
              Float64 v = 0.0;
              if(value(f, v))
              {
                  const Str lab = detail::label(f);
                  values += (values.empty() ? "" : ", ") + (lab.empty() ? Str() : lab + " ") + detail::say(f, v);
              }
          }
          const Vec<Alarm> a = alarms(nowS);
          if(a.empty())
          {
              return "ok, " + values;
          }
          Str why;
          for(const Alarm& x : a)
          {
              why += (why.empty() ? "" : "; ") + x.words;
          }
          return "ALARM " + why + " | " + values;
      }

      // True once the smoothed APD reading has reached targetC. The default is 45 C, the L2's usual good working
      // point; pass the temperature your unit settles at.
      [[nodiscard]] Bool warm(Float64 targetC = WARM_C) const
      {
          Float64 c = 0.0;
          return value(Field::FIELD_APD_C, c) && c >= targetC;
      }

      // "no point packet yet", "no apd temperature yet", "warming up, apd 40.0 C of 45.0 C (5.0 C to go)",
      // "warm, apd 45.2 C (target 45.0 C)", or the silence, as words() says it.
      [[nodiscard]] Str warmupWords(Float64 nowS, Float64 targetC = WARM_C) const
      {
          const Float64 quiet = silentS(nowS);
          if(quiet < 0.0)
          {
              return "no point packet yet";
          }
          if(quiet > 0.0)
          {
              return "SILENT, no point packet for " + std::to_string(static_cast<Int64>(quiet)) + " s";
          }
          Float64 c = 0.0;
          if(!value(Field::FIELD_APD_C, c))
          {
              return "no apd temperature yet";
          }
          if(c < targetC)
          {
              return "warming up, apd " + detail::num(c, 1) + " C of " + detail::num(targetC, 1) + " C ("
                     + detail::num(targetC - c, 1) + " C to go)";
          }
          return "warm, apd " + detail::num(c, 1) + " C (target " + detail::num(targetC, 1) + " C)";
      }

  private:
      Void note(Field f, Float64 v)
      {
          const Size i = static_cast<Size>(f);
          if(!std::isfinite(v))
          {
              return;
          }
          if(!have[i])
          {
              mean[i] = v;
              have[i] = true;
              return;
          }
          mean[i] += (v - mean[i]) / (SMOOTH_S * PACKETS_PER_S);
      }

      Void rate(Float64 atS)
      {
          constexpr Size RATE = static_cast<Size>(Field::FIELD_RATE);
          if(windowStartS < 0.0)
          {
              // The packet that opens a window is its start, not one of its count.
              windowStartS = atS;
              windowCount = 0;
              return;
          }
          ++windowCount;
          const Float64 span = atS - windowStartS;
          if(span >= RATE_WINDOW_S)
          {
              mean[RATE] = static_cast<Float64>(windowCount) / span;
              have[RATE] = true;
              windowStartS = atS;
              windowCount = 0;
          }
      }

      Bands bands;
      UInt64 total = 0;
      UInt64 settled = 0;
      UInt64 spinUp = 0;
      Float64 lastAtS = -1.0;
      Array<Float64, FIELDS> mean = {};
      Array<Bool, FIELDS> have = {};
      Float64 windowStartS = -1.0;
      UInt64 windowCount = 0;
  };

  // Whether the stream is whole: what was malformed by kind, IMU sequence gaps, stamps that did not advance, and silence.
  class Health
  {
  public:
      // A whole datagram that arrived at atS: each good point packet's header goes to onSweep(const Sweep&).
      template<typename OnSweep>
      Void datagram(const UInt8* bytes, Size len, Float64 atS, OnSweep&& onSweep)
      {
          const Walked w = eachPacket(bytes, len, [&](const UInt8* p, Size n) {
              const UInt32 type = readU32(p + 4);
              if(type == TYPE_POINT || type == TYPE_POINT_2D)
              {
                  Sweep s;
                  Kind why = Kind::KIND_POINT_SHAPE;
                  if(!readSweep(p, n, s, &why))
                  {
                      malformed(why);
                      return;
                  }
                  ++points;
                  stamped(p, n, lastPointStampS);
                  onSweep(static_cast<const Sweep&>(s));
              }
              else if(type == TYPE_IMU)
              {
                  Imu u;
                  if(!readImu(p, n, u))
                  {
                      malformed(Kind::KIND_IMU);
                      return;
                  }
                  if(imus > 0u)
                  {
                      const UInt32 lost = imuSeqLost(lastImuSeq, u.seq);
                      gaps += lost > 0u ? 1u : 0u;
                      lostImu += lost;
                  }
                  ++imus;
                  lastImuSeq = u.seq;
                  stamped(p, n, lastImuStampS);
              }
              else if(type != TYPE_ACK && type != TYPE_VERSION && type != TYPE_WORK_MODE_REPORT && type != TYPE_PARAM
                      && type != TYPE_TIME_STAMP && type != TYPE_IP_CONFIG && type != TYPE_MAC_CONFIG)
              {
                  malformed(Kind::KIND_UNKNOWN);
              }
          });
          if(w.packets == 0u && len > 0u)
          {
              malformed(Kind::KIND_NOT_A_PACKET);
              return;
          }
          if(w.leftover > 0u)
          {
              malformed(Kind::KIND_TRAILING);
          }
          if(w.packets > 0u)
          {
              lastAtS = atS;
          }
      }

      Void datagram(const UInt8* bytes, Size len, Float64 atS)
      {
          datagram(bytes, len, atS, [](const Sweep&) {});
      }

      Void malformed(Kind k)
      {
          ++badBy[static_cast<Size>(k)];
      }

      Void reset()
      {
          *this = Health();
      }

      [[nodiscard]] UInt64 pointPackets() const
      {
          return points;
      }

      [[nodiscard]] UInt64 imuPackets() const
      {
          return imus;
      }

      [[nodiscard]] UInt64 bad(Kind k) const
      {
          return badBy[static_cast<Size>(k)];
      }

      [[nodiscard]] UInt64 badTotal() const
      {
          UInt64 n = 0;
          for(UInt64 b : badBy)
          {
              n += b;
          }
          return n;
      }

      [[nodiscard]] UInt64 imuGaps() const
      {
          return gaps;
      }

      [[nodiscard]] UInt64 imuLost() const
      {
          return lostImu;
      }

      // Point or IMU packets whose stamp was not after the one before of their kind.
      [[nodiscard]] UInt64 staleStamps() const
      {
          return stale;
      }

      [[nodiscard]] Float64 silentS(Float64 nowS) const
      {
          if(lastAtS < 0.0)
          {
              return -1.0;
          }
          const Float64 quiet = nowS - lastAtS;
          return quiet > SILENT_S ? quiet : 0.0;
      }

      // "point crc 2, imu 1": each kind that happened, in Kind's order; empty when none.
      [[nodiscard]] Str badWords() const
      {
          Str out;
          for(Size k = 0; k < KINDS; ++k)
          {
              if(badBy[k] > 0u)
              {
                  out += (out.empty() ? "" : ", ") + Str(kindName(static_cast<Kind>(k))) + " " + std::to_string(badBy[k]);
              }
          }
          return out;
      }

      // Never empty: "no packet yet", "SILENT, no packet for 3 s", "ok, 110 point and 125 IMU packets", or
      // "FAULTS, ...: point crc 1, IMU sequence gaps 1 (3 lost), stale stamps 2 (...)".
      [[nodiscard]] Str words(Float64 nowS) const
      {
          Str faults = badWords();
          auto add = [&](const Str& s) { faults += (faults.empty() ? "" : ", ") + s; };
          if(gaps > 0u)
          {
              add("IMU sequence gaps " + std::to_string(gaps) + " (" + std::to_string(lostImu) + " lost)");
          }
          if(stale > 0u)
          {
              add("stale stamps " + std::to_string(stale) + " (the lidar's clock did not advance)");
          }
          const Str tail = faults.empty() ? Str() : ": " + faults;
          const Float64 quiet = silentS(nowS);
          if(quiet < 0.0)
          {
              return "no packet yet" + tail;
          }
          if(quiet > 0.0)
          {
              return "SILENT, no packet for " + std::to_string(static_cast<Int64>(quiet)) + " s" + tail;
          }
          const Str counts = std::to_string(points) + " point and " + std::to_string(imus) + " IMU packets";
          return faults.empty() ? "ok, " + counts : "FAULTS, " + counts + tail;
      }

  private:
      Void stamped(const UInt8* p, Size n, Float64& last)
      {
          const Opt<Float64> t = stampS(p, n);
          if(!t.has_value())
          {
              return;
          }
          stale += last >= 0.0 && *t <= last ? 1u : 0u;
          last = *t;
      }

      Array<UInt64, KINDS> badBy = {};
      UInt64 points = 0;
      UInt64 imus = 0;
      UInt64 gaps = 0;
      UInt64 lostImu = 0;
      UInt64 stale = 0;
      UInt32 lastImuSeq = 0;
      Float64 lastPointStampS = -1.0;
      Float64 lastImuStampS = -1.0;
      Float64 lastAtS = -1.0;
  };
}
