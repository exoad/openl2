// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)
// Packet layouts follow Unitree's unilidar_sdk2 (BSD 3-Clause, Copyright (c) 2024
// Unitree Robotics).
#pragma once

#include "openl2_types.hxx"

#include <bit>
#include <cmath>
#include <utility>

namespace openl2
{
  inline constexpr CharSeq LIDAR_IP = "192.168.1.62";
  inline constexpr UInt16 LIDAR_PORT = 6101;
  inline constexpr CharSeq HOST_IP = "192.168.1.2";
  inline constexpr UInt16 HOST_PORT = 6201;

  inline constexpr Array<UInt8, 4> MAGIC = {0x55, 0xAA, 0x05, 0x0A};
  inline constexpr Array<UInt8, 2> TAIL = {0x00, 0xFF};

  inline constexpr Size HEADER_BYTES = 12;
  inline constexpr Size TAIL_BYTES = 12;

  inline constexpr UInt32 TYPE_USER_CMD = 100;
  inline constexpr UInt32 TYPE_ACK = 101;
  inline constexpr UInt32 TYPE_POINT = 102;
  inline constexpr UInt32 TYPE_POINT_2D = 103;
  inline constexpr UInt32 TYPE_IMU = 104;
  inline constexpr UInt32 TYPE_VERSION = 105;
  inline constexpr UInt32 TYPE_TIME_STAMP = 106;
  inline constexpr UInt32 TYPE_WORK_MODE_REPORT = 107;   // reports a mode, never sets one
  inline constexpr UInt32 TYPE_IP_CONFIG = 108;
  inline constexpr UInt32 TYPE_MAC_CONFIG = 109;
  inline constexpr UInt32 TYPE_COMMAND = 2000;
  inline constexpr UInt32 TYPE_PARAM = 2001;
  inline constexpr UInt32 TYPE_WORK_MODE_SET = 2002;   // not 107, whatever the vendor header says

  inline constexpr UInt32 CMD_RESET = 1;
  inline constexpr UInt32 CMD_PARAM_SAVE = 2;
  inline constexpr UInt32 CMD_PARAM_GET = 3;
  inline constexpr UInt32 CMD_VERSION_GET = 4;
  inline constexpr UInt32 CMD_LATENCY = 6;

  inline constexpr UInt32 USER_CMD_RESET = 1;
  inline constexpr UInt32 USER_CMD_STANDBY = 2;
  inline constexpr UInt32 USER_CMD_VERSION_GET = 3;
  inline constexpr UInt32 USER_CMD_LATENCY = 4;
  inline constexpr UInt32 USER_CMD_CONFIG_RESET = 5;
  inline constexpr UInt32 USER_CMD_CONFIG_GET = 6;
  inline constexpr UInt32 USER_CMD_CONFIG_AUTO_STANDBY = 7;

  inline constexpr UInt32 STANDBY_ON = 1;
  inline constexpr UInt32 STANDBY_OFF = 0;

  inline constexpr UInt32 ACK_SUCCESS = 1;
  inline constexpr UInt32 ACK_CRC_ERROR = 2;
  inline constexpr UInt32 ACK_HEADER_ERROR = 3;
  inline constexpr UInt32 ACK_BLOCK_ERROR = 4;
  inline constexpr UInt32 ACK_WAIT_ERROR = 5;

  inline constexpr Size USER_CMD_BYTES = 32;

  using Frame = Array<UInt8, USER_CMD_BYTES>;
  inline constexpr Size ACK_BYTES = 40;

  namespace detail
  {
    inline constexpr UInt32 CRC_POLY = 0xEDB88320u;

    // CRC-32 a bit at a time: the definition, kept as the reference the tables are tested against.
    [[nodiscard]] constexpr UInt32 crc32Bitwise(const UInt8* buf, Size len)
    {
        UInt32 crc = 0xFFFFFFFFu;
        for(Size i = 0; i < len; ++i)
        {
            crc ^= buf[i];
            for(Int32 bit = 0; bit < 8; ++bit)
            {
                crc = (crc & 1u) != 0u ? (crc >> 1) ^ CRC_POLY : crc >> 1;
            }
        }
        return ~crc;
    }

    // Slicing by eight: table k holds a byte's CRC advanced past k more zero bytes, so eight bytes cost eight
    // lookups. Integer arithmetic, so the answer is the bitwise one's exactly.
    using CrcTables = Array<Array<UInt32, 256>, 8>;

    [[nodiscard]] constexpr CrcTables crcTables()
    {
        CrcTables t = {};
        for(UInt32 b = 0; b < 256u; ++b)
        {
            UInt32 c = b;
            for(Int32 bit = 0; bit < 8; ++bit)
            {
                c = (c & 1u) != 0u ? (c >> 1) ^ CRC_POLY : c >> 1;
            }
            t[0][b] = c;
        }
        for(Size k = 1; k < 8; ++k)
        {
            for(Size b = 0; b < 256; ++b)
            {
                t[k][b] = (t[k - 1][b] >> 8) ^ t[0][t[k - 1][b] & 0xFFu];
            }
        }
        return t;
    }

    inline constexpr CrcTables CRC_TABLES = crcTables();
  }

  // The CRC covers the data bytes only, not the header, despite the vendor
  // header's comment.
  [[nodiscard]] constexpr UInt32 crc32(const UInt8* buf, Size len)
  {
      const detail::CrcTables& t = detail::CRC_TABLES;
      UInt32 crc = 0xFFFFFFFFu;
      Size i = 0;
      for(; i + 8 <= len; i += 8)
      {
          const UInt32 lo = crc ^ (static_cast<UInt32>(buf[i]) | (static_cast<UInt32>(buf[i + 1]) << 8)
                                   | (static_cast<UInt32>(buf[i + 2]) << 16) | (static_cast<UInt32>(buf[i + 3]) << 24));
          crc = t[7][lo & 0xFFu] ^ t[6][(lo >> 8) & 0xFFu] ^ t[5][(lo >> 16) & 0xFFu] ^ t[4][lo >> 24]
                ^ t[3][buf[i + 4]] ^ t[2][buf[i + 5]] ^ t[1][buf[i + 6]] ^ t[0][buf[i + 7]];
      }
      for(; i < len; ++i)
      {
          crc = (crc >> 8) ^ t[0][(crc ^ buf[i]) & 0xFFu];
      }
      return ~crc;
  }

  [[nodiscard]] constexpr UInt32 readU32(const UInt8* p)
  {
      return static_cast<UInt32>(p[0]) | (static_cast<UInt32>(p[1]) << 8)
          | (static_cast<UInt32>(p[2]) << 16) | (static_cast<UInt32>(p[3]) << 24);
  }

  constexpr Void writeU32(UInt8* p, UInt32 v)
  {
      p[0] = static_cast<UInt8>(v & 0xFFu);
      p[1] = static_cast<UInt8>((v >> 8) & 0xFFu);
      p[2] = static_cast<UInt8>((v >> 16) & 0xFFu);
      p[3] = static_cast<UInt8>((v >> 24) & 0xFFu);
  }

  [[nodiscard]] constexpr Frame command(UInt32 type, UInt32 cmdType, UInt32 cmdValue)
  {
      Frame p = {};
      for(Size i = 0; i < MAGIC.size(); ++i)
      {
          p[i] = MAGIC[i];
      }
      writeU32(p.data() + 4, type);
      writeU32(p.data() + 8, static_cast<UInt32>(USER_CMD_BYTES));
      writeU32(p.data() + 12, cmdType);
      writeU32(p.data() + 16, cmdValue);
      writeU32(p.data() + 20, crc32(p.data() + 12, 8));
      p[30] = TAIL[0];
      p[31] = TAIL[1];
      return p;
  }

  [[nodiscard]] constexpr Frame userCmd(UInt32 cmdType, UInt32 cmdValue)
  {
      return command(TYPE_USER_CMD, cmdType, cmdValue);
  }

  [[nodiscard]] constexpr Frame standby()
  {
      return userCmd(USER_CMD_STANDBY, STANDBY_ON);
  }

  [[nodiscard]] constexpr Frame start()
  {
      return userCmd(USER_CMD_STANDBY, STANDBY_OFF);
  }

  [[nodiscard]] constexpr Frame versionRequest()
  {
      return command(TYPE_COMMAND, CMD_VERSION_GET, 0);
  }

  [[nodiscard]] constexpr Frame resetFrame()
  {
      return userCmd(USER_CMD_RESET, 1);
  }

  [[nodiscard]] constexpr Frame configGetFrame()
  {
      return userCmd(USER_CMD_CONFIG_GET, 0);
  }

  [[nodiscard]] constexpr Frame paramRequestFrame()
  {
      return command(TYPE_COMMAND, CMD_PARAM_GET, 3);
  }

  [[nodiscard]] constexpr Frame timeStampFrame(UInt32 sec, UInt32 nsec)
  {
      return command(TYPE_TIME_STAMP, sec, nsec);
  }

  [[nodiscard]] constexpr Frame latencyFrame(UInt32 seq)
  {
      return command(TYPE_COMMAND, CMD_LATENCY, seq);
  }

  [[nodiscard]] constexpr Opt<Frame> autoStandbyFrame(UInt32 value)
  {
      if(value > 1u)
      {
          return {};
      }
      return userCmd(USER_CMD_CONFIG_AUTO_STANDBY, value);
  }

  inline constexpr UInt32 WORK_WIDE_FOV = 1u << 0;   // 192 deg sweep, not 180
  inline constexpr UInt32 WORK_2D = 1u << 1;   // TYPE_POINT_2D packets
  inline constexpr UInt32 WORK_IMU_OFF = 1u << 2;   // no IMU packets
  inline constexpr UInt32 WORK_SERIAL = 1u << 3;   // refused: no way back over Ethernet
  inline constexpr UInt32 WORK_WAIT_FOR_START = 1u << 4;   // power on stopped

  // A work mode is kept by the lidar and applies only after a reset.
  inline constexpr UInt32 WORK_MODE_BUILDABLE = WORK_WIDE_FOV | WORK_2D | WORK_IMU_OFF
                                                | WORK_WAIT_FOR_START;

  inline constexpr Size WORK_MODE_BYTES = 28;
  using WorkModeFrame = Array<UInt8, WORK_MODE_BYTES>;

  [[nodiscard]] constexpr Opt<WorkModeFrame> workModeFrame(UInt32 mode)
  {
      if((mode & ~WORK_MODE_BUILDABLE) != 0u)
      {
          return {};
      }
      WorkModeFrame p = {};
      for(Size i = 0; i < MAGIC.size(); ++i)
      {
          p[i] = MAGIC[i];
      }
      writeU32(p.data() + 4, TYPE_WORK_MODE_SET);
      writeU32(p.data() + 8, static_cast<UInt32>(WORK_MODE_BYTES));
      writeU32(p.data() + 12, mode);
      writeU32(p.data() + 16, crc32(p.data() + 12, 4));
      p[26] = TAIL[0];
      p[27] = TAIL[1];
      return p;
  }

  [[nodiscard]] inline Str workModeWords(UInt32 mode)
  {
      Str s = (mode & WORK_WIDE_FOV) != 0u ? "192 deg FOV" : "180 deg FOV";
      s += (mode & WORK_2D) != 0u ? ", 2D" : ", 3D";
      s += (mode & WORK_IMU_OFF) != 0u ? ", IMU off" : ", IMU on";
      s += (mode & WORK_SERIAL) != 0u ? ", serial" : ", Ethernet";
      const Bool waits = (mode & WORK_WAIT_FOR_START) != 0u;
      s += waits ? ", waits for a start at power on" : ", spins at power on";
      const UInt32 reserved = mode & ~(WORK_MODE_BUILDABLE | WORK_SERIAL);
      if(reserved != 0u)
      {
          constexpr CharSeq DIGITS = "0123456789ABCDEF";
          Str hex;
          for(Int32 shift = 28; shift >= 0; shift -= 4)
          {
              const UInt32 digit = (reserved >> shift) & 0xFu;
              if(digit != 0u || !hex.empty())
              {
                  hex += DIGITS[digit];
              }
          }
          s += ", reserved bits 0x" + hex;
      }
      return s;
  }

  struct Header
  {
      UInt32 type = 0;
      UInt32 size = 0;
  };

  [[nodiscard]] constexpr Bool readHeader(const UInt8* buf, Size len, Header& out)
  {
      if(len < HEADER_BYTES + TAIL_BYTES)
      {
          return false;
      }
      for(Size i = 0; i < MAGIC.size(); ++i)
      {
          if(buf[i] != MAGIC[i])
          {
              return false;
          }
      }
      out.type = readU32(buf + 4);
      out.size = readU32(buf + 8);
      return out.size == len;
  }

  [[nodiscard]] constexpr Bool tailClosed(const UInt8* buf, Size len)
  {
      return len >= 2 && buf[len - 2] == TAIL[0] && buf[len - 1] == TAIL[1];
  }

  [[nodiscard]] constexpr Size packetAt(const UInt8* buf, Size len)
  {
      if(len < HEADER_BYTES + TAIL_BYTES)
      {
          return 0;
      }
      for(Size i = 0; i < MAGIC.size(); ++i)
      {
          if(buf[i] != MAGIC[i])
          {
              return 0;
          }
      }
      const Size size = readU32(buf + 8);
      if(size < HEADER_BYTES + TAIL_BYTES || size > len || !tailClosed(buf, size))
      {
          return 0;
      }
      return size;
  }

  [[nodiscard]] constexpr Size packetAt(ByteSpan bytes)
  {
      return packetAt(bytes.data(), bytes.size());
  }

  struct Walked
  {
      Size packets = 0;
      Size leftover = 0;
  };

  // One datagram can hold several packets; the readers take one packet each.
  template<typename Each>
  constexpr Walked eachPacket(const UInt8* buf, Size len, Each&& each)
  {
      Walked w;
      Size at = 0;
      while(at < len)
      {
          const Size n = packetAt(buf + at, len - at);
          if(n == 0)
          {
              break;
          }
          each(buf + at, n);
          ++w.packets;
          at += n;
      }
      w.leftover = len - at;
      return w;
  }

  template<typename Each>
  constexpr Walked eachPacket(ByteSpan bytes, Each&& each)
  {
      return eachPacket(bytes.data(), bytes.size(), std::forward<Each>(each));
  }

  [[nodiscard]] constexpr Bool dataCrcOk(const UInt8* buf, Size len)
  {
      if(len < HEADER_BYTES + TAIL_BYTES)
      {
          return false;
      }
      const Size data = len - HEADER_BYTES - TAIL_BYTES;
      return readU32(buf + len - TAIL_BYTES) == crc32(buf + HEADER_BYTES, data);
  }

  struct Ack
  {
      UInt32 packetType = 0;
      UInt32 cmdType = 0;
      UInt32 cmdValue = 0;
      UInt32 status = 0;
  };

  [[nodiscard]] constexpr Bool readAck(const UInt8* buf, Size len, Ack& out)
  {
      Header h;
      if(!readHeader(buf, len, h) || h.type != TYPE_ACK || len != ACK_BYTES || !tailClosed(
          buf,
          len
      ))
      {
          return false;
      }
      out.packetType = readU32(buf + 12);
      out.cmdType = readU32(buf + 16);
      out.cmdValue = readU32(buf + 20);
      out.status = readU32(buf + 24);
      return true;
  }

  [[nodiscard]] constexpr Bool readWorkModeReport(const UInt8* buf, Size len, UInt32& mode)
  {
      Header h;
      const Bool whole = readHeader(buf, len, h) && h.type == TYPE_WORK_MODE_REPORT
                         && len == WORK_MODE_BYTES && tailClosed(buf, len);
      if(!whole || readU32(buf + 16) != crc32(buf + HEADER_BYTES, 4))
      {
          return false;
      }
      mode = readU32(buf + HEADER_BYTES);
      return true;
  }

  inline constexpr Size PARAM_BYTES = 196;

  [[nodiscard]] constexpr Bool isParamReply(const UInt8* buf, Size len)
  {
      Header h;
      return readHeader(buf, len, h) && h.type == TYPE_PARAM && len == PARAM_BYTES
             && tailClosed(buf, len);
  }

  inline constexpr UInt32 LATENCY_SEQ_START = 100;

  [[nodiscard]] constexpr Bool answersLatency(const Ack& a, UInt32 seq)
  {
      if(a.packetType == TYPE_USER_CMD || a.cmdType != CMD_LATENCY)
      {
          return false;
      }
      return a.cmdValue == seq || (a.packetType == TYPE_COMMAND && a.cmdValue == 0u);
  }

  inline constexpr Size VERSION_BYTES = 104;

  struct Version
  {
      Array<UInt8, 4> hardware = {};
      Array<UInt8, 4> firmware = {};
      Array<Char, 25> name = {};
      Array<Char, 9> date = {};
  };

  [[nodiscard]] constexpr Bool readVersion(const UInt8* buf, Size len, Version& out)
  {
      Header h;
      if(!readHeader(buf, len, h) || h.type != TYPE_VERSION || len != VERSION_BYTES || !tailClosed(
          buf,
          len
      ))
      {
          return false;
      }
      for(Size i = 0; i < 4; ++i)
      {
          out.hardware[i] = buf[12 + i];
          out.firmware[i] = buf[16 + i];
      }
      Bool ended = false;
      for(Size i = 0; i < 24; ++i)
      {
          const Char c = static_cast<Char>(buf[20 + i]);
          ended = ended || c == '\0';
          out.name[i] = ended ? '\0' : c;
      }
      ended = false;
      for(Size i = 0; i < 8; ++i)
      {
          const Char c = static_cast<Char>(buf[44 + i]);
          ended = ended || c == '\0';
          out.date[i] = ended ? '\0' : c;
      }
      return true;
  }

  [[nodiscard]] constexpr Float32 readF32(const UInt8* p)
  {
      return std::bit_cast<Float32>(readU32(p));
  }

  inline constexpr Size POINT_PACKET_BYTES = 1044;
  inline constexpr Size POINTS_PER_PACKET = 300;

  struct Calib
  {
      Float32 aAxisM = 0.0f;
      Float32 bAxisM = 0.0f;
      Float32 thetaBiasRad = 0.0f;
      Float32 alphaBiasRad = 0.0f;
      Float32 betaRad = 0.0f;
      Float32 xiRad = 0.0f;
      Float32 rangeBiasMm = 0.0f;
      Float32 rangeScale = 0.0f;
  };

  struct Sweep
  {
      UInt32 seq = 0;
      UInt32 stampSec = 0;
      UInt32 stampNsec = 0;
      UInt32 upRotationUs = 0;
      UInt32 downRotationUs = 0;
      Float32 dirty = 0.0f;
      Float32 apdTempC = 0.0f;
      Float32 packetLostUp = 0.0f;
      Float32 packetLostDown = 0.0f;
      Float32 apdVoltageV = 0.0f;
      Float32 laserVoltageV = 0.0f;
      Float32 imuTempC = 0.0f;
      Calib calib;
      Float32 hAngleStartRad = 0.0f;
      Float32 hAngleStepRad = 0.0f;
      Float32 scanPeriodS = 0.0f;
      Float32 rangeMinM = 0.0f;
      Float32 rangeMaxM = 0.0f;
      Float32 angleMinRad = 0.0f;
      Float32 angleIncrementRad = 0.0f;
      Float32 timeIncrementS = 0.0f;
      UInt32 pointNum = 0;
  };

  struct Point
  {
      Float32 x = 0.0f;
      Float32 y = 0.0f;
      Float32 z = 0.0f;
      Float32 rangeM = 0.0f;
      Float32 timeS = 0.0f;
      UInt16 slot = 0;
      UInt8 intensity = 0;
  };

  using Points = Array<Point, POINTS_PER_PACKET>;

  struct Decoded
  {
      Sweep sweep;
      Points points = {};
      Size kept = 0;
  };

  constexpr Void readSweepHead(const UInt8* d, Sweep& s)
  {
      s.seq = readU32(d + 0);
      s.stampSec = readU32(d + 8);
      s.stampNsec = readU32(d + 12);
      s.upRotationUs = readU32(d + 16);
      s.downRotationUs = readU32(d + 20);
      s.dirty = readF32(d + 24);
      s.packetLostUp = readF32(d + 28);
      s.packetLostDown = readF32(d + 32);
      s.apdTempC = readF32(d + 36);
      s.apdVoltageV = readF32(d + 40);
      s.laserVoltageV = readF32(d + 44);
      s.imuTempC = readF32(d + 48);
      s.calib.aAxisM = readF32(d + 52);
      s.calib.bAxisM = readF32(d + 56);
      s.calib.thetaBiasRad = readF32(d + 60);
      s.calib.alphaBiasRad = readF32(d + 64);
      s.calib.betaRad = readF32(d + 68);
      s.calib.xiRad = readF32(d + 72);
      s.calib.rangeBiasMm = readF32(d + 76);
      s.calib.rangeScale = readF32(d + 80);
  }

  [[nodiscard]] inline Bool readPoints(const UInt8* buf, Size len, Decoded& out)
  {
      Header h;
      if(!readHeader(buf, len, h) || h.type != TYPE_POINT || len != POINT_PACKET_BYTES || !tailClosed(
          buf,
          len
      ) || !dataCrcOk(buf, len))
      {
          return false;
      }
      const UInt8* d = buf + HEADER_BYTES;
      Sweep s;
      readSweepHead(d, s);
      s.hAngleStartRad = readF32(d + 84);
      s.hAngleStepRad = readF32(d + 88);
      s.scanPeriodS = readF32(d + 92);
      s.rangeMinM = readF32(d + 96);
      s.rangeMaxM = readF32(d + 100);
      s.angleMinRad = readF32(d + 104);
      s.angleIncrementRad = readF32(d + 108);
      s.timeIncrementS = readF32(d + 112);
      s.pointNum = readU32(d + 116);
      if(s.pointNum > POINTS_PER_PACKET)
      {
          return false;
      }
      const UInt8* ranges = d + 120;
      const UInt8* intensities = d + 720;

      const Float64 sb = std::sin(s.calib.betaRad);
      const Float64 cb = std::cos(s.calib.betaRad);
      const Float64 sx = std::sin(s.calib.xiRad);
      const Float64 cx = std::cos(s.calib.xiRad);
      Float64 alpha = static_cast<Float64>(s.angleMinRad) + s.calib.alphaBiasRad;
      Float64 theta = static_cast<Float64>(s.hAngleStartRad) + s.calib.thetaBiasRad;
      Float64 t = 0.0;
      Size kept = 0;
      for(Size j = 0; j < s.pointNum; ++j)
      {
          const UInt32 raw = static_cast<UInt32>(ranges[2 * j]) | (static_cast<UInt32>(ranges[2 * j + 1]) << 8);
          if(raw >= 1u)
          {
              const Float64 r = static_cast<Float64>(s.calib.rangeScale) * (raw + static_cast<Float64>(s.calib.rangeBiasMm));
              if(r >= s.rangeMinM && r <= s.rangeMaxM)
              {
                  const Float64 sa = std::sin(alpha);
                  const Float64 ca = std::cos(alpha);
                  const Float64 st = std::sin(theta);
                  const Float64 ct = std::cos(theta);
                  const Float64 a = (-cb * sx + sb * cx * sa) * r + s.calib.bAxisM;
                  const Float64 b = ca * cx * r;
                  const Float64 c = (sb * sx + cb * cx * sa) * r;
                  Point& p = out.points[kept++];
                  p.x = static_cast<Float32>(ct * a - st * b);
                  p.y = static_cast<Float32>(st * a + ct * b);
                  p.z = static_cast<Float32>(c + s.calib.aAxisM);
                  p.rangeM = static_cast<Float32>(r);
                  p.timeS = static_cast<Float32>(t);
                  p.slot = static_cast<UInt16>(j);
                  p.intensity = intensities[j];
              }
          }
          alpha += s.angleIncrementRad;
          theta += s.hAngleStepRad;
          t += s.timeIncrementS;
      }
      out.sweep = s;
      out.kept = kept;
      return true;
  }

  [[nodiscard]] inline Bool readPoints(ByteSpan bytes, Decoded& out)
  {
      return readPoints(bytes.data(), bytes.size(), out);
  }

  inline constexpr Size POINT_2D_PACKET_BYTES = 5536;
  inline constexpr Size POINTS_2D_PER_PACKET = 1800;

  inline constexpr Size MAX_DATAGRAM_BYTES = 6144;   // a smaller buffer truncates a datagram
  static_assert(MAX_DATAGRAM_BYTES >= POINT_2D_PACKET_BYTES + 80);

  using Points2D = Array<Point, POINTS_2D_PER_PACKET>;

  struct Decoded2D
  {
      Sweep sweep;
      Points2D points = {};
      Size kept = 0;
  };

  [[nodiscard]] inline Bool readPoints2D(const UInt8* buf, Size len, Decoded2D& out)
  {
      Header h;
      const Bool whole = readHeader(buf, len, h) && h.type == TYPE_POINT_2D
                         && len == POINT_2D_PACKET_BYTES && tailClosed(buf, len);
      if(!whole || !dataCrcOk(buf, len))
      {
          return false;
      }
      const UInt8* d = buf + HEADER_BYTES;
      Sweep s;
      readSweepHead(d, s);
      s.scanPeriodS = readF32(d + 84);
      s.rangeMinM = readF32(d + 88);
      s.rangeMaxM = readF32(d + 92);
      s.angleMinRad = readF32(d + 96);
      s.angleIncrementRad = readF32(d + 100);
      s.timeIncrementS = readF32(d + 104);
      s.pointNum = readU32(d + 108);
      if(s.pointNum > POINTS_2D_PER_PACKET)
      {
          return false;
      }
      const UInt8* ranges = d + 112;
      const UInt8* intensities = d + 112 + 2 * POINTS_2D_PER_PACKET;

      Float64 alpha = static_cast<Float64>(s.angleMinRad) + s.calib.alphaBiasRad;
      Float64 t = 0.0;
      Size kept = 0;
      for(Size j = 0; j < s.pointNum; ++j)
      {
          const UInt32 raw = static_cast<UInt32>(ranges[2 * j]) | (static_cast<UInt32>(ranges[2 * j + 1]) << 8);
          if(raw >= 1u)
          {
              const Float64 r = static_cast<Float64>(s.calib.rangeScale) * (raw + static_cast<Float64>(s.calib.rangeBiasMm));
              if(r >= s.rangeMinM && r <= s.rangeMaxM)
              {
                  Point& p = out.points[kept++];
                  p.x = 0.0f;
                  p.y = static_cast<Float32>(std::cos(alpha) * r);
                  p.z = static_cast<Float32>(std::sin(alpha) * r + s.calib.aAxisM);
                  p.rangeM = static_cast<Float32>(r);
                  p.timeS = static_cast<Float32>(t);
                  p.slot = static_cast<UInt16>(j);
                  p.intensity = intensities[j];
              }
          }
          alpha += s.angleIncrementRad;
          t += s.timeIncrementS;
      }
      out.sweep = s;
      out.kept = kept;
      return true;
  }

  [[nodiscard]] inline Bool readPoints2D(ByteSpan bytes, Decoded2D& out)
  {
      return readPoints2D(bytes.data(), bytes.size(), out);
  }

  inline constexpr Size IMU_PACKET_BYTES = 80;

  inline constexpr Array<Size, 4> QUAT_WIRE_WXYZ = {0, 1, 2, 3};

  inline constexpr Array<Float32, 3> IMU_IN_LIDAR_M = {0.0f, 0.0f, 0.0f};

  struct Imu
  {
      UInt32 seq = 0;
      UInt32 stampSec = 0;
      UInt32 stampNsec = 0;
      Array<Float32, 4> quatWxyz = {1.0f, 0.0f, 0.0f, 0.0f};   // w first on the wire
      Array<Float32, 3> gyro = {};
      Array<Float32, 3> accel = {};
  };

  [[nodiscard]] constexpr Bool readImu(const UInt8* buf, Size len, Imu& out)
  {
      Header h;
      const Bool whole = readHeader(buf, len, h) && h.type == TYPE_IMU && len == IMU_PACKET_BYTES
                         && tailClosed(buf, len);
      if(!whole || !dataCrcOk(buf, len))
      {
          return false;
      }
      const UInt8* d = buf + HEADER_BYTES;
      Imu s;
      s.seq = readU32(d + 0);
      s.stampSec = readU32(d + 8);
      s.stampNsec = readU32(d + 12);
      for(Size k = 0; k < 4; ++k)
      {
          s.quatWxyz[k] = readF32(d + 16 + 4 * QUAT_WIRE_WXYZ[k]);
      }
      for(Size k = 0; k < 3; ++k)
      {
          s.gyro[k] = readF32(d + 32 + 4 * k);
          s.accel[k] = readF32(d + 44 + 4 * k);
      }
      out = s;
      return true;
  }

  [[nodiscard]] constexpr Bool readImu(ByteSpan bytes, Imu& out)
  {
      return readImu(bytes.data(), bytes.size(), out);
  }

  inline constexpr UInt32 IMU_SEQ_MODULUS = 1024;

  [[nodiscard]] constexpr UInt32 imuSeqLost(UInt32 prev, UInt32 next)
  {
      const UInt32 step = (next - prev) & (IMU_SEQ_MODULUS - 1u);
      return step == 0u ? 0u : step - 1u;
  }

  // The lidar's own clock runs at about half real time; stamp on receipt instead.
  [[nodiscard]] constexpr Opt<Float64> stampS(const UInt8* buf, Size len)
  {
      Header h;
      if(!readHeader(buf, len, h) || !tailClosed(buf, len))
      {
          return {};
      }
      const Bool stamped = (h.type == TYPE_POINT && len == POINT_PACKET_BYTES)
                           || (h.type == TYPE_POINT_2D && len == POINT_2D_PACKET_BYTES)
                           || (h.type == TYPE_IMU && len == IMU_PACKET_BYTES);
      const UInt32 sec = stamped ? readU32(buf + HEADER_BYTES + 8) : 0u;
      const UInt32 nsec = stamped ? readU32(buf + HEADER_BYTES + 12) : 0u;
      if(sec == 0u && nsec == 0u)
      {
          return {};
      }
      return static_cast<Float64>(sec) + static_cast<Float64>(nsec) * 1e-9;
  }

  inline constexpr Float64 GRAVITY_AGREES_RAD = 5.0 * 3.14159265358979323846 / 180.0;

  [[nodiscard]] inline Opt<Float64> gravityErrorRad(const Imu& s)
  {
      const Float64 w = s.quatWxyz[0];
      const Float64 x = s.quatWxyz[1];
      const Float64 y = s.quatWxyz[2];
      const Float64 z = s.quatWxyz[3];
      const Float64 qq = w * w + x * x + y * y + z * z;
      const Float64 ax = s.accel[0];
      const Float64 ay = s.accel[1];
      const Float64 az = s.accel[2];
      const Float64 a = std::sqrt(ax * ax + ay * ay + az * az);
      if(qq < 1e-6 || a < 1e-6)
      {
          return {};
      }
      const Float64 ux = 2.0 * (x * z - w * y) / qq;
      const Float64 uy = 2.0 * (y * z + w * x) / qq;
      const Float64 uz = 1.0 - 2.0 * (x * x + y * y) / qq;
      const Float64 c = (ux * ax + uy * ay + uz * az) / a;
      return std::acos(c > 1.0 ? 1.0 : (c < -1.0 ? -1.0 : c));
  }

  [[nodiscard]] inline Bool gravityAgrees(const Imu& s)
  {
      const Opt<Float64> e = gravityErrorRad(s);
      return e.has_value() && *e <= GRAVITY_AGREES_RAD;
  }

  [[nodiscard]] constexpr CharSeq ackStatusName(UInt32 status)
  {
      switch(status)
      {
      case ACK_SUCCESS:
          return "success";
      case ACK_CRC_ERROR:
          return "CRC error";
      case ACK_HEADER_ERROR:
          return "header error";
      case ACK_BLOCK_ERROR:
          return "block error";
      case ACK_WAIT_ERROR:
          return "not ready";
      default:
          return "an unknown status";
      }
  }
}
