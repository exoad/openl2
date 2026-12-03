// openl2: the L2's wire protocol against bytes worked out somewhere else. The
// golden packets below came from a Python reimplementation run beside the SDK's
// own crc32 loop, not from this header, so a test cannot pass by agreeing with
// itself.
#include "openl2_types.hxx"

#include "openl2.hxx"

#include "fixtures/l2_points.hxx"
#include "fixtures/l2_replies.hxx"
#include "fixtures/l2_turns.hxx"

#include <bit>
#include <cmath>
#include <cstdio>

static Int32 failures = 0;
static Int32 checks = 0;

static Void check(Bool ok, const Char* what)
{
    ++checks;
    if(ok)
    {
        std::printf("  ok    %s\n", what);
    }
    else
    {
        std::printf("  FAIL  %s\n", what);
        ++failures;
    }
}

namespace
{
  // 55 AA 05 0A | 64 00 00 00 | 20 00 00 00 | 02 00 00 00 | 01 00 00 00 | crc | 0 | 0 0 | 00 FF
  constexpr Array<UInt8, 32> GOLDEN_STANDBY = {
      0x55, 0xAA, 0x05, 0x0A, 0x64, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00,
      0x01, 0x00, 0x00, 0x00, 0x71, 0xBF, 0xBB, 0x9F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF,
  };
  constexpr Array<UInt8, 32> GOLDEN_START = {
      0x55, 0xAA, 0x05, 0x0A, 0x64, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00,
      0x00, 0x00, 0x00, 0x00, 0x14, 0xD8, 0x07, 0x27, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF,
  };

  // The version request is the OTHER family: type 2000 and cmd 4, as the SDK's
  // compiled sendRequestOfLidarVersion builds it - not USER_CMD_VERSION_GET.
  constexpr Array<UInt8, 32> GOLDEN_VERSION = {
      0x55, 0xAA, 0x05, 0x0A, 0xD0, 0x07, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00,
      0x00, 0x00, 0x00, 0x00, 0x93, 0xD1, 0x68, 0xE1, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF,
  };

  // THE BUILD REFUSES A WRONG PACKET. Every function here is constexpr, so the
  // bytes are checked before anything runs - a standby that went out with the
  // wrong CRC would leave a lidar whining with nothing to say why.
  static_assert(openl2::standby() == GOLDEN_STANDBY, "standby is not the packet the SDK sends");
  static_assert(openl2::start() == GOLDEN_START, "start is not the packet the SDK sends");
  static_assert(
      openl2::versionRequest() == GOLDEN_VERSION,
      "the version request is not the SDK's"
  );

  // The standard CRC-32 check value, from the definition of the algorithm and
  // not from this code: "123456789" is 0xCBF43926.
  constexpr Array<UInt8, 9> CHECK_TEXT = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  static_assert(openl2::crc32(CHECK_TEXT.data(), CHECK_TEXT.size()) == 0xCBF43926u);

  Void testCommands()
  {
      std::printf("-- the two packets that stop and start the motors --\n");
      const Array<UInt8, 32> s = openl2::standby();
      check(s == GOLDEN_STANDBY, "standby is byte for byte the SDK's");
      check(openl2::start() == GOLDEN_START, "and so is start");
      check(s.size() == openl2::USER_CMD_BYTES, "32 bytes, the size the header states");

      // THE CRC IS OVER THE DATA ALONE, which is what the protocol header's
      // comment gets wrong. Taken over the header and the data it is a
      // different number, and the lidar answers that with ACK_CRC_ERROR.
      const UInt32 dataOnly = openl2::crc32(s.data() + 12, 8);
      const UInt32 headAndData = openl2::crc32(s.data(), 20);
      check(openl2::readU32(s.data() + 20) == dataOnly, "the tail's crc covers the 8 data bytes");
      check(dataOnly != headAndData, "  which is NOT the crc of the header and the data");

      openl2::Header h;
      check(openl2::readHeader(s.data(), s.size(), h), "our own packet reads back as a packet");
      check(h.type == openl2::TYPE_USER_CMD && h.size == 32, "  a user command, 32 bytes");
      check(openl2::tailClosed(s.data(), s.size()), "  with the tail closed");
  }

  // An ACK as the lidar would send one, built by hand from the protocol header.
  Array<UInt8, 40> ack(UInt32 status)
  {
      Array<UInt8, 40> a = {};
      for(Size i = 0; i < 4; ++i)
      {
          a[i] = openl2::MAGIC[i];
      }
      openl2::writeU32(a.data() + 4, openl2::TYPE_ACK);
      openl2::writeU32(a.data() + 8, 40);
      openl2::writeU32(a.data() + 12, openl2::TYPE_USER_CMD);
      openl2::writeU32(a.data() + 16, openl2::USER_CMD_STANDBY);
      openl2::writeU32(a.data() + 20, openl2::STANDBY_ON);
      openl2::writeU32(a.data() + 24, status);
      a[38] = 0x00;
      a[39] = 0xFF;
      return a;
  }

  Void testAck()
  {
      std::printf("\n-- what the lidar answers --\n");
      const Array<UInt8, 40> good = ack(openl2::ACK_SUCCESS);
      openl2::Ack a;
      check(openl2::readAck(good.data(), good.size(), a), "an ACK reads");
      check(a.status == openl2::ACK_SUCCESS, "  and says success");
      check(
          a.cmdType == openl2::USER_CMD_STANDBY && a.cmdValue == 1,
          "  for the standby it was sent"
      );

      const Array<UInt8, 40> crc = ack(openl2::ACK_CRC_ERROR);
      check(
          openl2::readAck(crc.data(), crc.size(), a) && a.status == openl2::ACK_CRC_ERROR,
          "a CRC error reads as one"
      );
      check(Str(openl2::ackStatusName(a.status)) == "CRC error", "  and is named");

      // What must NOT read as an ACK: a truncated one, one with the wrong type,
      // one whose stated size disagrees with the datagram.
      check(!openl2::readAck(good.data(), 39, a), "a truncated ACK is refused");
      Array<UInt8, 40> wrongType = good;
      openl2::writeU32(wrongType.data() + 4, openl2::TYPE_IMU);
      check(
          !openl2::readAck(wrongType.data(), wrongType.size(), a),
          "a packet of another type is not an ACK"
      );
      Array<UInt8, 40> lies = good;
      openl2::writeU32(lies.data() + 8, 36);
      check(
          !openl2::readAck(lies.data(), lies.size(), a),
          "a size that disagrees with the datagram is refused"
      );
      Array<UInt8, 40> open = good;
      open[39] = 0x00;
      check(
          !openl2::readAck(open.data(), open.size(), a),
          "a tail that is not closed is refused"
      );
      Array<UInt8, 40> noMagic = good;
      noMagic[0] = 0x00;
      check(
          !openl2::readAck(noMagic.data(), noMagic.size(), a),
          "and so is one without the magic"
      );
  }

  Void testVersion()
  {
      std::printf("\n-- asking it what it is --\n");
      check(
          openl2::versionRequest() == GOLDEN_VERSION,
          "the version request is byte for byte the SDK's"
      );
      openl2::Header h;
      const Array<UInt8, 32> q = openl2::versionRequest();
      check(openl2::readHeader(q.data(), q.size(), h), "and reads back");
      check(h.type == openl2::TYPE_COMMAND, "  as a type-2000 command, not a user command");

      // A reply as the protocol header lays one out. The name is padded with
      // GARBAGE after its terminator, which must not reach the reader.
      Array<UInt8, 104> r = {};
      for(Size i = 0; i < 4; ++i)
      {
          r[i] = openl2::MAGIC[i];
      }
      openl2::writeU32(r.data() + 4, openl2::TYPE_VERSION);
      openl2::writeU32(r.data() + 8, 104);
      const Array<UInt8, 4> hw = {1, 1, 1, 1};
      const Array<UInt8, 4> sw = {2, 3, 3, 0};
      for(Size i = 0; i < 4; ++i)
      {
          r[12 + i] = hw[i];
          r[16 + i] = sw[i];
      }
      constexpr CharSeq NAME = "L2";
      for(Size i = 0; NAME[i] != '\0'; ++i)
      {
          r[20 + i] = static_cast<UInt8>(NAME[i]);
      }
      r[23] = 'X';   // after the terminator at 22
      r[102] = 0x00;
      r[103] = 0xFF;
      openl2::Version v;
      check(openl2::readVersion(r.data(), r.size(), v), "a version reply reads");
      check(v.firmware[0] == 2 && v.firmware[1] == 3 && v.firmware[2] == 3, "  firmware 2.3.3");
      check(
          Str(v.name.data()) == "L2",
          "  the name stops at its terminator, not at the garbage after it"
      );
      check(!openl2::readVersion(r.data(), 103, v), "a truncated reply is refused");
  }
}

namespace
{
  // AGAINST THE REAL L2. l2fixture holds the first four point packets the unit
  // sent, byte for byte, and what an independent Python decoder of the SDK's
  // math made of them - so this cannot pass by the C++ agreeing with itself.
  Void testRealPoints()
  {
      std::printf("\n-- the real lidar's own packets --\n");
      Size contiguous = 0;
      Bool allRead = true;
      Bool counts = true;
      Bool scaleSame = true;
      Bool dataCrc = true;
      Bool headCrc = false;
      for(Size i = 0; i < l2fixture::PACKETS; ++i)
      {
          const auto& bytes = l2fixture::BYTES[i];
          openl2::Decoded dec;
          allRead = allRead && openl2::readPoints(bytes.data(), bytes.size(), dec);
          counts = counts && dec.kept == l2fixture::KEPT[i];
          contiguous += dec.sweep.seq == l2fixture::FIRST_SEQ + i ? 1 : 0;
          scaleSame = scaleSame && std::fabs(dec.sweep.calib.rangeScale - l2fixture::RANGE_SCALE) < 1e-9;
          const Size n = bytes.size();
          dataCrc = dataCrc && openl2::dataCrcOk(bytes.data(), n);
          const UInt32 stated = openl2::readU32(bytes.data() + n - openl2::TAIL_BYTES);
          headCrc = headCrc || openl2::crc32(bytes.data(), n - openl2::TAIL_BYTES) == stated;
      }
      check(allRead, "every real packet reads as a point packet");
      check(counts, "  and keeps exactly the points the Python decoder kept");
      check(contiguous == l2fixture::PACKETS, "  with contiguous sequence numbers");
      check(scaleSame, "  and the calibrated range scale, 0.000981, not a round 0.001");
      check(
          dataCrc && !headCrc,
          "  every one's crc is over its data alone - over header and data, none matches"
      );

      // The stream opens with a packet whose every range is 0.
      openl2::Decoded d0;
      d0.kept = 99;
      check(
          openl2::readPoints(l2fixture::BYTES[0].data(), l2fixture::BYTES[0].size(), d0) && d0.kept == 0,
          "the stream's all-zero opener reads, and keeps no point"
      );
      check(
          d0.sweep.pointNum == 300,
          "  though it states 300 slots, so an empty packet is not a short one"
      );

      // Each golden point to a tenth of a millimeter. The SDK works in float and
      // this in double; both agree with Python's double far inside this.
      constexpr Float64 TOLERANCE_M = 1e-4;
      Size matched = 0;
      Float64 worst = 0.0;
      for(const l2fixture::Golden& g : l2fixture::GOLDEN)
      {
          const auto& bytes = l2fixture::BYTES[g.packet];
          openl2::Decoded dec;
          if(!openl2::readPoints(bytes.data(), bytes.size(), dec))
          {
              continue;
          }
          // Matched by SLOT, the ray the golden names, and not by nearness: a
          // nearest-point search could pass on the wrong point.
          for(Size k = 0; k < dec.kept; ++k)
          {
              if(dec.points[k].slot != g.index)
              {
                  continue;
              }
              const Float64 dx = dec.points[k].x - g.x;
              const Float64 dy = dec.points[k].y - g.y;
              const Float64 dz = dec.points[k].z - g.z;
              const Float64 e = std::sqrt(dx * dx + dy * dy + dz * dz);
              worst = e > worst ? e : worst;
              matched += e < TOLERANCE_M ? 1 : 0;
              break;
          }
      }
      std::printf(
          "        %zu of %zu golden points matched, worst %.2e m apart\n",
          matched,
          l2fixture::GOLDEN.size(),
          worst
      );
      check(
          matched == l2fixture::GOLDEN.size(),
          "every golden point is decoded to a tenth of a millimeter"
      );
  }

  Void testPointRefusals()
  {
      std::printf("\n-- what must not read as a point packet --\n");
      const auto& good = l2fixture::BYTES[1];
      openl2::Decoded dec;
      dec.kept = 7;
      check(
          !openl2::readPoints(good.data(), good.size() - 1, dec),
          "a truncated packet is refused"
      );
      check(dec.kept == 7, "  and touches nothing");

      // The 1036 the protocol header's @note claims is not a point packet on
      // this firmware; the real one is 1044.
      check(
          openl2::POINT_PACKET_BYTES == 1044,
          "a point packet is 1044 bytes, not the header's 1036"
      );

      auto lies = good;
      openl2::writeU32(lies.data() + openl2::HEADER_BYTES + 116, 301);
      check(
          !openl2::readPoints(lies.data(), lies.size(), dec),
          "a packet claiming 301 slots is refused"
      );

      auto other = good;
      openl2::writeU32(other.data() + 4, openl2::TYPE_IMU);
      check(
          !openl2::readPoints(other.data(), other.size(), dec),
          "an IMU packet is not a point packet"
      );
  }
}

namespace
{
  // THE REST OF THE COMMANDS, from the SDK's DISASSEMBLY and checksummed in Python
  // with zlib, not from this header.
  //
  // setLidarWorkMode: 55 AA 05 0A | D2 07 00 00, type 2002 and NOT the header's
  // 107 | 1C 00 00 00, 28 bytes | the mode | crc of the mode's 4 bytes | 0 | 00 FF
  constexpr Array<UInt8, 28> GOLDEN_WORK_MODE_0 = {
      0x55, 0xAA, 0x05, 0x0A, 0xD2, 0x07, 0x00, 0x00, 0x1C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
      0x1C, 0xDF, 0x44, 0x21, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF,
  };
  constexpr Array<UInt8, 28> GOLDEN_WORK_MODE_IMU_OFF = {
      0x55, 0xAA, 0x05, 0x0A, 0xD2, 0x07, 0x00, 0x00, 0x1C, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00,
      0x4B, 0x48, 0x26, 0xAE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF,
  };
  // 0x17: every bit but serial.
  constexpr Array<UInt8, 28> GOLDEN_WORK_MODE_ALL_SAFE = {
      0x55, 0xAA, 0x05, 0x0A, 0xD2, 0x07, 0x00, 0x00, 0x1C, 0x00, 0x00, 0x00, 0x17, 0x00, 0x00, 0x00,
      0x3A, 0xB0, 0x8A, 0xEC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF,
  };
  // resetLidar: user command 1, value 1.
  constexpr Array<UInt8, 32> GOLDEN_RESET = {
      0x55, 0xAA, 0x05, 0x0A, 0x64, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
      0x01, 0x00, 0x00, 0x00, 0x92, 0xB8, 0x34, 0x11, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF,
  };
  // User command 6, value 0: no SDK function sends it, so no disassembly backs the value.
  constexpr Array<UInt8, 32> GOLDEN_CONFIG_GET = {
      0x55, 0xAA, 0x05, 0x0A, 0x64, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00,
      0x00, 0x00, 0x00, 0x00, 0xEE, 0xD6, 0x4D, 0xA3, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF,
  };
  // sendRequestOfLidarParam: type 2000, cmd 3, value 3.
  constexpr Array<UInt8, 32> GOLDEN_PARAM = {
      0x55, 0xAA, 0x05, 0x0A, 0xD0, 0x07, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00,
      0x03, 0x00, 0x00, 0x00, 0x64, 0x77, 0x18, 0xF9, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF,
  };
  // sendRequestOfTimeDelay's frame: type 2000, cmd 6, its count - here 1. The
  // SDK's own first probe carries 101 (LATENCY_SEQ_START); the shape is the same.
  constexpr Array<UInt8, 32> GOLDEN_LATENCY_1 = {
      0x55, 0xAA, 0x05, 0x0A, 0xD0, 0x07, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00,
      0x01, 0x00, 0x00, 0x00, 0x8B, 0xB1, 0xF1, 0x1B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF,
  };
  // syncLidarTimeStamp at the README's 1730191291.304411172: type 106, sec, nsec.
  constexpr Array<UInt8, 32> GOLDEN_TIME_STAMP = {
      0x55, 0xAA, 0x05, 0x0A, 0x6A, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0xBB, 0x9F, 0x20, 0x67,
      0x24, 0xF2, 0x24, 0x12, 0x1F, 0xB2, 0xC1, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF,
  };
  // User command 7 with 1 and with 0; what either means is known to nobody here.
  constexpr Array<UInt8, 32> GOLDEN_AUTO_STANDBY_ON = {
      0x55, 0xAA, 0x05, 0x0A, 0x64, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00,
      0x01, 0x00, 0x00, 0x00, 0x15, 0xB1, 0x5B, 0xD7, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF,
  };
  constexpr Array<UInt8, 32> GOLDEN_AUTO_STANDBY_OFF = {
      0x55, 0xAA, 0x05, 0x0A, 0x64, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00,
      0x00, 0x00, 0x00, 0x00, 0x70, 0xD6, 0xE7, 0x6F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF,
  };

  static_assert(
      openl2::workModeFrame(0).value() == GOLDEN_WORK_MODE_0,
      "not setLidarWorkMode(0)"
  );
  static_assert(
      openl2::workModeFrame(openl2::WORK_IMU_OFF).value() == GOLDEN_WORK_MODE_IMU_OFF,
      "not setLidarWorkMode(4)"
  );
  static_assert(
      openl2::workModeFrame(0x17).value() == GOLDEN_WORK_MODE_ALL_SAFE,
      "not setLidarWorkMode(0x17)"
  );
  static_assert(openl2::resetFrame() == GOLDEN_RESET, "reset is not the packet resetLidar sends");
  static_assert(openl2::configGetFrame() == GOLDEN_CONFIG_GET, "not user command 6, value 0");
  static_assert(openl2::paramRequestFrame() == GOLDEN_PARAM, "not sendRequestOfLidarParam's");
  static_assert(openl2::latencyFrame(1) == GOLDEN_LATENCY_1, "not sendRequestOfTimeDelay's");
  static_assert(
      openl2::timeStampFrame(1730191291u, 304411172u) == GOLDEN_TIME_STAMP,
      "not syncLidarTimeStamp's"
  );
  static_assert(openl2::autoStandbyFrame(1).value() == GOLDEN_AUTO_STANDBY_ON);
  static_assert(openl2::autoStandbyFrame(0).value() == GOLDEN_AUTO_STANDBY_OFF);

  // THE SERIAL BIT IS REFUSED BEFORE ANYTHING RUNS. A lidar sent it stops talking
  // Ethernet at its next restart, and nothing on this cable can undo that.
  static_assert(
      !openl2::workModeFrame(openl2::WORK_SERIAL).has_value(),
      "a work mode with the serial bit must never be built"
  );

  Void testWorkMode()
  {
      std::printf("\n-- the work mode: what the lidar keeps across power cycles --\n");
      check(
          openl2::WORK_WIDE_FOV == 1u && openl2::WORK_2D == 2u && openl2::WORK_IMU_OFF == 4u
              && openl2::WORK_SERIAL == 8u && openl2::WORK_WAIT_FOR_START == 16u,
          "the five bits are the README's table, bit 0 to bit 4"
      );
      const Opt<openl2::WorkModeFrame> zero = openl2::workModeFrame(0);
      check(
          zero.has_value() && *zero == GOLDEN_WORK_MODE_0,
          "mode 0 is byte for byte setLidarWorkMode's"
      );
      const Opt<openl2::WorkModeFrame> off = openl2::workModeFrame(openl2::WORK_IMU_OFF);
      check(off.has_value() && *off == GOLDEN_WORK_MODE_IMU_OFF, "  and so is IMU off");
      const Opt<openl2::WorkModeFrame> all = openl2::workModeFrame(0x17);
      check(all.has_value() && *all == GOLDEN_WORK_MODE_ALL_SAFE, "  and every bit but serial");
      if(!zero.has_value())
      {
          return;
      }
      const openl2::WorkModeFrame& p = *zero;
      openl2::Header h;
      check(
          openl2::readHeader(p.data(), p.size(), h) && h.size == 28,
          "28 bytes, the size it states"
      );
      check(
          h.type == openl2::TYPE_WORK_MODE_SET && h.type == 2002,
          "  as type 2002, what the compiled SDK sends"
      );
      check(
          h.type != openl2::TYPE_WORK_MODE_REPORT,
          "  and NOT the header's 107, which is the report"
      );
      check(
          openl2::readU32(p.data() + 16) == openl2::crc32(p.data() + 12, 4)
              && openl2::readU32(p.data() + 16) != openl2::crc32(p.data(), 16),
          "  the crc over the mode's 4 bytes alone"
      );
      Bool placed = true;
      for(UInt32 bit : {0u, 1u, 2u, 4u})
      {
          const Opt<openl2::WorkModeFrame> one = openl2::workModeFrame(1u << bit);
          placed = placed && one.has_value() && openl2::readU32(one->data() + 12) == (1u << bit);
      }
      check(placed, "each buildable bit lands in the mode word, little-endian");

      check(
          !openl2::workModeFrame(openl2::WORK_SERIAL).has_value(),
          "SERIAL IS REFUSED: the README's own serial example, 8"
      );
      check(
          !openl2::workModeFrame(openl2::WORK_SERIAL | openl2::WORK_IMU_OFF).has_value(),
          "  and serial beside any other bit"
      );
      Int32 refused = 0;
      for(UInt32 bit = 5; bit < 32; ++bit)
      {
          refused += openl2::workModeFrame(1u << bit).has_value() ? 0 : 1;
      }
      check(refused == 27, "every reserved bit, 5 to 31, is refused");
      check(
          !openl2::workModeFrame(0x3FFFFFu).has_value(),
          "  including 0x3FFFFF, which the SDK's own mask would pass"
      );
      check(!openl2::workModeFrame(0xFFFFFFFFu).has_value(), "  and every bit at once");
  }

  Void testOtherCommands()
  {
      std::printf("\n-- restart, config, parameters, clock and latency --\n");
      check(
          openl2::resetFrame() == GOLDEN_RESET,
          "reset is resetLidar's: user command 1, value 1"
      );
      check(openl2::configGetFrame() == GOLDEN_CONFIG_GET, "config get: user command 6, value 0");
      check(
          openl2::paramRequestFrame() == GOLDEN_PARAM,
          "the parameter request is the SDK's: 2000, cmd 3, value 3"
      );
      check(
          openl2::timeStampFrame(1730191291u, 304411172u) == GOLDEN_TIME_STAMP,
          "the clock sync is syncLidarTimeStamp's: type 106, sec, nsec"
      );
      const openl2::Frame sync = openl2::timeStampFrame(1730191291u, 304411172u);
      check(
          openl2::readU32(sync.data() + 20) == openl2::crc32(sync.data() + 12, 8),
          "  its crc over the 8 stamp bytes alone"
      );
      check(
          openl2::latencyFrame(1) == GOLDEN_LATENCY_1,
          "the latency probe: 2000, cmd 6, its count"
      );
      const openl2::Frame two = openl2::latencyFrame(2);
      check(
          openl2::readU32(two.data() + 16) == 2 && openl2::readU32(two.data() + 12) == 6,
          "  the count is the value, the command stays 6"
      );
      check(
          openl2::CMD_LATENCY != openl2::USER_CMD_LATENCY,
          "  and it is the second family's 6, not USER_CMD_LATENCY's 4"
      );

      const Opt<openl2::Frame> on = openl2::autoStandbyFrame(1);
      const Opt<openl2::Frame> offAuto = openl2::autoStandbyFrame(0);
      check(
          on.has_value() && *on == GOLDEN_AUTO_STANDBY_ON && offAuto.has_value()
              && *offAuto == GOLDEN_AUTO_STANDBY_OFF,
          "auto standby: user command 7, with 1 or 0"
      );
      check(
          !openl2::autoStandbyFrame(2).has_value(),
          "  and nothing else, since nobody says what a value means"
      );

      // THE LATENCY ACK. The SDK matches cmd_type 6 and its count; a config get's
      // ACK carries cmd_type 6 too, from the other family, and must not pass.
      openl2::Ack a;
      a.packetType = openl2::TYPE_COMMAND;
      a.cmdType = openl2::CMD_LATENCY;
      a.cmdValue = 5;
      a.status = openl2::ACK_SUCCESS;
      check(openl2::answersLatency(a, 5), "an ACK of cmd 6 with probe 5's count answers probe 5");
      check(!openl2::answersLatency(a, 6), "  but not probe 6: a late answer is not the latest");
      openl2::Ack unechoed = a;
      unechoed.cmdValue = 0;
      check(
          openl2::answersLatency(unechoed, 101),
          "  one with value 0 answers too: the real unit's ACKs do not echo the value"
      );
      openl2::Ack cfg = a;
      cfg.packetType = openl2::TYPE_USER_CMD;
      check(
          !openl2::answersLatency(cfg, 5),
          "  and a config get's ACK, user cmd 6, answers no probe"
      );
      cfg.cmdValue = 0;
      check(!openl2::answersLatency(cfg, 101), "  not even with value 0");
      // Value 0 stands for the count only from the second family: the ACK of a
      // clock sync, type 106, says nothing of which cmd it carried.
      openl2::Ack stamped = unechoed;
      stamped.packetType = openl2::TYPE_TIME_STAMP;
      check(
          !openl2::answersLatency(stamped, 101),
          "  nor another type's ACK with cmd 6 and value 0"
      );
      openl2::Ack standby = a;
      standby.cmdType = openl2::USER_CMD_STANDBY;
      check(!openl2::answersLatency(standby, 5), "  nor does a standby's");
      standby.cmdValue = 0;
      check(!openl2::answersLatency(standby, 101), "  with value 0 either");
  }
}

namespace
{
  // THE README'S FIRST IMU SAMPLE as a packet: seq 87, 1730191291.304411172, its
  // four quaternion words in wire order, gyro and accel. Laid out and checksummed
  // in Python from LidarImuDataPacket, not from readImu.
  constexpr Array<UInt8, 80> GOLDEN_IMU = {
      0x55, 0xAA, 0x05, 0x0A, 0x68, 0x00, 0x00, 0x00, 0x50, 0x00, 0x00, 0x00, 0x57, 0x00, 0x00, 0x00,
      0x38, 0x00, 0x00, 0x00, 0xBB, 0x9F, 0x20, 0x67, 0x24, 0xF2, 0x24, 0x12, 0xBE, 0x9F, 0xBA, 0xBE,
      0x48, 0x50, 0xFC, 0x3B, 0x9C, 0x33, 0x22, 0x3C, 0x9B, 0xE6, 0x6D, 0x3F, 0x7A, 0x36, 0xAB, 0x3C,
      0x26, 0xE4, 0x83, 0xBD, 0xD7, 0x34, 0x6F, 0x3C, 0xE5, 0xD0, 0x62, 0x3E, 0x2B, 0x18, 0xB5, 0x3E,
      0xB1, 0x50, 0x19, 0x41, 0x8C, 0x0A, 0x1D, 0xAB, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF,
  };

  // Counted from the header's structs: FrameHeader, DataInfo, four floats, three,
  // three, FrameTail. The @note says 156.
  static_assert(openl2::IMU_PACKET_BYTES == 12 + 16 + 4 * 4 + 3 * 4 + 3 * 4 + 12);
  static_assert(openl2::IMU_PACKET_BYTES == 80);

  [[nodiscard]] constexpr Float64 degrees(Float64 rad)
  {
      return rad * 180.0 / 3.14159265358979323846;
  }

  Void testImu()
  {
      std::printf("\n-- IMU packets --\n");
      openl2::Imu s;
      check(
          openl2::readImu(GOLDEN_IMU.data(), GOLDEN_IMU.size(), s),
          "the README's sample reads"
      );
      check(
          s.seq == 87 && s.stampSec == 1730191291u && s.stampNsec == 304411172u,
          "  seq 87, its stamp"
      );
      check(
          s.quatWxyz[0] == -0.3645f && s.quatWxyz[1] == 0.0077f && s.quatWxyz[2] == 0.0099f
              && s.quatWxyz[3] == 0.9293f,
          "  the quaternion as the wire has it, w first"
      );
      check(
          s.gyro[0] == 0.0209f && s.gyro[1] == -0.0644f && s.gyro[2] == 0.0146f,
          "  the gyro, rad/s"
      );
      check(
          s.accel[0] == 0.2215f && s.accel[1] == 0.3537f && s.accel[2] == 9.5822f,
          "  the accelerometer, m/s^2"
      );
      check(
          openl2::readU32(GOLDEN_IMU.data() + 68) == openl2::crc32(GOLDEN_IMU.data() + 12, 56)
              && openl2::readU32(GOLDEN_IMU.data() + 68) != openl2::crc32(
                  GOLDEN_IMU.data(),
                  68
              ),
          "  its crc is over the 56 data bytes, not the header too"
      );

      // What must not read as an IMU sample, each touching nothing.
      openl2::Imu untouched;
      untouched.seq = 999;
      auto crc = GOLDEN_IMU;
      crc[40] ^= 0x01u;
      check(
          !openl2::readImu(crc.data(), crc.size(), untouched) && untouched.seq == 999,
          "one flipped bit in the data: the crc refuses it, touching nothing"
      );
      check(!openl2::readImu(GOLDEN_IMU.data(), 79, untouched), "a truncated packet is refused");
      Array<UInt8, 81> longer = {};
      for(Size i = 0; i < GOLDEN_IMU.size(); ++i)
      {
          longer[i] = GOLDEN_IMU[i];
      }
      check(
          !openl2::readImu(longer.data(), longer.size(), untouched),
          "  and so is a datagram longer than it states"
      );
      auto other = GOLDEN_IMU;
      openl2::writeU32(other.data() + 4, openl2::TYPE_POINT);
      check(
          !openl2::readImu(other.data(), other.size(), untouched),
          "the right bytes under another type are not an IMU packet"
      );
      auto open = GOLDEN_IMU;
      open[79] = 0x00;
      check(
          !openl2::readImu(open.data(), open.size(), untouched),
          "a tail that is not closed is refused"
      );
      auto lies = GOLDEN_IMU;
      openl2::writeU32(lies.data() + 8, 76);
      check(
          !openl2::readImu(lies.data(), lies.size(), untouched),
          "a stated size that disagrees too"
      );
      check(untouched.seq == 999, "  and none of them wrote a thing");

      // The real unit's point packets carry 0 or their own type in msg_type_check,
      // so nothing may read it.
      auto marked = GOLDEN_IMU;
      openl2::writeU32(marked.data() + 72, openl2::TYPE_IMU);
      openl2::Imu m;
      check(
          openl2::readImu(marked.data(), marked.size(), m) && m.seq == 87,
          "msg_type_check set, as the real unit sets it: still read"
      );
      const auto& points = l2fixture::BYTES[1];
      check(
          !openl2::readImu(points.data(), points.size(), m),
          "a point packet is not an IMU packet"
      );
  }

  // A packet whole in every way the header can say - its stated size, a closed
  // tail, a good crc over its data - at any length. What refuses one of these at
  // the wrong length is the reader's own length check and nothing else.
  [[nodiscard]] Vec<UInt8> wholePacket(UInt32 type, Size bytes)
  {
      Vec<UInt8> p(bytes, 0);
      for(Size i = 0; i < 4; ++i)
      {
          p[i] = openl2::MAGIC[i];
      }
      openl2::writeU32(p.data() + 4, type);
      openl2::writeU32(p.data() + 8, static_cast<UInt32>(bytes));
      const Size tail = bytes - openl2::TAIL_BYTES;
      openl2::writeU32(
          p.data() + tail,
          openl2::crc32(p.data() + openl2::HEADER_BYTES, tail - openl2::HEADER_BYTES)
      );
      p[bytes - 2] = openl2::TAIL[0];
      p[bytes - 1] = openl2::TAIL[1];
      return p;
  }

  Void testLengths()
  {
      std::printf("\n-- each reader's own length check --\n");
      openl2::Header h;
      const Vec<UInt8> imuRight = wholePacket(openl2::TYPE_IMU, openl2::IMU_PACKET_BYTES);
      const Vec<UInt8> imuLong = wholePacket(openl2::TYPE_IMU, openl2::IMU_PACKET_BYTES + 4);
      openl2::Imu imu;
      check(
          openl2::readImu(imuRight.data(), imuRight.size(), imu),
          "a whole IMU packet of 80 bytes reads"
      );
      check(
          openl2::readHeader(imuLong.data(), imuLong.size(), h) && openl2::dataCrcOk(
              imuLong.data(),
              imuLong.size()
          ),
          "  one of 84, whole by its header, tail and crc"
      );
      check(!openl2::readImu(imuLong.data(), imuLong.size(), imu), "  is refused all the same");

      UniqPtr<openl2::Decoded2D> d2 = makeUniq<openl2::Decoded2D>();
      const Vec<UInt8> twoRight = wholePacket(
          openl2::TYPE_POINT_2D,
          openl2::POINT_2D_PACKET_BYTES
      );
      // 5528 is what the protocol header's own comment says a 2D packet is.
      const Vec<UInt8> twoHeader = wholePacket(openl2::TYPE_POINT_2D, 5528);
      check(
          openl2::readPoints2D(twoRight.data(), twoRight.size(), *d2),
          "a whole 2D packet of 5536 bytes reads"
      );
      check(
          openl2::readHeader(twoHeader.data(), twoHeader.size(), h)
              && !openl2::readPoints2D(twoHeader.data(), twoHeader.size(), *d2),
          "  one of the header comment's 5528, whole otherwise, is refused"
      );

      openl2::Decoded d3;
      const Vec<UInt8> threeHeader = wholePacket(openl2::TYPE_POINT, 1036);
      check(
          openl2::readHeader(threeHeader.data(), threeHeader.size(), h)
              && !openl2::readPoints(threeHeader.data(), threeHeader.size(), d3),
          "and a point packet of the header comment's 1036, where the real unit sends 1044"
      );
  }

  // THE QUATERNION ORDER, decided by the README's own sample: a level lidar's
  // orientation must agree with its gravity.
  Void testQuaternionOrder()
  {
      std::printf("\n-- the quaternion is (w, x, y, z): the README's sample says so --\n");
      check(
          openl2::QUAT_WIRE_WXYZ == Array<Size,
          4>{0, 1, 2, 3},
          "w is read from the first wire slot"
      );
      openl2::Imu s;
      if(!openl2::readImu(GOLDEN_IMU.data(), GOLDEN_IMU.size(), s))
      {
          check(false, "the README's sample reads");
          return;
      }
      const Opt<Float64> right = openl2::gravityErrorRad(s);
      // The same four words taken as the example's printf labels them, (x, y, z, w).
      openl2::Imu xyzw = s;
      xyzw.quatWxyz = {s.quatWxyz[3], s.quatWxyz[0], s.quatWxyz[1], s.quatWxyz[2]};
      const Opt<Float64> wrong = openl2::gravityErrorRad(xyzw);
      std::printf(
          "        read (w, x, y, z): %.2f deg from gravity; read (x, y, z, w): %.2f deg\n",
          right.has_value() ? degrees(*right) : -1.0,
          wrong.has_value() ? degrees(*wrong) : -1.0
      );
      check(
          right.has_value() && degrees(*right) < 2.0 && openl2::gravityAgrees(s),
          "read w first, it agrees with its gravity to under 2 deg"
      );
      check(
          wrong.has_value() && degrees(*wrong) > 30.0 && !openl2::gravityAgrees(xyzw),
          "read w last, as the example's label has it, it is tens of degrees out"
      );

      // The README's second sample, seq 88, says the same.
      openl2::Imu next;
      next.quatWxyz = {-0.3646f, 0.0077f, 0.0099f, 0.9293f};
      next.accel = {0.1608f, 0.3222f, 9.7098f};
      check(openl2::gravityAgrees(next), "  and so does its second sample");

      // The geometry on its own, with nothing from the README: which way up is.
      openl2::Imu level;
      level.accel = {0.0f, 0.0f, 9.81f};
      const Opt<Float64> flat = openl2::gravityErrorRad(level);
      check(flat.has_value() && *flat < 1e-9, "no rotation and gravity up +Z: no error");
      openl2::Imu side = level;
      side.accel = {9.81f, 0.0f, 0.0f};
      const Opt<Float64> ninety = openl2::gravityErrorRad(side);
      check(
          ninety.has_value() && std::fabs(degrees(*ninety) - 90.0) < 1e-6,
          "  gravity along +X instead: 90 deg"
      );
      // A quarter turn about X takes the IMU's +Y to the world's up, so a still
      // IMU turned so reads gravity's reaction along its own +Y.
      openl2::Imu rolled;
      const Float32 h = static_cast<Float32>(std::sqrt(0.5));
      rolled.quatWxyz = {h, h, 0.0f, 0.0f};
      rolled.accel = {0.0f, 9.81f, 0.0f};
      check(openl2::gravityAgrees(rolled), "a quarter turn about X: up is the IMU's +Y");
      rolled.accel = {0.0f, -9.81f, 0.0f};
      check(!openl2::gravityAgrees(rolled), "  and gravity along -Y is 180 deg out");

      // AN IMU THAT IS OFF SENDS ZEROS, and zeros must never read as agreement.
      openl2::Imu zeros;
      zeros.quatWxyz = {0.0f, 0.0f, 0.0f, 0.0f};
      check(
          !openl2::gravityErrorRad(zeros).has_value() && !openl2::gravityAgrees(zeros),
          "all zeros: no answer, and never agreement"
      );
      openl2::Imu still;
      check(
          !openl2::gravityErrorRad(still).has_value() && !openl2::gravityAgrees(still),
          "  nor an identity with no gravity in it"
      );
      openl2::Imu noQuat = s;
      noQuat.quatWxyz = {0.0f, 0.0f, 0.0f, 0.0f};
      check(
          !openl2::gravityErrorRad(noQuat).has_value() && !openl2::gravityAgrees(noQuat),
          "  nor real gravity beside a zero quaternion"
      );

      check(
          openl2::IMU_IN_LIDAR_M[0] == 0.0f && openl2::IMU_IN_LIDAR_M[2] == 0.0f,
          "the IMU sits at the lidar's origin, as the SDK README gives it"
      );
  }

  Void writeF32(UInt8* p, Float32 v)
  {
      openl2::writeU32(p, std::bit_cast<UInt32>(v));
  }

  // THE FOUR InsideState FIELDS readPoints used to skip, at their offsets.
  Void testSweepHead()
  {
      std::printf("\n-- the point packet's inside state --\n");
      const auto& real = l2fixture::BYTES[1];
      openl2::Decoded dec;
      check(openl2::readPoints(real.data(), real.size(), dec), "a real packet reads");
      const openl2::Sweep& s = dec.sweep;
      std::printf(
          "        the real unit: lost %g / %g, APD %.4f V, laser %.4f V, APD %.2f C\n",
          s.packetLostUp,
          s.packetLostDown,
          s.apdVoltageV,
          s.laserVoltageV,
          s.apdTempC
      );
      check(
          s.packetLostUp == 0.0f && s.packetLostDown == 0.0f,
          "  packet_lost up and down: 0, as always"
      );
      check(std::fabs(s.apdVoltageV - 149.4118f) < 1e-3f, "  the APD at 149.41 V");
      check(std::fabs(s.laserVoltageV - 49.822f) < 1e-3f, "  the laser at 49.82 V");

      // A distinct value at each offset, so two fields swapped cannot pass.
      auto marked = real;
      UInt8* d = marked.data() + openl2::HEADER_BYTES;
      writeF32(d + 24, 7.5f);
      writeF32(d + 28, 1.25f);
      writeF32(d + 32, 2.5f);
      writeF32(d + 36, 41.0f);
      writeF32(d + 40, 150.75f);
      writeF32(d + 44, 49.5f);
      writeF32(d + 48, 33.0f);
      openl2::Decoded m;
      check(
          openl2::readPoints(marked.data(), marked.size(), m),
          "the same packet, each field marked"
      );
      const openl2::Sweep& t = m.sweep;
      check(
          t.dirty == 7.5f && t.apdTempC == 41.0f && t.imuTempC == 33.0f,
          "  dirty at 24, APD temperature at 36, IMU's at 48"
      );
      check(t.packetLostUp == 1.25f, "  packet_lost_up at 28");
      check(t.packetLostDown == 2.5f, "  packet_lost_down at 32");
      check(t.apdVoltageV == 150.75f, "  apd_voltage at 40");
      check(t.laserVoltageV == 49.5f, "  laser_voltage at 44");
      check(
          m.kept == dec.kept && t.calib.rangeScale == s.calib.rangeScale && t.seq == s.seq,
          "  and nothing else moved"
      );
  }
}

namespace
{
  constexpr Float32 QUARTER = 1.57079632679489661923f;

  // A 2D packet laid out from Lidar2DPointData by hand, its CRC and all. Chosen so
  // the answers can be worked on paper: alpha starts a quarter turn up and steps
  // a quarter turn, so the rays run along +Z, -Y, -Z, +Y in turn. angle_min and
  // the bias do NOT cancel, so a decoder that drops either one, or both, puts
  // every ray a turn-fraction off. b_axis, beta and xi are set, and the 2D
  // transform must ignore them, as the SDK's does.
  [[nodiscard]] Vec<UInt8> packet2D(UInt32 pointNum)
  {
      Vec<UInt8> p(openl2::POINT_2D_PACKET_BYTES, 0);
      for(Size i = 0; i < 4; ++i)
      {
          p[i] = openl2::MAGIC[i];
      }
      openl2::writeU32(p.data() + 4, openl2::TYPE_POINT_2D);
      openl2::writeU32(p.data() + 8, static_cast<UInt32>(p.size()));
      UInt8* d = p.data() + 12;
      openl2::writeU32(d + 0, 41);        // seq
      openl2::writeU32(d + 4, 5512);      // payload_size
      writeF32(d + 40, 149.5f);             // apd_voltage
      writeF32(d + 52, 0.05f);              // a_axis_dist
      writeF32(d + 56, 0.9f);               // b_axis_dist, which 2D drops
      writeF32(d + 64, 0.25f);              // alpha_angle_bias
      writeF32(d + 68, 0.3f);               // beta_angle, dropped
      writeF32(d + 72, 0.2f);               // xi_angle, dropped
      writeF32(d + 76, -300.0f);            // range_bias, mm
      writeF32(d + 80, 0.001f);             // range_scale
      writeF32(d + 84, 0.0046f);            // scan_period
      writeF32(d + 88, 0.05f);              // range_min
      writeF32(d + 92, 30.0f);              // range_max
      writeF32(d + 96, QUARTER - 0.25f);    // angle_min: with the bias, alpha starts at +Z
      writeF32(d + 100, QUARTER);           // angle_increment
      writeF32(d + 104, 8e-6f);             // time_increment
      openl2::writeU32(d + 108, pointNum);
      const auto range = [&](Size slot, UInt32 raw) {
          p[12 + 112 + 2 * slot] = static_cast<UInt8>(raw & 0xFFu);
          p[12 + 112 + 2 * slot + 1] = static_cast<UInt8>(raw >> 8);
      };
      range(0, 2300);      // 2.0 m along +Z
      range(1, 1300);      // 1.0 m along -Y
      range(3, 40300);     // 40 m: past range_max
      range(4, 320);       // 2 cm: short of range_min
      range(6, 1800);      // 1.5 m along -Z, seven quarter turns on
      range(1799, 1300);   // 1.0 m along +Y, the last slot: 1800 quarters, whole turns
      for(Size j = 0; j < openl2::POINTS_2D_PER_PACKET; ++j)
      {
          p[12 + 3712 + j] = static_cast<UInt8>(j % 251 + 1);
      }
      openl2::writeU32(p.data() + p.size() - 12, openl2::crc32(p.data() + 12, p.size() - 24));
      p[p.size() - 2] = openl2::TAIL[0];
      p[p.size() - 1] = openl2::TAIL[1];
      return p;
  }

  [[nodiscard]] Bool near(const openl2::Point& p, Float32 y, Float32 z, Float32 tol)
  {
      return p.x == 0.0f && std::fabs(p.y - y) < tol && std::fabs(p.z - z) < tol;
  }

  // Counted from Lidar2DPointData: DataInfo, LidarInsideState, LidarCalibParam,
  // six floats and point_num, 1800 u16 ranges, 1800 u8 intensities.
  static_assert(
      openl2::POINT_2D_PACKET_BYTES == 12 + 16 + 9 * 4 + 8 * 4 + 7 * 4 + 1800 * 2 + 1800 + 12
  );
  // And what the compiled runParse copies of a type-103 packet.
  static_assert(openl2::POINT_2D_PACKET_BYTES == 0x15A0);

  Void test2D()
  {
      std::printf("\n-- 2D packets: WORK_2D, never seen from the real unit --\n");
      const Vec<UInt8> p = packet2D(1800);
      UniqPtr<openl2::Decoded2D> dec = makeUniq<openl2::Decoded2D>();
      check(openl2::readPoints2D(p.data(), p.size(), *dec), "a 2D packet laid out by hand reads");
      check(dec->kept == 4, "  keeping 4: no return, too far and too near are dropped");
      const openl2::Sweep& s = dec->sweep;
      check(
          s.seq == 41 && s.pointNum == 1800 && s.apdVoltageV == 149.5f && s.scanPeriodS == 0.0046f,
          "  its head read as a 3D packet's is"
      );
      check(
          s.hAngleStartRad == 0.0f && s.hAngleStepRad == 0.0f,
          "  with no horizontal angle, as it has none"
      );
      if(dec->kept != 4)
      {
          return;
      }
      const openl2::Point& a = dec->points[0];
      const openl2::Point& b = dec->points[1];
      const openl2::Point& c = dec->points[2];
      const openl2::Point& e = dec->points[3];
      std::printf(
          "        (%.4f %.4f %.4f) (%.4f %.4f %.4f) (%.4f %.4f %.4f) (%.4f %.4f %.4f)\n",
          a.x,
          a.y,
          a.z,
          b.x,
          b.y,
          b.z,
          c.x,
          c.y,
          c.z,
          e.x,
          e.y,
          e.z
      );
      check(near(a, 0.0f, 2.05f, 1e-4f) && a.slot == 0, "slot 0: 2 m up, lifted by a_axis");
      check(near(b, -1.0f, 0.05f, 1e-4f) && b.slot == 1, "slot 1: a quarter turn on, 1 m along -Y");
      check(near(c, 0.0f, -1.45f, 1e-4f) && c.slot == 6, "slot 6: 1.5 m down");
      check(near(e, 1.0f, 0.05f, 1e-3f) && e.slot == 1799, "slot 1799: 1 m along +Y");
      check(
          std::fabs(a.rangeM - 2.0f) < 1e-4f && std::fabs(e.timeS - 1799 * 8e-6f) < 1e-7f,
          "  ranges with the bias taken off, times from the sweep's own step"
      );
      check(
          a.intensity == 1 && b.intensity == 2 && c.intensity == 7,
          "  and each its own intensity"
      );

      const Vec<UInt8> few = packet2D(6);
      check(
          openl2::readPoints2D(few.data(), few.size(), *dec) && dec->kept == 2,
          "point_num 6: the slots past it are not read"
      );

      // What must not read as one.
      Vec<UInt8> bad = p;
      bad[12 + 112] ^= 0x01u;
      check(
          !openl2::readPoints2D(bad.data(), bad.size(), *dec),
          "a flipped bit: the crc refuses it"
      );
      const Vec<UInt8> tooMany = packet2D(1801);
      check(
          !openl2::readPoints2D(tooMany.data(), tooMany.size(), *dec),
          "1801 slots claimed is refused"
      );
      check(!openl2::readPoints2D(p.data(), p.size() - 1, *dec), "a truncated packet is refused");
      const auto& real = l2fixture::BYTES[1];
      check(!openl2::readPoints2D(real.data(), real.size(), *dec), "a 3D packet is not a 2D one");
      openl2::Decoded d3;
      openl2::Imu imu;
      check(
          !openl2::readPoints(p.data(), p.size(), d3) && !openl2::readImu(
              p.data(),
              p.size(),
              imu
          ),
          "  nor a 2D one a 3D or an IMU packet"
      );
  }
}

namespace
{
  // The real unit's answers, as they came off the wire (fixtures/l2_replies.hxx).
  constexpr const auto& REAL_CONFIG_REPLY = l2replies::CONFIG_REPLY;
  constexpr const auto& REAL_REPORT_MODE_1 = l2replies::REPORT_MODE_1;

  // The walk, and the reading, done by the compiler: a reader that took the
  // datagram as one packet does not build.
  static_assert(
      openl2::eachPacket(
          REAL_CONFIG_REPLY.data(),
          REAL_CONFIG_REPLY.size(),
          [](const UInt8*, Size) {}
      ).packets == 2,
      "the real config reply is two packets"
  );
  static_assert([] {
      UInt32 mode = 0;
      return openl2::readWorkModeReport(
          REAL_CONFIG_REPLY.data(),
          openl2::WORK_MODE_BYTES,
          mode
      ) && mode == 5;
  }(), "the real report reads mode 5");
  static_assert([] {
      UInt32 mode = 0;
      return openl2::readWorkModeReport(
          REAL_REPORT_MODE_1.data(),
          REAL_REPORT_MODE_1.size(),
          mode
      ) && mode == 1;
  }(), "the real report after setting mode 1 reads mode 1");
  static_assert(openl2::imuSeqLost(1023, 0) == 0, "a wrap of the IMU's 10-bit seq loses nothing");

  Void testConfigReply()
  {
      std::printf("\n-- the real config reply: one datagram, two packets --\n");
      Vec<Vec<UInt8>> packets;
      const openl2::Walked w = openl2::eachPacket(
          REAL_CONFIG_REPLY.data(),
          REAL_CONFIG_REPLY.size(),
          [&packets](const UInt8* p, Size n) {
              packets.emplace_back(p, p + n);
          }
      );
      check(
          w.packets == 2 && w.leftover == 0,
          "68 bytes split into two whole packets, nothing left over"
      );
      if(packets.size() != 2)
      {
          return;
      }
      check(packets[0].size() == 28 && packets[1].size() == 40, "  28 bytes, then 40");
      UInt32 mode = 99;
      check(
          openl2::readWorkModeReport(packets[0].data(), packets[0].size(), mode) && mode == 5,
          "the first is the work-mode report: mode 5, as the unit came"
      );
      openl2::Ack a;
      check(
          openl2::readAck(packets[1].data(), packets[1].size(), a) && a.packetType == openl2::TYPE_COMMAND
              && a.cmdType == 6 && a.cmdValue == 0 && a.status == openl2::ACK_SUCCESS,
          "the second an ACK: 2000/6/0, success - though a config get is user command 6"
      );
      check(
          openl2::dataCrcOk(packets[0].data(), 28) && openl2::dataCrcOk(packets[1].data(), 40),
          "  both with their crc over their data alone"
      );
      UInt32 untouched = 77;
      openl2::Ack whole;
      check(
          !openl2::readWorkModeReport(
              REAL_CONFIG_REPLY.data(),
              REAL_CONFIG_REPLY.size(),
              untouched
          )
              && !openl2::readAck(REAL_CONFIG_REPLY.data(), REAL_CONFIG_REPLY.size(), whole) && untouched == 77,
          "taken whole, as one packet, the datagram reads as neither"
      );

      // THE HAZARD, in the real bytes: nothing tells this ACK from a latency
      // probe's unechoed one, so the two are never in flight together.
      check(
          openl2::answersLatency(a, openl2::LATENCY_SEQ_START + 1),
          "the config get's real ACK passes for the answer to a latency probe"
      );
      Array<UInt8, 40> probeAck = {};
      for(Size i = 0; i < 4; ++i)
      {
          probeAck[i] = openl2::MAGIC[i];
      }
      openl2::writeU32(probeAck.data() + 4, openl2::TYPE_ACK);
      openl2::writeU32(probeAck.data() + 8, 40);
      openl2::writeU32(probeAck.data() + 12, openl2::TYPE_COMMAND);
      openl2::writeU32(probeAck.data() + 16, openl2::CMD_LATENCY);
      openl2::writeU32(probeAck.data() + 20, 0);
      openl2::writeU32(probeAck.data() + 24, openl2::ACK_SUCCESS);
      openl2::writeU32(probeAck.data() + 28, openl2::crc32(probeAck.data() + 12, 16));
      probeAck[39] = 0xFF;
      Bool same = true;
      for(Size i = 0; i < probeAck.size(); ++i)
      {
          same = same && probeAck[i] == packets[1][i];
      }
      check(same, "  byte for byte a success ACK of latency cmd 6 with value 0");

      const auto& standby = l2replies::STANDBY_ACK;
      openl2::Ack s;
      check(
          openl2::readAck(standby.data(), standby.size(), s) && s.packetType == openl2::TYPE_USER_CMD
              && s.cmdType == openl2::USER_CMD_STANDBY && s.cmdValue == 0 && s.status == openl2::ACK_SUCCESS
              && openl2::dataCrcOk(standby.data(), standby.size()),
          "the real standby ACK: 100/2/0, success, its crc over its data too"
      );
  }

  Void testWalk()
  {
      std::printf("\n-- walking a datagram, and where the walk stops --\n");
      const auto count = [](const UInt8* buf, Size n) {
          return openl2::eachPacket(buf, n, [](const UInt8*, Size) {});
      };
      const Array<UInt8, 1> none = {0};
      const openl2::Walked empty = count(none.data(), 0);
      check(
          empty.packets == 0 && empty.leftover == 0,
          "an empty datagram: no packet, nothing left over"
      );
      const auto& point = l2fixture::BYTES[1];
      const openl2::Walked one = count(point.data(), point.size());
      check(one.packets == 1 && one.leftover == 0, "one real point packet: one packet");

      // A tail cut short: the report whole, the ACK not.
      const openl2::Walked cut = count(REAL_CONFIG_REPLY.data(), REAL_CONFIG_REPLY.size() - 1);
      check(
          cut.packets == 1 && cut.leftover == 39,
          "one byte short: the report, and 39 bytes left over"
      );
      const openl2::Walked shorter = count(REAL_CONFIG_REPLY.data(), 27);
      check(shorter.packets == 0 && shorter.leftover == 27, "27 bytes: not even the report");

      // Garbage between the two stops the walk there: past it nothing says where
      // a packet would start.
      Vec<UInt8> junked(REAL_CONFIG_REPLY.begin(), REAL_CONFIG_REPLY.begin() + 28);
      junked.insert(junked.end(), {0x01, 0x02, 0x03});
      junked.insert(junked.end(), REAL_CONFIG_REPLY.begin() + 28, REAL_CONFIG_REPLY.end());
      const openl2::Walked junk = count(junked.data(), junked.size());
      check(
          junk.packets == 1 && junk.leftover == 43,
          "3 junk bytes between: the report, then 43 left over"
      );

      // Sizes that would walk off the end, or never move.
      auto lies = REAL_CONFIG_REPLY;
      openl2::writeU32(lies.data() + 8, 200);
      const openl2::Walked big = count(lies.data(), lies.size());
      check(
          big.packets == 0 && big.leftover == 68,
          "a report claiming 200 bytes: none, all 68 left over"
      );
      auto zero = REAL_CONFIG_REPLY;
      openl2::writeU32(zero.data() + 8, 0);
      const openl2::Walked stuck = count(zero.data(), zero.size());
      check(
          stuck.packets == 0 && stuck.leftover == 68,
          "  one claiming 0 stops the walk, rather than spin on it"
      );
      auto small = REAL_CONFIG_REPLY;
      openl2::writeU32(small.data() + 8, 23);
      check(
          count(small.data(), small.size()).packets == 0,
          "  and one smaller than a header and a tail"
      );
      auto open = REAL_CONFIG_REPLY;
      open[27] = 0x00;
      check(
          count(open.data(), open.size()).packets == 0,
          "a report whose tail is not closed where its size says"
      );
  }

  Void testWorkModeReport()
  {
      std::printf("\n-- the work-mode report: what the lidar says it keeps --\n");
      const Array<UInt8, 28> five = [] {
          Array<UInt8, 28> r = {};
          for(Size i = 0; i < r.size(); ++i)
          {
              r[i] = REAL_CONFIG_REPLY[i];
          }
          return r;
      }();
      UInt32 mode = 0;
      check(
          openl2::readWorkModeReport(REAL_REPORT_MODE_1.data(), 28, mode) && mode == 1,
          "after setting mode 1 it reports 1"
      );
      check(
          openl2::readU32(five.data() + 16) == openl2::crc32(five.data() + 12, 4)
              && openl2::readU32(five.data() + 16) != openl2::crc32(five.data(), 16)
              && openl2::readU32(REAL_REPORT_MODE_1.data() + 16) == openl2::crc32(
                  REAL_REPORT_MODE_1.data() + 12,
                  4
              ),
          "the crc is over the mode's 4 bytes alone - over header and mode it is another number"
      );
      // The lidar reports its mode in the frame setLidarWorkMode sends it in,
      // with the header's 107 where the SDK puts 2002.
      Opt<openl2::WorkModeFrame> set = openl2::workModeFrame(5);
      Bool sameButType = set.has_value();
      for(Size i = 0; sameButType && i < 28; ++i)
      {
          sameButType = (i >= 4 && i < 8) || (*set)[i] == five[i];
      }
      check(sameButType, "  byte for byte the SET of mode 5 but for its type");
      check(
          set.has_value() && !openl2::readWorkModeReport(set->data(), set->size(), mode) && mode == 1,
          "a SET, type 2002, is not a report, and touches nothing"
      );
      auto bent = five;
      bent[12] ^= 0x02u;
      check(
          !openl2::readWorkModeReport(bent.data(), bent.size(), mode) && mode == 1,
          "a flipped mode bit: the crc refuses it"
      );
      check(!openl2::readWorkModeReport(five.data(), 27, mode), "a truncated report is refused");
      auto open = five;
      open[27] = 0x00;
      check(
          !openl2::readWorkModeReport(open.data(), open.size(), mode),
          "  and one whose tail is open"
      );

      check(
          openl2::workModeWords(1) == "192 deg FOV, 3D, IMU on, Ethernet, spins at power on",
          "mode 1 in words: 192 deg FOV, 3D, IMU on, Ethernet, spins at power on"
      );
      check(
          openl2::workModeWords(5) == "192 deg FOV, 3D, IMU off, Ethernet, spins at power on",
          "  mode 5, as it came: IMU off"
      );
      check(
          openl2::workModeWords(0) == "180 deg FOV, 3D, IMU on, Ethernet, spins at power on",
          "  mode 0, the SDK README's factory default"
      );
      check(
          openl2::workModeWords(0x1F) == "192 deg FOV, 2D, IMU off, serial, waits for a start at power on",
          "  every named bit set, serial said as serial"
      );
      check(
          openl2::workModeWords(1u | (1u << 20)) == "192 deg FOV, 3D, IMU on, Ethernet, spins at power on, reserved bits 0x100000",
          "  and a reserved bit named, never dropped"
      );
  }

  Void testParamReply()
  {
      std::printf("\n-- the parameter reply: recognized, not decoded --\n");
      const Vec<UInt8> param = wholePacket(openl2::TYPE_PARAM, openl2::PARAM_BYTES);
      check(
          openl2::isParamReply(param.data(), param.size()),
          "a whole type-2001 packet of 196 bytes is one"
      );
      Vec<UInt8> noCrc = param;
      noCrc[40] ^= 0x01u;
      check(
          openl2::isParamReply(noCrc.data(), noCrc.size()),
          "  with its crc not required: no real 2001's crc was checked"
      );
      const Vec<UInt8> longer = wholePacket(openl2::TYPE_PARAM, openl2::PARAM_BYTES + 4);
      check(!openl2::isParamReply(longer.data(), longer.size()), "one of 200 bytes is not");
      const Vec<UInt8> other = wholePacket(openl2::TYPE_VERSION, openl2::PARAM_BYTES);
      check(!openl2::isParamReply(other.data(), other.size()), "  nor 196 bytes of another type");
      check(!openl2::isParamReply(param.data(), param.size() - 1), "  nor one cut short");
      // As the real unit sent it, the reply and its ACK in one datagram of 236.
      Vec<UInt8> reply = param;
      const Vec<UInt8> ackBytes = wholePacket(openl2::TYPE_ACK, openl2::ACK_BYTES);
      reply.insert(reply.end(), ackBytes.begin(), ackBytes.end());
      Size params = 0;
      Size acks = 0;
      const openl2::Walked w = openl2::eachPacket(reply.data(), reply.size(), [&](const UInt8* p, Size n) {
          openl2::Ack a;
          params += openl2::isParamReply(p, n) ? 1 : 0;
          acks += openl2::readAck(p, n, a) ? 1 : 0;
      });
      check(
          reply.size() == 236 && w.packets == 2 && params == 1 && acks == 1,
          "236 bytes: the reply, then an ACK"
      );
  }

  Void testImuSeqAndStamp()
  {
      std::printf("\n-- the IMU's 10-bit seq, and the stamps a replay paces by --\n");
      check(openl2::IMU_SEQ_MODULUS == 1024, "the IMU's seq counts to 1023 and wraps");
      check(
          openl2::imuSeqLost(5, 6) == 0 && openl2::imuSeqLost(5, 8) == 2,
          "5 then 6 loses none, 5 then 8 two"
      );
      check(openl2::imuSeqLost(1023, 0) == 0, "1023 then 0 loses none: the wrap");
      check(openl2::imuSeqLost(1022, 1) == 2, "  1022 then 1 loses two, 1023 and 0");
      check(openl2::imuSeqLost(7, 7) == 0, "a repeat loses none");
      check(openl2::imuSeqLost(0, 1023) == 1022, "0 then 1023 is 1022 lost, not a step back");

      const auto& opener = l2fixture::BYTES[0];
      const Opt<Float64> s = openl2::stampS(opener.data(), opener.size());
      check(
          s.has_value() && std::fabs(*s - 1509.526216640) < 1e-9,
          "a point packet's stamp: the first unit's 1509.526216640 s"
      );
      const Opt<Float64> imu = openl2::stampS(GOLDEN_IMU.data(), GOLDEN_IMU.size());
      check(
          imu.has_value() && std::fabs(*imu - 1730191291.304411172) < 1e-6,
          "  an IMU packet's, the README sample's"
      );
      auto unstamped = GOLDEN_IMU;
      for(Size i = 20; i < 28; ++i)
      {
          unstamped[i] = 0;
      }
      check(
          !openl2::stampS(unstamped.data(), unstamped.size()).has_value(),
          "  a stamp of 0 is none"
      );
      check(
          !openl2::stampS(opener.data(), opener.size() - 1).has_value(),
          "  nor is a packet cut short"
      );
  }

  // The fixture beside this file, read whole; empty when it is not there.
  [[nodiscard]] Vec<UInt8> readFixture(CharSeq name)
  {
      const Str here = __FILE__;
      const Size cut = here.find_last_of("\\/");
      const Str path = (cut == Str::npos ? Str() : here.substr(0, cut + 1)) + "fixtures/" + name;
      Vec<UInt8> out;
      std::FILE* f = std::fopen(path.c_str(), "rb");
      if(f == nullptr)
      {
          return out;
      }
      Array<UInt8, 4096> chunk = {};
      Size n = 0;
      while((n = std::fread(chunk.data(), 1, chunk.size(), f)) > 0)
      {
          out.insert(out.end(), chunk.data(), chunk.data() + n);
      }
      std::fclose(f);
      return out;
  }

  // TWO WHOLE TURNS OF THE REAL L2 WITH ITS IMU ON, tests/fixtures/l2_turns.l2cap, every
  // datagram walked, every packet read by its own reader, against what the
  // Python reading beside it (l2_turns.hxx) says.
  Void testRealTurns()
  {
      std::printf("\n-- two whole turns of the real unit, IMU and all --\n");
      const Vec<UInt8> file = readFixture("l2_turns.l2cap");
      check(!file.empty(), "l2_turns.l2cap is there");
      Size datagrams = 0;
      Size packed = 0;
      Size leftover = 0;
      Size unread = 0;
      Vec<UInt32> pointSeqs;
      Vec<UInt32> imuSeqs;
      Vec<Float64> stamps;
      Float32 imuTemp = 0.0f;
      Size kept = 0;
      Size at = 0;
      while(at + 4 <= file.size())
      {
          const Size n = openl2::readU32(file.data() + at);
          if(n > file.size() - at - 4)
          {
              break;
          }
          const UInt8* gram = file.data() + at + 4;
          at += 4 + n;
          ++datagrams;
          const openl2::Walked w = openl2::eachPacket(gram, n, [&](const UInt8* p, Size len) {
              openl2::Decoded dec;
              openl2::Imu imu;
              if(openl2::readPoints(p, len, dec))
              {
                  pointSeqs.push_back(dec.sweep.seq);
                  imuTemp = dec.sweep.imuTempC;
                  kept += dec.kept;
              }
              else if(openl2::readImu(p, len, imu))
              {
                  imuSeqs.push_back(imu.seq);
              }
              else
              {
                  ++unread;
              }
          });
          packed += w.packets > 1 ? 1 : 0;
          leftover += w.leftover;
          const Opt<Float64> s = openl2::stampS(
              gram,
              w.packets > 0 ? openl2::packetAt(gram, n) : 0
          );
          stamps.push_back(s.value_or(-1.0));
      }
      std::printf(
          "        %zu datagrams, %zu packed; %zu point packets, %zu IMU\n",
          datagrams,
          packed,
          pointSeqs.size(),
          imuSeqs.size()
      );
      check(
          datagrams == l2turns::DATAGRAMS && leftover == 0 && unread == 0,
          "230 datagrams, every byte a packet, every packet read"
      );
      check(
          packed == l2turns::PACKED,
          "  5 of them an IMU packet and a point packet packed together"
      );
      Bool contiguous = pointSeqs.size() == l2turns::POINT_PACKETS;
      for(Size i = 0; contiguous && i < pointSeqs.size(); ++i)
      {
          contiguous = pointSeqs[i] == l2turns::FIRST_POINT_SEQ + i;
      }
      check(
          contiguous,
          "110 point packets, seq 167 to 276 without a gap: the packed ones were never lost"
      );
      check(kept == l2turns::KEPT, "  keeping the points the Python reading kept");
      check(
          imuTemp == l2turns::LAST_IMU_TEMP_C,
          "  and the last one's IMU temperature, 61.08 C: the IMU is on"
      );

      // THE 10-BIT SEQ, on the unit's own counter.
      Size wraps = 0;
      Size naiveBack = 0;
      UInt64 lost = 0;
      for(Size i = 1; i < imuSeqs.size(); ++i)
      {
          lost += openl2::imuSeqLost(imuSeqs[i - 1], imuSeqs[i]);
          wraps += imuSeqs[i] < imuSeqs[i - 1] ? 1 : 0;
          naiveBack += imuSeqs[i] > imuSeqs[i - 1] ? 0 : 1;
      }
      check(imuSeqs.size() == l2turns::IMU_PACKETS, "125 IMU packets");
      check(
          wraps == l2turns::IMU_WRAPS && imuSeqs.size() > l2turns::IMU_WRAP_AT
              && imuSeqs[l2turns::IMU_WRAP_AT - 1] == 1023 && imuSeqs[l2turns::IMU_WRAP_AT] == 0,
          "  whose seq goes from 1023 to 0 once, where the Python reading says"
      );
      check(
          lost == l2turns::IMU_LOST && naiveBack == 1,
          "  losing none modulo 1024 - where a plain > would call the wrap the seq going back"
      );

      Bool rising = !stamps.empty() && stamps[0] > 0.0;
      for(Size i = 1; rising && i < stamps.size(); ++i)
      {
          rising = stamps[i] > stamps[i - 1];
      }
      check(
          rising && std::fabs(stamps.front() - l2turns::FIRST_STAMP_S) < 1e-9
              && std::fabs(stamps.back() - l2turns::LAST_STAMP_S) < 1e-9,
          "every datagram's stamp, its first packet's, later than the one before"
      );
      const openl2::Frame ack = openl2::standby();
      check(!openl2::stampS(ack.data(), ack.size()).has_value(), "  and a command carries none");
  }
}

Int32 main()
{
    testCommands();
    testAck();
    testVersion();
    testRealPoints();
    testPointRefusals();
    testWorkMode();
    testOtherCommands();
    testImu();
    testQuaternionOrder();
    testLengths();
    testSweepHead();
    test2D();
    testConfigReply();
    testWalk();
    testWorkModeReport();
    testParamReply();
    testImuSeqAndStamp();
    testRealTurns();
    std::printf("\n%d checks, %d failed\n\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
