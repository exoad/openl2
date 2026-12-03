// openl2 - the Unitree L2 lidar's wire protocol, and nothing else. PURE: no
// socket and no clock, so the tests check every byte on any compiler.
//
// FROM Unitree's unilidar_sdk2 (BSD 3-Clause, Copyright (c) 2024 Unitree
// Robotics), unitree_lidar_protocol.h. Reimplemented rather than linked because
// the SDK ships its code only as Linux .a archives.
//
// THE PROTOCOL HEADER'S OWN COMMENT IS WRONG ABOUT THE CRC, so this is written
// from the SDK's COMPILED sendUserCtrlCmd instead. The header says the tail's
// crc32 is the "crc check of head and data"; the code computes it over the DATA
// ONLY - bytes 12..19 of a 32-byte command (lea rcx,[rsp+0xc] .. [rsp+0x14]). A
// CRC taken over the header too would be refused with ACK_CRC_ERROR.
// msg_type_check and the two reserve bytes are never written by the SDK at all -
// they are whatever was on its stack - so the lidar cannot be checking them.
// They are zeroed here.
//
// ADDRESSES, from the SDK's example, confirmed on the wire: the lidar is
// 192.168.1.62 and LISTENS on 6101; it SENDS to 192.168.1.2:6201.
#pragma once

#include "openl2_types.hxx"

#include <bit>
#include <cmath>

namespace openl2
{
  constexpr CharSeq LIDAR_IP = "192.168.1.62";
  constexpr UInt16 LIDAR_PORT = 6101;
  constexpr CharSeq HOST_IP = "192.168.1.2";
  constexpr UInt16 HOST_PORT = 6201;

  constexpr Array<UInt8, 4> MAGIC = {0x55, 0xAA, 0x05, 0x0A};
  constexpr Array<UInt8, 2> TAIL = {0x00, 0xFF};

  constexpr Size HEADER_BYTES = 12;
  constexpr Size TAIL_BYTES = 12;

  // Packet types, as unitree_lidar_protocol.h numbers them.
  constexpr UInt32 TYPE_USER_CMD = 100;
  constexpr UInt32 TYPE_ACK = 101;
  constexpr UInt32 TYPE_POINT = 102;
  constexpr UInt32 TYPE_POINT_2D = 103;
  constexpr UInt32 TYPE_IMU = 104;
  constexpr UInt32 TYPE_VERSION = 105;
  constexpr UInt32 TYPE_TIME_STAMP = 106;
  // The header's work-mode number, which the lidar uses for its REPORT of its
  // mode, never for a setting: the real unit answers a config get with a 28-byte
  // type-107 packet holding the mode it keeps. What sets a mode
  // is TYPE_WORK_MODE_SET.
  constexpr UInt32 TYPE_WORK_MODE_REPORT = 107;
  constexpr UInt32 TYPE_IP_CONFIG = 108;
  constexpr UInt32 TYPE_MAC_CONFIG = 109;
  // A SECOND command family, separate from TYPE_USER_CMD, with its own cmd
  // numbering. The SDK asks for the version THIS way - type 2000, cmd 4 - and not
  // through USER_CMD_VERSION_GET, which is what the header alone would suggest.
  constexpr UInt32 TYPE_COMMAND = 2000;
  // The answer to CMD_PARAM_GET: 196 bytes, the length the compiled runParse
  // copies, of a LidarParamData that no public header defines. The real unit
  // sends exactly that, with its ACK after it in the same datagram.
  constexpr UInt32 TYPE_PARAM = 2001;
  // WHAT setLidarWorkMode REALLY SENDS. The header numbers a work-mode packet
  // 107; the SDK's compiled setLidarWorkMode builds its frame as type 2002, a
  // number the header never mentions, in the x86-64 and the aarch64 archive
  // alike (the header word 0x000007d20a05aa55). This file sends the SDK's.
  constexpr UInt32 TYPE_WORK_MODE_SET = 2002;

  constexpr UInt32 CMD_RESET = 1;
  constexpr UInt32 CMD_PARAM_SAVE = 2;
  constexpr UInt32 CMD_PARAM_GET = 3;
  constexpr UInt32 CMD_VERSION_GET = 4;
  // The latency probe's cmd. The header calls it CMD_LATENCY_TYPE; the SDK sends
  // it, and never USER_CMD_LATENCY (4), which shares only the name.
  constexpr UInt32 CMD_LATENCY = 6;

  // A user command's cmd_type. STANDBY takes 1 to stop the motors and 0 to start
  // them again; the lidar comes back up spinning on every power cycle.
  constexpr UInt32 USER_CMD_RESET = 1;
  constexpr UInt32 USER_CMD_STANDBY = 2;
  constexpr UInt32 USER_CMD_VERSION_GET = 3;
  constexpr UInt32 USER_CMD_LATENCY = 4;
  constexpr UInt32 USER_CMD_CONFIG_RESET = 5;
  constexpr UInt32 USER_CMD_CONFIG_GET = 6;
  constexpr UInt32 USER_CMD_CONFIG_AUTO_STANDBY = 7;

  constexpr UInt32 STANDBY_ON = 1;
  constexpr UInt32 STANDBY_OFF = 0;

  // What the lidar answers a user command with, in the ACK's status field.
  constexpr UInt32 ACK_SUCCESS = 1;
  constexpr UInt32 ACK_CRC_ERROR = 2;
  constexpr UInt32 ACK_HEADER_ERROR = 3;
  constexpr UInt32 ACK_BLOCK_ERROR = 4;
  constexpr UInt32 ACK_WAIT_ERROR = 5;

  constexpr Size USER_CMD_BYTES = 32;

  // Every command either family sends is exactly one of these.
  using Frame = Array<UInt8, USER_CMD_BYTES>;
  constexpr Size ACK_BYTES = 40;

  // The SDK's crc32, which is the standard reflected IEEE one: init and final
  // xor 0xFFFFFFFF, polynomial 0xEDB88320. Byte for byte what zlib computes.
  [[nodiscard]] constexpr UInt32 crc32(const UInt8* buf, Size len)
  {
      UInt32 crc = 0xFFFFFFFFu;
      for(Size i = 0; i < len; ++i)
      {
          crc ^= buf[i];
          for(Int32 bit = 0; bit < 8; ++bit)
          {
              crc = (crc & 1u) != 0u ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
          }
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

  // A 32-byte command of either family: a type, a cmd_type and a cmd_value.
  // Little-endian, written byte by byte so nothing depends on how a compiler lays
  // a struct out. Both families share this shape and this CRC - the SDK's
  // sendUserCtrlCmd and sendRequestOfLidarVersion build byte-identical frames
  // bar the type and the two numbers.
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
      // Over the 8 data bytes alone; see the top of this file.
      writeU32(p.data() + 20, crc32(p.data() + 12, 8));
      // 24..29 are msg_type_check and reserve, left zero.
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

  // A restart, as the SDK's resetLidar sends it: user command 1, value 1. The
  // streams stop and the lidar boots again - which is what applies a work mode.
  [[nodiscard]] constexpr Frame resetFrame()
  {
      return userCmd(USER_CMD_RESET, 1);
  }

  // USER_CMD_CONFIG_GET. NOTHING in the SDK sends it and nothing there reads an
  // answer to it, so the value 0 is this file's choice. The real unit answers it
  // with ONE datagram of two packets: its work-mode report (readWorkModeReport),
  // then an ACK that reads 2000/6/0 - byte for byte an unechoed latency ACK, so
  // a config get and a latency probe must never be in flight together.
  [[nodiscard]] constexpr Frame configGetFrame()
  {
      return userCmd(USER_CMD_CONFIG_GET, 0);
  }

  // The SDK's own parameter request, which its runParse sends every 0.5 s until
  // a TYPE_PARAM reply arrives: type 2000, cmd 3, and the value 3, not 0.
  [[nodiscard]] constexpr Frame paramRequestFrame()
  {
      return command(TYPE_COMMAND, CMD_PARAM_GET, 3);
  }

  // What the SDK's syncLidarTimeStamp sends: CLOCK_REALTIME's seconds and
  // nanoseconds as two u32s, the CRC over those 8 bytes. The SDK's runParse sends
  // it BY ITSELF, once, on its first pass after initialize; without it the
  // lidar's stamp was measured at half rate.
  [[nodiscard]] constexpr Frame timeStampFrame(UInt32 sec, UInt32 nsec)
  {
      return command(TYPE_TIME_STAMP, sec, nsec);
  }

  // The SDK's latency probe, sendRequestOfTimeDelay: type 2000, CMD_LATENCY, and
  // a value it counts up, one per probe. Its runParse sends one every second by
  // itself; the lidar ACKs it, and answersLatency says which ACK.
  [[nodiscard]] constexpr Frame latencyFrame(UInt32 seq)
  {
      return command(TYPE_COMMAND, CMD_LATENCY, seq);
  }

  // USER_CMD_CONFIG_AUTO_STANDBY. ITS NAME IS ALL ANYONE HAS: no SDK function
  // sends it, and neither the README nor the manual says what its value means.
  // Only 0 and 1 are built, as off and on by analogy with STANDBY. A CONFIG_
  // command may well be kept across power cycles, so send it only deliberately.
  [[nodiscard]] constexpr Opt<Frame> autoStandbyFrame(UInt32 value)
  {
      if(value > 1u)
      {
          return {};
      }
      return userCmd(USER_CMD_CONFIG_AUTO_STANDBY, value);
  }

  // ---- work mode: settings the lidar keeps -----------------------------------
  //
  // A u32 of flags (the SDK README, section 3.2). The lidar KEEPS it across power
  // cycles and applies it only after a restart - the manual: "these settings will
  // take effect after saving the parameters and restarting" - so the SDK's example
  // sends it and then resetFrame(). Every bit here is a thing a person asks for.
  constexpr UInt32 WORK_WIDE_FOV = 1u << 0;         // a 192 deg sweep, not 180: "NEGA mode"
  constexpr UInt32 WORK_2D = 1u << 1;               // one plane, TYPE_POINT_2D packets
  constexpr UInt32 WORK_IMU_OFF = 1u << 2;          // SET means no IMU packets
  constexpr UInt32 WORK_SERIAL = 1u << 3;           // TTL UART instead of Ethernet
  constexpr UInt32 WORK_WAIT_FOR_START = 1u << 4;   // power on stopped, until a start

  // THE BITS THIS FILE WILL BUILD. SERIAL is refused because a lidar told it
  // stops talking Ethernet at its next restart, and nothing on this side of the
  // cable can tell it back - that takes a UART adapter and the SDK. Bits 5-31
  // are reserved and nothing says what they do, so they are refused too, though
  // the SDK itself passes bits 5-21 through (it masks the mode with 0x3FFFFF).
  constexpr UInt32 WORK_MODE_BUILDABLE = WORK_WIDE_FOV | WORK_2D | WORK_IMU_OFF
                                         | WORK_WAIT_FOR_START;

  constexpr Size WORK_MODE_BYTES = 28;
  using WorkModeFrame = Array<UInt8, WORK_MODE_BYTES>;

  // The frame the SDK's setLidarWorkMode builds: its header, the u32 mode, its
  // tail, 28 bytes, the CRC over the mode's 4 bytes. Empty for a mode with the
  // serial bit or a reserved bit in it.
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
      // 20..25 are msg_type_check and reserve, left zero as in command().
      p[26] = TAIL[0];
      p[27] = TAIL[1];
      return p;
  }

  // A work mode in words, every bit said, so a mode reads as what the lidar will
  // do: 1 is "192 deg FOV, 3D, IMU on, Ethernet, spins at power on". A reserved
  // bit, which this file never builds but a lidar could report, is named as a
  // number rather than dropped, so a mode never reads as less than it holds.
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

  // True for ONE PACKET: a buffer that opens with the magic and states exactly
  // its own length. A size that disagrees is refused rather than trusted, so a
  // datagram is split into its packets (eachPacket) before anything reads one.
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

  // The tail's two closing bytes are the cheapest proof the datagram was not
  // truncated in flight.
  [[nodiscard]] constexpr Bool tailClosed(const UInt8* buf, Size len)
  {
      return len >= 2 && buf[len - 2] == TAIL[0] && buf[len - 1] == TAIL[1];
  }

  // ---- a datagram's packets -------------------------------------------------
  //
  // ONE DATAGRAM CAN HOLD SEVERAL PACKETS, back to back, measured on the real
  // unit: a config get is answered with 68 bytes, its 28-byte work-mode report
  // and then a 40-byte ACK; the param request with 236, a 196-byte type-2001
  // packet and its ACK; and 55 of one capture's 7485 datagrams pack an IMU
  // packet and a point packet into 1124 bytes, which a reader that took a
  // datagram as one packet counted bad - losing that scan and that IMU sample.
  // So a datagram is walked packet by packet, each by its own header's size.
  //
  // The bytes of the whole packet at the start of buf, 0 for none: the magic, a
  // size no less than a header and a tail and no more than len, and its tail
  // closed where that size puts it. Its crc is the reader's to check.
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

  struct Walked
  {
      Size packets = 0;    // whole packets, from the datagram's start
      Size leftover = 0;   // bytes after the last of them: garbage, or a packet cut short
  };

  // Hands each whole packet of a datagram to each(bytes, length), in order, and
  // stops cleanly at the first thing that is not one: past garbage nothing can
  // say where a packet would start, so nothing after it is guessed at.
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

  // The tail's crc32 against the data between header and tail - the span the
  // SDK's compiled parser checks on every packet it takes (bytes 12 to size-12),
  // and every one of 326 packets from the real unit agrees.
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
      UInt32 packetType = 0;  // what the lidar says it received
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

  // The lidar's REPORT of the work mode it keeps: type 107, 28 bytes, the u32
  // mode, and the crc over those 4 bytes alone - the same span the SET's crc
  // covers. The real unit read 5 as it came (wide FOV, IMU off) and 1 after
  // setting mode 1. False, touching nothing, for anything else, a SET included.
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

  constexpr Size PARAM_BYTES = 196;

  // Whether this is the answer to paramRequestFrame: type 2001, 196 bytes, whole -
  // what the real unit was seen to send. NOTHING IN IT IS DECODED. Its bytes held
  // the point packets' calibration floats - a_axis, b_axis,
  // theta_bias 2.0769, in their bytes - and a u32 5 that looked like the mode, but
  // no header says where anything sits, and a guessed offset would read a wrong
  // number as a right one. So it is only recognized, not read.
  //
  // ITS CRC IS NOT REQUIRED. Every one of the 7541 packets in the real IMU
  // capture has its crc over its data, but no 2001's bytes were kept to check,
  // and a recognition resting on an unchecked guess would count a real reply bad.
  // the configuration read says whether it holds.
  [[nodiscard]] constexpr Bool isParamReply(const UInt8* buf, Size len)
  {
      Header h;
      return readHeader(buf, len, h) && h.type == TYPE_PARAM && len == PARAM_BYTES
             && tailClosed(buf, len);
  }

  // Where the SDK's probe count starts: its constructor stores 100 (x86-64
  // 0x15ae, aarch64 0x14c4) and sendRequestOfTimeDelay adds one before it
  // sends, so the SDK's first probe carries 101. Counted from here too, so the
  // lidar is sent only values the SDK sends.
  constexpr UInt32 LATENCY_SEQ_START = 100;

  // Whether an ACK answers the latency probe that went out with `seq`. The SDK's
  // runParse takes one whose cmd_type is CMD_LATENCY and cmd_value its latest
  // count, and never looks at packet_type. This also refuses packet_type
  // USER_CMD, which a config get's ACK was guessed to carry.
  //
  // AND ONE WITH VALUE 0 FROM THE SECOND FAMILY: the real unit (firmware
  // 2.8.11.1) ACKed a standby sent with value 1 with value 0, so its latency ACK
  // may not echo the count either. That the ACK echoes is the SDK's assumption,
  // from firmware 2.3.3. One probe is in flight at a time, so an answer without
  // its count is still this probe's.
  //
  // THAT GUESS WAS WRONG, and nothing here can tell the two apart: the real
  // unit ACKs a config get, sent as user command 6, as 2000/6/0 - byte for byte
  // this function's value-0 answer. A reader keeps them apart by never having a
  // config get and a probe in flight together.
  [[nodiscard]] constexpr Bool answersLatency(const Ack& a, UInt32 seq)
  {
      if(a.packetType == TYPE_USER_CMD || a.cmdType != CMD_LATENCY)
      {
          return false;
      }
      return a.cmdValue == seq || (a.packetType == TYPE_COMMAND && a.cmdValue == 0u);
  }

  constexpr Size VERSION_BYTES = 104;

  // What the lidar says it is. name is the device's own word for itself, which
  // is the one thing here that tells an L2 from an L1 without trusting a label.
  struct Version
  {
      Array<UInt8, 4> hardware = {};
      Array<UInt8, 4> firmware = {};
      Array<Char, 25> name = {};   // 24 on the wire, plus a terminator it may omit
      Array<Char, 9> date = {};    // 8 on the wire, likewise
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
      // Copied up to the first NUL and no further: a name padded with garbage
      // after its terminator must not print the garbage.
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

  // ---- point packets --------------------------------------------------------
  //
  // ONE VERTICAL SWEEP of about 192 degrees, 300 slots, every ~4.6 ms, the
  // horizontal angle advancing between packets (49 to 50 to a turn, 229.5 ms, 4.36 Hz: the median com_rotation_period
  // measured, 229.0 to 229.7 ms).
  //
  // 1044 BYTES, NOT THE 1036 unitree_lidar_protocol.h's @note CLAIMS. The struct
  // there is right and its byte counts are stale: counted field by field it is
  // 12 + 1020 + 12, and 1044 is what the real L2 sends. Offsets below are from the
  // start of the data, i.e. after the 12-byte frame header.
  constexpr Size POINT_PACKET_BYTES = 1044;
  constexpr Size POINTS_PER_PACKET = 300;

  // The lidar's own per-unit calibration, carried in every packet. range_scale
  // IS a millimeter-to-meter factor, calibrated: 0.000981 on the first unit, not
  // a round 0.001, with a range_bias of -324 mm. The header's "unit: 1" for it is
  // misleading, and a hard-coded 0.001 would put every point 2 % out.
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

  // Everything in a point packet except the points.
  //
  // The four after apdTempC, as the unit sends them (326 packets):
  // packetLostUp and packetLostDown read 0 in every one, so whether they are a
  // fraction, a percent or a count cannot be told from them. apdVoltageV read
  // 149.2 to 149.5 and laserVoltageV 49.66 to 49.87 - volts by their size, as the
  // header gives no unit: an APD bias near 150 V and a laser supply near 50 V.
  struct Sweep
  {
      UInt32 seq = 0;
      UInt32 stampSec = 0;
      UInt32 stampNsec = 0;
      UInt32 upRotationUs = 0;     // sys_rotation_period, the fast vertical mirror
      UInt32 downRotationUs = 0;   // com_rotation_period, the slow horizontal turn
      Float32 dirty = 0.0f;
      Float32 apdTempC = 0.0f;
      Float32 packetLostUp = 0.0f;
      Float32 packetLostDown = 0.0f;
      Float32 apdVoltageV = 0.0f;
      Float32 laserVoltageV = 0.0f;
      Float32 imuTempC = 0.0f;     // 0 with the IMU off, which is the factory default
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

  // A point in the lidar's own frame: right-handed, meters, origin at the center
  // of the bottom mounting face, +X opposite the cable outlet.
  struct Point
  {
      Float32 x = 0.0f;
      Float32 y = 0.0f;
      Float32 z = 0.0f;
      Float32 rangeM = 0.0f;
      Float32 timeS = 0.0f;        // since the start of this sweep
      UInt16 slot = 0;             // which of the sweep's rays it came from, 300 or 2D's 1800
      UInt8 intensity = 0;
  };

  using Points = Array<Point, POINTS_PER_PACKET>;

  // One decoded sweep: its header, its points, and how many of `points` hold one.
  struct Decoded
  {
      Sweep sweep;
      Points points = {};
      Size kept = 0;
  };

  // The 84 bytes a 3D and a 2D point packet share, from the start of the data:
  // DataInfo, LidarInsideState and LidarCalibParam, in that order.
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

  // The sweep's header and its points, the SDK's parseFromPacketToPointCloud
  // transform exactly. Returns false, touching nothing, for anything that is not
  // a whole point packet. out.kept is how many of out.points hold one: a slot with a
  // range of 0 is no return, and one outside the sweep's own range_min..range_max
  // is refused, both as the SDK does. The stream's FIRST packet is all zeros and
  // keeps none - that is the lidar, not a fault here.
  //
  // In Float64 where the SDK uses float: the angle is accumulated 300 times per
  // packet, and the extra precision costs nothing on either host.
  [[nodiscard]] inline Bool readPoints(const UInt8* buf, Size len, Decoded& out)
  {
      Header h;
      if(!readHeader(buf, len, h) || h.type != TYPE_POINT || len != POINT_PACKET_BYTES || !tailClosed(
          buf,
          len
      ))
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
      // More slots claimed than the packet has is a corrupt packet, not a big one.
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

  // ---- 2D point packets -----------------------------------------------------
  //
  // WORK_2D: the horizontal turn stops, and each packet is one sweep of up to 1800
  // slots. NEVER SEEN FROM THE REAL UNIT, which has only run in 3D.
  //
  // 5536 BYTES, NOT THE 5528 THE HEADER'S @note CLAIMS: 12 + 5512 + 12 counted
  // field by field, and the compiled runParse copies a type-103 packet as 0x15A0
  // bytes. Both @notes are 8 short. The data is the 3D packet's first 84 bytes,
  // then no horizontal angles: scan_period at 84 through point_num at 108, the
  // ranges at 112 and the intensities at 3712.
  //
  // THE POINTS LIE IN THE LIDAR'S Y-Z PLANE: x = 0, y = cos(alpha) r, z = sin(alpha)
  // r + a_axis. That is the SDK's parseFromPacketPointCloud2D, inline in
  // unitree_lidar_utilities.h - the 3D transform with the turn at 0 and beta, xi
  // and b_axis dropped. Nothing compiled into the SDK calls it; the ROS node
  // publishes a LaserScan of range_scale x raw, with no range_bias, instead.
  constexpr Size POINT_2D_PACKET_BYTES = 5536;
  constexpr Size POINTS_2D_PER_PACKET = 1800;

  using Points2D = Array<Point, POINTS_2D_PER_PACKET>;

  struct Decoded2D
  {
      Sweep sweep;                 // hAngleStartRad and hAngleStepRad stay 0
      Points2D points = {};
      Size kept = 0;
  };

  // As readPoints, for a 2D packet, and the CRC checked too, as the SDK's parser
  // checks it: a packet never seen is not one to trust unchecked.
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

  // ---- IMU packets ----------------------------------------------------------
  //
  // 80 BYTES, NOT THE 156 THE HEADER'S @note CLAIMS: 12 + 56 + 12 counted from its
  // structs, the 0x50 the compiled runParse copies, and the 56 after the header
  // its getImuData hands out. The @note's 132 for the data alone is as stale.
  //
  // THE REAL UNIT CAME WITH IT OFF, work mode 5, as the manual's factory default
  // has it (the SDK README says mode 0, IMU on). Mode 1 is IMU on, and one capture from a START holds 6576 IMU packets, every one 80
  // bytes with its crc over its data. They flow only while the lidar is started,
  // from 0.84 s after the START and ~22 s before the first scan, ~500 a second by
  // the lidar's own clock and ~248 by this side's (the clock runs at half rate).
  constexpr Size IMU_PACKET_BYTES = 80;

  // THE QUATERNION ON THE WIRE IS (w, x, y, z), a decision taken against the SDK's
  // own words, which disagree with each other. Its example prints the four words
  // as "(x, y, z, w)"; the ROS 2 node publishes [0] as x but broadcasts it as w;
  // the ROS 1 node reads [0] as w both times. The README's own sample settles it:
  // read w first, its orientation agrees with its accelerometer to under 2 deg;
  // read w last, they are 45 deg apart on a lidar that sat level.
  // test_openl2 holds that sample to this.
  //
  // The wire slot each of w, x, y, z is read from.
  constexpr Array<Size, 4> QUAT_WIRE_WXYZ = {0, 1, 2, 3};

  // The IMU's origin in the lidar's frame, meters. Its axes are parallel to the
  // lidar's, so this is the whole transform; zero, as the SDK README gives it.
  constexpr Array<Float32, 3> IMU_IN_LIDAR_M = {0.0f, 0.0f, 0.0f};

  // One IMU sample, in the IMU's frame.
  struct Imu
  {
      // A 10-BIT COUNTER, wrapping from 1023 to 0 (IMU_SEQ_MODULUS): compare two
      // with imuSeqLost, never with <.
      UInt32 seq = 0;
      // The lidar's own clock, which runs at HALF real time, for the IMU and the
      // point packets alike. Kept as sent.
      // Nor does the SDK, by default: with use_system_timestamp its runParse
      // writes the PC's clock over it before anyone can - so the README's sample
      // stamps are its PC's, not its lidar's.
      UInt32 stampSec = 0;
      UInt32 stampNsec = 0;
      // Turns the IMU's frame into the world's, if the SDK's ROS nodes publish
      // it right - the level README sample cannot tell that from its inverse.
      Array<Float32, 4> quatWxyz = {1.0f, 0.0f, 0.0f, 0.0f};
      Array<Float32, 3> gyro = {};    // rad/s
      Array<Float32, 3> accel = {};   // m/s^2; a still IMU reads +g up, not down
  };

  // A whole IMU packet whose CRC holds, or false, touching nothing.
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

  // THE IMU'S SEQ IS A 10-BIT COUNTER. In the real capture's 6576 samples it
  // took all 1024 values, stepped +1 every time, and went from 1023 back to 0
  // six times. So two seqs are compared modulo 1024, and a wrap is neither a
  // restart nor 1023 samples lost.
  constexpr UInt32 IMU_SEQ_MODULUS = 1024;

  // The samples lost between two that arrived in a row, `prev` then `next`: their
  // step modulo 1024, less one. 0 for a repeat - one sample twice is none lost.
  // The counter cannot see a gap of 1024 or more, which reads as less; a reader
  // must not count across a silence that long.
  [[nodiscard]] constexpr UInt32 imuSeqLost(UInt32 prev, UInt32 next)
  {
      const UInt32 step = (next - prev) & (IMU_SEQ_MODULUS - 1u);
      return step == 0u ? 0u : step - 1u;
  }

  // The stamp a whole point, 2D or IMU packet carries, seconds on the lidar's
  // own clock, which runs at HALF real time. Empty for any other packet, and for a
  // stamp of 0, which says nothing. A live reader should place a point by its own
  // clock at receipt; this is for replaying a recording.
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

  // Past this, a sample's orientation and its gravity disagree. The README sample
  // agrees to under 2 deg and read in the wrong order is 45 deg out; accelerometer
  // bias and a lidar not quite still move a right one a few degrees.
  constexpr Float64 GRAVITY_AGREES_RAD = 5.0 * 3.14159265358979323846 / 180.0;

  // The angle between the world's up as the quaternion sees it from the IMU - the
  // bottom row of its rotation, which turns (0, 0, 1) back into the IMU's frame -
  // and the accelerometer's, which on a still IMU is gravity's reaction. Empty
  // when either says nothing: an IMU that is off sends zeros, and zeros must
  // never read as agreement.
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
      // Divided by |q|^2, so a quaternion a little off unit length still rotates.
      const Float64 ux = 2.0 * (x * z - w * y) / qq;
      const Float64 uy = 2.0 * (y * z + w * x) / qq;
      const Float64 uz = 1.0 - 2.0 * (x * x + y * y) / qq;
      const Float64 c = (ux * ax + uy * ay + uz * az) / a;
      return std::acos(c > 1.0 ? 1.0 : (c < -1.0 ? -1.0 : c));
  }

  // Whether a STILL sample's quaternion agrees with its own gravity.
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
