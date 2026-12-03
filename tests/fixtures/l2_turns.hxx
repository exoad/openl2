// A capture of the real L2 (YS-L2, fw 2.8.11.1, work mode 1: IMU on) from a START
// to a STANDBY. l2_turns.l2cap is its datagrams from point seq 167 to 276, byte for
// byte, the IMU between them included. What an independent Python reading of
// them says is below.
#pragma once

#include "openl2_types.hxx"

namespace l2turns
{
  constexpr Size DATAGRAMS = 230;
  // Datagrams that pack an IMU packet and a point packet into one, 1124 bytes.
  constexpr Size PACKED = 5;
  constexpr Size POINT_PACKETS = 110;
  constexpr Size IMU_PACKETS = 125;

  // Point seqs, contiguous: every one from the first to the last is here.
  constexpr UInt32 FIRST_POINT_SEQ = 167;
  constexpr UInt32 LAST_POINT_SEQ = 276;
  constexpr Size POINTS_MISSING = 0;
  // Points the SDK's filter keeps, over every point packet.
  constexpr Size KEPT = 26059;

  // Where each turn starts, as the point packet's place among the point packets:
  // its horizontal angle went back. The two between them are whole.
  constexpr Array<Size, 3> TURN_STARTS = {5, 55, 105};

  // IMU seqs, a 10-bit counter: it wraps from 1023 to 0 once in here, and loses none.
  constexpr UInt32 FIRST_IMU_SEQ = 969;
  constexpr UInt32 LAST_IMU_SEQ = 69;
  constexpr Size IMU_WRAPS = 1;
  // The IMU packet the seq wrapped at, as its place among the IMU packets.
  constexpr Size IMU_WRAP_AT = 55;
  constexpr Size IMU_LOST = 0;

  // The lidar's own clock, seconds: the stamp of the first and of the last datagram,
  // each its first packet's. Every datagram's is later than the one before: true.
  // Inside a packed datagram the point packet may be stamped before the IMU packet
  // in front of it, by as much as 0.057 ms here.
  constexpr Float64 FIRST_STAMP_S = 153.240965290;
  constexpr Float64 LAST_STAMP_S = 153.492144080;
  // Samples a second by that clock, and by this laptop's at arrival.
  constexpr Float64 IMU_PER_STAMP_S = 500.000;
  constexpr Float64 POINTS_PER_STAMP_S = 433.954;
  constexpr Float64 IMU_PER_ARRIVAL_S = 248.000;
  constexpr Float64 POINTS_PER_ARRIVAL_S = 211.240;

  // The last point packet's inside state, degrees C.
  constexpr Float32 LAST_IMU_TEMP_C = 61.0800781f;
  constexpr Float32 LAST_APD_TEMP_C = 37.7321396f;
}
