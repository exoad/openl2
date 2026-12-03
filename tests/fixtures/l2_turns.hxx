#pragma once

#include "openl2_types.hxx"

namespace l2turns
{
  using namespace openl2;

  constexpr Size DATAGRAMS = 230;
  constexpr Size PACKED = 5;
  constexpr Size POINT_PACKETS = 110;
  constexpr Size IMU_PACKETS = 125;

  constexpr UInt32 FIRST_POINT_SEQ = 167;
  constexpr UInt32 LAST_POINT_SEQ = 276;
  constexpr Size POINTS_MISSING = 0;
  constexpr Size KEPT = 26059;

  constexpr Array<Size, 3> TURN_STARTS = {5, 55, 105};

  constexpr UInt32 FIRST_IMU_SEQ = 969;
  constexpr UInt32 LAST_IMU_SEQ = 69;
  constexpr Size IMU_WRAPS = 1;
  constexpr Size IMU_WRAP_AT = 55;
  constexpr Size IMU_LOST = 0;

  constexpr Float64 FIRST_STAMP_S = 153.240965290;
  constexpr Float64 LAST_STAMP_S = 153.492144080;
  constexpr Float64 IMU_PER_STAMP_S = 500.000;
  constexpr Float64 POINTS_PER_STAMP_S = 433.954;
  constexpr Float64 IMU_PER_ARRIVAL_S = 248.000;
  constexpr Float64 POINTS_PER_ARRIVAL_S = 211.240;

  constexpr Float32 LAST_IMU_TEMP_C = 61.0800781f;
  constexpr Float32 LAST_APD_TEMP_C = 37.7321396f;
}
