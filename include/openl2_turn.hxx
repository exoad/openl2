// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

// A turn is one sweep of the mirror. A point packet whose start angle is less than the one before begins the next
// turn; the turn it closes waits for take(). A turn keeps its packets' points, the host-clock receipt time of each
// point's packet (the lidar's own clock runs at about half real time, so a point's timeS is not a host-clock offset),
// and the IMU samples seen while it was open. The first turn after connecting and the last before the stream ends may
// be cut mid-revolution; wrapped says a wrap closed a turn, not the stream's end.
#pragma once

#include "openl2.hxx"

#include <utility>

namespace openl2
{
  // One turn's points and the samples beside them. points and packetS are parallel: packetS[i] is the host-clock time
  // when points[i]'s packet was received, the same for every point of that packet, in receipt order.
  struct Turn
  {
      Vec<Point> points;
      Vec<Float64> packetS;
      Vec<Imu> imus;
      UInt64 imuLost = 0;
      Float64 firstS = 0.0;
      Float64 lastS = 0.0;
      UInt32 firstSeq = 0;
      UInt32 lastSeq = 0;
      Size packets = 0;
      Bool wrapped = false;

      [[nodiscard]] Bool empty() const
      {
          return packets == 0u;
      }
  };

  // Fills a Turn from datagrams as they arrive. Feed it every datagram, not only the point packets: an IMU packet can
  // be packed with a point packet, and it belongs to the turn open when it arrives.
  class TurnBuilder
  {
  public:
      // One datagram as it arrived at atS on the host's monotonic clock. A datagram can hold several packets, so a
      // wrap inside it closes a turn before the packets after it are added. A 2D packet has no horizontal angle and
      // neither makes nor advances a turn.
      Void add(const UInt8* bytes, Size len, Float64 atS)
      {
          eachPacket(bytes, len, [&](const UInt8* p, Size n) {
              Imu imu;
              if(readImu(p, n, imu))
              {
                  if(haveImu)
                  {
                      current.imuLost += imuSeqLost(lastImuSeq, imu.seq);
                  }
                  haveImu = true;
                  lastImuSeq = imu.seq;
                  current.imus.push_back(imu);
                  return;
              }
              if(!readPoints(p, n, decoded))
              {
                  return;
              }
              const Sweep& s = decoded.sweep;
              if(haveAngle && s.hAngleStartRad < lastAngle && current.packets > 0u)
              {
                  current.wrapped = true;
                  done.push_back(std::move(current));
                  current = Turn();
              }
              if(current.packets == 0u)
              {
                  current.firstS = atS;
                  current.firstSeq = s.seq;
              }
              current.lastS = atS;
              current.lastSeq = s.seq;
              ++current.packets;
              for(Size i = 0; i < decoded.kept; ++i)
              {
                  current.points.push_back(decoded.points[i]);
                  current.packetS.push_back(atS);
              }
              lastAngle = s.hAngleStartRad;
              haveAngle = true;
          });
      }

      // The same datagram, as a view over its bytes.
      Void add(ByteSpan bytes, Float64 atS)
      {
          add(bytes.data(), bytes.size(), atS);
      }

      // A wrap has closed a turn since the last take().
      [[nodiscard]] Bool complete() const
      {
          return !done.empty();
      }

      // How many closed turns wait for take().
      [[nodiscard]] Size completed() const
      {
          return done.size();
      }

      // The oldest closed turn, moved out; an empty turn when none is waiting.
      [[nodiscard]] Turn take()
      {
          if(done.empty())
          {
              return Turn();
          }
          Turn out = std::move(done.front());
          done.erase(done.begin());
          return out;
      }

      // The turn still open, moved out: the stream ended before a wrap. Turns a wrap already closed still wait for
      // take(). A lower angle after it opens the next turn, never closes an empty one.
      [[nodiscard]] Turn flush()
      {
          Turn out = std::move(current);
          current = Turn();
          haveAngle = false;
          return out;
      }

      // The turn being filled, for a live count.
      [[nodiscard]] const Turn& partial() const
      {
          return current;
      }

      // Forget the turns, the last angle and the IMU sequence.
      Void reset()
      {
          done.clear();
          current = Turn();
          lastAngle = 0.0f;
          haveAngle = false;
          lastImuSeq = 0u;
          haveImu = false;
      }

  private:
      Vec<Turn> done;
      Turn current;
      Decoded decoded;
      Float32 lastAngle = 0.0f;
      Bool haveAngle = false;
      UInt32 lastImuSeq = 0u;
      Bool haveImu = false;
  };
}
