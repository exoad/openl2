// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#include "testkit.hxx"

#include "openl2_turn.hxx"
#include "fixtures/l2_turns.hxx"

#include <utility>

using namespace openl2;
using testkit::check;

namespace
{
  constexpr Float64 DATAGRAM_S = 0.002;

  [[nodiscard]] Vec<Vec<UInt8>> capture()
  {
      return testkit::datagramsOf(testkit::readFixture("l2_turns.l2cap"));
  }

  // The host stamp the tests give a datagram: 2 ms apart, as test_health paces the same capture.
  [[nodiscard]] Float64 atOf(Size datagram)
  {
      return 100.0 + DATAGRAM_S * static_cast<Float64>(datagram);
  }

  struct Packet
  {
      Vec<UInt8> bytes;
      Float64 atS = 0.0;
      UInt32 seq = 0;
      Size kept = 0;
  };

  [[nodiscard]] Vec<Packet> pointPackets(const Vec<Vec<UInt8>>& grams)
  {
      Vec<Packet> out;
      for(Size g = 0; g < grams.size(); ++g)
      {
          eachPacket(grams[g].data(), grams[g].size(), [&](const UInt8* p, Size n) {
              Decoded d;
              if(!readPoints(p, n, d))
              {
                  return;
              }
              Packet x;
              x.bytes.assign(p, p + n);
              x.atS = atOf(g);
              x.seq = d.sweep.seq;
              x.kept = d.kept;
              out.push_back(std::move(x));
          });
      }
      return out;
  }

  [[nodiscard]] Vec<Turn> turnsOf(const Vec<Vec<UInt8>>& grams)
  {
      TurnBuilder b;
      Vec<Turn> turns;
      for(Size g = 0; g < grams.size(); ++g)
      {
          b.add(grams[g].data(), grams[g].size(), atOf(g));
          while(b.complete())
          {
              turns.push_back(b.take());
          }
      }
      Turn tail = b.flush();
      if(!tail.empty())
      {
          turns.push_back(std::move(tail));
      }
      return turns;
  }

  [[nodiscard]] Vec<UInt8> packet2D()
  {
      Vec<UInt8> p(POINT_2D_PACKET_BYTES, 0);
      for(Size i = 0; i < MAGIC.size(); ++i)
      {
          p[i] = MAGIC[i];
      }
      writeU32(p.data() + 4, TYPE_POINT_2D);
      writeU32(p.data() + 8, static_cast<UInt32>(POINT_2D_PACKET_BYTES));
      writeU32(p.data() + HEADER_BYTES + 108, static_cast<UInt32>(POINTS_2D_PER_PACKET));
      writeU32(p.data() + p.size() - TAIL_BYTES,
               crc32(p.data() + HEADER_BYTES, p.size() - HEADER_BYTES - TAIL_BYTES));
      p[p.size() - 2] = TAIL[0];
      p[p.size() - 1] = TAIL[1];
      return p;
  }

  [[nodiscard]] Vec<UInt8> firstImu(const Vec<Vec<UInt8>>& grams)
  {
      Vec<UInt8> out;
      for(const Vec<UInt8>& g : grams)
      {
          eachPacket(g.data(), g.size(), [&](const UInt8* p, Size n) {
              Imu imu;
              if(out.empty() && readImu(p, n, imu))
              {
                  out.assign(p, p + n);
              }
          });
      }
      return out;
  }

  [[nodiscard]] Vec<Vec<UInt8>> imuPackets(const Vec<Vec<UInt8>>& grams)
  {
      Vec<Vec<UInt8>> out;
      for(const Vec<UInt8>& g : grams)
      {
          eachPacket(g.data(), g.size(), [&](const UInt8* p, Size n) {
              Imu imu;
              if(readImu(p, n, imu))
              {
                  out.emplace_back(p, p + n);
              }
          });
      }
      return out;
  }

  Void reseal(Vec<UInt8>& p)
  {
      writeU32(p.data() + p.size() - TAIL_BYTES,
               crc32(p.data() + HEADER_BYTES, p.size() - HEADER_BYTES - TAIL_BYTES));
  }

  // A datagram holding more than one packet. The capture's packed ones are an IMU packet and then a point packet.
  struct Packed
  {
      Size datagram = 0;
      Size packets = 0;
      Bool imuFirst = false;
      UInt32 imuSeq = 0;
      UInt32 pointSeq = 0;
  };

  [[nodiscard]] Vec<Packed> packedDatagrams(const Vec<Vec<UInt8>>& grams)
  {
      Vec<Packed> out;
      for(Size g = 0; g < grams.size(); ++g)
      {
          Packed p;
          p.datagram = g;
          eachPacket(grams[g].data(), grams[g].size(), [&](const UInt8* bytes, Size n) {
              if(p.packets == 0)
              {
                  p.imuFirst = readU32(bytes + 4) == TYPE_IMU;
              }
              ++p.packets;
              Imu imu;
              Decoded d;
              if(readImu(bytes, n, imu))
              {
                  p.imuSeq = imu.seq;
              }
              else if(readPoints(bytes, n, d))
              {
                  p.pointSeq = d.sweep.seq;
              }
          });
          if(p.packets > 1)
          {
              out.push_back(p);
          }
      }
      return out;
  }

  // The turn a point packet belongs to, from the fixture's starts: 0 before the first, then one per start.
  [[nodiscard]] Size turnOfPoint(UInt32 seq)
  {
      const Size index = static_cast<Size>(seq - l2turns::FIRST_POINT_SEQ);
      Size turn = 0;
      for(Size k = 0; k < l2turns::TURN_STARTS.size(); ++k)
      {
          turn = index >= l2turns::TURN_STARTS[k] ? k + 1 : turn;
      }
      return turn;
  }

  // The IMU sequence each turn should hold, walked from the raw datagrams: an IMU belongs to the turn open when it
  // arrives, and a point packet that starts a turn moves the open turn after any IMU before it in the datagram.
  [[nodiscard]] Vec<Vec<UInt32>> expectedImus(const Vec<Vec<UInt8>>& grams)
  {
      Vec<Vec<UInt32>> out(l2turns::TURN_STARTS.size() + 1);
      Size turn = 0;
      for(const Vec<UInt8>& g : grams)
      {
          eachPacket(g.data(), g.size(), [&](const UInt8* p, Size n) {
              Imu imu;
              if(readImu(p, n, imu))
              {
                  out[turn].push_back(imu.seq);
                  return;
              }
              Decoded d;
              if(readPoints(p, n, d))
              {
                  turn = turnOfPoint(d.sweep.seq);
              }
          });
      }
      return out;
  }

  [[nodiscard]] Bool hasImu(const Turn& t, UInt32 seq)
  {
      for(const Imu& imu : t.imus)
      {
          if(imu.seq == seq)
          {
              return true;
          }
      }
      return false;
  }

  Void testRealTurns()
  {
      std::printf("-- whole turns from the real capture --\n");
      const Vec<Vec<UInt8>> grams = capture();
      const Vec<Packet> packets = pointPackets(grams);
      check(packets.size() == l2turns::POINT_PACKETS, "the capture's 110 point packets");

      const Vec<Turn> turns = turnsOf(grams);
      const Array<Size, 4> starts = { 0, l2turns::TURN_STARTS[0], l2turns::TURN_STARTS[1],
                                      l2turns::TURN_STARTS[2] };
      check(turns.size() == starts.size(), "four turns: a 5-packet head, two whole, a 5-packet tail");
      if(turns.size() != starts.size())
      {
          return;
      }

      // The fixture's TURN_STARTS are where a wrap begins a turn. The capture is cut five packets into the first
      // turn and five into the last; the two middle turns are whole.
      const Array<Size, 4> PER_TURN = { 1189, 11863, 11898, 1109 };
      Bool counted = true;
      Bool flagged = true;
      Bool ranged = true;
      Bool parallel = true;
      Bool timed = true;
      Size points = 0;
      Size imus = 0;
      Bool lost = true;
      for(Size k = 0; k < turns.size(); ++k)
      {
          const Turn& t = turns[k];
          const Size from = starts[k];
          const Size to = k + 1 < starts.size() ? starts[k + 1] : packets.size();
          counted = counted && t.packets == to - from && t.points.size() == PER_TURN[k];
          flagged = flagged && t.wrapped == (k + 1 < turns.size());
          ranged = ranged && t.firstSeq == packets[from].seq && t.lastSeq == packets[to - 1].seq
                   && t.firstS == packets[from].atS && t.lastS == packets[to - 1].atS;
          parallel = parallel && t.points.size() == t.packetS.size();
          Size at = 0;
          for(Size i = from; i < to; ++i)
          {
              for(Size j = 0; j < packets[i].kept; ++j)
              {
                  timed = timed && at < t.packetS.size() && t.packetS[at++] == packets[i].atS;
              }
          }
          timed = timed && at == t.points.size();
          points += t.points.size();
          imus += t.imus.size();
          lost = lost && t.imuLost == 0;
      }
      check(counted, "each turn's packets and points: 5/50/50/5 and 1189/11863/11898/1109");
      check(flagged, "three turns closed by a wrap; only the tail was flushed");
      check(ranged, "each turn's first and last point packet, by sequence and host stamp");
      check(parallel, "every point has its packet's time, one to one");
      check(timed, "each point's time is its packet's arrival, not the sweep's offset added");
      check(points == l2turns::KEPT, "the turns together keep the capture's 26059 points");
      check(imus == l2turns::IMU_PACKETS && lost, "125 IMU samples, none missing by sequence");

      Bool contiguous = true;
      Bool ordered = true;
      for(Size k = 1; k < turns.size(); ++k)
      {
          contiguous = contiguous && turns[k - 1].lastSeq + 1u == turns[k].firstSeq;
          ordered = ordered && turns[k - 1].lastS <= turns[k].firstS;
      }
      check(contiguous, "sequence ranges contiguous: 167 to 276, no packet in two turns or none");
      check(turns.front().firstSeq == l2turns::FIRST_POINT_SEQ
                && turns.back().lastSeq == l2turns::LAST_POINT_SEQ,
            "  from the capture's first point packet to its last");
      check(ordered, "and turns in host-clock order");
  }

  Void testPackedImuAttribution()
  {
      std::printf("\n-- IMU attribution across the packed datagrams --\n");
      const Vec<Vec<UInt8>> grams = capture();
      const Vec<Turn> turns = turnsOf(grams);
      check(turns.size() == l2turns::TURN_STARTS.size() + 1, "the capture's four turns");
      if(turns.size() != l2turns::TURN_STARTS.size() + 1)
      {
          return;
      }

      const Vec<Vec<UInt32>> expected = expectedImus(grams);
      Bool same = expected.size() == turns.size();
      for(Size k = 0; same && k < turns.size(); ++k)
      {
          same = turns[k].imus.size() == expected[k].size();
          for(Size i = 0; same && i < expected[k].size(); ++i)
          {
              same = turns[k].imus[i].seq == expected[k][i];
          }
      }
      check(same, "every IMU is in the turn open when it arrives, in receipt order");
      const Bool counts = turns[0].imus.size() == 5u && turns[1].imus.size() == 58u
                          && turns[2].imus.size() == 58u && turns[3].imus.size() == 4u;
      check(counts, "the capture's 125 IMUs split 5, 58, 58, 4");
      if(!counts)
      {
          return;
      }
      check(turns[0].imus.front().seq == 969 && turns[0].imus.back().seq == 973
                && turns[1].imus.front().seq == 974 && turns[1].imus.back().seq == 7
                && turns[2].imus.front().seq == 8 && turns[2].imus.back().seq == 65
                && turns[3].imus.front().seq == 66 && turns[3].imus.back().seq == 69,
            "  from seq 969 to 69 across them");
      Bool wrapped = false;
      for(Size i = 1; i < turns[1].imus.size(); ++i)
      {
          wrapped = wrapped || (turns[1].imus[i - 1].seq == 1023 && turns[1].imus[i].seq == 0);
      }
      check(wrapped, "turn 1 crosses the IMU's 1023 to 0 wrap");

      // All five are mid-turn: the IMU comes first, and the point beside it belongs to the turn already open.
      const Vec<Packed> packed = packedDatagrams(grams);
      const Array<Packed, 5> WANT = {{
          { 55, 2, true, 998, 193 },
          { 82, 2, true, 1013, 206 },
          { 109, 2, true, 4, 219 },
          { 179, 2, true, 42, 252 },
          { 206, 2, true, 57, 265 },
      }};
      Bool found = packed.size() == WANT.size();
      Bool placed = found;
      for(Size i = 0; found && i < WANT.size(); ++i)
      {
          const Packed& p = packed[i];
          const Packed& want = WANT[i];
          found = p.datagram == want.datagram && p.packets == want.packets && p.imuFirst == want.imuFirst
                  && p.imuSeq == want.imuSeq && p.pointSeq == want.pointSeq;
          const Size turn = turnOfPoint(want.pointSeq);
          placed = placed && hasImu(turns[turn], want.imuSeq);
          for(Size k = 0; k < turns.size(); ++k)
          {
              placed = placed && (k == turn || !hasImu(turns[k], want.imuSeq));
          }
      }
      check(found, "the five packed datagrams: an IMU then a point, 998/1013/4/42/57 beside 193/206/219/252/265");
      check(placed, "each packed IMU is in its point's turn and no other: 1, 1, 1, 2, 2");
  }

  Void testImuBeforeWrap()
  {
      std::printf("\n-- an IMU before a wrapping point, in one datagram --\n");
      const Vec<Vec<UInt8>> grams = capture();
      const Vec<Packet> packets = pointPackets(grams);
      const Vec<UInt8> imu = firstImu(grams);
      check(!imu.empty(), "the capture has an IMU packet");
      if(imu.empty())
      {
          return;
      }
      Imu sample;
      check(readImu(imu.data(), imu.size(), sample), "  which reads");
      const UInt32 imuSeq = sample.seq;
      const Size wrap = l2turns::TURN_STARTS[0];

      // One datagram: the turn's last point, an IMU, then the point that wraps into the next turn.
      Vec<UInt8> datagram = packets[wrap - 1].bytes;
      datagram.insert(datagram.end(), imu.begin(), imu.end());
      datagram.insert(datagram.end(), packets[wrap].bytes.begin(), packets[wrap].bytes.end());
      TurnBuilder b;
      b.add(datagram.data(), datagram.size(), 1.0);
      check(b.complete() && b.completed() == 1, "three packets: the wrap closes the turn the first one opened");
      const Turn closed = b.take();
      check(closed.packets == 1 && closed.points.size() == packets[wrap - 1].kept,
            "  the point before the wrap is the turn's");
      check(closed.imus.size() == 1 && closed.imus[0].seq == imuSeq,
            "  and the IMU that arrived before the wrap, though the wrap followed it in the datagram");
      check(closed.wrapped && closed.firstSeq == packets[wrap - 1].seq && closed.firstS == 1.0,
            "  wrapped, at the datagram's arrival");
      const Turn& open = b.partial();
      check(open.packets == 1 && open.firstSeq == packets[wrap].seq && open.firstS == 1.0,
            "the wrapping point starts the next turn");
      check(open.imus.empty(), "  with no IMU: that one belonged to the turn open when it arrived");

      // The other order: the wrapping point first, the IMU after it, and the IMU is the new turn's.
      Vec<UInt8> later = packets[wrap - 1].bytes;
      later.insert(later.end(), packets[wrap].bytes.begin(), packets[wrap].bytes.end());
      later.insert(later.end(), imu.begin(), imu.end());
      TurnBuilder r;
      r.add(later.data(), later.size(), 2.0);
      const Turn first = r.take();
      check(first.wrapped && first.imus.empty(),
            "the point, the wrapping point, then the IMU: the closing turn has none");
      check(r.partial().imus.size() == 1 && r.partial().imus[0].seq == imuSeq,
            "  the IMU is the new turn's: the side of the wrap it arrives on decides");
  }

  Void testTwoImusAroundWrap()
  {
      std::printf("\n-- two IMUs on opposite sides of a wrap, in one datagram --\n");
      const Vec<Vec<UInt8>> grams = capture();
      const Vec<Packet> packets = pointPackets(grams);
      const Vec<Vec<UInt8>> imus = imuPackets(grams);
      check(imus.size() >= 2, "the capture has two IMU packets");
      if(imus.size() < 2)
      {
          return;
      }
      Imu before;
      Imu after;
      check(readImu(imus[0].data(), imus[0].size(), before) && readImu(imus[1].data(), imus[1].size(), after),
            "  both read");
      const Size wrap = l2turns::TURN_STARTS[0];

      // One datagram: the turn's last point, an IMU, the wrapping point, then an IMU after the wrap.
      Vec<UInt8> datagram = packets[wrap - 1].bytes;
      datagram.insert(datagram.end(), imus[0].begin(), imus[0].end());
      datagram.insert(datagram.end(), packets[wrap].bytes.begin(), packets[wrap].bytes.end());
      datagram.insert(datagram.end(), imus[1].begin(), imus[1].end());
      TurnBuilder b;
      b.add(datagram.data(), datagram.size(), 1.0);
      check(b.complete() && b.completed() == 1, "four packets: the wrap closes exactly one turn");

      const Turn closed = b.take();
      check(closed.packets == 1 && closed.points.size() == packets[wrap - 1].kept,
            "the closing turn has the point before the wrap");
      check(closed.imus.size() == 1 && closed.imus[0].seq == before.seq,
            "  and only the IMU that arrived before the wrap");
      const Turn& open = b.partial();
      check(open.packets == 1 && open.firstSeq == packets[wrap].seq && open.points.size() == packets[wrap].kept,
            "the new turn has the wrapping point");
      check(open.imus.size() == 1 && open.imus[0].seq == after.seq,
            "  and only the IMU that arrived after it");
      check(before.seq != after.seq && closed.imuLost == 0 && open.imuLost == 0,
            "  two distinct IMUs, neither lost: the wrap divides them, not the sequence");
  }

  Void testImuGapAcrossWrap()
  {
      std::printf("\n-- an IMU sequence gap across a wrap, in one datagram --\n");
      const Vec<Vec<UInt8>> grams = capture();
      const Vec<Packet> packets = pointPackets(grams);
      const Vec<Vec<UInt8>> imus = imuPackets(grams);
      check(imus.size() >= 2, "the capture has two IMU packets");
      if(imus.size() < 2)
      {
          return;
      }
      Vec<UInt8> a = imus[0];
      Vec<UInt8> b = imus[1];
      writeU32(a.data() + HEADER_BYTES, 100);
      writeU32(b.data() + HEADER_BYTES, 104);
      reseal(a);
      reseal(b);
      Imu before;
      Imu after;
      check(readImu(a.data(), a.size(), before) && readImu(b.data(), b.size(), after),
            "  seq 100 and 104: a gap of 3");
      const Size wrap = l2turns::TURN_STARTS[0];

      // One datagram: the turn's last point, IMU 100, the wrapping point, IMU 104.
      Vec<UInt8> datagram = packets[wrap - 1].bytes;
      datagram.insert(datagram.end(), a.begin(), a.end());
      datagram.insert(datagram.end(), packets[wrap].bytes.begin(), packets[wrap].bytes.end());
      datagram.insert(datagram.end(), b.begin(), b.end());
      TurnBuilder t;
      t.add(datagram.data(), datagram.size(), 1.0);
      check(t.complete() && t.completed() == 1, "the wrap closes the turn the first point opened");

      const Turn closed = t.take();
      check(closed.imus.size() == 1 && closed.imus[0].seq == before.seq, "the closing turn has IMU 100");
      check(closed.imuLost == 0, "  and no loss: nothing came before it");
      const Turn& open = t.partial();
      check(open.imus.size() == 1 && open.imus[0].seq == after.seq, "the new turn has IMU 104");
      check(open.imuLost == 3, "  and the 3 between them: the gap is the new turn's, found after the wrap");
  }

  Void testImuModuloGapAcrossWrap()
  {
      std::printf("\n-- an IMU gap across the modulo and the turn wrap, in one datagram --\n");
      const Vec<Vec<UInt8>> grams = capture();
      const Vec<Packet> packets = pointPackets(grams);
      const Vec<Vec<UInt8>> imus = imuPackets(grams);
      check(imus.size() >= 2, "the capture has two IMU packets");
      if(imus.size() < 2)
      {
          return;
      }
      Vec<UInt8> a = imus[0];
      Vec<UInt8> b = imus[1];
      writeU32(a.data() + HEADER_BYTES, 1023);
      writeU32(b.data() + HEADER_BYTES, 2);
      reseal(a);
      reseal(b);
      Imu before;
      Imu after;
      check(readImu(a.data(), a.size(), before) && readImu(b.data(), b.size(), after),
            "  seq 1023 and 2");
      check(imuSeqLost(before.seq, after.seq) == 2, "  two lost: 0 and 1, not a step back");
      const Size wrap = l2turns::TURN_STARTS[0];

      // One datagram: the turn's last point, IMU 1023, the wrapping point, IMU 2.
      Vec<UInt8> datagram = packets[wrap - 1].bytes;
      datagram.insert(datagram.end(), a.begin(), a.end());
      datagram.insert(datagram.end(), packets[wrap].bytes.begin(), packets[wrap].bytes.end());
      datagram.insert(datagram.end(), b.begin(), b.end());
      TurnBuilder t;
      t.add(datagram.data(), datagram.size(), 1.0);
      check(t.complete() && t.completed() == 1, "the turn wrap and the 1023 to 0 sequence wrap share a datagram");

      const Turn closed = t.take();
      check(closed.imus.size() == 1 && closed.imus[0].seq == 1023, "the closing turn has IMU 1023");
      check(closed.imuLost == 0, "  and no loss before the modulus");
      const Turn& open = t.partial();
      check(open.imus.size() == 1 && open.imus[0].seq == 2, "the new turn has IMU 2");
      check(open.imuLost == 2, "  and the 2 lost across 1023 to 0 to 2 belong to it");
  }

  Void testWrapInsideOneDatagram()
  {
      std::printf("\n-- a wrap inside one datagram --\n");
      const Vec<Vec<UInt8>> grams = capture();
      const Vec<Packet> packets = pointPackets(grams);
      const Size wrap = l2turns::TURN_STARTS[0];
      Vec<UInt8> both = packets[wrap - 1].bytes;
      both.insert(both.end(), packets[wrap].bytes.begin(), packets[wrap].bytes.end());

      TurnBuilder b;
      // Through the span overload: one datagram, two packets.
      b.add(ByteSpan(both), 1.0);
      check(b.complete() && b.completed() == 1, "the second packet's angle falls: one turn closed");
      const Turn first = b.take();
      check(first.wrapped && first.packets == 1 && first.points.size() == packets[wrap - 1].kept,
            "the packet before the wrap is a whole turn, its points kept");
      check(first.firstSeq == packets[wrap - 1].seq && first.lastSeq == packets[wrap - 1].seq,
            "  its one packet's sequence");
      check(first.firstS == 1.0 && first.lastS == 1.0, "  stamped at the datagram's arrival");
      const Turn& open = b.partial();
      check(open.packets == 1 && open.firstSeq == packets[wrap].seq && open.points.size() == packets[wrap].kept,
            "the wrapping packet begins the next turn");
      check(!open.wrapped && open.firstS == 1.0 && open.lastS == 1.0, "  unwrapped, at the same arrival");
      check(!b.complete() && b.completed() == 0, "  and nothing else is waiting");
  }

  Void testIgnored()
  {
      std::printf("\n-- what makes no turn --\n");
      TurnBuilder b;
      const Vec<UInt8> twoD = packet2D();
      b.add(twoD.data(), twoD.size(), 1.0);
      check(b.partial().empty() && b.partial().points.empty() && !b.complete(),
            "a 2D packet has no horizontal angle: no turn, no points");

      const Vec<Vec<UInt8>> grams = capture();
      const Vec<Packet> packets = pointPackets(grams);
      Vec<UInt8> bad = packets[10].bytes;
      bad[HEADER_BYTES + 300] ^= 0x01u;
      b.add(bad.data(), bad.size(), 1.1);
      check(b.partial().empty() && b.partial().points.empty() && b.partial().imus.empty(),
            "a corrupt point packet is left out, touching nothing");

      b.add(packets[10].bytes.data(), packets[10].bytes.size(), 1.2);
      check(b.partial().packets == 1 && b.partial().points.size() == packets[10].kept,
            "  the whole packet after it opens a turn");
  }

  Void testFlushAndReset()
  {
      std::printf("\n-- flush, take and reset --\n");
      const Vec<Vec<UInt8>> grams = capture();
      const Vec<Packet> packets = pointPackets(grams);

      TurnBuilder b;
      check(b.partial().empty() && !b.complete() && b.completed() == 0, "a new builder holds no turn");
      check(b.take().empty(), "take() with none waiting is empty, not a made-up turn");

      b.add(packets[0].bytes.data(), packets[0].bytes.size(), 1.0);
      check(b.partial().packets == 1 && b.partial().points.size() == packets[0].kept, "one packet opens a turn");
      const Turn cut = b.flush();
      check(cut.packets == 1 && !cut.wrapped && cut.firstSeq == packets[0].seq,
            "flush() gives it, cut rather than wrapped");
      check(b.partial().empty() && !b.complete(), "  and leaves nothing open");

      // flush() forgets the last angle, so a lower one opens the next turn instead of closing an empty one.
      const Size lower = l2turns::TURN_STARTS[0];
      b.add(packets[lower].bytes.data(), packets[lower].bytes.size(), 2.0);
      check(!b.complete() && b.partial().packets == 1,
            "a lower angle after a flush opens, never closes an empty turn");

      b.reset();
      check(b.partial().empty() && !b.complete() && b.completed() == 0,
            "reset() forgets the open turn and the angle");
      check(b.take().empty(), "  and take() is empty again");

      const Vec<UInt8> imu = firstImu(grams);
      Vec<UInt8> a = imu;
      Vec<UInt8> c = imu;
      writeU32(a.data() + HEADER_BYTES, 100);
      writeU32(c.data() + HEADER_BYTES, 104);
      reseal(a);
      reseal(c);
      TurnBuilder g;
      g.add(a.data(), a.size(), 3.0);
      g.add(c.data(), c.size(), 3.1);
      check(g.partial().imus.size() == 2 && g.partial().imuLost == 3,
            "an IMU sequence step of 4: 3 lost, the open turn's");
      const Turn t = g.flush();
      check(t.imus.size() == 2 && t.imuLost == 3, "  and it moves out with the turn");

      writeU32(a.data() + HEADER_BYTES, 1023);
      writeU32(c.data() + HEADER_BYTES, 0);
      reseal(a);
      reseal(c);
      TurnBuilder w;
      w.add(a.data(), a.size(), 4.0);
      w.add(c.data(), c.size(), 4.1);
      check(w.partial().imuLost == 0 && w.partial().imus.size() == 2, "1023 then 0 is the wrap, not a loss");
  }
}

Int32 main()
{
    testRealTurns();
    testPackedImuAttribution();
    testImuBeforeWrap();
    testTwoImusAroundWrap();
    testImuGapAcrossWrap();
    testImuModuloGapAcrossWrap();
    testWrapInsideOneDatagram();
    testIgnored();
    testFlushAndReset();
    return testkit::finish();
}
