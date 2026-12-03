// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#include "testkit.hxx"

#include "openl2_host.hxx"

#include <cmath>

#if defined(__linux__)
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

using namespace openl2;
using testkit::check;

namespace
{
  constexpr Int64 REAL0_NS = 1700000000000000000LL;

  [[nodiscard]] Int64 realAt(Float64 s)
  {
      return REAL0_NS + static_cast<Int64>(std::llround(s * 1.0e9));
  }

  [[nodiscard]] Rx kernelAt(Float64 s)
  {
      Rx rx;
      rx.have = true;
      rx.realNs = realAt(s);
      return rx;
  }

  Void testStampMapping()
  {
      std::printf("-- a kernel receive time on the monotonic clock --\n");
      Stamper st;
      st.reset(100.0);
      Source how = Source::SOURCE_NONE;
      const Float64 at = st.stamp(kernelAt(9.998), realAt(10.0), 100.5, how);
      check(how == Source::SOURCE_KERNEL, "a kernel time is taken");
      check(std::fabs(at - 100.498) < 1e-6, "  as its age before the monotonic now: 2 ms early");
      check(st.counters().kernel == 1 && st.counters().total == 1, "  counted");
      check(std::fabs(st.counters().lagMaxS - 0.002) < 1e-6, "  its wait is the lag");

      Rx none;
      const Float64 loop = st.stamp(none, realAt(10.1), 100.6, how);
      check(how == Source::SOURCE_NONE && loop == 100.6, "no kernel time: the loop's own time, said as none");

      const Float64 early = st.stamp(kernelAt(10.15), realAt(10.2), 100.7, how);
      check(how == Source::SOURCE_KERNEL && std::fabs(early - 100.65) < 1e-9, "a later kernel time after a loop one");
      const Float64 back = st.stamp(kernelAt(10.05), realAt(10.21), 100.71, how);
      check(back == early && st.counters().ordered == 1, "one that would go back is lifted, never backwards");

      const Float64 future = st.stamp(kernelAt(11.0), realAt(10.3), 100.8, how);
      check(how == Source::SOURCE_STEP && future == 100.8, "a kernel time after now: a step, the loop's time");
      const Float64 old = st.stamp(kernelAt(-5.0), realAt(10.4), 100.9, how);
      check(how == Source::SOURCE_STEP && old == 100.9, "one older than the socket could hold: a step");
      check(st.counters().stepped == 2 && st.counters().none == 1, "  each counted by why");
  }

  Void testStampDrained()
  {
      std::printf("\n-- a drained socket bounds the next stamps --\n");
      Stamper st;
      st.reset(0.0);
      st.drained(5.0);
      Source how = Source::SOURCE_NONE;
      const Float64 at = st.stamp(kernelAt(4.0), realAt(5.1), 5.1, how);
      check(how == Source::SOURCE_STEP && at == 5.1, "a time before the socket was last empty: a step");
      const Float64 fine = st.stamp(kernelAt(5.0), realAt(5.2), 5.2, how);
      check(how == Source::SOURCE_KERNEL && fine == 5.1, "one after it: kernel, lifted to the last stamp");
      const Float64 lag = st.lagTaken();
      check(lag > 0.0 && st.lagTaken() == 0.0, "lagTaken gives the window's longest wait and starts again");
  }

  Void testClocks()
  {
      std::printf("\n-- both clocks at once --\n");
      const Float64 a = monoNowS();
      Int64 realNs = 0;
      Float64 monoS = 0.0;
      nowBoth(realNs, monoS);
      const Float64 b = monoNowS();
      check(a <= monoS && monoS <= b, "the pair's monotonic reading is between two others");
      const Int64 sys = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::system_clock::now().time_since_epoch()
      )
                            .count();
      check(std::llabs(sys - realNs) < 1000000000LL, "its real time is the wall clock's");
  }

  Void testKernelStamps()
  {
      std::printf("\n-- the kernel's receive stamps on a real socket --\n");
      Str why;
#if defined(__linux__)
      const Int32 fd = ::socket(AF_INET, SOCK_DGRAM, 0);
      sockaddr_in addr = {};
      addr.sin_family = AF_INET;
      addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
      check(::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == 0, "a loopback socket");
      socklen_t len = sizeof(addr);
      ::getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &len);
      check(enableKernelStamps(fd, why), "SO_TIMESTAMPNS is on");
      const Array<UInt8, 3> hello = { 1, 2, 3 };
      ::sendto(fd, hello.data(), hello.size(), 0, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr));
      Array<UInt8, 16> buf = {};
      Rx rx;
      From from;
      const ISize n = receiveFrom(fd, buf.data(), buf.size(), 0, rx, from);
      check(n == 3 && buf[2] == 3, "the datagram comes back");
      check(rx.have, "  with the kernel's time");
      check(from.ip == 0x7F000001u && from.port == ntohs(addr.sin_port), "  and where it came from");
      Int64 realNs = 0;
      Float64 monoS = 0.0;
      nowBoth(realNs, monoS);
      check(std::llabs(realNs - rx.realNs) < 1000000000LL, "  a time of now");
      ::close(fd);
      check(!enableKernelStamps(-1, why) && !why.empty(), "a bad socket is refused with why");
#else
      check(!enableKernelStamps(0, why) && !why.empty(), "off Linux: refused, and why said");
#endif
  }

  Void testStandbyGuard()
  {
      std::printf("\n-- the standby guard --\n");
      Vec<Frame> sent;
      {
          StandbyGuard guard([&](const Frame& f) { sent.push_back(f); });
          check(sent.empty(), "nothing is sent while it lives");
      }
      check(sent.size() == 1 && sent[0] == standby(), "its end sends one standby");

      sent.clear();
      {
          StandbyGuard guard([&](const Frame& f) { sent.push_back(f); });
          guard.release();
      }
      check(sent.empty(), "released: the lidar is left spinning");

      sent.clear();
      {
          StandbyGuard first([&](const Frame& f) { sent.push_back(f); });
          StandbyGuard second(std::move(first));
      }
      check(sent.size() == 1, "moved: one standby, not two");
  }
}

Int32 main()
{
    testStampMapping();
    testStampDrained();
    testClocks();
    testKernelStamps();
    testStandbyGuard();
    return testkit::finish();
}
