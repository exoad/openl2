// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

// Host-side helpers: packets stamped on the host's monotonic clock at the kernel's receive time, and a guard that puts
// the lidar in standby when it goes out of scope. The socket calls are Linux only; elsewhere they refuse and say why.
#pragma once

#include "openl2.hxx"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <utility>

#if defined(__linux__)
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <time.h>
#endif

namespace openl2
{
  // The host's monotonic clock in seconds. The lidar's own stamps run at about half real time and drift with
  // temperature, so stamp on receipt.
  [[nodiscard]] inline Float64 monoNowS()
  {
      return std::chrono::duration<Float64>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  // Both clocks at one instant: CLOCK_REALTIME in nanoseconds bracketing the monotonic reading.
  inline Void nowBoth(Int64& realNs, Float64& monoS)
  {
      auto real = [] {
          return std::chrono::duration_cast<std::chrono::nanoseconds>(
                     std::chrono::system_clock::now().time_since_epoch()
          )
              .count();
      };
      const Int64 before = static_cast<Int64>(real());
      monoS = monoNowS();
      const Int64 after = static_cast<Int64>(real());
      realNs = before + (after - before) / 2;
  }

  // The kernel's receive time of one datagram (CLOCK_REALTIME, ns), when it gave one.
  struct Rx
  {
      Bool have = false;
      Int64 realNs = 0;
  };

  enum class Source : UInt8
  {
      SOURCE_KERNEL,   // the kernel's time, mapped to the monotonic clock
      SOURCE_NONE,     // the kernel gave none: the read's own time
      SOURCE_STEP      // the kernel's time cannot be right (the wall clock stepped): the read's own time
  };

  struct StampCounts
  {
      UInt64 total = 0;
      UInt64 kernel = 0;
      UInt64 none = 0;
      UInt64 stepped = 0;
      UInt64 ordered = 0;    // kernel stamps lifted to the one before, so time never goes back
      Float64 lagSumS = 0.0;
      Float64 lagMaxS = 0.0;
      Float64 lagRecentMaxS = 0.0;
  };

  // Maps kernel receive times onto the monotonic clock. Only the age is taken from CLOCK_REALTIME, the difference of
  // two readings of one clock: at = nowMono - (nowReal - kernelReal). A slew or a wrong date costs nothing; a step
  // between the receive and the read lands outside the bounds and falls back to the read's own time, counted.
  class Stamper
  {
  public:
      // A 4 MiB socket buffer holds about this much of the L2's stream: an older kernel time is a step.
      static constexpr Float64 MAX_AGE_S = 12.0;
      // The kernel stamps a datagram a little before it is queued.
      static constexpr Float64 SLACK_S = 0.005;

      // A new socket, empty at nowMonoS.
      Void reset(Float64 nowMonoS)
      {
          count = StampCounts();
          emptyAtS = nowMonoS;
          lastS = nowMonoS;
      }

      // The socket was read to its end, the read begun at beforeMonoS: nothing after this is stamped earlier.
      Void drained(Float64 beforeMonoS)
      {
          emptyAtS = std::max(emptyAtS, beforeMonoS);
      }

      // The arrival of a datagram read at (nowRealNs, nowMonoS), two readings taken together (nowBoth).
      [[nodiscard]] Float64 stamp(const Rx& rx, Int64 nowRealNs, Float64 nowMonoS, Source& how)
      {
          ++count.total;
          const Float64 age = static_cast<Float64>(nowRealNs - rx.realNs) * 1.0e-9;
          const Float64 at = nowMonoS - age;
          const Float64 lowest = std::max(emptyAtS - SLACK_S, nowMonoS - MAX_AGE_S);
          if(!rx.have || age < -SLACK_S || at < lowest)
          {
              ++(rx.have ? count.stepped : count.none);
              how = rx.have ? Source::SOURCE_STEP : Source::SOURCE_NONE;
              lastS = std::max(lastS, nowMonoS);
              return lastS;
          }
          Float64 out = std::min(at, nowMonoS);
          if(out < lastS)
          {
              out = lastS;
              ++count.ordered;
          }
          lastS = out;
          const Float64 lag = nowMonoS - out;
          ++count.kernel;
          count.lagSumS += lag;
          count.lagMaxS = std::max(count.lagMaxS, lag);
          count.lagRecentMaxS = std::max(count.lagRecentMaxS, lag);
          how = Source::SOURCE_KERNEL;
          return out;
      }

      [[nodiscard]] const StampCounts& counters() const
      {
          return count;
      }

      // The longest wait since the last call; the window starts again.
      [[nodiscard]] Float64 lagTaken()
      {
          const Float64 v = count.lagRecentMaxS;
          count.lagRecentMaxS = 0.0;
          return v;
      }

  private:
      StampCounts count;
      Float64 emptyAtS = -1.0e18;
      Float64 lastS = -1.0e18;
  };

  // Where a datagram came from: IPv4 in host order and its port, both 0 for anything else.
  struct From
  {
      UInt32 ip = 0;
      UInt16 port = 0;
  };

  // SO_TIMESTAMPNS on the socket; false with the reason in why when the kernel will not.
  [[nodiscard]] inline Bool enableKernelStamps(Int32 fd, Str& why)
  {
#if defined(__linux__)
      const int on = 1;
      if(::setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS, &on, sizeof(on)) != 0)
      {
          why = std::strerror(errno);
          return false;
      }
      return true;
#else
      static_cast<Void>(fd);
      why = "kernel receive stamps are Linux only";
      return false;
#endif
  }

  // recvmsg with the kernel's receive time in rx and the sender in from; the length, or -1 with errno set.
  [[nodiscard]] inline ISize receiveFrom(Int32 fd, UInt8* buf, Size len, Int32 flags, Rx& rx, From& from)
  {
      rx = Rx();
      from = From();
#if defined(__linux__)
      iovec iov = {};
      iov.iov_base = buf;
      iov.iov_len = len;
      alignas(cmsghdr) Array<UInt8, 128> control = {};
      sockaddr_in peer = {};
      msghdr m = {};
      m.msg_name = &peer;
      m.msg_namelen = sizeof(peer);
      m.msg_iov = &iov;
      m.msg_iovlen = 1;
      m.msg_control = control.data();
      m.msg_controllen = control.size();
      const ISize n = ::recvmsg(fd, &m, flags);
      if(n >= 0 && m.msg_namelen >= sizeof(sockaddr_in) && peer.sin_family == AF_INET)
      {
          from.ip = ntohl(peer.sin_addr.s_addr);
          from.port = ntohs(peer.sin_port);
      }
      if(n < 0 || (m.msg_flags & MSG_CTRUNC) != 0)
      {
          return n;
      }
      for(cmsghdr* c = CMSG_FIRSTHDR(&m); c != nullptr; c = CMSG_NXTHDR(&m, c))
      {
          const Bool stamp = c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPNS;
          if(stamp && c->cmsg_len >= CMSG_LEN(sizeof(timespec)))
          {
              timespec ts = {};
              std::memcpy(&ts, CMSG_DATA(c), sizeof(ts));
              rx.have = ts.tv_sec > 0;
              rx.realNs = static_cast<Int64>(ts.tv_sec) * 1000000000LL + static_cast<Int64>(ts.tv_nsec);
          }
      }
      return n;
#else
      static_cast<Void>(fd);
      static_cast<Void>(buf);
      static_cast<Void>(len);
      static_cast<Void>(flags);
      errno = ENOSYS;
      return -1;
#endif
  }

  [[nodiscard]] inline ISize receive(Int32 fd, UInt8* buf, Size len, Int32 flags, Rx& rx)
  {
      From from;
      return receiveFrom(fd, buf, len, flags, rx, from);
  }

  // Sends standby when it goes out of scope, through send(const Frame&): the lidar keeps spinning after a program
  // exits otherwise. A destructor does not run when a signal kills the process, so catch SIGINT and SIGTERM and
  // return from main.
  template<typename Send>
  class StandbyGuard
  {
  public:
      explicit StandbyGuard(Send s) : send(std::move(s))
      {
      }

      StandbyGuard(StandbyGuard&& o) noexcept : send(std::move(o.send)), armed(o.armed)
      {
          o.armed = false;
      }

      StandbyGuard(const StandbyGuard&) = delete;
      StandbyGuard& operator=(const StandbyGuard&) = delete;
      StandbyGuard& operator=(StandbyGuard&&) = delete;

      ~StandbyGuard()
      {
          if(armed)
          {
              send(standby());
          }
      }

      // Leave the lidar running.
      Void release()
      {
          armed = false;
      }

  private:
      Send send;
      Bool armed = true;
  };
}
