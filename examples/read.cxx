// openl2_read: start a Unitree L2, read its point and IMU packets, stamp each one with
// the host's monotonic clock on receipt, print a line per revolution, and put the
// lidar in standby on Ctrl-C. Linux only (POSIX UDP).
//
// The lidar sits at 192.168.1.62 and sends to 192.168.1.2:6201, so give this
// machine that address. Work mode 1 keeps the 192 degree sweep, the 6 degrees
// below the horizon included, with the IMU on. A mode is kept by the lidar and
// applies after a restart: if it reports another mode, this sets mode 1, resets
// it, and exits; run it again once the lidar is back up.
#include "openl2.hxx"

#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <csignal>
#include <cstdio>
#include <cstring>
#include <ctime>

namespace
{
  volatile std::sig_atomic_t stopRequested = 0;

  Void onSignal(Int32)
  {
      stopRequested = 1;
  }

  [[nodiscard]] Float64 monoNow()
  {
      timespec ts = {};
      clock_gettime(CLOCK_MONOTONIC, &ts);
      return static_cast<Float64>(ts.tv_sec) + static_cast<Float64>(ts.tv_nsec) * 1e-9;
  }

  sockaddr_in addrOf(CharSeq ip, UInt16 port)
  {
      sockaddr_in a = {};
      a.sin_family = AF_INET;
      a.sin_port = htons(port);
      inet_pton(AF_INET, ip, &a.sin_addr);
      return a;
  }

  Void send(Int32 fd, const sockaddr_in& to, const UInt8* data, Size len)
  {
      sendto(fd, data, len, 0, reinterpret_cast<const sockaddr*>(&to), sizeof(to));
  }

  // Waits up to ms for one datagram; returns its length, 0 on timeout.
  Size receive(Int32 fd, UInt8* buf, Size cap, Int32 ms)
  {
      pollfd p = {fd, POLLIN, 0};
      if(poll(&p, 1, ms) <= 0)
      {
          return 0;
      }
      const ssize_t n = recv(fd, buf, cap, 0);
      return n > 0 ? static_cast<Size>(n) : 0;
  }

  // Asks for the work mode the lidar keeps; false if it does not answer in time.
  Bool readMode(Int32 fd, const sockaddr_in& lidar, UInt32& mode)
  {
      const openl2::Frame ask = openl2::configGetFrame();
      send(fd, lidar, ask.data(), ask.size());
      Array<UInt8, 2048> buf = {};
      const Float64 end = monoNow() + 2.0;
      while(monoNow() < end)
      {
          const Size n = receive(fd, buf.data(), buf.size(), 200);
          Bool got = false;
          openl2::eachPacket(buf.data(), n, [&](const UInt8* p, Size len) {
              got = got || openl2::readWorkModeReport(p, len, mode);
          });
          if(got)
          {
              return true;
          }
      }
      return false;
  }

  struct Revolution
  {
      Size points = 0;
      Size packets = 0;
      Size imu = 0;
      Size imuLost = 0;
      Opt<UInt32> lastImuSeq;
      Float64 startedAt = 0.0;
      Float32 lastAngle = 0.0f;
  };
}

Int32 main()
{
    constexpr UInt32 WANTED_MODE = openl2::WORK_WIDE_FOV;   // mode 1

    const Int32 fd = socket(AF_INET, SOCK_DGRAM, 0);
    if(fd < 0)
    {
        std::perror("socket");
        return 1;
    }
    const Int32 rcvbuf = 4 * 1024 * 1024;
    setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
    const sockaddr_in host = addrOf(openl2::HOST_IP, openl2::HOST_PORT);
    if(bind(fd, reinterpret_cast<const sockaddr*>(&host), sizeof(host)) != 0)
    {
        std::perror("bind 192.168.1.2:6201");
        return 1;
    }
    const sockaddr_in lidar = addrOf(openl2::LIDAR_IP, openl2::LIDAR_PORT);

    UInt32 mode = 0;
    if(readMode(fd, lidar, mode) && mode != WANTED_MODE)
    {
        std::printf("lidar mode is %u (%s); setting mode 1 and resetting it\n", mode,
                    openl2::workModeWords(mode).c_str());
        const Opt<openl2::WorkModeFrame> set = openl2::workModeFrame(WANTED_MODE);
        send(fd, lidar, set->data(), set->size());
        const openl2::Frame reset = openl2::resetFrame();
        send(fd, lidar, reset.data(), reset.size());
        std::printf("run again when the lidar has restarted\n");
        return 0;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    const openl2::Frame go = openl2::start();
    send(fd, lidar, go.data(), go.size());
    std::printf("started; Ctrl-C to stop\n");

    UniqPtr<openl2::Decoded> sweep = makeUniq<openl2::Decoded>();
    Revolution rev;
    Array<UInt8, 4096> buf = {};
    while(stopRequested == 0)
    {
        const Size n = receive(fd, buf.data(), buf.size(), 200);
        // Stamped here, once per datagram: the lidar's own stamps run at about
        // half real time and drift with temperature.
        const Float64 now = monoNow();
        openl2::eachPacket(buf.data(), n, [&](const UInt8* p, Size len) {
            openl2::Imu imu;
            if(openl2::readPoints(p, len, *sweep))
            {
                const Float32 angle = sweep->sweep.hAngleStartRad;
                if(rev.packets > 0 && angle < rev.lastAngle)
                {
                    const Float64 dt = now - rev.startedAt;
                    std::printf("t=%.3f  turn: %zu points in %zu packets, %.2f Hz, IMU %zu (lost %zu)\n",
                                now, rev.points, rev.packets, dt > 0.0 ? 1.0 / dt : 0.0, rev.imu,
                                rev.imuLost);
                    rev = Revolution{.lastImuSeq = rev.lastImuSeq};
                }
                if(rev.packets == 0)
                {
                    rev.startedAt = now;
                }
                rev.lastAngle = angle;
                rev.points += sweep->kept;
                ++rev.packets;
            }
            else if(openl2::readImu(p, len, imu))
            {
                if(rev.lastImuSeq.has_value())
                {
                    rev.imuLost += openl2::imuSeqLost(*rev.lastImuSeq, imu.seq);
                }
                rev.lastImuSeq = imu.seq;
                ++rev.imu;
            }
        });
    }

    const openl2::Frame stop = openl2::standby();
    send(fd, lidar, stop.data(), stop.size());
    std::printf("\nstandby sent\n");
    close(fd);
    return 0;
}
