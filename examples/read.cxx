// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#include "openl2.hxx"
#include "openl2_capture.hxx"
#include "openl2_health.hxx"
#include "openl2_host.hxx"

#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <csignal>
#include <cstdio>
#include <cstring>

using namespace openl2;

namespace
{
  volatile std::sig_atomic_t stopRequested = 0;

  Void onSignal(Int32)
  {
      stopRequested = 1;
  }

  Void usage(CharSeq program)
  {
      std::printf("usage: %s [--record capture.l2cap]\n", program);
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

  Bool readMode(Int32 fd, const sockaddr_in& lidar, UInt32& mode)
  {
      const openl2::Frame ask = openl2::configGetFrame();
      send(fd, lidar, ask.data(), ask.size());
      Array<UInt8, 2048> buf = {};
      const Float64 end = openl2::monoNowS() + 2.0;
      while(openl2::monoNowS() < end)
      {
          const Size n = receive(fd, buf.data(), buf.size(), 200);
          const openl2::ByteSpan bytes(buf.data(), n);
          Bool got = false;
          openl2::eachPacket(bytes, [&](const UInt8* p, Size len) {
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

Int32 main(Int32 argc, Char** argv)
{
    constexpr UInt32 WANTED_MODE = openl2::WORK_WIDE_FOV;   // mode 1

    Bool recording = false;
    Str recordPath;
    for(Int32 i = 1; i < argc; ++i)
    {
        const Str arg = argv[i];
        if(arg == "--record" && !recording && i + 1 < argc)
        {
            recording = true;
            recordPath = argv[++i];
        }
        else
        {
            usage(argv[0]);
            return 2;
        }
    }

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

    UniqPtr<CaptureWriter> capture;
    if(recording)
    {
        capture = makeUniq<CaptureWriter>(recordPath);
        if(!capture->ok())
        {
            std::fprintf(stderr, "record: %s\n", capture->why().c_str());
            return 2;
        }
        std::printf("recording to %s\n", recordPath.c_str());
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    const openl2::Frame go = openl2::start();
    send(fd, lidar, go.data(), go.size());
    std::printf("started; Ctrl-C to stop\n");
    Bool recordFailed = false;
    {
        // Standby when this scope ends, however the loop is left.
        openl2::StandbyGuard guard([&](const openl2::Frame& f) {
            send(fd, lidar, f.data(), f.size());
            std::printf("\nstandby sent\n");
        });
        UniqPtr<openl2::Decoded> sweep = makeUniq<openl2::Decoded>();
        openl2::Inside inside;
        openl2::Health health;
        Revolution rev;
        Float64 saidAt = openl2::monoNowS();
        Array<UInt8, openl2::MAX_DATAGRAM_BYTES> buf = {};
        while(stopRequested == 0)
        {
            const Size n = receive(fd, buf.data(), buf.size(), 200);
            const openl2::ByteSpan bytes(buf.data(), n);
            if(capture != nullptr && n > 0u && !capture->write(bytes))
            {
                std::fprintf(stderr, "record: %s\n", capture->why().c_str());
                recordFailed = true;
                break;
            }
            // Stamped here, once per datagram: the lidar's own stamps run at about
            // half real time and drift with temperature.
            const Float64 now = openl2::monoNowS();
            health.datagram(bytes.data(), bytes.size(), now, [&](const openl2::Sweep& s) { inside.sweep(s, now); });
            if(now - saidAt >= 5.0)
            {
                std::printf("inside: %s\nwarmup: %s\nstream: %s\n",
                            inside.words(now).c_str(),
                            inside.warmupWords(now).c_str(),
                            health.words(now).c_str());
                saidAt = now;
            }
            openl2::eachPacket(bytes, [&](const UInt8* p, Size len) {
                const openl2::ByteSpan packet(p, len);
                openl2::Imu imu;
                if(openl2::readPoints(packet, *sweep))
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
                else if(openl2::readImu(packet, imu))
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
    }
    close(fd);
    return recordFailed ? 1 : 0;
}
