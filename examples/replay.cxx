// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#include "openl2_capture.hxx"
#include "openl2_health.hxx"
#include "openl2_host.hxx"
#include "openl2_turn.hxx"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <thread>

using namespace openl2;

namespace
{
  // The capture has no host timestamps: fixed mode advances a virtual clock, real time sleeps on the host clock.
  constexpr Float64 DEFAULT_STEP_S = 0.002;

  Void usage(CharSeq program)
  {
      std::printf("usage: %s <capture.l2cap> [--step seconds] [--real-time]\n", program);
  }

  Void printTurn(const Turn& t, Size index)
  {
      const Float64 span = t.lastS - t.firstS;
      const Float64 hz = span > 0.0 ? 1.0 / span : 0.0;
      std::printf("turn %zu: %zu points in %zu packets, %.2f Hz, %zu IMU%s\n",
                  index,
                  t.points.size(),
                  t.packets,
                  hz,
                  t.imus.size(),
                  t.wrapped ? "" : ", tail");
  }
}

Int32 main(Int32 argc, Char** argv)
{
    Str capturePath;
    Bool realTime = false;
    Float64 step = DEFAULT_STEP_S;
    for(Int32 i = 1; i < argc; ++i)
    {
        const Str arg = argv[i];
        if(arg == "--real-time")
        {
            realTime = true;
        }
        else if(arg == "--step")
        {
            if(i + 1 >= argc)
            {
                usage(argv[0]);
                return 2;
            }
            Char* end = nullptr;
            const Float64 value = std::strtod(argv[++i], &end);
            if(end == argv[i] || *end != '\0' || !(value > 0.0) || !std::isfinite(value))
            {
                usage(argv[0]);
                return 2;
            }
            step = value;
        }
        else if(!arg.empty() && arg[0] == '-')
        {
            usage(argv[0]);
            return 2;
        }
        else if(capturePath.empty())
        {
            capturePath = arg;
        }
        else
        {
            usage(argv[0]);
            return 2;
        }
    }
    if(capturePath.empty())
    {
        usage(argv[0]);
        return 2;
    }

    CaptureReader reader(capturePath);
    if(!reader.ok())
    {
        std::fprintf(stderr, "%s\n", reader.why().c_str());
        return 2;
    }
    std::printf("pacing: %s, step %.6g s\n", realTime ? "real time" : "fixed", step);

    Health health;
    TurnBuilder turns;
    Size closed = 0;
    Size index = 0;
    const Float64 startS = realTime ? monoNowS() : 0.0;
    Float64 atS = 0.0;
    Vec<UInt8> datagram;
    for(;;)
    {
        const CaptureRead status = reader.next(datagram);
        if(status == CaptureRead::CAPTURE_END)
        {
            break;
        }
        if(status == CaptureRead::CAPTURE_ERROR)
        {
            std::fprintf(stderr, "%s\n", reader.why().c_str());
            return 1;
        }
        if(realTime)
        {
            const Float64 due = startS + static_cast<Float64>(index) * step;
            const Float64 wait = due - monoNowS();
            if(wait > 0.0)
            {
                std::this_thread::sleep_for(std::chrono::duration<Float64>(wait));
            }
            atS = monoNowS();
        }
        else
        {
            atS = static_cast<Float64>(index) * step;
        }

        const ByteSpan bytes(datagram);
        health.datagram(bytes.data(), bytes.size(), atS);
        turns.add(bytes, atS);
        while(turns.complete())
        {
            printTurn(turns.take(), ++closed);
        }
        ++index;
    }

    const Turn tail = turns.flush();
    if(!tail.empty())
    {
        printTurn(tail, ++closed);
    }
    std::printf("%s\n", health.words(atS).c_str());
    return 0;
}
