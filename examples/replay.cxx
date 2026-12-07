// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#include "openl2_capture.hxx"
#include "openl2_health.hxx"
#include "openl2_host.hxx"
#include "openl2_turn.hxx"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <thread>

using namespace openl2;

namespace
{
  // The capture has no host timestamps: fixed mode advances a virtual clock, real time sleeps on the host clock.
  constexpr Float64 DEFAULT_STEP_S = 0.002;
  constexpr Float64 WARM_SAY_S = 5.0;

  [[nodiscard]] Str jsonEscape(CharSeq text)
  {
      Str out;
      for(const Char* p = text; *p != '\0'; ++p)
      {
          const unsigned char c = static_cast<unsigned char>(*p);
          switch(c)
          {
          case '"':
              out += "\\\"";
              break;
          case '\\':
              out += "\\\\";
              break;
          case '\b':
              out += "\\b";
              break;
          case '\f':
              out += "\\f";
              break;
          case '\n':
              out += "\\n";
              break;
          case '\r':
              out += "\\r";
              break;
          case '\t':
              out += "\\t";
              break;
          default:
              if(c < 0x20u)
              {
                  Array<Char, 7> buf = {};
                  std::snprintf(buf.data(), buf.size(), "\\u%04x", static_cast<UInt32>(c));
                  out += buf.data();
              }
              else
              {
                  out += static_cast<Char>(c);
              }
              break;
          }
      }
      return out;
  }

  Void usage(CharSeq program)
  {
      std::printf("usage: %s [--json] <capture.l2cap> [--step seconds] [--real-time] [--turns count] [--wait-warm [--warm-target C]]\n",
                  program);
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
    Float64 warmTargetC = WARM_C;
    Size limit = 0;
    Bool waitWarm = false;
    Bool json = false;
    for(Int32 i = 1; i < argc; ++i)
    {
        const Str arg = argv[i];
        if(arg == "--real-time")
        {
            realTime = true;
        }
        else if(arg == "--json")
        {
            json = true;
        }
        else if(arg == "--wait-warm")
        {
            waitWarm = true;
        }
        else if(arg == "--warm-target")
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
            warmTargetC = value;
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
        else if(arg == "--turns")
        {
            if(i + 1 >= argc)
            {
                usage(argv[0]);
                return 2;
            }
            const Char* text = argv[++i];
            Char* end = nullptr;
            errno = 0;
            const unsigned long long value = std::strtoull(text, &end, 10);
            if(errno != 0 || end == text || *end != '\0' || text[0] == '-' || value == 0
               || value > static_cast<unsigned long long>(std::numeric_limits<Size>::max()))
            {
                usage(argv[0]);
                return 2;
            }
            limit = static_cast<Size>(value);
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
    if(!json)
    {
        std::printf("pacing: %s, step %.6g s\n", realTime ? "real time" : "fixed", step);
        if(waitWarm)
        {
            std::printf("wait-warm: holding turns until apd %.1f C\n", warmTargetC);
        }
    }

    Health health;
    Inside inside;
    TurnBuilder turns;
    Size closed = 0;
    Size skipped = 0;
    Size datagrams = 0;
    Size payloadBytes = 0;
    Size turnPoints = 0;
    Size turnPackets = 0;
    Size turnImus = 0;
    UInt64 turnImuLost = 0;
    Bool warmSeen = false;
    Float64 saidAtS = -1.0;
    Size index = 0;
    const Float64 startS = realTime ? monoNowS() : 0.0;
    Float64 atS = 0.0;
    Vec<UInt8> datagram;
    auto emitTurn = [&](const Turn& turn) {
        ++closed;
        turnPoints += turn.points.size();
        turnPackets += turn.packets;
        turnImus += turn.imus.size();
        turnImuLost += turn.imuLost;
        if(!json)
        {
            printTurn(turn, closed);
        }
    };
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
        ++datagrams;
        payloadBytes += datagram.size();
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
        health.datagram(bytes.data(), bytes.size(), atS, [&](const Sweep& s) { inside.sweep(s, atS); });
        if(waitWarm && !warmSeen && inside.warm(warmTargetC))
        {
            warmSeen = true;
            if(!json)
            {
                std::printf("%s, %zu%s\n", inside.warmupWords(atS, warmTargetC).c_str(), skipped,
                            skipped == 1 ? " turn skipped" : " turns skipped");
            }
        }
        turns.add(bytes, atS);
        Bool reachedLimit = false;
        while(turns.complete())
        {
            Turn turn = turns.take();
            if(waitWarm && !warmSeen)
            {
                ++skipped;
                continue;
            }
            emitTurn(turn);
            if(limit != 0 && closed >= limit)
            {
                reachedLimit = true;
                break;
            }
        }
        if(waitWarm && !warmSeen && !json)
        {
            if(saidAtS < 0.0)
            {
                saidAtS = atS;
            }
            else if(atS - saidAtS >= WARM_SAY_S)
            {
                std::printf("wait-warm: %s, %zu%s\n",
                            inside.warmupWords(atS, warmTargetC).c_str(),
                            skipped,
                            skipped == 1 ? " turn skipped" : " turns skipped");
                saidAtS = atS;
            }
        }
        if(reachedLimit)
        {
            break;
        }
        ++index;
    }

    if((limit == 0 || closed < limit) && (!waitWarm || warmSeen))
    {
        const Turn tail = turns.flush();
        if(!tail.empty())
        {
            emitTurn(tail);
        }
    }
    if(waitWarm && !warmSeen && !json)
    {
        std::printf("wait-warm: %s, %zu%s\n", inside.warmupWords(atS, warmTargetC).c_str(), skipped,
                    skipped == 1 ? " turn skipped" : " turns skipped");
    }
    if(json)
    {
        Float64 apd = 0.0;
        const Bool haveApd = inside.value(Field::FIELD_APD_C, apd);
        const Str warmWords = inside.warmupWords(atS, warmTargetC);
        const Str healthWords = health.words(atS);
        std::printf("{\"capture\":\"%s\",\"mode\":\"%s\",\"stepS\":%.6g,\"waitWarm\":%s,"
                    "\"datagrams\":%zu,\"payloadBytes\":%zu,\"turns\":%zu,\"turnPoints\":%zu,"
                    "\"turnPackets\":%zu,\"turnImuSamples\":%zu,\"turnImuLost\":%llu,"
                    "\"skippedTurns\":%zu,\"warm\":{\"targetC\":%.6g,\"apdC\":",
                    jsonEscape(capturePath.c_str()).c_str(),
                    realTime ? "real-time" : "fixed",
                    step,
                    waitWarm ? "true" : "false",
                    datagrams,
                    payloadBytes,
                    closed,
                    turnPoints,
                    turnPackets,
                    turnImus,
                    static_cast<unsigned long long>(turnImuLost),
                    skipped,
                    warmTargetC);
        if(haveApd)
        {
            std::printf("%.6g", apd);
        }
        else
        {
            std::printf("null");
        }
        std::printf(",\"ready\":%s,\"words\":\"%s\"},"
                    "\"health\":{\"pointPackets\":%llu,\"imuPackets\":%llu,\"bad\":%llu,"
                    "\"imuGaps\":%llu,\"imuLost\":%llu,\"staleStamps\":%llu,\"silentS\":%.3f,"
                    "\"words\":\"%s\"}}\n",
                    inside.warm(warmTargetC) ? "true" : "false",
                    jsonEscape(warmWords.c_str()).c_str(),
                    static_cast<unsigned long long>(health.pointPackets()),
                    static_cast<unsigned long long>(health.imuPackets()),
                    static_cast<unsigned long long>(health.badTotal()),
                    static_cast<unsigned long long>(health.imuGaps()),
                    static_cast<unsigned long long>(health.imuLost()),
                    static_cast<unsigned long long>(health.staleStamps()),
                    health.silentS(atS),
                    jsonEscape(healthWords.c_str()).c_str());
    }
    else
    {
        std::printf("%s\n", health.words(atS).c_str());
    }
    return 0;
}
