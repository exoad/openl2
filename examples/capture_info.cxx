// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#include "openl2_capture.hxx"

#include <cstdio>

using namespace openl2;

namespace
{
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
      std::printf("usage: %s [--json] <capture.l2cap>\n", program);
  }
}

Int32 main(Int32 argc, Char** argv)
{
    Bool json = false;
    CharSeq path = nullptr;
    for(Int32 i = 1; i < argc; ++i)
    {
        const Str arg = argv[i];
        if(arg == "--json")
        {
            json = true;
        }
        else if(!arg.empty() && arg[0] == '-')
        {
            usage(argv[0]);
            return 2;
        }
        else if(path == nullptr)
        {
            path = argv[i];
        }
        else
        {
            usage(argv[0]);
            return 2;
        }
    }
    if(path == nullptr)
    {
        usage(argv[0]);
        return 2;
    }

    CaptureReader reader(path);
    if(!reader.ok())
    {
        std::fprintf(stderr, "%s\n", reader.why().c_str());
        return 2;
    }

    Size datagrams = 0;
    Size packets = 0;
    Size points = 0;
    Size points2D = 0;
    Size imus = 0;
    Size other = 0;
    Size empty = 0;
    Size bytes = 0;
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
        ++datagrams;
        bytes += datagram.size();
        if(datagram.empty())
        {
            ++empty;
            continue;
        }
        eachPacket(datagram.data(), datagram.size(), [&](const UInt8* p, Size) {
            ++packets;
            const UInt32 type = readU32(p + 4);
            if(type == TYPE_POINT)
            {
                ++points;
            }
            else if(type == TYPE_POINT_2D)
            {
                ++points2D;
            }
            else if(type == TYPE_IMU)
            {
                ++imus;
            }
            else
            {
                ++other;
            }
        });
    }

    if(json)
    {
        std::printf("{\"capture\":\"%s\",\"datagrams\":%zu,\"packets\":%zu,\"pointPackets\":%zu,"
                    "\"point2DPackets\":%zu,\"imuPackets\":%zu,\"otherPackets\":%zu,"
                    "\"emptyDatagrams\":%zu,\"payloadBytes\":%zu}\n",
                    jsonEscape(path).c_str(),
                    datagrams,
                    packets,
                    points,
                    points2D,
                    imus,
                    other,
                    empty,
                    bytes);
    }
    else
    {
        std::printf("capture: %s\n", path);
        std::printf("%zu datagrams, %zu packets (%zu point, %zu 2D, %zu IMU, %zu other), %zu empty, %zu payload bytes\n",
                    datagrams,
                    packets,
                    points,
                    points2D,
                    imus,
                    other,
                    empty,
                    bytes);
    }
    return 0;
}
