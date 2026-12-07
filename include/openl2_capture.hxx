// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

// The .l2cap format is each datagram's length (u32, little endian) and then its bytes. A capture holds datagrams
// exactly as they arrived, so a replay feeds the same bytes the socket did.
#pragma once

#include "openl2.hxx"

#include <cstdio>

namespace openl2
{
  enum class CaptureRead : UInt8
  {
      CAPTURE_DATAGRAM,
      CAPTURE_END,
      CAPTURE_ERROR
  };

  // Reads a capture one datagram at a time.
  class CaptureReader
  {
  public:
      explicit CaptureReader(Str path) : file(std::fopen(path.c_str(), "rb"))
      {
          if(file == nullptr)
          {
              reason = "cannot open " + path;
          }
      }

      CaptureReader(const CaptureReader&) = delete;
      CaptureReader& operator=(const CaptureReader&) = delete;

      ~CaptureReader()
      {
          if(file != nullptr)
          {
              std::fclose(file);
          }
      }

      [[nodiscard]] Bool ok() const
      {
          return file != nullptr;
      }

      [[nodiscard]] const Str& why() const
      {
          return reason;
      }

      // The next datagram, END at the file's end, or ERROR with why() set.
      [[nodiscard]] CaptureRead next(Vec<UInt8>& out)
      {
          if(file == nullptr)
          {
              if(reason.empty())
              {
                  reason = "capture is not open";
              }
              return CaptureRead::CAPTURE_ERROR;
          }
          reason.clear();
          out.clear();
          Array<UInt8, 4> head = {};
          const Size got = std::fread(head.data(), 1, head.size(), file);
          if(got == 0u && std::feof(file))
          {
              return CaptureRead::CAPTURE_END;
          }
          if(got != head.size())
          {
              reason = std::ferror(file) ? "reading the capture failed" : "capture ends inside a datagram length";
              return CaptureRead::CAPTURE_ERROR;
          }
          const Size len = static_cast<Size>(readU32(head.data()));
          if(len > MAX_DATAGRAM_BYTES)
          {
              reason = "capture datagram of " + std::to_string(len) + " bytes is longer than "
                       + std::to_string(MAX_DATAGRAM_BYTES);
              return CaptureRead::CAPTURE_ERROR;
          }
          out.resize(len);
          if(len > 0u)
          {
              const Size read = std::fread(out.data(), 1, len, file);
              if(read != len)
              {
                  out.clear();
                  reason = std::ferror(file) ? "reading the capture failed" : "capture ends inside a datagram";
                  return CaptureRead::CAPTURE_ERROR;
              }
          }
          return CaptureRead::CAPTURE_DATAGRAM;
      }

  private:
      std::FILE* file = nullptr;
      Str reason;
  };

  // Writes a capture one datagram at a time.
  class CaptureWriter
  {
  public:
      explicit CaptureWriter(Str path) : file(std::fopen(path.c_str(), "wb"))
      {
          if(file == nullptr)
          {
              reason = "cannot open " + path;
          }
      }

      CaptureWriter(const CaptureWriter&) = delete;
      CaptureWriter& operator=(const CaptureWriter&) = delete;

      ~CaptureWriter()
      {
          if(file != nullptr)
          {
              std::fclose(file);
          }
      }

      [[nodiscard]] Bool ok() const
      {
          return file != nullptr;
      }

      [[nodiscard]] const Str& why() const
      {
          return reason;
      }

      Bool write(ByteSpan datagram)
      {
          if(file == nullptr)
          {
              if(reason.empty())
              {
                  reason = "capture is not open";
              }
              return false;
          }
          reason.clear();
          if(datagram.size() > MAX_DATAGRAM_BYTES)
          {
              reason = "datagram of " + std::to_string(datagram.size()) + " bytes is longer than "
                       + std::to_string(MAX_DATAGRAM_BYTES);
              return false;
          }
          Array<UInt8, 4> head = {};
          writeU32(head.data(), static_cast<UInt32>(datagram.size()));
          if(std::fwrite(head.data(), 1, head.size(), file) != head.size())
          {
              reason = "writing the capture failed";
              return false;
          }
          if(!datagram.empty() && std::fwrite(datagram.data(), 1, datagram.size(), file) != datagram.size())
          {
              reason = "writing the capture failed";
              return false;
          }
          return true;
      }

  private:
      std::FILE* file = nullptr;
      Str reason;
  };
}
