// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#pragma once

#include "openl2_types.hxx"

#include "openl2.hxx"

#include <cstdio>

namespace testkit
{
  using namespace openl2;

  inline Int32 failures = 0;
  inline Int32 checks = 0;

  inline Void check(Bool ok, CharSeq what)
  {
      ++checks;
      std::printf(ok ? "  ok    %s\n" : "  FAIL  %s\n", what);
      failures += ok ? 0 : 1;
  }

  inline Void checkSays(const Str& got, const Str& want, CharSeq what)
  {
      check(got == want, what);
      if(got != want)
      {
          std::printf("        got  \"%s\"\n        want \"%s\"\n", got.c_str(), want.c_str());
      }
  }

  [[nodiscard]] inline Int32 finish()
  {
      std::printf("\n%d checks, %d failed\n\n", checks, failures);
      return failures == 0 && checks > 0 ? 0 : 1;
  }

  [[nodiscard]] inline Vec<UInt8> readFixture(CharSeq name)
  {
      const Str here = __FILE__;
      const Size cut = here.find_last_of("\\/");
      const Str path = (cut == Str::npos ? Str() : here.substr(0, cut + 1)) + "fixtures/" + name;
      Vec<UInt8> out;
      std::FILE* f = std::fopen(path.c_str(), "rb");
      if(f == nullptr)
      {
          return out;
      }
      Array<UInt8, 4096> chunk = {};
      Size n = 0;
      while((n = std::fread(chunk.data(), 1, chunk.size(), f)) > 0)
      {
          out.insert(out.end(), chunk.data(), chunk.data() + n);
      }
      std::fclose(f);
      return out;
  }

  // An .l2cap is each datagram's length (u32, little endian) and then its bytes.
  [[nodiscard]] inline Vec<Vec<UInt8>> datagramsOf(const Vec<UInt8>& file)
  {
      Vec<Vec<UInt8>> out;
      Size at = 0;
      while(at + 4 <= file.size())
      {
          const Size n = readU32(file.data() + at);
          if(n > file.size() - at - 4)
          {
              break;
          }
          out.emplace_back(file.data() + at + 4, file.data() + at + 4 + n);
          at += 4 + n;
      }
      return out;
  }
}
