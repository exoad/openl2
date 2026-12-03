// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#include <openl2.hxx>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <vector>

#include <unistd.h>

#include <sys/types.h>

struct Done
{
};

namespace
{
  std::vector<std::uint8_t> file;
  std::size_t at = 0;
}

extern "C" ssize_t snippet_recv(int, void* buf, std::size_t cap, int)
{
  if(at + 4 > file.size())
  {
    throw Done{};
  }
  const std::size_t len = openl2::readU32(file.data() + at);
  if(len > file.size() - at - 4 || len > cap)
  {
    throw Done{};
  }
  std::copy(file.begin() + static_cast<std::ptrdiff_t>(at + 4),
            file.begin() + static_cast<std::ptrdiff_t>(at + 4 + len), static_cast<std::uint8_t*>(buf));
  at += 4 + len;
  return static_cast<ssize_t>(len);
}

extern "C" ssize_t snippet_sendto(int, const void*, std::size_t len, int, const void*, unsigned)
{
  return static_cast<ssize_t>(len);
}

int snippet_main();

int main(int argc, char** argv)
{
  if(argc < 2)
  {
    return 2;
  }
  std::FILE* f = std::fopen(argv[1], "rb");
  if(f == nullptr)
  {
    std::printf("no capture at %s\n", argv[1]);
    return 2;
  }
  std::uint8_t chunk[4096];
  std::size_t n = 0;
  while((n = std::fread(chunk, 1, sizeof chunk, f)) > 0)
  {
    file.insert(file.end(), chunk, chunk + n);
  }
  std::fclose(f);

  std::vector<std::size_t> wanted;
  for(std::size_t pos = 0; pos + 4 <= file.size();)
  {
    const std::size_t len = openl2::readU32(file.data() + pos);
    if(len > file.size() - pos - 4)
    {
      break;
    }
    openl2::eachPacket(file.data() + pos + 4, len, [&](const std::uint8_t* p, std::size_t pl) {
      openl2::Decoded d;
      if(openl2::readPoints(p, pl, d))
      {
        wanted.push_back(d.kept);
      }
    });
    pos += 4 + len;
  }

  std::FILE* out = std::tmpfile();
  std::fflush(stdout);
  const int saved = dup(1);
  dup2(fileno(out), 1);
  try
  {
    snippet_main();
  }
  catch(const Done&)
  {
  }
  std::fflush(stdout);
  dup2(saved, 1);
  close(saved);

  std::rewind(out);
  std::vector<std::size_t> printed;
  std::size_t count = 0;
  while(std::fscanf(out, "%zu points\n", &count) == 1)
  {
    printed.push_back(count);
  }
  std::fclose(out);
  std::printf("snippet printed %zu of %zu point packets\n", printed.size(), wanted.size());
  return !wanted.empty() && printed == wanted ? 0 : 1;
}
