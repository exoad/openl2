// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#include "openl2.hxx"

#include <arpa/inet.h>
#include <sys/socket.h>

#include <cstdio>

// snippet begin
int main()
{
  const int fd = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in addr = {};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(openl2::HOST_PORT);
  bind(fd, (sockaddr*)&addr, sizeof addr);
  addr.sin_port = htons(openl2::LIDAR_PORT);
  inet_pton(AF_INET, openl2::LIDAR_IP, &addr.sin_addr);
  const auto go = openl2::start();
  sendto(fd, go.data(), go.size(), 0, (sockaddr*)&addr, sizeof addr);
  std::uint8_t buf[openl2::MAX_DATAGRAM_BYTES];
  openl2::Decoded sweep;
  for(;;)
  {
    const ssize_t n = recv(fd, buf, sizeof buf, 0);
    const auto bytes = openl2::ByteSpan(buf, static_cast<openl2::Size>(n));
    openl2::eachPacket(bytes, [&](const std::uint8_t* p, std::size_t len) {
      if(openl2::readPoints(openl2::ByteSpan(p, len), sweep)) std::printf("%zu points\n", sweep.kept);
    });
  }
}
// snippet end
