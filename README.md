<p align="center">
  <img src="docs/logo.png" alt="openl2" width="180">
</p>

<h1 align="center">openl2</h1>

<p align="center">A refined open source driver for Unitree's L2 4D LiDAR</p>

A header-only C++20 decoder and command builder for the L2's UDP protocol, with stream-health, host-clock, mount-check and turn-assembly helpers (`openl2_turn.hxx`) and a Linux example. No ROS, no vendor library: standard C++ only.

Requirements: a C++20 compiler with `std::bit_cast` (GCC 11 or newer, Clang 14 or newer) and, to build the tests, CMake 3.21 or newer.

## Why it exists

- Unitree's ROS 2 driver resets the work mode to 0 on every start, which drops the 6 degrees below the horizon; this sets mode 1 and keeps it.
- The IMU quaternion on the wire is $(w, x, y, z)$; the ROS 2 node publishes the $w$ slot as $x$.
- The lidar's own stamps, measured without a time sync frame, run at about half real time, $t_\text{real} \approx 2\,t_\text{lidar}$, and drift with temperature; the example stamps each packet with the host's monotonic clock on receipt.
- Unitree's ROS 2 driver never sends standby, so the lidar keeps spinning after it exits; `StandbyGuard` sends it when its scope ends.
- The protocol header says the CRC covers header and data; the lidar checks the data only, and that is what this sends.

## Use

Start the lidar and print each sweep's point count:

```cpp
#include "openl2.hxx"
...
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
```

The full example, with the work mode, standby and the health lines, is `examples/read.cxx`.

## Helpers

Each is its own header, pure unless it says otherwise, and every status it returns says why in words.

- `openl2_health.hxx`: `Inside` reads the state every point packet carries (both motor periods, the dirty index, the APD and laser voltages, the APD and IMU temperatures, the packet rate) against bands you can replace, and tells a motor spinning up from a fault. `warmupWords` shows warm-up progress at the L2's usual 45 C APD working point, and `warm` gates on it; pass another target if your unit settles elsewhere. `Health` counts what was malformed by kind, IMU sequence gaps and stamps that did not advance, and says how long the stream has been silent. `readSweep` reads a point packet's header without its points.
- `openl2_host.hxx`: `monoNowS`, and `Stamper`, which puts the kernel's receive time (`SO_TIMESTAMPNS`, Linux) on the monotonic clock and falls back to the read's own time when the wall clock steps. `StandbyGuard` sends standby when it goes out of scope; a signal skips destructors, so catch `SIGINT` and `SIGTERM` and return from `main`.
- `openl2_floor.hxx`: `FloorSampler` gathers points and IMU samples while the lidar stands still; `checkMount` fits the floor (RANSAC, then least squares) and reports height, pitch and roll beside the IMU's gravity, with how far apart they are.
- `openl2_turn.hxx`: `TurnBuilder` gathers whole turns, each point with its packet's host-clock time and the IMU samples seen while the turn was open; `take` gives a turn a wrap closed, `flush` the partial one the stream ends on.
- `openl2_capture.hxx`: `CaptureReader` and `CaptureWriter` for the length-prefixed `.l2cap` captures the tests use; the `openl2_replay` example feeds one through `Health` and `TurnBuilder`, and `openl2_capture_info` prints a capture's datagram and packet totals, plain or with `--json`.

## JSON summaries

`openl2_capture_info --json` prints one object:

- `capture`, `datagrams`, `packets`, `pointPackets`, `point2DPackets`, `imuPackets`, `otherPackets`, `emptyDatagrams`, `payloadBytes`.

`openl2_replay --json` prints one object and no human lines:

- Replay: `capture`, `mode` (`fixed` or `real-time`), `stepS`, `waitWarm`, `datagrams`, `payloadBytes`.
- Turns: `turns`, `turnPoints`, `turnPackets`, `turnImuSamples`, `turnImuLost`, `skippedTurns`.
- Warm: `warm.targetC`, `warm.apdC` (`null` before an APD reading), `warm.ready`, `warm.words`.
- Health: `health.pointPackets`, `health.imuPackets`, `health.bad`, `health.imuGaps`, `health.imuLost`, `health.staleStamps`, `health.silentS` (`-1` before any packet), `health.words`.

The `json_fields` test checks these fields against the fixture capture.

## Points

Each packet carries raw ranges $n$ and the unit's calibration (`Sweep::calib`). A range is $r = s\,(n + n_0)$, where $s$ is `rangeScale` and $n_0$ is `rangeBiasMm`. The vertical angle $\alpha$ starts at `angleMinRad` plus `alphaBiasRad` and steps by `angleIncrementRad`; the horizontal angle $\theta$ starts at `hAngleStartRad` plus `thetaBiasRad` and steps by `hAngleStepRad`. The mount angles are $\beta$ (`betaRad`) and $\xi$ (`xiRad`), and the offsets are $d_b$ (`bAxisM`) and $d_a$ (`aAxisM`):

$$
\begin{aligned}
a &= (\sin\beta\cos\xi\sin\alpha - \cos\beta\sin\xi)\,r + d_b \\
b &= \cos\alpha\cos\xi\,r \\
c &= (\sin\beta\sin\xi + \cos\beta\cos\xi\sin\alpha)\,r
\end{aligned}
\qquad
\begin{aligned}
x &= a\cos\theta - b\sin\theta \\
y &= a\sin\theta + b\cos\theta \\
z &= c + d_a
\end{aligned}
$$

## Build and run

```sh
cmake -S . -B build && cmake --build build
./build/test_openl2
./build/openl2_read    # host needs 192.168.1.2; the lidar is 192.168.1.62
./build/openl2_read --record capture.l2cap   # write each received datagram
./build/openl2_replay tests/fixtures/l2_turns.l2cap   # --step <s>, --real-time, --turns <n>, --wait-warm [--warm-target <C>]
./build/openl2_replay tests/fixtures/l2_turns.l2cap --json              # one-line summary
./build/openl2_capture_info tests/fixtures/l2_turns.l2cap          # --json for scripting
```

To use it from another CMake project, install it and link the target (the version is 0.4.2):

```sh
cmake --install build --prefix /usr/local
```

```cmake
find_package(openl2 0.4.2 REQUIRED)
target_link_libraries(app PRIVATE openl2::openl2)
```

`add_subdirectory` and `FetchContent` work the same way and skip the tests. They also skip the install rules; if your own library installs an export that links `openl2::openl2`, configure with `-DOPENL2_INSTALL=ON`.

The tests run against a short real capture from an L2 (`tests/fixtures/l2_turns.l2cap`).

The packet layouts follow Unitree's unilidar_sdk2 (BSD 3-Clause; its notice is kept in the header).

## License

AGPL-3.0-or-later. Copyright (C) 2026 Jiaming Meng (exoad).
