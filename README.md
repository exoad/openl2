<p align="center">
  <img src="docs/logo.png" alt="openl2" width="180">
</p>

<h1 align="center">openl2</h1>

<p align="center">A refined open source driver for Unitree's L2 4D LiDAR</p>

A header-only C++20 decoder and command builder for the L2's UDP protocol, with a Linux example. No ROS, no vendor library: standard C++ only.

## Why it exists

- Unitree's ROS 2 driver resets the work mode to 0 on every start, which drops the 6 degrees below the horizon; this sets mode 1 and keeps it.
- The IMU quaternion on the wire is $(w, x, y, z)$; the ROS 2 node publishes the $w$ slot as $x$.
- The lidar's own stamps run at about half real time, $t_\text{real} \approx 2\,t_\text{lidar}$, and drift with temperature; the example stamps each packet with the host's monotonic clock on receipt.
- Unitree's ROS 2 driver never sends standby, so the lidar keeps spinning after it exits; the example sends it on Ctrl-C.
- The protocol header says the CRC covers header and data; the lidar checks the data only, and that is what this sends.

## Points

Each packet carries raw ranges $n$ and the unit's calibration. A range is $r = s\,(n + n_0)$, then with the vertical angle $\alpha$, the horizontal angle $\theta$ and the mount angles $\beta, \xi$:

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
```

The tests run against a short real capture from an L2 (`tests/l2_turns.l2cap`).

The packet layouts follow Unitree's unilidar_sdk2 (BSD 3-Clause; its notice is kept in the header).

## License

AGPL-3.0-or-later. Copyright (C) 2026 Jiaming Meng (exoad).
