// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#include <openl2.hxx>
#include <openl2_capture.hxx>
#include <openl2_floor.hxx>
#include <openl2_health.hxx>
#include <openl2_host.hxx>
#include <openl2_turn.hxx>

using Size = int;
using Str = int;
using Vec = int;
using Opt = int;
using Void = int;
using Bool = int;
using Float32 = int;
using UInt8 = int;
struct Array {};
struct UniqPtr {};

int main()
{
  const openl2::Frame f = openl2::standby();
  openl2::TurnBuilder turns;
  const openl2::Turn t = turns.flush();
  Size n = static_cast<Size>(f.size());
  Str s = n;
  return s == 0 || !t.empty() ? 1 : 0;
}
