// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#include <openl2.hxx>
#include <openl2_capture.hxx>
#include <openl2_turn.hxx>

int main()
{
  const openl2::Frame f = openl2::standby();
  openl2::TurnBuilder turns;
  return f.size() == openl2::USER_CMD_BYTES && turns.flush().empty() ? 0 : 1;
}
