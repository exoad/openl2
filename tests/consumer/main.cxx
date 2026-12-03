// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#include <openl2.hxx>

int main()
{
  const openl2::Frame f = openl2::standby();
  return f.size() == openl2::USER_CMD_BYTES ? 0 : 1;
}
