// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Jiaming Meng (exoad)

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace openl2
{
  using Int32 = std::int32_t;
  using UInt8 = std::uint8_t;
  using UInt16 = std::uint16_t;
  using UInt32 = std::uint32_t;
  using Int64 = std::int64_t;
  using UInt64 = std::uint64_t;
  using Size = std::size_t;
  using ISize = std::ptrdiff_t;
  using Float32 = float;
  using Float64 = double;
  using Bool = bool;
  using Void = void;
  using Char = char;
  using CharSeq = const char*;
  using ByteSpan = std::span<const UInt8>;
  using Str = std::string;

  template<typename T>
  using Vec = std::vector<T>;

  template<typename T, Size N>
  using Array = std::array<T, N>;

  template<typename T>
  using UniqPtr = std::unique_ptr<T>;

  template<typename T>
  using Opt = std::optional<T>;

  template<typename T, typename... Args>
  [[nodiscard]] inline UniqPtr<T> makeUniq(Args&&... args)
  {
    return std::make_unique<T>(std::forward<Args>(args)...);
  }
}
