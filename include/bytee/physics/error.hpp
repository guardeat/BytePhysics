#pragma once

// Errors for fallible operations (impossible descriptions, a full world). Programmer errors assert instead
// (config.hpp).
//
//   Result<BodyId> World::create_body(const BodyDesc& desc) {
//       if (desc.mass <= 0.0f) return make_error(ErrorCode::InvalidArgument, "mass {} is not positive", desc.mass);
//       ...
//   }

#include <expected>
#include <format>
#include <string>
#include <string_view>
#include <utility>

namespace bytee::physics {

enum class ErrorCode {
    InvalidArgument,  // a description the world cannot simulate (a non-positive mass or size, a non-unit rotation)
    CapacityExceeded, // a capacity set when the world was created is used up
};

[[nodiscard]] std::string_view to_string(ErrorCode code) noexcept;

struct Error {
    ErrorCode code = ErrorCode::InvalidArgument;
    std::string message;
};

template <class Value_>
using Result = std::expected<Value_, Error>;

// Creates an error with a formatted message: `return make_error(ErrorCode::InvalidArgument, "radius {}", radius);`
template <class... Args_>
[[nodiscard]] std::unexpected<Error> make_error(ErrorCode code, std::format_string<Args_...> format, Args_&&... args) {
    return std::unexpected<Error>{Error{code, std::format(format, std::forward<Args_>(args)...)}};
}

} // namespace bytee::physics
