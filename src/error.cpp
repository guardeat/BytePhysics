#include <bytee/physics/error.hpp>

namespace bytee::physics {

std::string_view to_string(ErrorCode code) noexcept {
    switch (code) {
    case ErrorCode::InvalidArgument: return "invalid argument";
    case ErrorCode::CapacityExceeded: return "capacity exceeded";
    }
    return "unknown error";
}

} // namespace bytee::physics
