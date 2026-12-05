#include <bytee/math/scalar.hpp>
#include <bytee/physics/shapes.hpp>

namespace bytee::physics {

float volume(const Sphere& sphere) noexcept {
    return 4.0f / 3.0f * math::k_pi * sphere.radius * sphere.radius * sphere.radius;
}

float volume(const Box& box) noexcept {
    return 8.0f * box.half_extents.x * box.half_extents.y * box.half_extents.z;
}

float volume(const Capsule& capsule) noexcept {
    const float r = capsule.radius;
    return math::k_pi * r * r * (2.0f * capsule.half_height + 4.0f / 3.0f * r);
}

} // namespace bytee::physics
