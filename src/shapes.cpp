#include <bytee/math/scalar.hpp>
#include <bytee/physics/shapes.hpp>

namespace bytee::physics {

namespace {

struct Volume {
    float operator()(const Sphere& sphere) const noexcept {
        return 4.0f / 3.0f * math::k_pi * sphere.radius * sphere.radius * sphere.radius;
    }
    float operator()(const Box& box) const noexcept {
        return 8.0f * box.half_extents.x * box.half_extents.y * box.half_extents.z;
    }
    float operator()(const Capsule& capsule) const noexcept {
        const float r = capsule.radius;
        return math::k_pi * r * r * (2.0f * capsule.half_height + 4.0f / 3.0f * r);
    }
};

} // namespace

float volume(const Shape& shape) noexcept {
    return std::visit(Volume{}, shape);
}

} // namespace bytee::physics
