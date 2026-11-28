#include "layer_filters.hpp"

namespace bytee::physics::detail {

ObjectPairFilter::ObjectPairFilter(const CollisionMatrix& matrix) noexcept {
    for (std::size_t i = 0; i < matrix.size(); ++i) {
        for (std::size_t j = 0; j < matrix.size(); ++j) {
            if (matrix.collides(Layer{static_cast<std::uint8_t>(i)}, Layer{static_cast<std::uint8_t>(j)})) {
                collides_[i] |= 1u << j;
            }
        }
    }
}

} // namespace bytee::physics::detail
