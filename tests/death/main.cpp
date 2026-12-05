// Runs the death test case named by the first argument. A case that returns did not abort: exit code 1, which
// expect_abort.cmake reports as a failure.

#include "cases.hpp"

#include <array>
#include <cstdio>
#include <string_view>

namespace {

struct DeathCase {
    std::string_view name;
    void (*run)();
};

namespace death = bytee::tests::death;

constexpr std::array k_cases{
    DeathCase{"assert_failure", death::assert_failure},
    DeathCase{"step_not_positive", death::step_not_positive},
    DeathCase{"gravity_not_finite", death::gravity_not_finite},
    DeathCase{"layer_not_in_matrix", death::layer_not_in_matrix},
    DeathCase{"stale_body_id", death::stale_body_id},
    DeathCase{"impulse_on_static_body", death::impulse_on_static_body},
    DeathCase{"destroy_held_body", death::destroy_held_body},
    DeathCase{"wrong_joint_kind", death::wrong_joint_kind},
    DeathCase{"drive_span_size", death::drive_span_size},
    DeathCase{"destroy_part_body", death::destroy_part_body},
    DeathCase{"stale_character_id", death::stale_character_id},
    DeathCase{"static_to_dynamic", death::static_to_dynamic},
    DeathCase{"destroy_character_body", death::destroy_character_body},
    DeathCase{"destroy_used_hull", death::destroy_used_hull},
};

} // namespace

int main(int argc, char** argv) {
    const std::string_view name = argc == 2 ? std::string_view{argv[1]} : std::string_view{};
    for (const DeathCase& death_case : k_cases) {
        if (death_case.name == name) {
            death_case.run();
            return 1;
        }
    }
    std::fprintf(stderr, "usage: bytee_physics_death_tests <case>; unknown case '%.*s'\n",
                 static_cast<int>(name.size()), name.data());
    return 2;
}
