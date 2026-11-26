#pragma once

// Build switches and BYTEE_PHYSICS_ASSERT.
//
// Asserts are on unless NDEBUG is defined (Debug builds), or forced with BYTEE_PHYSICS_ENABLE_ASSERTS /
// BYTEE_PHYSICS_DISABLE_ASSERTS (CMake: BYTEE_PHYSICS_ASSERTS = AUTO / ON / OFF). Every translation unit of a program
// must use the same setting.

#include <cstdio>
#include <cstdlib>
#include <format>
#include <source_location>
#include <string>
#include <string_view>
#include <utility>

#if defined(BYTEE_PHYSICS_ENABLE_ASSERTS) && defined(BYTEE_PHYSICS_DISABLE_ASSERTS)
    #error "BYTEE_PHYSICS_ENABLE_ASSERTS and BYTEE_PHYSICS_DISABLE_ASSERTS are both defined"
#endif
#if !defined(BYTEE_PHYSICS_ENABLE_ASSERTS) && !defined(BYTEE_PHYSICS_DISABLE_ASSERTS) && !defined(NDEBUG)
    #define BYTEE_PHYSICS_ENABLE_ASSERTS
#endif

namespace bytee::physics::detail {

// Prints the failed condition, message and location to stderr, then aborts.
[[noreturn]] inline void assert_failed(std::string_view expression, std::string_view message,
                                       const std::source_location& location) noexcept {
    const std::string text =
        std::format("[bytee::physics][assert] {}:{}: in '{}'\n  condition: {}\n  message:   {}\n", location.file_name(),
                    location.line(), location.function_name(), expression, message);
    std::fputs(text.c_str(), stderr);
    std::fflush(stderr);
#if defined(_MSC_VER)
    // The report above says everything: no CRT message box or error-reporting dialog (they block unattended runs).
    _set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
#endif
    std::abort();
}

template <class... Args_>
[[noreturn]] void assert_failed(std::string_view expression, const std::source_location& location,
                                std::format_string<Args_...> format, Args_&&... args) noexcept {
    assert_failed(expression, std::format(format, std::forward<Args_>(args)...), location);
}

// Never defined: only named inside sizeof() so disabled asserts still "use" their operands (no unused warnings)
// without evaluating them.
template <class... Args_>
bool assert_operands(Args_&&... args) noexcept;

} // namespace bytee::physics::detail

// BYTEE_PHYSICS_ASSERT(condition, "message")
// BYTEE_PHYSICS_ASSERT(condition, "row {} out of range [0, {})", row, size)
//
// For programmer errors only. When disabled, neither the condition nor the message arguments are evaluated.
#if defined(BYTEE_PHYSICS_ENABLE_ASSERTS)
    #define BYTEE_PHYSICS_ASSERT(condition, ...)                                                                       \
        do {                                                                                                           \
            if (!(condition)) [[unlikely]] {                                                                           \
                ::bytee::physics::detail::assert_failed(#condition, std::source_location::current(), __VA_ARGS__);     \
            }                                                                                                          \
        } while (false)
#else
    #define BYTEE_PHYSICS_ASSERT(condition, ...)                                                                       \
        do {                                                                                                           \
            static_cast<void>(sizeof(::bytee::physics::detail::assert_operands((condition), __VA_ARGS__)));            \
        } while (false)
#endif
