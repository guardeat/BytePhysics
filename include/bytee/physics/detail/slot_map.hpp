#pragma once

// Internal to BytePhysics and its implementations: the table behind a kind of strong id. Each slot holds a value and
// a generation; erasing bumps the generation, so ids of erased values never match again (docs/architecture.md §3).
// The capacity is fixed at construction: inserting never allocates.

#include <bytee/physics/config.hpp>
#include <bytee/physics/ids.hpp>

#include <concepts>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace bytee::physics::detail {

template <class Tag_, class Value_>
class SlotMap {
public:
    using Key = Id<Tag_>;
    using Value = Value_;

private:
    struct Slot {
        std::optional<Value_> value; // empty: free
        std::uint32_t generation = 1;
    };
    std::vector<Slot> slots_;
    std::vector<std::uint32_t> free_; // free slot indices, used last-in first-out
    std::uint32_t size_ = 0;

public:
    explicit SlotMap(std::uint32_t capacity)
        : slots_(capacity) {
        free_.reserve(capacity);
        for (std::uint32_t index = capacity; index > 0; --index) {
            free_.push_back(index - 1);
        }
    }

    // The new value's id, or none when every slot is in use.
    [[nodiscard]] std::optional<Key> insert(Value_ value) noexcept {
        if (free_.empty()) {
            return std::nullopt;
        }
        const std::uint32_t index = free_.back();
        free_.pop_back();
        Slot& slot = slots_[index];
        slot.value = std::move(value);
        ++size_;
        return Key{index, slot.generation};
    }

    void erase(Key key) noexcept {
        Slot& slot = checked_slot(key);
        slot.value.reset();
        slot.generation = slot.generation == UINT32_MAX ? 1 : slot.generation + 1; // 0 is the invalid id
        free_.push_back(key.index());
        --size_;
    }

    [[nodiscard]] bool contains(Key key) const noexcept {
        return key.index() < slots_.size() && slots_[key.index()].value.has_value() &&
               slots_[key.index()].generation == key.generation();
    }

    // The value of a living id (asserted: a stale or foreign id is a programmer error).
    [[nodiscard]] Value_& operator[](Key key) noexcept { return *checked_slot(key).value; }
    [[nodiscard]] const Value_& operator[](Key key) const noexcept { return *checked_slot(key).value; }

    // The id of the living value in slot `index`, if any (implementations map engine handles back to ids).
    [[nodiscard]] std::optional<Key> key_at(std::uint32_t index) const noexcept {
        if (index >= slots_.size() || !slots_[index].value) {
            return std::nullopt;
        }
        return Key{index, slots_[index].generation};
    }

    // Calls `function(value)` for every living value, in slot order.
    template <std::invocable<Value_&> Function_>
    void for_each(Function_&& function) {
        for (Slot& slot : slots_) {
            if (slot.value) {
                function(*slot.value);
            }
        }
    }

    // Calls `function(key)` for every living value, in slot order.
    template <std::invocable<Key> Function_>
    void for_each_key(Function_&& function) const {
        for (std::uint32_t index = 0; index < slots_.size(); ++index) {
            if (slots_[index].value) {
                function(Key{index, slots_[index].generation});
            }
        }
    }

    [[nodiscard]] std::uint32_t size() const noexcept { return size_; }
    [[nodiscard]] std::uint32_t capacity() const noexcept { return static_cast<std::uint32_t>(slots_.size()); }

    // Asserts that `key` names a living value (a stale or foreign id is a programmer error).
    void assert_contains([[maybe_unused]] Key key) const noexcept {
        BYTEE_PHYSICS_ASSERT(contains(key), "id (index {}, generation {}) is stale or not from this world", key.index(),
                             key.generation());
    }

private:
    Slot& checked_slot(Key key) noexcept {
        assert_contains(key);
        return slots_[key.index()];
    }
    const Slot& checked_slot(Key key) const noexcept {
        assert_contains(key);
        return slots_[key.index()];
    }
};

} // namespace bytee::physics::detail
