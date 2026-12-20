#pragma once

#include <cstddef>
#include <cstdint>

// One ROS task owns this pool and its exclusive, aligned backing storage.
// Metadata stays outside message bytes. Account for both this object and its
// backing region in the firmware memory profile; do not put it on a task stack.
// ROS entities/callbacks must be finalized before the owner resets or rebinds it.
class RosMemory {
public:
    static constexpr size_t max_segments = 160;  // measured peak 79 (guard: 2x) (test_memory_placement.py)
    static constexpr size_t alignment = alignof(std::max_align_t);
    struct Stats {
        size_t capacity{0}, used_bytes{0}, requested_bytes{0};
        size_t high_water_bytes{0}, active_allocations{0};
        size_t peak_segments{0};  // most segment-table entries ever in use
        uint32_t allocation_failures{0}, invalid_pointers{0};
    };

    RosMemory(void *storage, size_t capacity) noexcept;
    RosMemory(const RosMemory &) = delete;
    RosMemory &operator=(const RosMemory &) = delete;
    bool ready() const noexcept { return storage_ != nullptr; }
    void *allocate(size_t size) noexcept;
    bool deallocate(void *memory) noexcept;
    void *reallocate(void *memory, size_t size) noexcept;
    void *zero_allocate(size_t count, size_t size) noexcept;
    // Refuses live allocations; cumulative diagnostics survive reconnects.
    bool reset() noexcept;
    Stats stats() const noexcept { return stats_; }

private:
    // Sorted, contiguous segments partition the entire arena. The next
    // offset (or capacity) is the end, even after a split or merge.
    struct Segment { size_t offset{0}, requested{0}; };
    size_t span(size_t index) const noexcept;
    Segment segments_[max_segments]{};
    unsigned char *storage_{nullptr};
    size_t count_{0};
    Stats stats_{};
    size_t find(void *memory) const noexcept;
    void insert(size_t index, Segment segment) noexcept;
    void erase(size_t index) noexcept;
    void *failed() noexcept;
    void update_peak() noexcept;
};
