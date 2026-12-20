#include "RosMemory.h"

#include <cstring>
#include <limits>

namespace {
void increment(uint32_t &value) noexcept
{
    if(value != std::numeric_limits<uint32_t>::max()) ++value;
}
}

RosMemory::RosMemory(void *storage, size_t capacity) noexcept
{
    const auto address = reinterpret_cast<uintptr_t>(storage);
    if(!storage || address % alignment || capacity < alignment ||
       capacity > std::numeric_limits<uintptr_t>::max() - address) return;
    storage_ = static_cast<unsigned char *>(storage);
    stats_.capacity = capacity - capacity % alignment;
    segments_[0] = {};
    count_ = 1;
    stats_.peak_segments = 1;
}

void *RosMemory::failed() noexcept
{
    increment(stats_.allocation_failures);
    return nullptr;
}

void RosMemory::update_peak() noexcept
{
    if(stats_.used_bytes > stats_.high_water_bytes) stats_.high_water_bytes = stats_.used_bytes;
}

void RosMemory::insert(size_t index, Segment segment) noexcept
{
    for(size_t i = count_; i > index; --i) segments_[i] = segments_[i - 1];
    segments_[index] = segment;
    ++count_;
    if(count_ > stats_.peak_segments) stats_.peak_segments = count_;
}

void RosMemory::erase(size_t index) noexcept
{
    for(size_t i = index; i + 1 < count_; ++i) segments_[i] = segments_[i + 1];
    --count_;
}

size_t RosMemory::span(size_t index) const noexcept
{
    const size_t end = index + 1 < count_ ? segments_[index + 1].offset : stats_.capacity;
    return end - segments_[index].offset;
}

void *RosMemory::allocate(size_t size) noexcept
{
    if(!size) return nullptr;
    if(!ready() || size > std::numeric_limits<size_t>::max() - (alignment - 1)) return failed();
    const size_t length = (size + alignment - 1) / alignment * alignment;
    size_t selected = count_;
    size_t best = 0;
    for(size_t i = 0; i < count_; ++i) {
        if(segments_[i].requested) continue;
        const size_t available = span(i);
        if(available < length || (best && available >= best)) continue;
        selected = i;
        best = available;
        if(best == length) break;
    }
    if(selected == count_) return failed();
    auto &segment = segments_[selected];
    if(best > length) {
        if(count_ == max_segments) return failed();
        insert(selected + 1, {segment.offset + length, 0});
    }
    segment.requested = size;
    stats_.used_bytes += length;
    stats_.requested_bytes += size;
    ++stats_.active_allocations;
    update_peak();
    return storage_ + segment.offset;
}

size_t RosMemory::find(void *memory) const noexcept
{
    const auto address = reinterpret_cast<uintptr_t>(memory);
    const auto base = reinterpret_cast<uintptr_t>(storage_);
    if(!ready() || address < base || address - base >= stats_.capacity) return count_;
    const auto offset = address - base;
    for(size_t i = 0; i < count_; ++i) {
        if(segments_[i].requested && segments_[i].offset == offset) return i;
    }
    return count_;
}

bool RosMemory::deallocate(void *memory) noexcept
{
    if(!memory) return true;
    size_t index = find(memory);
    if(index == count_) { increment(stats_.invalid_pointers); return false; }
    stats_.used_bytes -= span(index);
    stats_.requested_bytes -= segments_[index].requested;
    --stats_.active_allocations;
    segments_[index].requested = 0;
    if(index && !segments_[index - 1].requested) {
        erase(index);
        --index;
    }
    if(index + 1 < count_ && !segments_[index + 1].requested) {
        erase(index + 1);
    }
    return true;
}

void *RosMemory::reallocate(void *memory, size_t size) noexcept
{
    if(!memory) return allocate(size);
    const size_t index = find(memory);
    if(index == count_) { increment(stats_.invalid_pointers); return nullptr; }
    if(!size) { deallocate(memory); return nullptr; }
    if(size > std::numeric_limits<size_t>::max() - (alignment - 1)) return failed();
    const size_t length = (size + alignment - 1) / alignment * alignment;
    auto &segment = segments_[index];
    const size_t old_requested = segment.requested;
    const bool next_free = index + 1 < count_ && !segments_[index + 1].requested;
    const size_t current = span(index);
    if(length <= current) {
        if(length < current && (next_free || count_ < max_segments)) {
            if(next_free) segments_[index + 1].offset = segment.offset + length;
            else insert(index + 1, {segment.offset + length, 0});
            stats_.used_bytes -= current - length;
        }
    } else if(next_free && span(index + 1) >= length - current) {
        const size_t extra = length - current;
        stats_.used_bytes += extra;
        if(span(index + 1) == extra) erase(index + 1);
        else segments_[index + 1].offset += extra;
    } else {
        void *replacement = allocate(size);
        if(!replacement) return nullptr; // Original allocation remains valid.
        std::memcpy(replacement, memory, old_requested);
        deallocate(memory);
        return replacement;
    }
    segment.requested = size;
    stats_.requested_bytes -= old_requested;
    stats_.requested_bytes += size;
    update_peak();
    return memory;
}

void *RosMemory::zero_allocate(size_t count, size_t size) noexcept
{
    if(!count || !size) return nullptr;
    if(size > std::numeric_limits<size_t>::max() / count) return failed();
    void *memory = allocate(count * size);
    if(memory) std::memset(memory, 0, count * size);
    return memory;
}

bool RosMemory::reset() noexcept
{
    if(!ready() || stats_.active_allocations) return false;
    count_ = 1;
    segments_[0] = {};
    return true;
}
