#include "ResourceRegistry.h"
#include <cstring>

namespace {
bool identifier(const char *name)
{
    if (!name || name[0] < 'a' || name[0] > 'z') return false;
    for (size_t i = 0; i <= 32; ++i) {
        const char c = name[i];
        if (!c) return true;
        if (i == 32 || !((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_')) return false;
    }
    return false;
}

// Catalog order: family, then id. Resource ids are unique within a family only.
int compare(const ResourceRegistry::Registration &a, const ResourceRegistry::Registration &b)
{
    const int family = std::strcmp(a.family, b.family);
    return family ? family : std::strcmp(a.id, b.id);
}
}

ResourceRegistry::Status ResourceRegistry::build(const ConfiguredMachineView &machine)
{
    ready_ = false;
    count_ = 0;
    if (generation_ == UINT32_MAX) return Status::GenerationExhausted;
    ++generation_;
    if (machine.count > capacity) return Status::Capacity;
    if (machine.count && !machine.resources) return Status::InvalidView;
    uint16_t order[capacity];
    for (size_t i = 0; i < machine.count; ++i) {
        const auto &source = machine.resources[i];
        const bool has_parent = source.parent && *source.parent;
        const bool has_parent_family = source.parent_family && *source.parent_family;
        if (!identifier(source.id) || !identifier(source.family) ||
            (has_parent && !identifier(source.parent)) ||
            (has_parent_family && !identifier(source.parent_family))) return Status::InvalidName;
        if (has_parent != has_parent_family) return Status::InvalidParent;
        // Insert indices, not whole records. Registration strings are valid
        // only during build, so copy each name once after the order is known.
        size_t j = i;
        while (j) {
            const int cmp = compare(source, machine.resources[order[j - 1]]);
            if (!cmp) return Status::Duplicate;
            if (cmp > 0) break;
            order[j] = order[j - 1];
            --j;
        }
        order[j] = static_cast<uint16_t>(i);
    }
    for (size_t i = 0; i < machine.count; ++i) {
        const auto &child = machine.resources[order[i]];
        auto &record = records_[i];
        std::strcpy(record.id, child.id);
        std::strcpy(record.family, child.family);
        record.adapter_index = child.adapter_index;
        record.parent_index = UINT16_MAX;
        if (!child.parent || !*child.parent) continue;
        for (size_t j = 0; j < machine.count; ++j) {
            const auto &candidate = machine.resources[order[j]];
            if (std::strcmp(child.parent, candidate.id) != 0) continue;
            if (std::strcmp(child.parent_family, candidate.family) == 0) {
                record.parent_index = static_cast<uint16_t>(j);
                continue;
            }
            // Same id in another family that parents this child family: ambiguous.
            for (size_t k = 0; k < machine.count; ++k) {
                const auto &other = machine.resources[k];
                if (other.parent_family && std::strcmp(other.family, child.family) == 0 &&
                    std::strcmp(other.parent_family, candidate.family) == 0) return Status::InvalidParent;
            }
        }
        if (record.parent_index == UINT16_MAX) return Status::InvalidParent;
    }
    for (size_t i = 0; i < machine.count; ++i) {
        uint16_t node = static_cast<uint16_t>(i);
        size_t depth = 0;
        while (node != UINT16_MAX) {
            if (++depth > machine.count) return Status::InvalidParent;
            node = records_[node].parent_index;
        }
    }
    count_ = static_cast<uint16_t>(machine.count);
    ready_ = true;
    return Status::Ok;
}

ResourceRegistry::Lookup ResourceRegistry::find(const char *family, const char *id, uint32_t generation) const
{
    if (!ready_) return {Status::NotReady, {}};
    if (generation != generation_) return {Status::StaleGeneration, {}};
    if (!identifier(family) || !identifier(id)) return {Status::InvalidName, {}};
    uint16_t first = 0, end = count_;
    while (first < end) {
        const uint16_t mid = first + (end - first) / 2;
        int cmp = std::strcmp(family, records_[mid].family);
        if (!cmp) cmp = std::strcmp(id, records_[mid].id);
        if (!cmp) return {Status::Ok, {mid, generation_}};
        if (cmp < 0) end = mid;
        else first = mid + 1;
    }
    return {Status::NotConfigured, {}};
}

const ResourceRegistry::Entry *ResourceRegistry::resolve(Handle handle) const
{
    if (!ready_ || handle.generation != generation_ || handle.index >= count_) return nullptr;
    return &records_[handle.index];
}

uint16_t ResourceRegistry::family_bound(const char *family, bool upper) const
{
    uint16_t first = 0, end = count_;
    while (first < end) {
        const uint16_t mid = first + (end - first) / 2;
        const int cmp = std::strcmp(records_[mid].family, family);
        if (cmp < 0 || (upper && !cmp)) first = mid + 1;
        else end = mid;
    }
    return first;
}

ResourceRegistry::Family ResourceRegistry::family(uint32_t generation, const char *name) const
{
    if (!ready_ || generation != generation_ || !identifier(name)) return {nullptr, nullptr};
    return {records_ + family_bound(name, false), records_ + family_bound(name, true)};
}

ResourceRegistry::Page ResourceRegistry::page(uint32_t generation, uint16_t cursor, const char *family) const
{
    Page result;
    result.generation = generation_;
    if (!ready_) return result;
    if ((generation == 0 && cursor != 0) || (generation && generation != generation_)) {
        result.status = Status::StaleGeneration;
        return result;
    }
    if (cursor > count_) { result.status = Status::InvalidCursor; return result; }
    const bool filtered = family && *family;
    if (filtered && !identifier(family)) { result.status = Status::InvalidName; return result; }
    const uint16_t first = filtered ? family_bound(family, false) : 0;
    const uint16_t end = filtered ? family_bound(family, true) : count_;
    result.total = end - first;
    uint16_t i = cursor < first ? first : cursor;
    while (i < end && result.count < page_capacity) {
        const auto &source = records_[i++];
        auto &row = result.records[result.count++];
        std::strcpy(row.id, source.id);
        std::strcpy(row.family, source.family);
        row.adapter_index = source.adapter_index;
        if (source.parent_index != UINT16_MAX) {
            const auto &parent = records_[source.parent_index];
            std::strcpy(row.parent, parent.id);
            std::strcpy(row.parent_family, parent.family);
        }
    }
    result.more = i < end;
    result.next_cursor = result.more ? i : count_;
    result.status = Status::Ok;
    return result;
}
