#pragma once

#include <cstddef>
#include <cstdint>

// Built in command context and immutable while the ROS task runs.
// Records and pages contain copied identifiers, never module or ROS pointers.
class ResourceRegistry {
public:
    static constexpr size_t capacity = 64;
    static constexpr size_t page_capacity = 4;  // 4 descriptors keep the reply near 7 KB (A5)
    enum class Status : uint8_t {
        Ok, NotReady, InvalidView, InvalidName, Duplicate, Capacity,
        InvalidParent, NotConfigured, StaleGeneration, InvalidCursor,
        GenerationExhausted
    };
    // A parent is named by (parent_family, parent). Descriptors publish only the
    // parent id, so it must be unambiguous among the parent families that the
    // child's family uses (for example motor: axis or extruder).
    struct Registration {
        const char *id;
        const char *family;
        const char *parent_family;
        const char *parent;
        uint16_t adapter_index;
    };
    struct ConfiguredMachineView {
        const Registration *resources;
        size_t count;
    };
    // Only the catalog owns names. Keep a sorted parent index internally,
    // and expand it when making an independent page for a caller.
    struct Entry {
        char id[33]{};
        char family[33]{};
        uint16_t adapter_index{0};
        uint16_t parent_index{0};
    };
    struct Record {
        char id[33]{};
        char family[33]{};
        char parent_family[33]{};
        char parent[33]{};
        uint16_t adapter_index{0};
    };
    struct Handle {
        uint16_t index{0};
        uint32_t generation{0};
    };
    struct Lookup {
        Status status{Status::NotReady};
        Handle handle{};
    };
    struct Page {
        Status status{Status::NotReady};
        uint32_t generation{0};
        uint16_t total{0}, count{0}, next_cursor{0};
        bool more{false};
        Record records[page_capacity]{};
    };

    ResourceRegistry() = default;
    ResourceRegistry(const ResourceRegistry &) = delete;
    ResourceRegistry &operator=(const ResourceRegistry &) = delete;

    // Every attempt invalidates prior handles. Failure leaves no usable catalog.
    Status build(const ConfiguredMachineView &machine);
    // Services name a resource within the family they control.
    Lookup find(const char *family, const char *id, uint32_t generation) const;
    // A view borrows the sorted entries until the next build. Publishers
    // use it synchronously. An empty family is valid, a stale view is not.
    struct Family {
        const Entry *first;
        const Entry *limit;
        const Entry *begin() const { return first; }
        const Entry *end() const { return limit; }
    };
    Family family(uint32_t generation, const char *name) const;
    // The returned pointer has the same lifetime as a family view.
    const Entry *resolve(Handle handle) const;
    // A zero generation is accepted only at cursor zero. Cursor indexes the
    // complete catalog sorted by family then id, also with a family filter.
    Page page(uint32_t generation, uint16_t cursor, const char *family) const;

private:
    uint16_t family_bound(const char *family, bool upper) const;
    Entry records_[capacity]{};
    uint32_t generation_{0};
    uint16_t count_{0};
    bool ready_{false};
};
