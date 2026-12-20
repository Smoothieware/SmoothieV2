#pragma once

#include <cstring>

#include "MachineDiscovery.h"
#include "Module.h"

// The module instance of `group` whose registry id is `id`: discovery maps
// instance names to ids, so a plain Module::lookup by id misses "Fan-1".
// Configuration time only (lookup_group allocates).
inline Module *module_by_id(const char *group, const char *id)
{
    for (Module *m : Module::lookup_group(group)) {
        char mapped[33];
        if (MachineDiscovery::contract_id(m->get_instance_name(), mapped) && std::strcmp(mapped, id) == 0) return m;
    }
    return nullptr;
}
