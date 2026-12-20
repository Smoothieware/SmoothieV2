#include "Module.h"
#include <cstdio>
#include <cstring>

int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    if (!std::strcmp(argv[1], "normal-lifecycle")) {
        Module original("group", "one");
        {
            Module other("group", "two");
            if (!original.was_added() || !other.was_added() ||
                Module::lookup("group", "one") != &original ||
                Module::lookup("group", "two") != &other) return 1;
        }
        if (Module::lookup("group", "one") != &original ||
            Module::lookup("group", "two") != nullptr) return 1;
    } else if (!std::strcmp(argv[1], "duplicate-instance")) {
        Module original("group", "one");
        {
            Module duplicate("group", "one");
            if (duplicate.was_added()) { std::fputs("duplicate instance accepted\n", stderr); return 1; }
        }
        if (Module::lookup("group", "one") != &original) return 1;
    } else if (!std::strcmp(argv[1], "duplicate-singleton")) {
        Module original("group");
        { Module duplicate("group"); if (duplicate.was_added()) return 1; }
        if (Module::lookup("group") != &original) { std::fputs("original singleton removed\n", stderr); return 1; }
    } else if (!std::strcmp(argv[1], "singleton-over-group")) {
        Module original("group", "one");
        { Module duplicate("group"); if (duplicate.was_added()) return 1; }
        if (Module::lookup("group", "one") != &original) { std::fputs("original group removed\n", stderr); return 1; }
    } else if (!std::strcmp(argv[1], "instance-over-singleton")) {
        Module original("group");
        { Module duplicate("group", "one"); if (duplicate.was_added()) return 1; }
        if (Module::lookup("group") != &original) return 1;
    } else return 2;
    return 0;
}
