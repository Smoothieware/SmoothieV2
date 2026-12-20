#include "GcodeBinding.h"

#include "Consoles.h"
#include "Dispatcher.h"
#include "Module.h"
#include "OutputStream.h"

GcodeCore::Core *GcodeBinding::core_ = nullptr;

bool GcodeBinding::halted() const { return Module::is_halted(); }

bool GcodeBinding::dispatch(const char *line)
{
    // Owned for the whole run: never a stack stream, never freed on a
    // network disconnect. Writes outside a running line are dropped.
    static OutputStream output([](const char *data, size_t n) -> size_t {
        if (core_ != nullptr) core_->capture(data, n);
        return n;
    });
    output.clear_flags();
    // dispatch_line is the console path: console commands, G/M codes and their
    // replies. The raw THEDISPATCHER->dispatch(line, os) it replaces only knows
    // console commands, so every G/M code failed as unsupported on the first
    // board run. Runs on the command thread; ros_executing_ makes the legacy
    // admission hook let it through.
    const bool handled = dispatch_line(output, line);
    output.set_done();
    return handled;
}
