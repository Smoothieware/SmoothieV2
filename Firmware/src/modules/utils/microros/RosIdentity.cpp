#include "RosIdentity.h"

#include <cstring>

RosIdentity::Status RosIdentity::initialize(ReadWord read, void *context)
{
    if (attempted_) return Status::AlreadyInitialized;
    if (!read) return Status::SourceError;  // no source: may be retried with one
    attempted_ = true;
    // Discard one word after enabling, then apply a continuous test: every
    // word must differ from its predecessor and must not be stuck at 0 or ~0.
    uint32_t previous = 0, words[4] = {};
    if (!read(context, &previous)) return Status::SourceError;
    for (auto &word : words) {
        if (!read(context, &word)) return Status::SourceError;
        if (word == previous || word == 0 || word == UINT32_MAX) return Status::HealthFailure;
        previous = word;
    }
    std::memcpy(id_, words, sizeof id_);
    valid_ = true;
    return Status::Ok;
}
