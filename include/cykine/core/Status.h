// CyKine — Status codes (no exceptions on hot paths).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>

namespace cykine {

enum class Status : cysokl::u32 {
    Ok = 0,
    InvalidArgument,
    OutOfMemory,
    CapacityExceeded,
    CorruptData,
    VersionMismatch,
    NotFound,
    Unsupported,
    IoError,
    NotConverged,
};

constexpr bool succeeded(Status s) { return s == Status::Ok; }
constexpr bool failed(Status s) { return s != Status::Ok; }

constexpr const char* toString(Status s) {
    switch (s) {
        case Status::Ok: return "Ok";
        case Status::InvalidArgument: return "InvalidArgument";
        case Status::OutOfMemory: return "OutOfMemory";
        case Status::CapacityExceeded: return "CapacityExceeded";
        case Status::CorruptData: return "CorruptData";
        case Status::VersionMismatch: return "VersionMismatch";
        case Status::NotFound: return "NotFound";
        case Status::Unsupported: return "Unsupported";
        case Status::IoError: return "IoError";
        case Status::NotConverged: return "NotConverged";
    }
    return "Unknown";
}

}  // namespace cykine
