#ifndef DEFLECTOMETRY_TIMESTAMP_H
#define DEFLECTOMETRY_TIMESTAMP_H

#include <yaml-cpp/yaml.h>

#include <chrono>
#include <string>


namespace deflectometry {

// A moment and the UTC offset it was written with, in ISO 8601 to the second: 2026-12-05T18:49:57+01:00. The offset is
// kept, so a timestamp is written back as it was read. A Z for UTC is read too, and written as +00:00.
struct Timestamp {
    std::chrono::sys_seconds mTime{};    // the moment, in UTC
    std::chrono::minutes     mOffset{};  // the local time written minus UTC

    // Reads aNode in the form above. Throws YAML::RepresentationException for any other form or an impossible date.
    static Timestamp read(YAML::Node const& aNode);

    std::string toString() const;

    bool operator==(Timestamp const&) const = default;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_TIMESTAMP_H
