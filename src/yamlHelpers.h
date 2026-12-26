#ifndef DEFLECTOMETRY_YAMLHELPERS_H
#define DEFLECTOMETRY_YAMLHELPERS_H

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <limits>
#include <filesystem>
#include <string_view>
#include <source_location>


namespace YAML {

YAML::Node requireKey(YAML::Node const& aMap, char const * const aKey);

inline std::string getFilename(std::source_location const& aLocation) {
    std::filesystem::path path(aLocation.file_name());
    return std::string('(') + path.filename() + ')';
}

template<typename tNum>
tNum readNonNegative(YAML::Node const& aNode, char const* const aKey, const std::source_location aLocation = std::source_location::current()) {
    auto const nodeSetting = YAML::requireKey(aNode, aKey);
    auto const result      = nodeSetting.as<tNum>();
    if(!(std::isfinite(result) && result >= 0)) {
        auto const where = getFilename(aLocation);
        throw YAML::RepresentationException(nodeSetting.Mark(), where + ' ' + aKey + ": must be finite and non-negative");
    }
    else {} // nothing to do
    return result;
}

template<typename tNum>
tNum readPositive(YAML::Node const& aNode, char const* const aKey, const std::source_location aLocation = std::source_location::current()) {
    auto const nodeSetting = YAML::requireKey(aNode, aKey);
    auto const result      = nodeSetting.as<tNum>();
    if(!(std::isfinite(result) && result > 0)) {
        auto const where = getFilename(aLocation);
        throw YAML::RepresentationException(nodeSetting.Mark(), where + ' ' + aKey + ": must be finite and positive");
    }
    else {} // nothing to do
    return result;
}

template<typename tNum>
tNum readFinite(YAML::Node const& aNode, char const* const aKey, const std::source_location aLocation = std::source_location::current()) {
    auto const nodeSetting = YAML::requireKey(aNode, aKey);
    auto const result      = nodeSetting.as<tNum>();
    if(!(std::isfinite(result))) {
        auto const where = getFilename(aLocation);
        throw YAML::RepresentationException(nodeSetting.Mark(), where + ' ' + aKey + ": must be finite");
    }
    else {} // nothing to do
    return result;
}


// For YAML::Emitter: the doubles after it get max_digits10 significant digits, so they read back exactly, whatever
// precision the emitter is set to. yaml-cpp writes the shortest form that does, e.g. 0.3, not 0.29999999999999999.
// It lasts for one scalar or one group: yaml-cpp restores the emitter's own setting when a group ends, so each
// nested group needs it again.
inline _Precision exactPrecision() { return DoublePrecision(std::numeric_limits<double>::max_digits10); }
}

#endif // DEFLECTOMETRY_YAMLHELPERS_H