#ifndef DEFLECTOMETRY_YAMLHELPERS_H
#define DEFLECTOMETRY_YAMLHELPERS_H

#include <yaml-cpp/yaml.h>

#include <limits>

namespace YAML {
YAML::Node requireKey(YAML::Node const& aMap, char const * const aKey);

// For YAML::Emitter: the doubles after it get max_digits10 significant digits, so they read back exactly, whatever
// precision the emitter is set to. yaml-cpp writes the shortest form that does, e.g. 0.3, not 0.29999999999999999.
// It lasts for one scalar or one group: yaml-cpp restores the emitter's own setting when a group ends, so each
// nested group needs it again.
inline _Precision exactPrecision() { return DoublePrecision(std::numeric_limits<double>::max_digits10); }
}

#endif // DEFLECTOMETRY_YAMLHELPERS_H