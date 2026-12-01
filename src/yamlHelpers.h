#ifndef DEFLECTOMETRY_YAMLHELPERS_H
#define DEFLECTOMETRY_YAMLHELPERS_H

#include <yaml-cpp/yaml.h>

namespace YAML {
YAML::Node requireKey(YAML::Node const& aMap, char const * const aKey);
}

#endif // DEFLECTOMETRY_YAMLHELPERS_H