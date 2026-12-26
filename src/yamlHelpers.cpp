#include "yamlHelpers.h"


namespace YAML {

YAML::Node requireKey(YAML::Node const& aMap, char const * const aKey) {
    YAML::Node result = aMap[aKey];
    if(!result) {
        throw YAML::RepresentationException(aMap.Mark(), std::string("YAML: missing key ") + aKey);
    }
    else {} // nothing to do
    return result;
}

}

