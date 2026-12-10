#include "Device.h"
#include "yamlHelpers.h"


namespace deflectometry {

Device::Device(YAML::Node const& aNode)
: mPixelSize(YAML::requireKey(aNode, csYamlKeyPixelSize).as<double>()) {
    auto const nodeResolution = YAML::requireKey(aNode, csYamlKeyResolution);
    auto const resolution = nodeResolution.as<std::vector<uint32_t>>();
    if(resolution.size() != 2u) {
        throw YAML::RepresentationException(nodeResolution.Mark(), "Device: resolution must have two entries");
    }
    else {} // nothing to do
    mWidth = resolution[0u];
    mHeight = resolution[1u];
    mPixelSize = YAML::requireKey(aNode, csYamlKeyPixelSize).as<double>();
}

}