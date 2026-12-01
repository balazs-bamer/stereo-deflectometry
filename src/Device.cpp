#include "Device.h"
#include "yamlHelpers.h"


namespace deflectometry {

Device::Device(YAML::Node const& aNode)
: mPixelSize(requireKey(aNode, cYamlKeyPixelSize).as<double>()) {
    auto const resolution = requireKey(aNode, cYamlKeyResolution).as<std::vector<uint32_t>>();
    if(resolution.size() != 2u) {
        throw std::invalid_argument("Device: resolution must have two entries");
    }
    else {} // nothing to do
    mWidth = resolution[0u];
    mHeight = resolution[1u];
}

}