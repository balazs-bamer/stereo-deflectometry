#include "Device.h"
#include "util/yamlHelpers.h"

#include <string>
#include <vector>


namespace deflectometry {

Device::Device(YAML::Node const& aNode, double const aWavelength)
: mPixelSize(YAML::requireKey(aNode, csYamlKeyPixelSize).as<double>())
, mWavelength(aWavelength) {
    auto const nodeResolution = YAML::requireKey(aNode, csYamlKeyResolution);
    auto const resolution = nodeResolution.as<std::vector<uint32_t>>();
    if(resolution.size() != 2u) {
        throw YAML::RepresentationException(nodeResolution.Mark(), "Device: resolution must have two entries");
    }
    else {} // nothing to do
    mWidth = resolution[0u];
    mHeight = resolution[1u];
    mPixelSize = YAML::readPositive<double>(aNode, csYamlKeyPixelSize);
    auto const nodeBitDepth = YAML::requireKey(aNode, csYamlKeyBitDepth);
    mBitDepth = nodeBitDepth.as<uint32_t>();
    if(mBitDepth < csBitDepthMin || mBitDepth > csBitDepthMax) {
        throw YAML::RepresentationException(nodeBitDepth.Mark(), "Device: invalid bitDepth");
    }
    else {} // nothing to do
}

void Device::exportTo(YAML::Emitter& aEmitter) const {
    aEmitter << YAML::BeginMap;
    exportEntries(aEmitter);
    aEmitter << YAML::EndMap;
}

void Device::exportEntries(YAML::Emitter& aEmitter) const {
    aEmitter << YAML::Key << csYamlKeyResolution << YAML::Value << YAML::Flow << std::vector<uint32_t>{mWidth, mHeight}
             << YAML::Key << csYamlKeyPixelSize  << YAML::Value << YAML::exactPrecision() << mPixelSize
             << YAML::Key << csYamlKeyBitDepth   << YAML::Value << mBitDepth;
}

}
