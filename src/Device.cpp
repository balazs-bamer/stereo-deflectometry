#include "Device.h"
#include "yamlHelpers.h"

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
    mPixelSize = YAML::requireKey(aNode, csYamlKeyPixelSize).as<double>();
    auto const nodeBitDepth = YAML::requireKey(aNode, csYamlKeyBitDepth);
    mBitDepth = nodeBitDepth.as<uint32_t>();
    if(mBitDepth == 0u || mBitDepth > csMaxBitDepth) {
        throw YAML::RepresentationException(nodeBitDepth.Mark(), "Device: bitDepth must be between 1 and " +
                                                                 std::to_string(csMaxBitDepth));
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
