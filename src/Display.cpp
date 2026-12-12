#include "Display.h"
#include "yamlHelpers.h"

namespace deflectometry {

Display::Display(YAML::Node const& aNode, Noise const& aNoise) : Device(aNode), mNoise(aNoise) {
    if(aNode.contains(csYamlKeyCalibration)) {
        auto const nodeCalibration      = aNode[csYamlKeyCalibration];
        auto const nodeSurfaceDeviation = YAML::requireKey(nodeCalibration, csYamlKeySurfaceDeviation);
        auto const nodeGammaCorrection  = YAML::requireKey(nodeCalibration, csYamlKeyGammaCorrection);
        auto const nodeLuminanceFalloff = YAML::requireKey(nodeCalibration, csYamlKeyLuminanceFalloff);
        mSurfaceDeviation = PolynomApprox(nodeSurfaceDeviation);
        mGammaCorrection  = PolynomApprox(nodeGammaCorrection);
        mLuminanceFalloff = PolynomApprox(nodeLuminanceFalloff);
        if(mSurfaceDeviation.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeSurfaceDeviation.Mark(), "Display: surfaceDeviation must have two variables");
        }
        else if(mGammaCorrection.getVariableCount() != 1u) {
            throw YAML::RepresentationException(nodeGammaCorrection.Mark(), "Display: gammaCorrection must have one variable");
        }
        else if(mLuminanceFalloff.getVariableCount() != 1u) {
            throw YAML::RepresentationException(nodeLuminanceFalloff.Mark(), "Display: luminanceFalloff must have one variable");
        }
        else {} // nothing to do
        mCalibrated = true;
    }
    else {} // nothing to do
}

void Display::exportEntries(YAML::Emitter& aEmitter) const {
    Device::exportEntries(aEmitter);
    if(mCalibrated) {
        aEmitter << YAML::Key << csYamlKeyCalibration << YAML::Value << YAML::BeginMap
                 << YAML::Key << csYamlKeySurfaceDeviation << YAML::Value;
        mSurfaceDeviation.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeyGammaCorrection << YAML::Value;
        mGammaCorrection.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeyLuminanceFalloff << YAML::Value;
        mLuminanceFalloff.exportTo(aEmitter);
        aEmitter << YAML::EndMap;
    }
    else {} // nothing to do
}

}