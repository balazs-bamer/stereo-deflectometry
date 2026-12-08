#include "Display.h"
#include "yamlHelpers.h"

namespace deflectometry {

Display::Display(YAML::Node const& aNode, Noise const& aNoise) : Device(aNode), mNoise(aNoise) {
    if(aNode.contains(cYamlKeyCalibration)) {
        auto const nodeCalibration      = aNode[cYamlKeyCalibration];
        auto const nodeSurfaceDeviation = requireKey(nodeCalibration, cYamlKeySurfaceDeviation);
        auto const nodeGammaCorrection  = requireKey(nodeCalibration, cYamlKeyGammaCorrection);
        auto const nodeLuminanceFalloff = requireKey(nodeCalibration, cYamlKeyLuminanceFalloff);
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

}