#include <stdexcept>
#include "Display.h"
#include "yamlHelpers.h"

namespace deflectometry {

Display::Display(YAML::Node const& aNode) : Device(aNode) {
    if(aNode.contains(cYamlKeyCalibration)) {
        auto const calibration = aNode[cYamlKeyCalibration];
        mSurfaceDeviation = PolynomApprox(requireKey(calibration, cYamlKeySurfaceDeviation));
        mGammaCorrection = PolynomApprox(requireKey(calibration, cYamlKeyGammaCorrection));
        mLuminanceFalloff = PolynomApprox(requireKey(calibration, cYamlKeyLuminanceFalloff));
        if(mSurfaceDeviation.getVariableCount() != 2u || mGammaCorrection.getVariableCount() != 1u || mLuminanceFalloff.getVariableCount() != 1u) {
            throw std::invalid_argument("Display: surfaceDeviation polynomn must have two variables, the other two must have one variable");
        }
        else {} // nothing to do
        mCalibrated = true;
    }
    else {} // nothing to do
}

}