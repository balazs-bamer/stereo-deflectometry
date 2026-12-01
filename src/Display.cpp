#include <stdexcept>
#include "Display.h"
#include "yamlHelpers.h"

namespace deflectometry {

    static constexpr char cYamlKeySurfaceDeviation[] = "surfaceDeviation";
    static constexpr char cYamlKeyGammaCorrection[]  = "gammaCorrection";
    static constexpr char cYamlKeyLuminanceFalloff[] = "luminanceFalloff";
Display::Display(YAML::Node const& aNode) : Device(aNode) {
    if(aNode.contains(cYamlKeyCalibration)) {
        auto const calibration = aNode[cYamlKeyCalibration];
        mSurfaceDeviation = PolynomApprox(requireKey(calibration, cYamlKeySurfaceDeviation));
        mGammaCorrection = PolynomApprox(requireKey(calibration, cYamlKeyGammaCorrection));
        mLuminanceFalloff = PolynomApprox(requireKey(calibration, cYamlKeyLuminanceFalloff));
        mCalibrated = true;
    }
    else {} // nothing to do
}

}