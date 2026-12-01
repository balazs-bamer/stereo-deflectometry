#include <stdexcept>
#include "Camera.h"
#include "yamlHelpers.h"

namespace deflectometry {

Camera::Camera(YAML::Node const& aNode) : Device(aNode) {
    if(aNode.contains(cYamlKeyCalibration)) {
        auto const calibration = aNode[cYamlKeyCalibration];
        mVignettingOuter = PolynomApprox(requireKey(calibration, cYamlKeyVignetting));
        mVignettingInner = PolynomApprox(requireKey(calibration, cYamlKeyVignetting));
        mConjugatePointDepth = PolynomApprox(requireKey(calibration, cYamlKeyConjugatePointDepth));
        if(mVignettingOuter.getVariableCount() != 2u || mVignettingInner.getVariableCount() != 2u || mConjugatePointDepth.getVariableCount() != 2u) {
            throw std::invalid_argument("Camera: calibration polynoms must have two variables");
        }
        else {} // nothing to do
        auto const spread = requireKey(calibration, cYamlKeySpread);
        for(auto const& entry : requireKey(spread, cYamlKeyMiddle).as<std::map<double, double>>()) {
            mSpreadMiddle[entry.first] = entry.second;
        }
        for(auto const& entry : requireKey(spread, cYamlKeyLongEdge).as<std::map<double, double>>()) {
            mSpreadLongEdge[entry.first] = entry.second;
        }
        mCalibrated = true;
    }
    else {} // nothing to do
}

}