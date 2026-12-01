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