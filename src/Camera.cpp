#include "Camera.h"
#include "yamlHelpers.h"

namespace deflectometry {

Camera::Camera(YAML::Node const& aNode, Noise const& aNoise, Mirror& aMirrorRef, MirrorThbs& aMirrorFit, Display& aDisplay)
    : Device(aNode)
    , mNoise(aNoise)
    , mMirrorRef(aMirrorRef)
    , mMirrorFit(aMirrorFit)
    , mDisplay(aDisplay) {
    updateTransform2mirror();  // mTransform2world is still the identity here
    mDirectCalibrationViewBand = YAML::requireKey(aNode, csYamlKeyDcvb).as<double>();
    if(aNode.contains(csYamlKeyCalibration)) {
        auto const nodeCalibration         = aNode[csYamlKeyCalibration];
        mPupilDepth = YAML::requireKey(nodeCalibration, csYamlKeyVignetting).as<double>();
        auto const nodeVignetting          = YAML::requireKey(nodeCalibration, csYamlKeyVignetting);
        auto const nodeVignettingOuter     = YAML::requireKey(nodeVignetting, csYamlKeyOuter);
        auto const nodeVignettingInner     = YAML::requireKey(nodeVignetting, csYamlKeyInner);
        auto const nodeConjugatePointDepth = YAML::requireKey(nodeCalibration, csYamlKeyConjugatePointDepth);
        mVignettingOuter     = PolynomApprox(nodeVignettingOuter);
        mVignettingInner     = PolynomApprox(nodeVignettingInner);
        mConjugatePointDepth = PolynomApprox(nodeConjugatePointDepth);
        if(mVignettingOuter.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeVignettingOuter.Mark(), "Camera: vignetting outer must have two variables");
        }
        else if(mVignettingInner.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeVignettingInner.Mark(), "Camera: vignetting inner must have two variables");
        }
        else if(mConjugatePointDepth.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeConjugatePointDepth.Mark(), "Camera: conjugatePointDepth must have two variables");
        }
        else {} // nothing to do
        auto const nodeSpread         = YAML::requireKey(nodeCalibration, csYamlKeySpread);
        auto const nodeSpreadMiddle   = YAML::requireKey(nodeSpread, csYamlKeyMiddle);
        auto const nodeSpreadLongEdge = YAML::requireKey(nodeSpread, csYamlKeyLongEdge);
        for(auto const& entry : nodeSpreadMiddle.as<std::map<double, double>>()) {
            mSpreadMiddle[entry.first] = entry.second;
        }
        for(auto const& entry : nodeSpreadLongEdge.as<std::map<double, double>>()) {
            mSpreadLongEdge[entry.first] = entry.second;
        }
        mCalibrated = true;
    }
    else {} // nothing to do
}

}