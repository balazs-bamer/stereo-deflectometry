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
    mDirectCalibrationViewBand = requireKey(aNode, cYamlKeyDcvb).as<double>();
    if(aNode.contains(cYamlKeyCalibration)) {
        auto const nodeCalibration         = aNode[cYamlKeyCalibration];
        mPupilDepth = requireKey(nodeCalibration, cYamlKeyVignetting).as<double>();
        auto const nodeVignetting          = requireKey(nodeCalibration, cYamlKeyVignetting);
        auto const nodeVignettingOuter     = requireKey(nodeVignetting, cYamlKeyOuter);
        auto const nodeVignettingInner     = requireKey(nodeVignetting, cYamlKeyInner);
        auto const nodeConjugatePointDepth = requireKey(nodeCalibration, cYamlKeyConjugatePointDepth);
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
        auto const nodeSpread         = requireKey(nodeCalibration, cYamlKeySpread);
        auto const nodeSpreadMiddle   = requireKey(nodeSpread, cYamlKeyMiddle);
        auto const nodeSpreadLongEdge = requireKey(nodeSpread, cYamlKeyLongEdge);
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