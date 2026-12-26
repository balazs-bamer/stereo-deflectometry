#include "Camera.h"
#include "util/yamlHelpers.h"

#include <cmath>

namespace deflectometry {

Camera::Camera(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise, MirrorThbs& aMirrorFit,
               Display& aDisplay)
    : Device(aNode, aWavelength)
    , mNoise(aNoise)
    , mMirrorFit(aMirrorFit)
    , mDisplay(aDisplay) {
    updateTransform2mirror();  // mTransform2world is still the identity here
    mDirectCalibrationViewBand = YAML::readPositive<double>(aNode, csYamlKeyDcvb);
    if(mDirectCalibrationViewBand >= 0.8) {
        throw YAML::RepresentationException(aNode[csYamlKeyDcvb].Mark(), "Camera: directCalibrationViewBand must be in (0 : 0.8)");
    }
    else {} // nothing to do
    mFstop      = YAML::readPositive<double>(aNode, csYamlKeyFstop);
    mExposure   = YAML::readPositive<double>(aNode, csYamlKeyExposure);
    mGainDb     = YAML::readNonNegative<double>(aNode, csYamlKeyGain);
    mGainFactor = std::pow(10.0, mGainDb / 20.0);
    mFullWell   = YAML::readPositive<double>(aNode, csYamlKeyFullWell);
    mQuantumEfficiency = YAML::readPositive<double>(aNode, csYamlKeyQuantumEfficiency);
    if(mQuantumEfficiency > 1.0) {
        throw YAML::RepresentationException(aNode[csYamlKeyQuantumEfficiency].Mark(), "Camera: quantumEfficiency must be in (0 : 1]");
    }
    else {} // nothing to do
    if(aNode.contains(csYamlKeyCalibration)) {
        auto const nodeCalibration         = aNode[csYamlKeyCalibration];
        mCalibrationDate = Timestamp::read(YAML::requireKey(nodeCalibration, csYamlKeyDate));
        auto const nodeTransferFunction    = YAML::requireKey(nodeCalibration, csYamlKeyTransferFunction);
        auto const nodeVignetting          = YAML::requireKey(nodeCalibration, csYamlKeyVignetting);
        auto const nodeVignettingOuter     = YAML::requireKey(nodeVignetting, csYamlKeyOuter);
        auto const nodeVignettingInner     = YAML::requireKey(nodeVignetting, csYamlKeyInner);
        auto const nodeEntrancePupilX      = YAML::requireKey(nodeCalibration, csYamlKeyEntrancePupilX);
        auto const nodeEntrancePupilY      = YAML::requireKey(nodeCalibration, csYamlKeyEntrancePupilY);
        auto const nodeConjugatePointX     = YAML::requireKey(nodeCalibration, csYamlKeyConjugatePointX);
        auto const nodeConjugatePointY     = YAML::requireKey(nodeCalibration, csYamlKeyConjugatePointY);
        auto const nodeConjugatePointZ     = YAML::requireKey(nodeCalibration, csYamlKeyConjugatePointZ);
        mCorrectingTransferFunction = PolynomApprox(nodeTransferFunction);
        mVignettingOuter = PolynomApprox(nodeVignettingOuter);
        mVignettingInner = PolynomApprox(nodeVignettingInner);
        mEntrancePupilX  = PolynomApprox(nodeEntrancePupilX);
        mEntrancePupilY  = PolynomApprox(nodeEntrancePupilY);
        mConjugatePointX = PolynomApprox(nodeConjugatePointX);
        mConjugatePointY = PolynomApprox(nodeConjugatePointY);
        mConjugatePointZ = PolynomApprox(nodeConjugatePointZ);
        if(mCorrectingTransferFunction.getVariableCount() != 1u) {
            throw YAML::RepresentationException(nodeTransferFunction.Mark(), "Camera: transferFunction must have one variable");
        }
        else if(mVignettingOuter.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeVignettingOuter.Mark(), "Camera: vignetting outer must have two variables");
        }
        else if(mVignettingInner.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeVignettingInner.Mark(), "Camera: vignetting inner must have two variables");
        }
        else if(mEntrancePupilX.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeEntrancePupilX.Mark(), "Camera: entrancePupilX must have two variables");
        }
        else if(mEntrancePupilY.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeEntrancePupilY.Mark(), "Camera: entrancePupilY must have two variables");
        }
        else if(mConjugatePointX.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeConjugatePointX.Mark(), "Camera: conjugatePointX must have two variables");
        }
        else if(mConjugatePointY.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeConjugatePointY.Mark(), "Camera: conjugatePointY must have two variables");
        }
        else if(mConjugatePointZ.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeConjugatePointZ.Mark(), "Camera: conjugatePointZ must have two variables");
        }
        else {} // nothing to do
        auto const nodeSpread         = YAML::requireKey(nodeCalibration, csYamlKeySpread);
        mSpreadMiddle   = YAML::readFinite<double>(nodeSpread, csYamlKeyMiddle);
        mSpreadLongEdge = YAML::readFinite<double>(nodeSpread, csYamlKeyLongEdge);
        mCalibrated = true;
    }
    else {} // nothing to do
}

void Camera::exportEntries(YAML::Emitter& aEmitter) const {
    Device::exportEntries(aEmitter);
    aEmitter << YAML::Key << csYamlKeyDcvb << YAML::Value << YAML::exactPrecision() << mDirectCalibrationViewBand;
    aEmitter << YAML::Key << csYamlKeyExposure << YAML::Value << YAML::exactPrecision() << mExposure;
    aEmitter << YAML::Key << csYamlKeyGain     << YAML::Value << YAML::exactPrecision() << mGainDb;
    aEmitter << YAML::Key << csYamlKeyFullWell << YAML::Value << YAML::exactPrecision() << mFullWell;
    aEmitter << YAML::Key << csYamlKeyQuantumEfficiency << YAML::Value << YAML::exactPrecision() << mQuantumEfficiency;
    aEmitter << YAML::Key << csYamlKeyFstop << YAML::Value << YAML::exactPrecision() << mFstop;
    if(mCalibrated) {
        aEmitter << YAML::Key << csYamlKeyCalibration << YAML::Value << YAML::BeginMap
                 << YAML::Key << csYamlKeyDate << YAML::Value << mCalibrationDate.toString()
                 << YAML::Key << csYamlKeyTransferFunction << YAML::Value;
        mCorrectingTransferFunction.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeyVignetting << YAML::Value << YAML::BeginMap
                 << YAML::Key << csYamlKeyOuter << YAML::Value;
        mVignettingOuter.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeyInner << YAML::Value;
        mVignettingInner.exportTo(aEmitter);
        aEmitter << YAML::EndMap
                 << YAML::Key << csYamlKeyEntrancePupilX << YAML::Value;
        mEntrancePupilX.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeyEntrancePupilY << YAML::Value;
        mEntrancePupilY.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeyConjugatePointX << YAML::Value;
        mConjugatePointX.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeyConjugatePointY << YAML::Value;
        mConjugatePointY.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeyConjugatePointZ << YAML::Value;
        mConjugatePointZ.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeySpread << YAML::Value << YAML::BeginMap
                 << YAML::Key << csYamlKeyMiddle   << YAML::Value << YAML::exactPrecision() << mSpreadMiddle
                 << YAML::Key << csYamlKeyLongEdge << YAML::Value << YAML::exactPrecision() << mSpreadLongEdge
                 << YAML::EndMap
                 << YAML::EndMap;
    }
    else {} // nothing to do
}

}
