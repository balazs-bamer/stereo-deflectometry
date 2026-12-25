#include "Camera.h"
#include "yamlHelpers.h"

#include <cmath>

namespace deflectometry {

Camera::Camera(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise, MirrorThbs& aMirrorFit,
               Display& aDisplay)
    : Device(aNode, aWavelength)
    , mNoise(aNoise)
    , mMirrorFit(aMirrorFit)
    , mDisplay(aDisplay) {
    updateTransform2mirror();  // mTransform2world is still the identity here
    mDirectCalibrationViewBand = YAML::requireKey(aNode, csYamlKeyDcvb).as<double>();
    YAML::Node const nodeFstop = YAML::requireKey(aNode, csYamlKeyFstop);
    mFstop = nodeFstop.as<double>();
    if(!(std::isfinite(mFstop) && mFstop > 0.)) {
        throw YAML::RepresentationException(nodeFstop.Mark(), "Camera: fStop must be positive");
    }
    else {} // nothing to do
    auto const nodeExposure = YAML::requireKey(aNode, csYamlKeyExposure);
    mExposure = nodeExposure.as<double>();
    if(!(std::isfinite(mExposure) && mExposure > 0.)) {
        throw YAML::RepresentationException(nodeExposure.Mark(), "Camera: exposure must be positive");
    }
    else {} // nothing to do
    auto const nodeGain = YAML::requireKey(aNode, csYamlKeyGain);
    mGainDb = nodeGain.as<double>();
    if(!(std::isfinite(mGainDb) && mGainDb >= 0.)) {
        throw YAML::RepresentationException(nodeGain.Mark(), "Camera: gain must be finite and non-negative");
    }
    else {} // nothing to do
    mGainFactor = std::pow(10.0, mGainDb / 20.0);
    auto const nodeFullWell = YAML::requireKey(aNode, csYamlKeyFullWell);
    mFullWell = nodeFullWell.as<double>();
    if(!(std::isfinite(mFullWell) && mFullWell > 0.)) {
        throw YAML::RepresentationException(nodeFullWell.Mark(), "Camera: fullWell must be positive");
    }
    else {} // nothing to do
    auto const nodeQuantumEfficiency = YAML::requireKey(aNode, csYamlKeyQuantumEfficiency);
    mQuantumEfficiency = nodeQuantumEfficiency.as<double>();
    if(!(mQuantumEfficiency > 0. && mQuantumEfficiency <= 1.)) {
        throw YAML::RepresentationException(nodeQuantumEfficiency.Mark(), "Camera: quantumEfficiency must be in (0 : 1]");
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
        mSpreadMiddle   = YAML::requireKey(nodeSpread, csYamlKeyMiddle).as<double>();
        mSpreadLongEdge = YAML::requireKey(nodeSpread, csYamlKeyLongEdge).as<double>();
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
