#include "Display.h"
#include "yamlHelpers.h"

#include <cmath>
#include <numbers>
#include <string>

namespace deflectometry {

Display::Display(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise)
    : Device(aNode, aWavelength)
    , mNoise(aNoise) {
    if(mWidth == 0u || mHeight == 0u) {
        throw YAML::RepresentationException(aNode[csYamlKeyResolution].Mark(), "Display: resolution must be positive");
    }
    else {} // nothing to do
    if(mBitDepth != csBitDepthMin) {
        auto const nodeBitDepth = YAML::requireKey(aNode, csYamlKeyBitDepth);
        throw YAML::RepresentationException(nodeBitDepth.Mark(), "Display: no other bit depth supported now than " +
                                                                 std::to_string(csBitDepthMin));
    }
    else {} // nothing to do
    mContrast   = readNonNegative(aNode, csYamlKeyContrast);
    mBrightness = readNonNegative(aNode, csYamlKeyBrightness);
    auto const nodeWhiteLuminance = YAML::requireKey(aNode, csYamlKeyWhiteLuminance);
    mWhiteLuminance = nodeWhiteLuminance.as<double>();
    if(!(std::isfinite(mWhiteLuminance) && mWhiteLuminance > 0.)) {
        throw YAML::RepresentationException(nodeWhiteLuminance.Mark(), "Display: whiteLuminance must be positive");
    }
    else {} // nothing to do
    mSettleTime = readNonNegative(aNode, csYamlKeySettleTime);
    mContent = cv::Mat(static_cast<int>(mHeight), static_cast<int>(mWidth), CV_64FC1, cv::Scalar(0.));
    if(aNode.contains(csYamlKeyCalibration)) {
        YAML::Node const nodeCalibration = aNode[csYamlKeyCalibration];
        mCalibrationDate = Timestamp::read(YAML::requireKey(nodeCalibration, csYamlKeyDate));
        readModel(nodeCalibration, mCalibratedCoverThickness, mCalibratedSurfaceDeviation, mCorrectingTransferFunction,
                  mCorrectingLuminanceFalloff);
        mCalibrated = true;
    }
    else {} // nothing to do
}

double Display::readNonNegative(YAML::Node const& aNode, char const* const aKey) {
    auto const   nodeSetting = YAML::requireKey(aNode, aKey);
    double const result      = nodeSetting.as<double>();
    if(!(std::isfinite(result) && result >= 0.)) {
        throw YAML::RepresentationException(nodeSetting.Mark(), std::string("Display: ") + aKey + " must be finite and non-negative");
    }
    else {} // nothing to do
    return result;
}

void Display::exportEntries(YAML::Emitter& aEmitter) const {
    Device::exportEntries(aEmitter);
    aEmitter << YAML::Key << csYamlKeyContrast       << YAML::Value << YAML::exactPrecision() << mContrast
             << YAML::Key << csYamlKeyBrightness     << YAML::Value << YAML::exactPrecision() << mBrightness
             << YAML::Key << csYamlKeyWhiteLuminance << YAML::Value << YAML::exactPrecision() << mWhiteLuminance
             << YAML::Key << csYamlKeySettleTime     << YAML::Value << YAML::exactPrecision() << mSettleTime;
    if(mCalibrated) {
        aEmitter << YAML::Key << csYamlKeyCalibration << YAML::Value << YAML::BeginMap
                 << YAML::Key << csYamlKeyDate << YAML::Value << mCalibrationDate.toString();
        exportModel(aEmitter, mCalibratedCoverThickness, mCalibratedSurfaceDeviation, mCorrectingTransferFunction,
                    mCorrectingLuminanceFalloff);
        aEmitter << YAML::EndMap;
    }
    else {} // nothing to do
}

void Display::readModel(YAML::Node const& aNode, double& aCoverThickness, PolynomApprox& aSurfaceDeviation,
                        PolynomApprox& aTransferFunction, PolynomApprox& aLuminanceFalloff) {
    aCoverThickness = readNonNegative(aNode, csYamlKeyCoverThickness);
    auto const nodeSurfaceDeviation = YAML::requireKey(aNode, csYamlKeySurfaceDeviation);
    auto const nodeTransferFunction  = YAML::requireKey(aNode, csYamlKeyTransferFunction);
    auto const nodeLuminanceFalloff = YAML::requireKey(aNode, csYamlKeyLuminanceFalloff);
    aSurfaceDeviation = PolynomApprox(nodeSurfaceDeviation);
    aTransferFunction  = PolynomApprox(nodeTransferFunction);
    aLuminanceFalloff = PolynomApprox(nodeLuminanceFalloff);
    if(aSurfaceDeviation.getVariableCount() != 2u) {
        throw YAML::RepresentationException(nodeSurfaceDeviation.Mark(), "Display: surfaceDeviation must have two variables");
    }
    else if(aTransferFunction.getVariableCount() != 1u) {
        throw YAML::RepresentationException(nodeTransferFunction.Mark(), "Display: transferFunction must have one variable");
    }
    else if(aLuminanceFalloff.getVariableCount() != 1u) {
        throw YAML::RepresentationException(nodeLuminanceFalloff.Mark(), "Display: luminanceFalloff must have one variable");
    }
    else {} // nothing to do
}

void Display::exportModel(YAML::Emitter& aEmitter, double const aCoverThickness, PolynomApprox const& aSurfaceDeviation,
                          PolynomApprox const& aTransferFunction, PolynomApprox const& aLuminanceFalloff) {
    aEmitter << YAML::Key << csYamlKeyCoverThickness   << YAML::Value << YAML::exactPrecision() << aCoverThickness
             << YAML::Key << csYamlKeySurfaceDeviation << YAML::Value;
    aSurfaceDeviation.exportTo(aEmitter);
    aEmitter << YAML::Key << csYamlKeyTransferFunction << YAML::Value;
    aTransferFunction.exportTo(aEmitter);
    aEmitter << YAML::Key << csYamlKeyLuminanceFalloff << YAML::Value;
    aLuminanceFalloff.exportTo(aEmitter);
}

void Display::renderFringes(double const aFrequency, double const aPhase, bool const aWaveAlongX) {
    int const    size      = aWaveAlongX ? mContent.cols : mContent.rows;
    double const phaseStep = 2. * std::numbers::pi * aFrequency / size;
    if(aWaveAlongX) {
        // The first row, copied to the others.
        auto* const first = mContent.ptr<double>(0);
        for(int x = 0; x < size; ++x) {
            first[x] = .5 + .5 * std::cos(phaseStep * (x + .5) + aPhase);
        }
        for(int y = 1; y < mContent.rows; ++y) {
            mContent.row(0).copyTo(mContent.row(y));
        }
    }
    else {
        for(int y = 0; y < size; ++y) {
            mContent.row(y).setTo(.5 + .5 * std::cos(phaseStep * (y + .5) + aPhase));
        }
    }
}

}
