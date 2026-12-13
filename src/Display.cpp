#include "Display.h"
#include "yamlHelpers.h"

#include <cmath>
#include <numbers>

namespace deflectometry {

Display::Display(YAML::Node const& aNode, Noise const& aNoise) : Device(aNode), mNoise(aNoise) {
    if(mWidth == 0u || mHeight == 0u) {
        throw YAML::RepresentationException(aNode[csYamlKeyResolution].Mark(), "Display: resolution must be positive");
    }
    else {} // nothing to do
    mContent = cv::Mat(static_cast<int>(mHeight), static_cast<int>(mWidth), CV_64FC1, cv::Scalar(0.));
    if(aNode.contains(csYamlKeyCalibration)) {
        auto const nodeCalibration      = aNode[csYamlKeyCalibration];
        auto const nodeSurfaceDeviation = YAML::requireKey(nodeCalibration, csYamlKeySurfaceDeviation);
        auto const nodeGammaCorrection  = YAML::requireKey(nodeCalibration, csYamlKeyGammaCorrection);
        auto const nodeLuminanceFalloff = YAML::requireKey(nodeCalibration, csYamlKeyLuminanceFalloff);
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

void Display::exportEntries(YAML::Emitter& aEmitter) const {
    Device::exportEntries(aEmitter);
    if(mCalibrated) {
        aEmitter << YAML::Key << csYamlKeyCalibration << YAML::Value << YAML::BeginMap
                 << YAML::Key << csYamlKeySurfaceDeviation << YAML::Value;
        mSurfaceDeviation.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeyGammaCorrection << YAML::Value;
        mGammaCorrection.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeyLuminanceFalloff << YAML::Value;
        mLuminanceFalloff.exportTo(aEmitter);
        aEmitter << YAML::EndMap;
    }
    else {} // nothing to do
}

void Display::renderFringes(double const aFrequency, double const aPhase, bool const aWaveAlongX) {
    int const    size      = aAlongX ? mContent.cols : mContent.rows;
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
