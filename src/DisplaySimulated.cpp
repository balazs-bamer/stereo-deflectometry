#include "DisplaySimulated.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>


namespace deflectometry {

DisplaySimulated::DisplaySimulated(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise)
    : Display(aNode, aWavelength, aNoise) {
#ifndef USE_CALIBRATION
    if(!aNode.contains(csYamlKeyCalibration)) {
        throw YAML::RepresentationException(aNode.Mark(),
                                            "Display: calibration is required in simulation without the calibration code");
    }
    else {} // nothing to do
#endif
    if(aNode.contains(Display::csYamlKeySimulated)) {
        mSimulatedRead = true;
        YAML::Node const nodeSimulated = aNode[Display::csYamlKeySimulated];
        Display::readModel(nodeSimulated, mSimulatedCoverThickness, mSimulatedSurfaceDeviation,
                           mSimulatedTransferFunction, mSimulatedLuminanceFalloff);
        mBlackLevel = YAML::readNonNegative<double>(nodeSimulated, csYamlKeyBlackLevel);
        if(mBlackLevel >= 1.) {
            throw YAML::RepresentationException(nodeSimulated[csYamlKeyBlackLevel].Mark(), "Display: blackLevel must be in [0 : 1)");
        }
        else {} // nothing to do
    }
    else {} // nothing to do
}

void DisplaySimulated::exportEntries(YAML::Emitter& aEmitter) const {
    Display::exportEntries(aEmitter);
    if(mSimulatedRead) {
        aEmitter << YAML::Key << Display::csYamlKeySimulated << YAML::Value << YAML::BeginMap
                 << YAML::Key << csYamlKeyBlackLevel << YAML::Value << YAML::exactPrecision() << mBlackLevel;
        Display::exportModel(aEmitter, mSimulatedCoverThickness, mSimulatedSurfaceDeviation, mSimulatedTransferFunction,
                             mSimulatedLuminanceFalloff);
        aEmitter << YAML::EndMap;
    }
    else {} // nothing to do
}

ScreenHits DisplaySimulated::getScreenHits(Rays const& aRaysInWorldSpace) const {
    Locations3d const&  origins    = aRaysInWorldSpace.mOrigins;
    Directions2d const& directions = aRaysInWorldSpace.mDirections;
    if(origins.cols() != directions.cols()) {
        throw std::invalid_argument("DisplaySimulated::getScreenHits: every ray needs its own origin");
    }
    else if(static_cast<uint64_t>(mWidth) * mHeight > static_cast<uint64_t>(std::numeric_limits<int32_t>::max())) {
        throw std::length_error("DisplaySimulated::getScreenHits: too many pixels for ScreenHits' 32-bit index");
    }
    else {} // nothing to do
    auto const count = static_cast<std::size_t>(directions.cols());
    Scratch    scratch;
    ScreenHits result;
    result.mPixels.assign(count, ScreenHits::csMissed);
    result.mFalloffs.assign(count, 0.f);
    for(Eigen::Index i = 0; i < directions.cols(); ++i) {
        auto const index = static_cast<std::size_t>(i);
        trace(origins.col(i), directions.col(i), scratch, result.mPixels[index], result.mFalloffs[index]);
    }
    return result;
}

// A panel bends by 0.1–1 mm over its size, so its slopes are about 10⁻³. Each step shrinks the error by about the slope
// times the tangent of the incidence, and a flat layer ends after the first evaluation.
double DisplaySimulated::intersect(Eigen::Vector3d const& aOrigin, Eigen::Vector3d const& aDirection, double const aOffset,
                                   Scratch& aScratch) const {
    double constexpr cNan = std::numeric_limits<double>::quiet_NaN();
    if(!(aDirection.z() > 0.)) {
        return cNan;
    }
    else {} // nothing to do
    std::vector<double>& variables = aScratch.mVariables;
    double               s         = (aOffset - aOrigin.z()) / aDirection.z();
    for(uint32_t iteration = 0u; iteration < csHitIterationsMax; ++iteration) {
        variables[0] = aOrigin.x() + s * aDirection.x();
        variables[1] = aOrigin.y() + s * aDirection.y();
        double const next = (mSimulatedSurfaceDeviation.eval(variables) + aOffset - aOrigin.z()) / aDirection.z();
        if(std::abs(next - s) <= csHitTolerance) {
            return next >= 0. ? next : cNan;
        }
        else {} // nothing to do
        s = next;
    }
    return cNan;
}

Eigen::Vector3d DisplaySimulated::getNormal(double const aX, double const aY, Scratch& aScratch) const {
    aScratch.mVariables[0] = aX;
    aScratch.mVariables[1] = aY;
    mSimulatedSurfaceDeviation.evalWithGradient(aScratch.mVariables, aScratch.mGradient);
    return Eigen::Vector3d(-aScratch.mGradient[0], -aScratch.mGradient[1], 1.).normalized();
}

// The glass's top is the layer moved toward the viewer by the thickness along z, not along the normal. They differ by
// the thickness times 1 − cos of the slope, about 10⁻⁶ of it. So both surfaces have the same normal at the same x, y.
bool DisplaySimulated::trace(Eigen::Vector3d const& aOrigin, Eigen::Vector3d const& aDirection, Scratch& aScratch,
                             int32_t& aPixel, float& aFalloff) const {
    bool const   glass = mSimulatedCoverThickness > 0.;
    double const toTop = intersect(aOrigin, aDirection, glass ? -mSimulatedCoverThickness : 0., aScratch);
    if(std::isnan(toTop)) {
        return false;
    }
    else {} // nothing to do
    Eigen::Vector3d       hit    = aOrigin + toTop * aDirection;
    Eigen::Vector3d const normal = getNormal(hit.x(), hit.y(), aScratch);
    double const          cosine = aDirection.dot(normal);
    if(!(cosine > 0.)) {
        return false;
    }
    else {} // nothing to do
    double const viewing = std::atan2(aDirection.cross(normal).norm(), cosine);
    if(glass) {
        // Snell's law: the part along the surface shrinks by 1 / n, the part along the normal keeps the unit length.
        double constexpr      cRatio    = 1. / csCoverGlassIndex;
        double const          along     = std::sqrt(1. - cRatio * cRatio * (1. - cosine * cosine));
        Eigen::Vector3d const refracted = cRatio * aDirection + (along - cRatio * cosine) * normal;
        double const          toLayer   = intersect(hit, refracted, 0., aScratch);
        if(std::isnan(toLayer)) {
            return false;
        }
        else {} // nothing to do
        hit += toLayer * refracted;
    }
    else {} // nothing to do
    double const column = hit.x() / mPixelSize + .5 * mWidth;
    double const row    = hit.y() / mPixelSize + .5 * mHeight;
    if(!(column >= 0. && column < mWidth && row >= 0. && row < mHeight)) {
        return false;
    }
    else {} // nothing to do
    aPixel   = static_cast<int32_t>(row) * static_cast<int32_t>(mWidth) + static_cast<int32_t>(column);
    aFalloff = static_cast<float>(mSimulatedLuminanceFalloff.eval(viewing));
    return true;
}

}
