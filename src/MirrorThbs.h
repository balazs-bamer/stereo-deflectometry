#ifndef DEFLECTOMETRY_MIRRORTHBS_H
#define DEFLECTOMETRY_MIRRORTHBS_H

#include "Mirror.h"
#include "util/yamlHelpers.h"
#include "gsHSplines/gsTHBSpline.h"

#include <limits>


namespace deflectometry {

class MirrorThbs final : public Mirror {
private:
    static constexpr char  csYamlKeyRadius[]       = "radius";
    static constexpr char  csYamlKeySpline[]       = "spline";
    static constexpr char  csYamlKeyValidRadius[]  = "validRadius";
    static constexpr char  csYamlKeyDegree[]       = "degree";
    static constexpr char  csYamlKeyKnots[]        = "knots";
    static constexpr char  csYamlKeyRefinedBoxes[] = "refinedBoxes";
    static constexpr char  csYamlKeyCoefficients[] = "coefficients";
    static constexpr short cDimension              = 2;

    // Needs to be here, because it will be used to retrace the principal rays in every Gauss-Newton step.
    // Its place will be dynamically set to each member of the mCameraPositions
    Camera *mCamera;
    // Location and direction for each camera
    CameraPositions mCameraPositions;
    // Physical aperture, centred on the mirror frame origin. Rays hitting outside it are rejected.
    double  mRadius      = std::numeric_limits<double>::quiet_NaN();
    // Only data inside this radius was fitted, the surface is trusted only here. NaN without spline.
    double  mValidRadius = std::numeric_limits<double>::quiet_NaN();
    // Height z over the x-y plane of the mirror frame. Empty, without basis and coefficients, until read or fitted.
    gismo::gsTHBSpline<cDimension> mSurface;

public:
    // aNode is the fit node of the measured mirror, or the thbSpline node of the reference. The radius is required,
    // the spline is optional, without it the mirror has no surface until fit().
    MirrorThbs(YAML::Node const& aNode, Noise const& aNoise, Display& aDisplay);
    virtual ~MirrorThbs() = default;

    bool hasSurface() const { return mSurface.coefs().size() > 0; }

    double getRadius() const { return mRadius; }

    // aCount points on the edge of the aperture, in world coordinates, at the angles 2π·i / aCount from the mirror
    // frame's X axis toward its Y axis. On the surface, if the mirror has one covering the whole edge, else in the x-y
    // plane of the mirror frame, which lacks the sag of a curved mirror.
    Locations3d getRim(uint32_t const aCount) const;

    void setCameraPositions(CameraPositions const& aCameraPositions) { mCameraPositions = aCameraPositions; }
    void setCamera(Camera * const aCamera) { mCamera = aCamera; }

    // Where each ray of aRaysInMirrorSpace lands on the simulated display after the mirror, see Mirror::reflect() and
    // DisplaySimulated::getScreenHits(). std::logic_error if the mirror has no surface or the display isn't simulated.
    ScreenHits  reflectLight(Rays const& aRaysInMirrorSpace) const override;
    // Where each ray of aRaysInMirrorSpace meets the screen after the mirror, by Display::getLocations(), see
    // Mirror::traceToLocations(). NaN for a ray that misses the mirror. std::logic_error if the mirror has no surface.
    Locations2d reflectLocations(Rays const& aRaysInMirrorSpace) const override;

    // Writes what the constructor reads: the radius, and the spline if there is one, as the knots and
    // degrees of level 0, the refined boxes and the coefficients. The boxes rebuild the same basis with the same
    // coefficient order, but they are not necessarily the boxes read: for each level from 1 up, they cover the
    // region refined to at least that level, merged into rectangles. So a spline is always written the same way.
    void exportEntries(YAML::Emitter& aEmitter) const override;

    // Calls getEstimatedPixelLocations for both cameras in each Gauss-Newton step
    // This is also the place for the stereo depth search in rough-algorithm-plan
    // Returns σ²(JᵀJ)⁻¹
    cv::Mat     fit(StereoPixelLocations const& aSeenLocations);

private:
    // The spline as Mirror::reflect() takes it. Its height bound is the coefficients' range, because the truncated
    // basis is non-negative and sums to 1. std::logic_error if the mirror has no surface.
    Surface getTraceSurface() const;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_MIRRORTHBS_H
