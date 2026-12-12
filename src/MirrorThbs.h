#ifndef DEFLECTOMETRY_MIRRORTHBS_H
#define DEFLECTOMETRY_MIRRORTHBS_H

#include "Mirror.h"
#include "yamlHelpers.h"
#include "gsHSplines/gsTHBSpline.h"

#include <limits>


namespace deflectometry {

class MirrorThbs final : public Mirror {
private:
    static constexpr char  csYamlKeyRadius[]       = "radius";
    static constexpr char  csYamlKeyThbSpline[]    = "thbSpline";
    static constexpr char  csYamlKeyValidRadius[]  = "validRadius";
    static constexpr char  csYamlKeyDegree[]       = "degree";
    static constexpr char  csYamlKeyKnots[]        = "knots";
    static constexpr char  csYamlKeyRefinedBoxes[] = "refinedBoxes";
    static constexpr char  csYamlKeyCoefficients[] = "coefficients";
    static constexpr char  csYamlKeyFit[]          = "fit";
    static constexpr short cDimension              = 2;

    // Needs to be here, because it will be used to retrace the principal rays in every Gauss-Newton step.
    // Its place will be dynamically set to each member of the mCameraPositions
    Camera *mCamera;
    // Location and direction for each camera
    CameraPositions mCameraPositions;
    // Physical aperture, centred on the mirror frame origin. Rays hitting outside it are rejected. NaN without fit.
    double  mRadius      = std::numeric_limits<double>::quiet_NaN();
    // Only data inside this radius was fitted, the surface is trusted only here. NaN without fit.
    double  mValidRadius = std::numeric_limits<double>::quiet_NaN();
    // Height z over the x-y plane of the mirror frame. Empty, without basis and coefficients, until read or fitted.
    gismo::gsTHBSpline<cDimension> mSurface;

public:
    // aNode is the mirror node. Its fit node is optional, without it the mirror has no surface until fit().
    MirrorThbs(YAML::Node const& aNode, Noise const& aNoise, Display& aDisplay);

    bool hasSurface() const { return mSurface.coefs().size() > 0; }

    void setCameraPositions(CameraPositions const& aCameraPositions) { mCameraPositions = aCameraPositions; }
    void setCamera(Camera * const aCamera) { mCamera = aCamera; }

    Values      reflectLight(Rays const& aRaysInMirrorSpace) const override { return {}; } // TODO
    Locations2d reflectLocations(Rays const& aRaysInMirrorSpace) const override { return {}; } // TODO

    // Writes the fit node, if the constructor read one: the radius, and the spline if there is one, as the knots and
    // degrees of level 0, the refined boxes and the coefficients. The boxes rebuild the same basis with the same
    // coefficient order, but they are not necessarily the boxes read: for each level from 1 up, they cover the
    // region refined to at least that level, merged into rectangles. So a spline is always written the same way.
    void exportEntries(YAML::Emitter& aEmitter) const override;

    // Calls getEstimatedPixelLocations for both cameras in each Gauss-Newton step
    // This is also the place for the stereo depth search in rough-algorithm-plan
    // Returns σ²(JᵀJ)⁻¹
    cv::Mat     fit(StereoPixelLocations const& aSeenLocations);

private:
    void readFit(YAML::Node const& aNodeFit);
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_MIRRORTHBS_H
