#ifndef DEFLECTOMETRY_MIRRORTHBS_H
#define DEFLECTOMETRY_MIRRORTHBS_H

#include "Mirror.h"
#include "yamlHelpers.h"
#include "gsHSplines/gsTHBSpline.h"

#include <limits>


namespace deflectometry {

class MirrorThbs final : public Mirror {
private:
    static constexpr char  cYamlKeyRadius[]       = "radius";
    static constexpr char  cYamlKeyThbSpline[]    = "thbSpline";
    static constexpr char  cYamlKeyValidRadius[]  = "validRadius";
    static constexpr char  cYamlKeyDegree[]       = "degree";
    static constexpr char  cYamlKeyKnots[]        = "knots";
    static constexpr char  cYamlKeyRefinedBoxes[] = "refinedBoxes";
    static constexpr char  cYamlKeyCoefficients[] = "coefficients";
    static constexpr char  cYamlKeyFit[]          = "fit";
    static constexpr short cDimension            = 2;

    Cameras mCameras;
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

    void setCameras(Cameras aCameras) { mCameras = aCameras; }

    Values      reflectLight(Rays const& aRaysInMirrorSpace) const override;
    Locations2d reflectLocations(Rays const& aRaysInMirrorSpace) const override;

    // Calls getEstimatedPixelLocations for both cameras in each Gauss-Newton step
    // This is also the place for the stereo depth search in rough-algorithm-plan
    // Returns σ²(JᵀJ)⁻¹
    cv::Mat     fit(StereoPixelLocations const& aSeenLocations);

private:
    void readFit(YAML::Node const& aNodeFit);
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_MIRRORTHBS_H
