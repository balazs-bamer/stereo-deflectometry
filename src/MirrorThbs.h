#ifndef DEFLECTOMETRY_MIRRORTHBS_H
#define DEFLECTOMETRY_MIRRORTHBS_H

#include "Mirror.h"
#include "gsHSplines/gsTHBSpline.h"


namespace deflectometry {

class MirrorThbs final : public Mirror {
private:
    Cameras mCameras;

public:
    explicit MirrorThbs(Display &aDisplay) : Mirror(aDisplay) {}

    void setCameras(Cameras aCameras) { mCameras = aCameras; }

    Values      reflectLight(Rays const& aRaysInMirrorSpace) const override;
    Locations2d reflectLocations(Rays const& aRaysInMirrorSpace) const override;

    // Calls getEstimatedPixelLocations for both cameras in each Gauss-Newton step
    // This is also the place for the stereo depth search in rough-algorithm-plan
    // Returns σ²(JᵀJ)⁻¹
    cv::Mat     fit(StereoPixelLocations const& aSeenLocations);
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_MIRRORTHBS_H
