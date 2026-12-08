#ifndef DEFLECTOMETRY_CAMERASIMULATED_H
#define DEFLECTOMETRY_CAMERASIMULATED_H

#include "Camera.h"


namespace deflectometry {

class CameraSimulated : public Camera {
public:
    CameraSimulated(YAML::Node const& aNode, Noise const& aNoise, Mirror& aMirrorRef, MirrorThbs& aMirrorFit, Display& aDisplay)
        : Camera(aNode, aNoise, aMirrorRef, aMirrorFit, aDisplay) {}

    cv::Mat        capture() override;
    PixelLocations getEstimatedPixelLocations() const override;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_CAMERASIMULATED_H
