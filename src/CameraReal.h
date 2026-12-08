#ifndef DEFLECTOMETRY_CAMERAREAL_H
#define DEFLECTOMETRY_CAMERAREAL_H

#include "Camera.h"


namespace deflectometry {

class CameraReal : public Camera {
public:
    CameraReal(YAML::Node const& aNode, Noise const& aNoise, Mirror& aMirrorRef, MirrorThbs& aMirrorFit, Display& aDisplay)
        : Camera(aNode, aNoise, aMirrorRef, aMirrorFit, aDisplay) {}

    cv::Mat        capture() override;
    PixelLocations getEstimatedPixelLocations() const override;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_CAMERAREAL_H
