#ifndef DEFLECTOMETRY_CAMERAREAL_H
#define DEFLECTOMETRY_CAMERAREAL_H

#include "Camera.h"


namespace deflectometry {

class CameraReal : public Camera {
public:
    CameraReal(YAML::Node const& aNode, Mirror& aMirror, Display& aDisplay)
        : Camera(aNode, aMirror, aDisplay) {}

    cv::Mat        capture() override;
    PixelLocations getEstimatedPixelLocations() const override;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_CAMERAREAL_H
