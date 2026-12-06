#ifndef DEFLECTOMETRY_CAMERASIMULATED_H
#define DEFLECTOMETRY_CAMERASIMULATED_H

#include "Camera.h"


namespace deflectometry {

class CameraSimulated : public Camera {
public:
    CameraSimulated(YAML::Node const& aNode, Mirror& aMirror, Display& aDisplay)
        : Camera(aNode, aMirror, aDisplay) {}

    cv::Mat        capture() override;
    PixelLocations getEstimatedPixelLocations() const override;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_CAMERASIMULATED_H
