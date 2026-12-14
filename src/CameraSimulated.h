#ifndef DEFLECTOMETRY_CAMERASIMULATED_H
#define DEFLECTOMETRY_CAMERASIMULATED_H

#include "Camera.h"


namespace deflectometry {

class CameraSimulated : public Camera {
public:
    CameraSimulated(YAML::Node const& aNode, Noise const& aNoise, Mirror& aMirrorRef, MirrorThbs& aMirrorFit, Display& aDisplay)
        : Camera(aNode, aNoise, aMirrorRef, aMirrorFit, aDisplay) {}
    virtual ~CameraSimulated() = default;

    cv::Mat        capture() override { return {}; } // TODO
    PixelLocations getEstimatedPixelLocations() const override { return {}; } // TODO
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_CAMERASIMULATED_H
