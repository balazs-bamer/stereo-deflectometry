#ifndef DEFLECTOMETRY_CAMERASIMULATEDLENSCONFIG_H
#define DEFLECTOMETRY_CAMERASIMULATEDLENSCONFIG_H

#include "Camera.h"


namespace deflectometry {

class CameraSimulatedLensConfig : public Camera {
public:
    CameraSimulatedLensConfig(YAML::Node const& aNode, Mirror& aMirror, Display& aDisplay)
        : Camera(aNode, aMirror, aDisplay) {}

    cv::Mat        capture() override;
    PixelLocations getEstimatedPixelLocations() const override;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_CAMERASIMULATEDLENSCONFIG_H
