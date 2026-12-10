#ifndef DEFLECTOMETRY_CAMERAREAL_H
#define DEFLECTOMETRY_CAMERAREAL_H

#include "Camera.h"


namespace deflectometry {

class CameraReal : public Camera {
protected:
    static constexpr char csYamlKeyId[] = "id";
    std::string mId;

public:
    CameraReal(YAML::Node const& aNode, Noise const& aNoise, Mirror& aMirrorRef, MirrorThbs& aMirrorFit, Display& aDisplay)
        : Camera(aNode, aNoise, aMirrorRef, aMirrorFit, aDisplay) {
            mId = YAML::requireKey(aNode, csYamlKeyId).as<std::string>();
        }

    cv::Mat        capture() override;
    PixelLocations getEstimatedPixelLocations() const override;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_CAMERAREAL_H
