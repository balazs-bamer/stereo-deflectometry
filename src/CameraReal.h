#ifndef DEFLECTOMETRY_CAMERAREAL_H
#define DEFLECTOMETRY_CAMERAREAL_H

#include "Camera.h"


namespace deflectometry {

class CameraReal : public Camera {
protected:
    static constexpr char csYamlKeyId[] = "id";

    std::string mId;

public:
    CameraReal(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise, MirrorThbs& aMirrorFit,
               Display& aDisplay)
        : Camera(aNode, aWavelength, aNoise, aMirrorFit, aDisplay) {
            mId = YAML::requireKey(aNode, csYamlKeyId).as<std::string>();
            if(aNode.contains(csYamlKeySimulated)) {
                throw YAML::RepresentationException(aNode[csYamlKeySimulated].Mark(), "Camera: simulated is only permitted in simulation");
            }
            else {} // nothing to do
        }
    virtual ~CameraReal() = default;

    void exportEntries(YAML::Emitter& aEmitter) const override {
        Camera::exportEntries(aEmitter);
        aEmitter << YAML::Key << csYamlKeyId << YAML::Value << mId;
    }

    cv::Mat        capture() override { return {}; } // TODO
    PixelLocations getEstimatedPixelLocations() const override { return {}; } // TODO
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_CAMERAREAL_H
