#ifndef DEFLECTOMETRY_CAMERAREAL_H
#define DEFLECTOMETRY_CAMERAREAL_H

#include "Camera.h"

#include <map>
#include <string>


namespace deflectometry {

class CameraReal : public Camera {
protected:
    static constexpr char csYamlKeyPlugin[]   = "plugin";
    static constexpr char csYamlKeySettings[] = "settings";
    static constexpr char csYamlKeyId[]       = "id";

    // The itom grabber plugin of the camera, e.g. OpenCVGrabber. Not empty.
    std::string                        mPlugin;
    // Camera-specific settings that the other keys don't cover, name → value.
    std::map<std::string, std::string> mSettings;
    std::string                        mId;

public:
    CameraReal(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise, MirrorThbs& aMirrorFit,
               Display& aDisplay)
        : Camera(aNode, aWavelength, aNoise, aMirrorFit, aDisplay) {
            auto const nodePlugin = YAML::requireKey(aNode, csYamlKeyPlugin);
            mPlugin = nodePlugin.as<std::string>();
            if(mPlugin.empty()) {
                throw YAML::RepresentationException(nodePlugin.Mark(), "Camera: plugin must not be empty");
            }
            else {} // nothing to do
            auto const nodeSettings = YAML::requireKey(aNode, csYamlKeySettings);
            if(!nodeSettings.IsMap()) {
                throw YAML::RepresentationException(nodeSettings.Mark(), "Camera: settings must be a map, {} if empty");
            }
            else {} // nothing to do
            for(auto const& entry : nodeSettings) {
                if(!entry.first.IsScalar()) {
                    throw YAML::RepresentationException(entry.first.Mark(), "Camera: a settings name must be a string");
                }
                else if(!entry.second.IsScalar()) {
                    throw YAML::RepresentationException(entry.second.Mark(), "Camera: a settings value must be a string");
                }
                else {} // nothing to do
                mSettings.emplace(entry.first.Scalar(), entry.second.Scalar());  // yaml-cpp rejects a name given twice
            }
            mId = YAML::requireKey(aNode, csYamlKeyId).as<std::string>();
            if(aNode.contains(csYamlKeySimulated)) {
                throw YAML::RepresentationException(aNode[csYamlKeySimulated].Mark(), "Camera: simulated is only permitted in simulation");
            }
            else {} // nothing to do
        }
    virtual ~CameraReal() = default;

    std::string const&                        getPlugin()   const { return mPlugin; }
    std::map<std::string, std::string> const& getSettings() const { return mSettings; }
    std::string const&                        getId()       const { return mId; }

    void exportEntries(YAML::Emitter& aEmitter) const override {
        Camera::exportEntries(aEmitter);
        aEmitter << YAML::Key << csYamlKeyPlugin   << YAML::Value << mPlugin
                 << YAML::Key << csYamlKeySettings << YAML::Value;
        if(mSettings.empty()) {
            aEmitter << YAML::Flow;  // settings: {}, the block style would put the {} on a line of its own
        }
        else {} // nothing to do
        aEmitter << YAML::BeginMap;
        for(auto const& [name, value] : mSettings) {
            aEmitter << YAML::Key << name << YAML::Value << value;
        }
        aEmitter << YAML::EndMap;
        aEmitter << YAML::Key << csYamlKeyId << YAML::Value << mId;
    }

    cv::Mat        capture(CaptureMode const aMode) override { return {}; } // TODO
    PixelLocations getEstimatedPixelLocations() const override { return {}; } // TODO
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_CAMERAREAL_H
