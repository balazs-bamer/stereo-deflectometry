#ifndef DEFLECTOMETRY_DISPLAYREAL_H
#define DEFLECTOMETRY_DISPLAYREAL_H

#include "Display.h"

#include <string>


namespace deflectometry {

// TODO turn off display light sensor
class DisplayReal : public Display {
protected:
    static constexpr char csYamlKeyMonitor[]   = "monitor";
    static constexpr char csYamlKeyModel[]     = "model";      // in the monitor node
    static constexpr char csYamlKeyConnector[] = "connector";  // in the monitor node

    // The monitor showing mContent, as the windowing system reports it: the model name from its EDID, not empty.
    std::string mMonitorModel;
    // The connector the monitor is plugged into, e.g. DP-5, to tell identical monitors apart. Its name depends on the
    // graphics driver. Empty if not given, then any connector will do.
    std::string mMonitorConnector;

public:
    DisplayReal(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise);
    virtual ~DisplayReal() = default;

    std::string const& getMonitorModel()     const { return mMonitorModel; }
    std::string const& getMonitorConnector() const { return mMonitorConnector; }

    // Adds the monitor node, the connector only if given.
    void exportEntries(YAML::Emitter& aEmitter) const override;

    Locations2d getLocations(Rays const& aRaysInWorldSpace) const override { return {}; } // TODO
    void        renderFringes(double const aFrequency, double const aPhase, bool const aWaveAlongX) override;
    void        renderCameraCalibrationSpot(double const aWorldX, double const aWorldY, double const aRadius) override {} // TODO
    void        renderGammaCalibrationPattern() override {} // TODO
    void        renderLuminanceFalloffCalibrationPattern() override {} // TODO
    void        renderSurfaceDeviationCalibrationPattern() override {} // TODO

protected:
    // Reads aNode, the value of aKey in the monitor node, which must be a text, not empty.
    static std::string readMonitorText(YAML::Node const& aNode, char const* const aKey);
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DISPLAYREAL_H
