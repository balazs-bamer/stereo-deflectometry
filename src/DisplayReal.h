#ifndef DEFLECTOMETRY_DISPLAYREAL_H
#define DEFLECTOMETRY_DISPLAYREAL_H

#include "Display.h"


namespace deflectometry {

class DisplayReal : public Display {
public:
    DisplayReal(YAML::Node const& aNode, Noise const& aNoise) : Display(aNode, aNoise) {
        if(aNode.contains(csYamlKeySimulated)) {
            throw YAML::RepresentationException(aNode[csYamlKeySimulated].Mark(), "Display: simulated is only permitted in simulation");
        }
        else {} // nothing to do
    }
    virtual ~DisplayReal() = default;

    Values      getPixels(Rays const& aRaysInWorldSpace) const override { return {}; } // TODO
    Locations2d getLocations(Rays const& aRaysInWorldSpace) const override { return {}; } // TODO
    void        renderFringes(double const aFrequency, double const aPhase, bool const aWaveAlongX) override {
        Display::renderFringes(aFrequency, aPhase, aWaveAlongX);
        // TODO show mContent on the screen
    }
    void        renderCameraCalibrationSpot(double const aWorldX, double const aWorldY, double const aRadius) override {} // TODO
    void        renderGammaCalibrationPattern() override {} // TODO
    void        renderLuminanceFalloffCalibrationPattern() override {} // TODO
    void        renderSurfaceDeviationCalibrationPattern() override {} // TODO
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DISPLAYREAL_H
