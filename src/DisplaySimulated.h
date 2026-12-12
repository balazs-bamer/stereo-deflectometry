#ifndef DEFLECTOMETRY_DISPLAYSIMULATED_H
#define DEFLECTOMETRY_DISPLAYSIMULATED_H

#include "Display.h"


namespace deflectometry {

class DisplaySimulated : public Display {
public:
    DisplaySimulated(YAML::Node const& aNode, Noise const& aNoise) : Display(aNode, aNoise) {}

    Values      getPixels(Rays const& aRaysInWorldSpace) const override { return {}; } // TODO
    Locations2d getLocations(Rays const& aRaysInWorldSpace) const override { return {}; } // TODO
    void        renderFringes(double const aFrequency, double const aPhase, bool const aAlongX) override {} // TODO
    void        renderCameraCalibrationSpot(double const aWorldX, double const aWorldY, double const aRadius) override {} // TODO
    void        renderGammaCalibrationPattern() override {} // TODO
    void        renderLuminanceFalloffCalibrationPattern() override {} // TODO
    void        renderSurfaceDeviationCalibrationPattern() override {} // TODO
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DISPLAYSIMULATED_H
