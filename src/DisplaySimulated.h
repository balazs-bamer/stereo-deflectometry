#ifndef DEFLECTOMETRY_DISPLAYSIMULATED_H
#define DEFLECTOMETRY_DISPLAYSIMULATED_H

#include "Display.h"


namespace deflectometry {

class DisplaySimulated : public Display {
public:
    DisplaySimulated(YAML::Node const& aNode, Noise const& aNoise) : Display(aNode, aNoise) {}

    Values      getPixels(Rays const& aRaysInWorldSpace) const override;
    Locations2d getLocations(Rays const& aRaysInWorldSpace) const override;
    void        renderFringes(double const aFrequency, double const aPhase, bool const aAlongX) override;
    void        renderCameraCalibrationSpot(double const aWorldX, double const aWorldY, double const aRadius) override;
    void        renderGammaCalibrationPattern() override;
    void        renderLuminanceFalloffCalibrationPattern() override;
    void        renderSurfaceDeviationCalibrationPattern() override;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DISPLAYSIMULATED_H
