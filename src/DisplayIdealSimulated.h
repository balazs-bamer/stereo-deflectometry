#ifndef DEFLECTOMETRY_DISPLAYIDEALSIMULATED_H
#define DEFLECTOMETRY_DISPLAYIDEALSIMULATED_H

#include "Display.h"


namespace deflectometry {

class DisplayIdealSimulated : public Display {
public:
    explicit DisplayIdealSimulated(YAML::Node const& aNode) : Display(aNode) {}

    Values      getPixels(Rays const& aRaysInWorldSpace) const override;
    Locations2d getLocations(Rays const& aRaysInWorldSpace) const override;
    void        renderFringes(double const aFrequency, double const aPhase, bool const aAlongX) override;
    void        renderCameraCalibrationSpot(double const aWorldX, double const aWorldY, double const aRadius) override;
    void        renderGammaCalibrationPattern() override;
    void        renderLuminanceFalloffCalibrationPattern() override;
    void        renderSurfaceDeviationCalibrationPattern() override;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DISPLAYIDEALSIMULATED_H
