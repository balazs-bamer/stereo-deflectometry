#ifndef DEFLECTOMETRY_DISPLAYSIMULATED_H
#define DEFLECTOMETRY_DISPLAYSIMULATED_H

#include "Display.h"


namespace deflectometry {

class DisplaySimulated : public Display {
protected:
    // The defects to simulate, from the simulated node of the display. DisplayReal rejects that node, so these are only
    // set in simulation, and only if the node is there: they have no variables otherwise.
    PolynomApprox mSimulatedSurfaceDeviation;
    PolynomApprox mSimulatedGammaCorrection;
    PolynomApprox mSimulatedLuminanceFalloff;
    bool          mSimulatedRead = false;

public:
    DisplaySimulated(YAML::Node const& aNode, Noise const& aNoise);
    virtual ~DisplaySimulated() = default;

    Values      getPixels(Rays const& aRaysInWorldSpace) const override { return {}; } // TODO
    Locations2d getLocations(Rays const& aRaysInWorldSpace) const override { return {}; } // TODO
    void        renderCameraCalibrationSpot(double const aWorldX, double const aWorldY, double const aRadius) override {} // TODO
    void        renderGammaCalibrationPattern() override {} // TODO
    void        renderLuminanceFalloffCalibrationPattern() override {} // TODO
    void        renderSurfaceDeviationCalibrationPattern() override {} // TODO
    
    // Adds the simulated node, as read, to what the display writes.
    void exportEntries(YAML::Emitter& aEmitter) const override;

};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DISPLAYSIMULATED_H
