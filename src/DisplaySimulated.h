#ifndef DEFLECTOMETRY_DISPLAYSIMULATED_H
#define DEFLECTOMETRY_DISPLAYSIMULATED_H

#include "Display.h"


namespace deflectometry {

class DisplaySimulated : public Display {
protected:
    static constexpr char csYamlKeyBlackLevel[] = "blackLevel";

    // The defects to simulate, all ideal by default.
    // This will be the screen surface to test the hit against.
    // Variables and result in world coordinates X, Y | Z
    PolynomApprox mSimulatedSurfaceDeviation{ {0.0}, {
        PolynomApprox::Var({0.0}, 0u),
        PolynomApprox::Var({0.0}, 0u)}};
    // These 2 will be applied in getPixels() on mContent
    // input and output is [0 : 1]
    PolynomApprox mSimulatedTransferFunction{ {0.0, 1.0}, {PolynomApprox::Var({0.0, 1.0}, 1u)}};
    // input is the incidence [0 : pi/2], output is a factor in [0 : 1]
    PolynomApprox mSimulatedLuminanceFalloff{ {1.0}, {PolynomApprox::Var({0.0}, 0u)}};
    // Added to the output of mSimulatedTransferFunction, relative to display white: 1 / contrast ratio, in [0 : 1).
    double        mBlackLevel = 0.;
    // The glass over the emitting layer, as in Display::mCalibratedCoverThickness.
    double        mSimulatedCoverThickness = 0.;
    bool          mSimulatedRead = false;

public:
    // Without the calibration code the calibration node is required, because nothing could calibrate the display, so
    // the simulation reconstructs with the given one.
    DisplaySimulated(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise);
    virtual ~DisplaySimulated() = default;

    // The luminance relative to white at normal incidence for aCode, the code over full scale in [0 : 1]:
    // mSimulatedTransferFunction plus mBlackLevel. The luminance falloff only lowers it.
    double      getSimulatedLuminance(double const aCode) const {
        return mSimulatedTransferFunction.eval(aCode) + mBlackLevel;
    }
    Values      getPixels(Rays const& aRaysInWorldSpace) const { return {}; } // TODO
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
