#ifndef DEFLECTOMETRY_DISPLAYSIMULATED_H
#define DEFLECTOMETRY_DISPLAYSIMULATED_H

#include "Display.h"


namespace deflectometry {

class DisplaySimulated : public Display {
protected:
    static constexpr char csYamlKeyBlackLevel[] = "blackLevel";
    // The cover glass's refractive index, as everywhere for coverThickness.
    static constexpr double   csCoverGlassIndex      = 1.5;
    // getScreenHits() meets the surface by fixed-point iteration along the ray: the step in mm that ends it, and the most
    // iterations, after which the ray misses.
    static constexpr double   csHitTolerance         = 1e-9;
    static constexpr uint32_t csHitIterationsMax     = 50u;

    // The defects to simulate, all ideal by default.
    // The emitting layer, the screen surface the rays hit, z = deviation(x, y).
    // Variables and result in world coordinates X, Y | Z
    PolynomApprox mSimulatedSurfaceDeviation{ {0.0}, {
        PolynomApprox::Var({0.0}, 0u),
        PolynomApprox::Var({0.0}, 0u)}};
    // Turns mContent into luminance, see getSimulatedLuminance().
    // input and output is [0 : 1]
    PolynomApprox mSimulatedTransferFunction{ {0.0, 1.0}, {PolynomApprox::Var({0.0, 1.0}, 1u)}};
    // getScreenHits() gives it for each ray.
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
    // Where each ray of aRaysInWorldSpace meets the emitting layer: the pixel of mContent it sees, and the luminance
    // falloff at its viewing angle, see ScreenHits. Every ray needs its own origin, so mOrigins must have as many
    // columns as mDirections, else std::invalid_argument. mStartCount isn't read. The directions are unit vectors.
    // - The layer is z = mSimulatedSurfaceDeviation(x, y). With a cover glass, a ray first meets the glass's top,
    //   mSimulatedCoverThickness nearer the viewer, and refracts there into the glass, of index csCoverGlassIndex.
    // - The falloff takes the viewing angle in radians: the angle in air between the ray and the surface normal.
    // - Pixel column c covers x in [(c − width / 2) · pixelSize : (c + 1 − width / 2) · pixelSize), rows likewise.
    // - A ray misses if it doesn't travel into the screen (+z), meets the layer outside the panel or behind its
    //   origin, or the iteration doesn't converge, which only a ray grazing a steep deviation can cause.
    // Thread safe. It reads neither mContent nor anything a render changes.
    ScreenHits  getScreenHits(Rays const& aRaysInWorldSpace) const;
    Locations2d getLocations(Rays const& aRaysInWorldSpace) const override { return {}; } // TODO
    void        renderCameraCalibrationSpot(double const aWorldX, double const aWorldY, double const aRadius) override {} // TODO
    void        renderGammaCalibrationPattern() override {} // TODO
    void        renderLuminanceFalloffCalibrationPattern() override {} // TODO
    void        renderSurfaceDeviationCalibrationPattern() override {} // TODO

    // Adds the simulated node, as read, to what the display writes.
    void exportEntries(YAML::Emitter& aEmitter) const override;

private:
    // Scratch for PolynomApprox, one per getScreenHits() call, so it allocates once.
    struct Scratch {
        std::vector<double> mVariables = std::vector<double>(2u);  // x, y
        std::vector<double> mGradient  = std::vector<double>(2u);
    };

    // Where aOrigin + s · aDirection meets z = deviation(x, y) + aOffset: s. The iteration starts on the plane
    // z = aOffset. NaN if aDirection doesn't point into the screen, the surface is behind aOrigin, or it doesn't
    // converge.
    double          intersect(Eigen::Vector3d const& aOrigin, Eigen::Vector3d const& aDirection, double const aOffset,
                              Scratch& aScratch) const;
    // The unit normal of the layer at (aX, aY), pointing into the screen, from the deviation's gradient.
    Eigen::Vector3d getNormal(double const aX, double const aY, Scratch& aScratch) const;
    // What getScreenHits() gives for one ray. False if the ray misses, then aPixel and aFalloff are left alone.
    bool            trace(Eigen::Vector3d const& aOrigin, Eigen::Vector3d const& aDirection, Scratch& aScratch,
                          int32_t& aPixel, float& aFalloff) const;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DISPLAYSIMULATED_H
