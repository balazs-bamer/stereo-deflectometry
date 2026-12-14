#ifndef DEFLECTOMETRY_DISPLAY_H
#define DEFLECTOMETRY_DISPLAY_H

#include "yamlHelpers.h"
#include "mathUtil.h"
#include "Device.h"
#include "Noise.h"
#include "Types.h"

#include <opencv2/core/mat.hpp>


namespace deflectometry {

// The world coordinate system is tied to the display,
// with +x right, +y down and +z into the screen, away from the viewer.
// The origin is at the middle of the screen. This is a right-handed frame (x × y = z).
class Display : public Device {
protected:
    static constexpr char csYamlKeySimulated[]        = "simulated";
    static constexpr char csYamlKeySurfaceDeviation[] = "surfaceDeviation";
    static constexpr char csYamlKeyTransferFunction[] = "transferFunction";
    static constexpr char csYamlKeyLuminanceFalloff[] = "luminanceFalloff";

    Noise const&  mNoise;
    // These are applied on the seen values to compensate the defects, except for the surface deviation.
    // This surface is tested for hit instead of the imagined ideal plane during ray backtracing.
    PolynomApprox mCorrectingSurfaceDeviation{ {0.0}, {
        PolynomApprox::Var({0.0}, 0u),
        PolynomApprox::Var({0.0}, 0u)}};
    // These have no use here. TODO find out how to take them into camera. The problem is that it
    // mostly sees them via the mirror. Taking them there would only be feasible in a late stage
    // of the surface reconstruction, when the mirror is accurate enough to use it for backtracing
    // and applying the correcting functions on the image seen by the camera.
    PolynomApprox mCorrectingTransferFunction{ {0.0, 1.0}, {PolynomApprox::Var({0.0, 1.0}, 1u)}};
    PolynomApprox mCorrectingLuminanceFalloff{ {0.0, 1.0}, {PolynomApprox::Var({0.0, 1.0}, 1u)}};

    // What an ideal display shows: the intended relative luminance 0..1 of each pixel, CV_64FC1, mHeight rows and mWidth
    // columns.
    cv::Mat       mContent;

public:
    Display(YAML::Node const& aNode, Noise const& aNoise);
    virtual ~Display() = default;

    Display(Display&&) = delete;
    Display(const Display&) = delete;
    void operator=(Display&&) = delete;
    void operator=(const Display&) = delete;

    void exportEntries(YAML::Emitter& aEmitter) const override;

    cv::Mat const& getContent() const { return mContent; }

    virtual Locations2d getLocations(Rays const& aRaysInWorldSpace) const = 0;

    // Renders 0.5 + 0.5 cos(2π aFrequency u / size + aPhase) into mContent. The phase changes along x if aWaveAlongX
    // (vertical stripes), else along y. u is the position in pixels from the left (top) edge.
    // aPhase is in radians. Used for camera calibration and for phase measuring.
    virtual void        renderFringes(double const aFrequency, double const aPhase, bool const aWaveAlongX);
    virtual void        renderCameraCalibrationSpot(double const aWorldX, double const aWorldY, double const aRadius) = 0;
    // TODO consider a rectangular point array pattern.
    virtual void        renderGammaCalibrationPattern() = 0;
    virtual void        renderLuminanceFalloffCalibrationPattern() = 0;
    virtual void        renderSurfaceDeviationCalibrationPattern() = 0;

protected:
    // The simulated node, read by DisplayFit, and the calibration node hold the same functions, read and written by
    // these.
    static void readFunctions(YAML::Node const& aNode, PolynomApprox& aSurfaceDeviation,
                              PolynomApprox& aTransferFunction, PolynomApprox& aLuminanceFalloff);
    static void exportFunctions(YAML::Emitter& aEmitter, PolynomApprox const& aSurfaceDeviation,
                                PolynomApprox const& aTransferFunction, PolynomApprox const& aLuminanceFalloff);
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DISPLAY_H
