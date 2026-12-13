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
    static constexpr char csYamlKeySimulated[]        = "simulated";  // read by DisplayFit, only in simulation
    static constexpr char csYamlKeySurfaceDeviation[] = "surfaceDeviation";
    static constexpr char csYamlKeyGammaCorrection[]  = "gammaCorrection";
    static constexpr char csYamlKeyLuminanceFalloff[] = "luminanceFalloff";

    Noise const&  mNoise;
    // Applied on the seen values to compensate the defects, from the calibration node. mCalibrated tells if it was
    // read. The defects to simulate are in DisplayFit.
    PolynomApprox mCorrectingSurfaceDeviation;
    PolynomApprox mCorrectingGammaCorrection;
    PolynomApprox mCorrectingLuminanceFalloff;

    // What the display shows: the intended relative luminance 0..1 of each pixel, CV_64FC1, mHeight rows and mWidth
    // columns. Gamma pre-compensation and quantization belong to the code that puts it on the real screen.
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

    virtual Values      getPixels(Rays const& aRaysInWorldSpace) const = 0;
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
                              PolynomApprox& aGammaCorrection, PolynomApprox& aLuminanceFalloff);
    static void exportFunctions(YAML::Emitter& aEmitter, PolynomApprox const& aSurfaceDeviation,
                                PolynomApprox const& aGammaCorrection, PolynomApprox const& aLuminanceFalloff);
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DISPLAY_H
