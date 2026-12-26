#ifndef DEFLECTOMETRY_DISPLAY_H
#define DEFLECTOMETRY_DISPLAY_H

#include "util/yamlHelpers.h"
#include "util/mathUtil.h"
#include "Device.h"
#include "Noise.h"
#include "Types.h"

#include <opencv2/core/mat.hpp>


namespace deflectometry {

// Display signal path:
// apply cover glass thickness shift and on incoming ray
// get the appropriate pixel from mContent
// apply mCorrectingTransferFunction (pre-compensation)
// quantization to mBitDepth (simulation) or *=(2^mBitDepth-1) (real)
// apply mSimulatedTransferFunction !only in simulation!
// add mBlackLevel                  !only in simulation!
// *= mSimulatedLuminanceFalloff    !only in simulation!
// The result is the luminance relative to white, which is mWhiteLuminance in cd/m².

// The world coordinate system is tied to the display,
// with +x right, +y down and +z into the screen, away from the viewer.
// The origin is at the middle of the screen. This is a right-handed frame (x × y = z).
class Display : public Device {
protected:
    static constexpr char csYamlKeySimulated[]        = "simulated";
    static constexpr char csYamlKeyCoverThickness[]   = "coverThickness";
    static constexpr char csYamlKeySurfaceDeviation[] = "surfaceDeviation";
    static constexpr char csYamlKeyTransferFunction[] = "transferFunction";
    static constexpr char csYamlKeyLuminanceFalloff[] = "luminanceFalloff";
    static constexpr char csYamlKeyContrast[]         = "contrast";
    static constexpr char csYamlKeyBrightness[]       = "brightness";
    static constexpr char csYamlKeyWhiteLuminance[]   = "whiteLuminance";
    static constexpr char csYamlKeySettleTime[]       = "settleTime";

    Noise const&  mNoise;
    // The monitor's own menu settings, in its own arbitrary scale (DDC/CI VCP 0x12 and 0x10). The calibration is valid
    // only with these. Only documentation.
    double        mContrast   = 0.;
    double        mBrightness = 0.;
    // The luminance of full white in cd/m², at mContrast and mBrightness. The simulated camera takes its light from it,
    // for real it is documentation, and the camera's responsivity is derived with it.
    double        mWhiteLuminance = 0.;
    // The time in seconds from changing the displayed image to the start of the capture: the buffer swap, the monitor's
    // input lag and the liquid crystal's response. Only the real display waits, in simulation only documentation.
    double        mSettleTime = 0.;
    // The thickness in mm of the glass over the emitting layer, of refractive index 1.5. Its refraction moves the pixel
    // an oblique ray sees sideways.
    double        mCalibratedCoverThickness = 0.;
    // This surface is tested for hit instead of the imagined ideal plane during ray backtracing.
    // Variables and result in world coordinates X, Y | Z
    PolynomApprox mCalibratedSurfaceDeviation{ {0.0}, {
        PolynomApprox::Var({0.0}, 0u),
        PolynomApprox::Var({0.0}, 0u)}};
    // This is applied just before rendering.
    // input and output is [0 : 1]
    PolynomApprox mCorrectingTransferFunction{ {0.0, 1.0}, {PolynomApprox::Var({0.0, 1.0}, 1u)}};
    // Perhaps not interesting. PSCP is not sensitive to luminance falloff.
    // input is the incidence [0 : pi/2], output is a factor in [0 : 1]
    PolynomApprox mCorrectingLuminanceFalloff{ {1.0}, {PolynomApprox::Var({0.0}, 1u)}};

    DisplayContent mContent;

public:
    // aWavelength: see Device.
    Display(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise);
    virtual ~Display() = default;

    Display(Display&&) = delete;
    Display(const Display&) = delete;
    void operator=(Display&&) = delete;
    void operator=(const Display&) = delete;

    void exportEntries(YAML::Emitter& aEmitter) const override;

    cv::Mat const& getContent()        const { return mContent.mData; }
    ContentColor   getContentColor()   const { return mContent.mColor; }
    double         getSettleTime()     const { return mSettleTime; }
    double         getWhiteLuminance() const { return mWhiteLuminance; }

    virtual Locations2d getLocations(Rays const& aRaysInWorldSpace) const = 0;

    // Renders 0.5 + 0.5 cos(2π aFrequency u / size + aPhase) into mContent. The phase changes along x if aWaveAlongX
    // (vertical stripes), else along y. u is the position in pixels from the left (top) edge.
    // aPhase is in radians. Used for camera calibration and for phase measuring. Shown in green.
    virtual void        renderFringes(double const aFrequency, double const aPhase, bool const aWaveAlongX);
    // Copies aContent, rendered elsewhere, renderAimingPattern() for example, into mContent, so later renders don't
    // change the caller's matrix. Throws std::invalid_argument unless aContent.mData is CV_64FC1 of the resolution.
    void                setContent(DisplayContent const& aContent);
    virtual void        renderCameraCalibrationSpot(double const aWorldX, double const aWorldY, double const aRadius) = 0;
    // TODO consider a rectangular point array pattern.
    virtual void        renderGammaCalibrationPattern() = 0;
    virtual void        renderLuminanceFalloffCalibrationPattern() = 0;
    virtual void        renderSurfaceDeviationCalibrationPattern() = 0;

protected:
    // The simulated node, read by DisplayFit, and the calibration node hold the same model: the cover thickness and the
    // three functions, read and written by these. The calibration node also has the date, the simulated one the black
    // level.
    static void readModel(YAML::Node const& aNode, double& aCoverThickness, PolynomApprox& aSurfaceDeviation,
                          PolynomApprox& aTransferFunction, PolynomApprox& aLuminanceFalloff);
    static void exportModel(YAML::Emitter& aEmitter, double const aCoverThickness, PolynomApprox const& aSurfaceDeviation,
                            PolynomApprox const& aTransferFunction, PolynomApprox const& aLuminanceFalloff);
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DISPLAY_H
