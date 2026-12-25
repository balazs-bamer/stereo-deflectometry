#ifndef DEFLECTOMETRY_DISPLAY_H
#define DEFLECTOMETRY_DISPLAY_H

#include "yamlHelpers.h"
#include "mathUtil.h"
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
public:
    // The colour mContent is shown in: the aiming pattern in white, everything measured or calibrated in green, the
    // channel both use.
    enum class ContentColor { White, Green };

    // The layout of the aiming pattern, in mm on the screen, see renderAimingPattern().
    static constexpr double csAimingGridStep    = 50.;  // between the grid lines, which start at the screen centre
    static constexpr double csAimingLineWidth   = 2.5;  // of the grid lines, the two axes are twice as wide
    static constexpr double csAimingMarkerSize  = 28.;  // the side of an ArUco marker, its black border included
    static constexpr double csAimingLabelHeight = 8.;   // of the digits of the cell labels and the ruler
    static constexpr double csAimingRulerHeight = 40.;  // of the ruler band along the bottom edge
    // Cells up to this many grid steps from the centre get a marker, so DICT_4X4_1000 has enough ids for them.
    static constexpr int    csAimingCellRange   = 15;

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

    // What an ideal display shows: the intended relative luminance [0 : 1] of each pixel, CV_64FC1, mHeight rows and mWidth
    // columns.
    cv::Mat       mContent;
    // The colour mContent is shown in, set by the function that rendered it.
    ContentColor  mContentColor = ContentColor::Green;

public:
    // aWavelength: see Device.
    Display(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise);
    virtual ~Display() = default;

    Display(Display&&) = delete;
    Display(const Display&) = delete;
    void operator=(Display&&) = delete;
    void operator=(const Display&) = delete;

    void exportEntries(YAML::Emitter& aEmitter) const override;

    cv::Mat const& getContent()        const { return mContent; }
    ContentColor   getContentColor()   const { return mContentColor; }
    double         getSettleTime()     const { return mSettleTime; }
    double         getWhiteLuminance() const { return mWhiteLuminance; }

    virtual Locations2d getLocations(Rays const& aRaysInWorldSpace) const = 0;

    // Renders 0.5 + 0.5 cos(2π aFrequency u / size + aPhase) into mContent. The phase changes along x if aWaveAlongX
    // (vertical stripes), else along y. u is the position in pixels from the left (top) edge.
    // aPhase is in radians. Used for camera calibration and for phase measuring. Shown in green.
    virtual void        renderFringes(double const aFrequency, double const aPhase, bool const aWaveAlongX);
    // Renders the aiming pattern into mContent, black on white, shown in white. It shows where a camera looks, in the
    // mirror and directly. The sizes are the csAiming* constants, in mm on the screen, so the pattern looks the same
    // on any display. All lengths are measured from the screen centre, the world origin:
    // - A grid of csAimingGridStep, the two axes through the centre twice as wide.
    // - In each whole cell above the ruler, an ArUco marker of DICT_4X4_1000, and under it the cell's top left corner
    //   as "x,y" in cm. The cell from x = i·csAimingGridStep and y = j·csAimingGridStep has the marker id
    //   (j + csAimingCellRange)·(2·csAimingCellRange + 1) + i + csAimingCellRange, or none beyond csAimingCellRange.
    //   In the mirror they appear flipped, so a detector needs the flipped image.
    // - In the cell right of the centre and above it, a large F instead: its mirror image can't pass for it.
    // - Along the bottom edge, which the direct calibration view band sees, a ruler: ticks every 10 mm, longer every
    //   50 and 100 mm, numbered with x in cm every 100 mm.
    void                renderAimingPattern();
    virtual void        renderCameraCalibrationSpot(double const aWorldX, double const aWorldY, double const aRadius) = 0;
    // TODO consider a rectangular point array pattern.
    virtual void        renderGammaCalibrationPattern() = 0;
    virtual void        renderLuminanceFalloffCalibrationPattern() = 0;
    virtual void        renderSurfaceDeviationCalibrationPattern() = 0;

protected:
    // Reads the required number aKey from aNode, it must be finite and non-negative.
    static double readNonNegative(YAML::Node const& aNode, char const* const aKey);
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
