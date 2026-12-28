#ifndef DEFLECTOMETRY_CAMERA_H
#define DEFLECTOMETRY_CAMERA_H

#include "util/yamlHelpers.h"
#include "util/mathUtil.h"
#include "util/CoordinateTransform.h"
#include "Device.h"
#include "MirrorThbs.h"
#include "Display.h"
#include "Noise.h"
#include "Types.h"
#include "util/LinearAlgebra.h"

#include <opencv2/core/mat.hpp>

#include <limits>


namespace deflectometry {

// Camera signal path, relative to display white up to the electrons:
// Simulation: Sample the whole entrance pupil, with added jitter to the conjugate
// point (PSF below), reject everything outside the two vignetting curves.
// += mAmbient                                       !only in simulation!
// *= cos⁴ of the calibrated ray's angle to the axis !only in simulation!
// *= getWhiteElectronRate() · mExposure: electrons  !only in simulation!
//    the rate is π/4 · whiteLuminance · lensTransmission / fStop² · responsivity, see CameraSimulated
// add shot noise: Poisson, variance = electrons     !only in simulation!
// *= mGainFactor / mFullWell: full scale is 1       !only in simulation!
// clip at 1                                         !only in simulation!
// apply mSimulatedTransferFunction                  !only in simulation!
// quantize to mBitDepth                             !only in simulation!
// norm the camera range into [0 : 1]                !only in real!
// apply mCorrectingTransferFunction: linear signal, full scale is 1

// OpenCVGrabber and V2L2:
// With Z along the optical axis pointing out of the sensor toward the scene:
// +X points to the right in the image, the direction of increasing column index
// (mat.at<T>(row, col), the second index).
// +Y points down in the image, the direction of increasing row index (the first index).
// This is a right-handed frame (X × Y = Z) and it is the standard OpenCV pinhole convention.
// On the physical sensor the axes are rotated 180°. The result above uses the virtual image
// plane in front of the pinhole.
// V4L2 built-in quirk table, LIBV4LCONTROL_FLAGS, Emulated "Horizontal Flip"/"Vertical Flip" controls
// or the driver's own flip controls can change the above behaviour.
class Camera : public Device {
public:
    enum class CaptureMode : uint32_t {
        cRealistic = 0u,
        cFast      = 1u
    };

protected:
    static constexpr char csYamlKeyDcvb[]                = "directCalibrationViewBand";
    static constexpr char csYamlKeyFstop[]               = "fStop";
    static constexpr char csYamlKeyFocalLength[]         = "focalLength";
    static constexpr char csYamlKeyExposure[]            = "exposure";
    static constexpr char csYamlKeyGain[]                = "gain";
    static constexpr char csYamlKeyFullWell[]            = "fullWell";
    static constexpr char csYamlKeyQuantumEfficiency[]   = "quantumEfficiency";
    static constexpr char csYamlKeySimulated[]           = "simulated";  // read by CameraSimulated
    static constexpr char csYamlKeyTransferFunction[]    = "transferFunction";
    static constexpr char csYamlKeyVignetting[]          = "vignetting";
    static constexpr char csYamlKeyOuter[]               = "outer";
    static constexpr char csYamlKeyInner[]               = "inner";
    static constexpr char csYamlKeyEntrancePupilX[]      = "entrancePupilX";
    static constexpr char csYamlKeyEntrancePupilY[]      = "entrancePupilY";
    static constexpr char csYamlKeyConjugatePointX[]     = "conjugatePointX";
    static constexpr char csYamlKeyConjugatePointY[]     = "conjugatePointY";
    static constexpr char csYamlKeyConjugatePointZ[]     = "conjugatePointZ";
    static constexpr char csYamlKeySpread[]              = "spread";
    static constexpr char csYamlKeyMiddle[]              = "middle";
    static constexpr char csYamlKeyLongEdge[]            = "longEdge";
    // The Gaussian fitted to the Airy pattern has σ = 0.21·λ / NA = 0.42·λ·N.
    static constexpr double csAirySigmaFactor            = 0.42;

    Noise const&             mNoise;
    MirrorThbs&              mMirrorFit;
    Display&                 mDisplay;
    // ratio of upper band of CCD with definitely no view of the mirror.
    double                   mDirectCalibrationViewBand = 0.3;
    // The f-stop set on the lens for the calibration and the experiment:
    double                   mFstop = std::numeric_limits<double>::quiet_NaN();
    // The lens's effective focal length in mm, the optional focalLength key, 0 if unknown. Real: typed in from the
    // lens's datasheet, so an uncalibrated camera can be aimed. Simulation with the calibration code and a lens:
    // traced by goptical at mWavelength, see CameraSimulated, in place of the read one. Written back if known.
    double                   mFocalLength = 0.;
    // Only simulation uses these four, for real they are only documentation.
    // The exposure time in seconds.
    double                   mExposure;
    // The analog gain in dB, 20·log10 of the amplification before the ADC. 0 is the camera's base gain.
    // Negative values are rejected, because the full well is defined at 0 dB.
    double                   mGainDb;
    double                   mGainFactor;
    // The electrons at the digital full scale at 0 dB gain (EMVA 1288 saturation capacity), it sets the shot noise.
    // At mGainFactor the full scale is reached at mFullWell / mGainFactor electrons.
    double                   mFullWell;
    // Electrons per photon at the effective wavelength mWavelength, in (0 : 1], from the sensor's QE curve. It stands
    // for the average over the display white. Only simulation uses it, for the responsivity when the simulated node
    // lacks it, see CameraSimulated.
    double                   mQuantumEfficiency;
    // The origin of the camera frame, the camera location: the centre of the entrance pupil, as in cameraPositions,
    // simulated or real, calibrated or not. A simulated lens has its entrance pupil there, the sensor behind it.
    CoordinateTransform      mTransform2world;
    CoordinateTransform      mTransform2mirror;  // camera → mirror, derived from mTransform2world and the mirror's
    // Linearizes the camera output, applied to every frame before decoding. A nonlinear response adds harmonics to the
    // fringes like the display's gamma, but after the per-pixel scaling and the ambient light, so the display's
    // pre-compensation can't remove it. It also bends the display's transfer function measured through the camera.
    // Calibrated by stepping the exposure on a constant scene, because the collected light is proportional to it.
    // input: the camera output normed into [0 : 1], output: the linear signal, full scale is 1
    PolynomApprox            mCorrectingTransferFunction{ {0.0, 1.0}, {PolynomApprox::Var({0.0, 1.0}, 1u)}};
    // The polynomials below are valid for the actual focus and f-stop of the calibration.
    // Here the two 2-variable polynomials draw the outer and inner limit of the entrance pupil
    // with one variable the radial start on the sensor, the other variable the tangential
    // displacement along the entrance pupil.
    PolynomApprox            mVignettingOuter;
    PolynomApprox            mVignettingInner;
    // (entrancePupilX, entrancePupilY, 0), where the calibrated ray crosses the entrance pupil plane, through the
    // conjugate point (conjugatePointX, conjugatePointY, conjugatePointZ), the point imaged sharply on the pixel.
    PolynomApprox            mEntrancePupilX;
    PolynomApprox            mEntrancePupilY;
    // These are the locations of a camera pixel image in camera space
    // Location x and y on sensor are the free variables.
    PolynomApprox            mConjugatePointX;
    PolynomApprox            mConjugatePointY;
    PolynomApprox            mConjugatePointZ;
    // Both the PSF's Gaussian σ, in mm on the sensor
    // Vary the spread with the square of the distance from the centre, because astigmatism and field curvature grow that way: σ(r) = middle + (longEdge − middle)·(r / r_edge)².
    // These will be used to jitter the conjugate point during bundle raytracing
    // to simulate aberrations and diffraction. Rendering through the simulated lens uses its traced aberrations and
    // getDiffractionSpread() instead.
    double                   mSpreadMiddle   = 0.;  // blur in the middle of the image
    double                   mSpreadLongEdge = 0.;  // blur at the long edge of the image
    double                   mAmbientLight;

public:
    // aWavelength: see Device.
    Camera(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise, MirrorThbs& aMirrorFit,
           Display& aDisplay);
    virtual ~Camera() = default;

    Camera(Camera&&) = delete;
    Camera(const Camera&) = delete;
    void operator=(Camera&&) = delete;
    void operator=(const Camera&) = delete;

    void setAmbientLight(double const aAmbientLight) { mAmbientLight = aAmbientLight; }

    // The Gaussian σ of the diffraction blur on the sensor in mm, at best focus: 0.42·λ·N with N = mFstop, about 0.8 µm
    // at f/3.45 and 550 nm. Strictly N is the working f-number N·(1 + m/p), with the magnification m and the pupil
    // magnification p, a few % more at our distances, within the 5–10 % that the spread needs. A rendering through
    // the simulated lens adds it, because geometric tracing lacks it. The calibrated spread already contains it, so
    // this is its lower bound.
    double getDiffractionSpread() const { return csAirySigmaFactor * mWavelength * mFstop; }

    // The effective focal length in mm. Calibrated: derived from the calibration with the thin-lens equation
    // f = s·m / (1 + m) for the object imaged at the image centre. s = conjugatePointZ is its distance from the
    // entrance pupil plane, and the magnification m is the mean of the inverse central differences of conjugatePointX
    // over x and of conjugatePointY over y. It puts both principal planes in the entrance pupil, so it is only
    // approximate: 24.88 mm for the test files' ideal calibration of their Tessar, which traces 24.81 mm. NaN if the
    // calibration doesn't image the centre in front of the camera with a positive magnification.
    // Uncalibrated: mFocalLength, 0 if unknown.
    double getFocalLength() const;

    // The ratio of the image height, from the top, that sees the screen directly and never the mirror.
    double getDirectCalibrationViewBand() const { return mDirectCalibrationViewBand; }

    // Where the calibrated ray model images aPoint, given in camera coordinates, in continuous pixel coordinates: x
    // along the columns, y along the rows, pixel (c, r) covering [c, c + 1) × [r, r + 1). The calibration polynomials
    // take the sensor position (x, y) in mm from the image centre, x along the columns and y along the rows, which is
    // (x / pixelSize + width / 2, y / pixelSize + height / 2) in pixel coordinates. Newton's method, from the image
    // centre, finds the sensor position whose ray, from its entrance pupil crossing through its conjugate point,
    // passes through aPoint. False if the camera isn't calibrated, aPoint isn't in front of the entrance pupil plane,
    // or the iteration doesn't converge. Far outside the calibrated field the polynomials extrapolate, so a result
    // there is only rough.
    bool project(Eigen::Vector3d const& aPoint, Eigen::Vector2d& aPixel) const;

    void exportEntries(YAML::Emitter& aEmitter) const override;

    void setTransform2world(CoordinateTransform const& aTransform) {
        mTransform2world = aTransform;
        updateTransform2mirror();
    }

    void updateTransform2mirror() {
        mTransform2mirror = CoordinateTransform(mMirrorFit.getTransform2world().getBackward() * mTransform2world.getForward());
    }

    // Physical camera: grabs a frame.
    // Simulated camera: renders one from its own scene, calls MirrorRef.reflectLight() internally.
    virtual cv::Mat capture(CaptureMode const aMode = CaptureMode::cRealistic) = 0;

    // Result in world coordinates, as in 3D, but with z=0.
    // Calls MirrorFit.reflectLocations() internally.
    virtual PixelLocations getEstimatedPixelLocations() const = 0;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_CAMERA_H
