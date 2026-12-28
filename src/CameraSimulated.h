#ifndef DEFLECTOMETRY_CAMERASIMULATED_H
#define DEFLECTOMETRY_CAMERASIMULATED_H

#include "Camera.h"

#include <vector>
#include <cmath>
#include <cstdint>
#include <numbers>


namespace deflectometry {

class CameraSimulated : public Camera {
public:
    // An entry of the lens node as read. CameraFit builds the goptical lens from these, and they are written back,
    // because goptical's lens doesn't tell all of it, n_d and V_d for example. Public, because CameraFit<CameraReal>
    // also names it.
    struct LensElement {
        bool   mStop        = false;
        double mRadius      = 0.;     // For the stop the actual radius at Camera::mFstop, scaled from mOpenRadius.
        double mOpenRadius  = 0.;     // stop only: the radius as read, at mOpenFstop. Written back.
        double mThickness   = 0.;
        double mRoc         = 0.;     // surfaces only, 0 for flat. Sign same as in goptical.
        bool   mHasMaterial = false;  // surfaces only, without material the environment, which is air
        double mNd          = 0.;
        double mVd          = 0.;
    };

protected:
    static constexpr char csYamlKeyPupilSamples[]      = "pupilSamples";
    static constexpr char csYamlKeyResponsivity[]      = "responsivity";
    static constexpr char csYamlKeyLensTransmission[]  = "lensTransmission";
    static constexpr char csYamlKeyLens[]              = "lens";
    static constexpr char csYamlKeyFrontFromSensor[]   = "frontFromSensor";
    static constexpr char csYamlKeyOpenFstop[]         = "openFstop";
    static constexpr char csYamlKeyStop[]              = "stop";
    static constexpr char csYamlKeyRoc[]               = "roc";
    static constexpr char csYamlKeyRadius[]            = "radius";
    static constexpr char csYamlKeyThickness[]         = "thickness";
    static constexpr char csYamlKeyMaterial[]          = "material";
    static constexpr char csYamlKeyType[]              = "type";
    static constexpr char csYamlKeyNd[]                = "n_d";
    static constexpr char csYamlKeyVd[]                = "V_d";
    static constexpr char cYamlValueAbbeVd[]           = "AbbeVd";
    // Photons per lumen of the display white, 1 / (luminous efficacy × mean photon energy): about 300 lm/W and 2.3 eV
    // for an LCD white. Only roughly, the efficacy differs by some 10 % between displays.
    static constexpr double csPhotonsPerLumen          = 9e15;
    // The rays per pixel of a realistic capture without the pupilSamples key.
    static constexpr uint32_t csPupilSamplesDefault    = 32u;
    // The most pupilSamples a file may ask for, to catch typing errors. The hit cache takes 8 bytes per ray, so 256
    // samples need about 17 GB at 8.3 MP.
    static constexpr uint32_t csPupilSamplesMax        = 256u;

    // The simulated mirror the rendered image comes from. Real runs have none.
    Mirror&                  mMirrorRef;
    // The rays per pixel of a realistic capture, sampled over the entrance pupil: the quadrature of the pixel's bundle.
    // More samples bring the rendered centroid closer to the exact one, and cost time and the hit cache's memory in
    // proportion. Optional, csPupilSamplesDefault if missing, and always written back, so a later default doesn't
    // change an old experiment.
    uint32_t                 mPupilSamples = csPupilSamplesDefault;
    // Electrons per lux·second that a pixel collects: its area × quantum efficiency × photons per lumen of the display
    // white. Measured on the real setup by photon transfer and copied in, so the simulated shot noise matches.
    // Optional, without it the pixel area × mQuantumEfficiency × csPhotonsPerLumen.
    double                   mResponsivity;
    // Whether the simulated node had the responsivity. Only then is it written back, so a derived one follows a changed
    // quantumEfficiency or pixelSize.
    bool                     mResponsivityGiven = false;
    // The lens's transmission for the display white, in (0 : 1]. The coatings decide it and the lens data lacks them,
    // so it is typed in, not traced.
    double                   mLensTransmission;
    // The camera's response to simulate, applied after clipping and before quantization, the counterpart of the
    // display's simulated transfer function. The calibration's transferFunction is meant to invert it.
    // input: the linear signal, full scale is 1, output: the camera output in [0 : 1]
    PolynomApprox            mSimulatedTransferFunction{ {0.0, 1.0}, {PolynomApprox::Var({0.0, 1.0}, 1u)}};
    // Empty if the simulated node has no lens.
    std::vector<LensElement> mLensElements;
    // With a lens: the distance of the lens's front vertex from the sensor, along the optical axis.
    // It places the lens in front of the sensor, so it sets the focus.
    // If 0, must be calibrated.
    double                   mFrontFromSensor = 0.;
    // With a lens: the f-stop of the fully open lens, where the stop has the radius of the lens node.
    // Camera::mFstop closes the stop from it.
    double                   mOpenFstop       = 0.;

public:
    // Reads the simulated node of aNode, which is required: lensTransmission and transferFunction, and optionally
    // pupilSamples, the responsivity and the lens with frontFromSensor and openFstop. Without the calibration code the
    // calibration node is required too, because nothing could calibrate the camera, so the simulation renders and
    // reconstructs with the given one. With the calibration code and a lens it traces the lens's paraxial effective
    // focal length at mWavelength, which must be positive. Rounded to 1 nm, it replaces the camera's focalLength key in
    // Camera::mFocalLength, so it is written back. The rounding is far below what the trace and the lens data mean,
    // and the written value reads back as the same double on every build.
    CameraSimulated(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise, Mirror& aMirrorRef,
                    MirrorThbs& aMirrorFit, Display& aDisplay);
    virtual ~CameraSimulated() = default;

    // Writes what Camera writes, then the simulated node as read, pupilSamples also when it was missing.
    void exportEntries(YAML::Emitter& aEmitter) const override;

    // Electrons per second that a pixel on the optical axis collects from the display white: the sensor illuminance
    // π/4 · whiteLuminance · lensTransmission / fStop² in lux, times the responsivity. Off axis cos⁴ lowers it. Strictly
    // the working f-number N·(1 + m/p) belongs here, see getDiffractionSpread(), a few % less light at our distances,
    // which a measured responsivity already contains.
    double getWhiteElectronRate() const {
        return std::numbers::pi / 4. * mDisplay.getWhiteLuminance() * mLensTransmission / (mFstop * mFstop) * mResponsivity;
    }

    // The linear signal on the optical axis before clipping, full scale is 1, for aLuminance relative to display white,
    // the ambient light included: aLuminance · getWhiteElectronRate() · exposure · 10^(gain/20) / fullWell.
    double getSignal(double const aLuminance) const {
        return aLuminance * getWhiteElectronRate() * mExposure * mGainFactor / mFullWell;
    }


    cv::Mat        capture(CaptureMode const aMode) override { return {}; } // TODO
    PixelLocations getEstimatedPixelLocations() const override { return {}; } // TODO

private:
    // aStopScale multiplies the stop radius read, to get the actual one.
    static std::vector<LensElement> readLens(YAML::Node const& aNodeLens, double const aStopScale);
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_CAMERASIMULATED_H
