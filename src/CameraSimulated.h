#ifndef DEFLECTOMETRY_CAMERASIMULATED_H
#define DEFLECTOMETRY_CAMERASIMULATED_H

#include "Camera.h"

#include <vector>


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
    static constexpr char csYamlKeyWhiteElectronRate[] = "whiteElectronRate";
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

    // The simulated mirror the rendered image comes from. Real runs have none.
    Mirror&                  mMirrorRef;
    // Electrons per second that a pixel on the optical axis collects from the display white seen via the mirror.
    // The white signal is then whiteElectronRate · exposure · 10^(gain/20) / fullWell.
    double                   mWhiteElectronRate;
    // The camera's response to simulate, applied after clipping and before quantization, the counterpart of the
    // display's simulated transfer function. The calibration's transferFunction is meant to invert it.
    // input: the linear signal, full scale is 1, output: the camera output in [0 : 1]
    PolynomApprox            mSimulatedTransferFunction{ {0.0, 1.0}, {PolynomApprox::Var({0.0, 1.0}, 1u)}};
    // Empty if the simulated node has no lens.
    std::vector<LensElement> mLensElements;
    // With a lens: the distance of the lens's front vertex from the sensor, along the optical axis.
    // It places the lens in front of the sensor, so it sets the focus.
    double                   mFrontFromSensor = 0.;
    // With a lens: the f-stop of the fully open lens, where the stop has the radius of the lens node.
    // Camera::mFstop closes the stop from it.
    double                   mOpenFstop       = 0.;

public:
    // Reads the simulated node of aNode, which is required: whiteElectronRate and transferFunction, and optionally the
    // lens with frontFromSensor and openFstop. Without the calibration code the calibration node is required too, because
    // nothing could calibrate the camera, so the simulation renders and reconstructs with the given one.
    CameraSimulated(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise, Mirror& aMirrorRef,
                    MirrorThbs& aMirrorFit, Display& aDisplay);
    virtual ~CameraSimulated() = default;

    // Writes what Camera writes, then the simulated node as read.
    void exportEntries(YAML::Emitter& aEmitter) const override;

    cv::Mat        capture() override { return {}; } // TODO
    PixelLocations getEstimatedPixelLocations() const override { return {}; } // TODO

private:
    // aStopScale multiplies the stop radius read, to get the actual one.
    static std::vector<LensElement> readLens(YAML::Node const& aNodeLens, double const aStopScale);
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_CAMERASIMULATED_H
