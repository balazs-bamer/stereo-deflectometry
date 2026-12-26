#ifndef DEFLECTOMETRY_DEFLECTOMETRY_H
#define DEFLECTOMETRY_DEFLECTOMETRY_H

#include "Types.h"
#include "Camera.h"
#include "MirrorThbs.h"
#include "Display.h"
#include "PhaseMeasure.h"
#include "util/Progress.h"

#include <memory>


namespace deflectometry {

class Deflectometry final {
private:
    static constexpr double csColorLimitBlue         = 0.0004;  // both in mm
    static constexpr double csColorLimitRed          = 0.0007;
    // The simulated camera's linear signal on the optical axis, full scale is 1. Display white with the ambient light
    // must stay below csSignalPeakMax, which leaves room for the shot noise, about 0.01 at 10000 electrons full well. The
    // fringes, from display black to white, must span at least csSignalSwingMin.
    static constexpr double csSignalPeakMax          = 0.95;
    static constexpr double csSignalSwingMin         = 0.3;
    static constexpr char csYamlKeySimulation[]      = "simulation";
    static constexpr char csYamlKeyWavelength[]      = "wavelength";
    static constexpr char csYamlKeyNoise[]           = "noise";
    static constexpr char csYamlKeyPhaseMeasure[]    = "phaseMeasure";
    static constexpr char csYamlKeyType[]            = "type";
    static constexpr char csPhaseMeasureType3[]      = "3";
    static constexpr char csPhaseMeasureType7[]      = "7";
    static constexpr char csPhaseMeasureTypeDual[]   = "dual";
    static constexpr char csYamlKeyCamera[]          = "camera";
    static constexpr char csYamlKeyCameraPositions[] = "cameraPositions";
    static constexpr char csYamlKeyAmbientLight[]    = "ambientLight";
    static constexpr char csYamlKeyMirrorPosition[]  = "mirrorPosition";
    static constexpr char csYamlKeyMirror[]          = "mirror";
    static constexpr char csYamlKeyReference[]       = "reference";
    static constexpr char csYamlKeyZernike[]         = "zernike";
    static constexpr char csYamlKeyThbSpline[]       = "thbSpline";
    static constexpr char csYamlKeySpline[]          = "spline";
    static constexpr char csYamlKeyFit[]             = "fit";
    static constexpr char csYamlKeyDisplay[]         = "display";

    std::unique_ptr<Noise>                  mNoise;
    std::unique_ptr<Display>                mDisplay;
    std::unique_ptr<PhaseMeasure>           mPhaseMeasure;
    std::unique_ptr<Mirror>                 mMirrorRef;
    std::unique_ptr<MirrorThbs>             mMirrorFit;
    std::unique_ptr<Camera>                 mCamera;
    bool                                    mSimulation;
    // The effective wavelength in mm, given to the camera and the display, see Device::mWavelength.
    double                                  mWavelength;
    // Only used in initial version of simulation. Later even simulation will rely on estimated values.
    CameraPositions                         mCameraPositions;
    bool                                    mHasCameraPositions = false;  // read, so they are written back
    // Images showing the experiment with the display fully black. To be substracted from each measurement image.
    ActualBlackImages                       mActualBlackImages;
    // Only in simulation, required there: the ambient light of each camera position.
    // Relative to display white.
    Doubles                                 mAmbientLights;

public:
    Deflectometry(YAML::Node const& aNode);

    // Writes what the constructor reads, as one YAML map at the emitter's current position, normally the document
    // root. Keys the constructor doesn't read, such as the fit report in a reference spline, are not written. Throws
    // std::logic_error for a phase measurement or reference mirror class the constructor can't make. Check
    // aEmitter.good() when the document is complete.
    void exportTo(YAML::Emitter& aEmitter) const;

    // Runs the measurement and the fit. Reports to aObserver and throws Cancelled when it asks to stop.
    // Blocks until done, so a GUI must call it from a worker thread. Calls from other threads must wait meanwhile.
    void run(Observer& aObserver);

    bool           isSimulation() const { return mSimulation; }
    Display&       getDisplay()         { return *mDisplay; }
    Display const& getDisplay()   const { return *mDisplay; }
    Camera const&  getCamera()    const { return *mCamera; }

    // Simulation: the camera positions as read, the identity if the file has none. A real run has none.
    CoordinateTransform const& getCameraPosition(uint32_t const aIndex) const { return mCameraPositions.at(aIndex); }
    // Simulation only, throws std::logic_error otherwise. The positions are written back then, even if the file had
    // none.
    void                       setCameraPosition(uint32_t const aIndex, CoordinateTransform const& aPosition);
    // Simulation only, throws std::logic_error otherwise: what the camera captures from position aIndex. Empty until
    // the simulated camera can render.
    cv::Mat                    captureSimulated(uint32_t const aIndex);
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DEFLECTOMETRY_H
