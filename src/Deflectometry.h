#ifndef DEFLECTOMETRY_DEFLECTOMETRY_H
#define DEFLECTOMETRY_DEFLECTOMETRY_H

#include "Types.h"
#include "Camera.h"
#include "MirrorThbs.h"
#include "Display.h"
#include "PhaseMeasure.h"
#include "util/aimingOverlay.h"
#include "util/Progress.h"
#include "util/ThreadPool.h"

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
    // The most threads a file may ask for. The computations are CPU bound, so more threads than cores only add
    // overhead. The limit catches typing errors, before the system runs out of threads.
    static constexpr uint32_t csThreadCountMax       = 1024u;
    static constexpr char csYamlKeySimulation[]      = "simulation";
    static constexpr char csYamlKeyWavelength[]      = "wavelength";
    static constexpr char csYamlKeyThreads[]         = "threads";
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

    // The threads for the parallel loops, the calling one included, as read: 0 is one per core, and is written back
    // as 0, so the file suits any computer. Optional, 0 if missing.
    uint32_t                                mThreadCount = 0u;
    // Declared before the objects that may run loops on it, so it outlives them.
    std::unique_ptr<ThreadPool>             mThreadPool;
    std::unique_ptr<Noise>                  mNoise;
    std::unique_ptr<Display>                mDisplay;
    std::unique_ptr<PhaseMeasure>           mPhaseMeasure;
    std::unique_ptr<Mirror>                 mMirrorRef;
    std::unique_ptr<MirrorThbs>             mMirrorFit;
    std::unique_ptr<Camera>                 mCamera;
    bool                                    mSimulation;
    // The effective wavelength in mm, given to the camera and the display, see Device::mWavelength.
    double                                  mWavelength;
    // Simulation: the poses the simulated camera captures from, the real ones. Later even simulation will rely on
    // estimated values. Real: the target poses to aim the camera at, the measurement estimates the real ones from the
    // direct view.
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
    // The pool for every parallel loop of the experiment, with the threads the file asks for. It isn't part of the
    // experiment's state, and is thread safe, so const methods may run loops on it too.
    ThreadPool&    getThreadPool() const { return *mThreadPool; }
    Display&       getDisplay()         { return *mDisplay; }
    Display const& getDisplay()   const { return *mDisplay; }
    Camera const&  getCamera()    const { return *mCamera; }

    // The camera positions as read, see mCameraPositions, the identity if the file has none.
    CoordinateTransform const& getCameraPosition(uint32_t const aIndex) const { return mCameraPositions.at(aIndex); }
    bool                       hasCameraPositions() const { return mHasCameraPositions; }
    // Simulation only, throws std::logic_error otherwise. The positions are written back then, even if the file had
    // none.
    void                       setCameraPosition(uint32_t const aIndex, CoordinateTransform const& aPosition);
    // Simulation only, throws std::logic_error otherwise: what the camera captures from position aIndex. Empty until
    // the simulated camera can render.
    cv::Mat                    captureSimulated(uint32_t const aIndex);
    // The lines to draw over the image while aiming the camera at position aIndex, see computeAimingOverlay(). The
    // ghost's target pose is the camera position, none without camera positions. The rim is the reference mirror's
    // if it is a THB spline with a surface, so in simulation it has the sag, else the measured mirror's aperture,
    // which lacks the sag until a fit gives it a surface. Not thread safe, see Camera::project().
    AimingOverlay              getAimingOverlay(uint32_t const aIndex) const;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DEFLECTOMETRY_H
