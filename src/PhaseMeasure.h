#ifndef DEFLECTOMETRY_PHASEMEASURE_H
#define DEFLECTOMETRY_PHASEMEASURE_H

#include "Types.h"
#include "Camera.h"
#include "Display.h"

#include <opencv2/core/mat.hpp>
#include <cstdint>
#include <vector>


namespace deflectometry {

// TODO define
// Decoding result of one camera. Every map has the camera resolution.
struct PhaseMap {
    cv::Mat screen;     // CV_64FC2: display pixel position (u, v) seen by each camera pixel
    cv::Mat modulation; // CV_64FC1: fringe modulation, usable as a weight
    cv::Mat valid;      // CV_8UC1: non-zero where decoding succeeded
};

class PhaseMeasure {
protected:
    Camera&                  mCamera;
    Display&                 mDisplay;
    std::array<PhaseMap, 2u> mPhaseMaps;

public:
    PhaseMeasure(YAML::Node const& aNode, Camera& aCamera, Display& aDisplay)
        : mCamera(aCamera), mDisplay(aDisplay) {}
    virtual ~PhaseMeasure() = default;

    PhaseMeasure(PhaseMeasure&&) = delete;
    PhaseMeasure(const PhaseMeasure&) = delete;
    void operator=(PhaseMeasure&&) = delete;
    void operator=(const PhaseMeasure&) = delete;

    // Camera localization and real pixel image positions based on direct display view
    // and full PSCP results.
    // Calls Camera::capture() and Display::renderFringes() internally.
    virtual RealCameraInfo getRealCameraInfo() = 0;

    // Writes what the constructor of the subclass reads from the phaseMeasure node, as keys and values into the
    // map open at the emitter. The type key is Deflectometry's. Nothing for the subclasses that read nothing.
    virtual void exportEntries(YAML::Emitter& aEmitter) const {}
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_PHASEMEASURE_H
