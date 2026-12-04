#ifndef DEFLECTOMETRY_PHASEMEASURE_H
#define DEFLECTOMETRY_PHASEMEASURE_H

#include "Types.h"
#include "Camera.h"
#include "Display.h"

#include <opencv2/core/mat.hpp>
#include <cstdint>
#include <vector>


namespace deflectometry {

/* Decoding result of one camera. Every map has the camera resolution.
struct PhaseMap {
    cv::Mat screen;     // CV_64FC2: display pixel position (u, v) seen by each camera pixel
    cv::Mat modulation; // CV_64FC1: fringe modulation, usable as a weight
    cv::Mat valid;      // CV_8UC1: non-zero where decoding succeeded
};*/


class PhaseMeasure {
protected:
    Camera const& mCamera;
    Display const& mDisplay;

public:
    PhaseMeasure(Camera const& aCamera, Display const& aDisplay)
        : mCamera(aCamera), mDisplay(aDisplay) {}
    virtual ~PhaseMeasure() = default;

    PhaseMeasure(PhaseMeasure&&) = delete;
    PhaseMeasure(const PhaseMeasure&) = delete;
    void operator=(PhaseMeasure&&) = delete;
    void operator=(const PhaseMeasure&) = delete;

    // Camera localization based on direct display view and full PSCP results.
    virtual CameraLocations getCameraLocations() = 0;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_PHASEMEASURE_H
