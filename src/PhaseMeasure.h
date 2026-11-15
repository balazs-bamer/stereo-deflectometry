#ifndef DEFLECTOMETRY_PHASEMEASURE_H
#define DEFLECTOMETRY_PHASEMEASURE_H

#include <cstdint>
#include <vector>
#include <opencv2/core/mat.hpp>


namespace deflectometry {

// Decoding result of one camera. Every map has the camera resolution.
struct PhaseMap {
    cv::Mat screen;     // CV_64FC2: display pixel position (u, v) seen by each camera pixel
    cv::Mat modulation; // CV_64FC1: fringe modulation, usable as a weight
    cv::Mat valid;      // CV_8UC1: non-zero where decoding succeeded
};


// Creates the fringe pattern sequence for the display and decodes the captured images.
class PhaseMeasure {
protected:
    uint32_t mWidth;  // display width in pixels
    uint32_t mHeight; // display height in pixels

public:
    PhaseMeasure(uint32_t aWidth, uint32_t aHeight)
        : mWidth(aWidth), mHeight(aHeight) {}
    virtual ~PhaseMeasure() = default;

    PhaseMeasure(PhaseMeasure&&) = delete;
    PhaseMeasure(const PhaseMeasure&) = delete;
    void operator=(PhaseMeasure&&) = delete;
    void operator=(const PhaseMeasure&) = delete;

    uint32_t getWidth() const { return mWidth; }
    uint32_t getHeight() const { return mHeight; }

    // Patterns to show, in order. CV_32FC1 intensities in [0, 1], the Display quantizes them.
    virtual std::vector<cv::Mat> createPatterns() const = 0;

    // Decodes the images of one camera, captured in the order of createPatterns().
    virtual PhaseMap decode(const std::vector<cv::Mat>& aImages) const = 0;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_PHASEMEASURE_H
