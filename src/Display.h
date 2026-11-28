#ifndef DEFLECTOMETRY_DISPLAY_H
#define DEFLECTOMETRY_DISPLAY_H

#include <cstdint>
#include <opencv2/core/mat.hpp>


namespace deflectometry {

// The world coordinate system is tied to the display,
// with +x right, +y down and +z into the screen, towards the viewer.
// The origin is at the centre of the top-left pixel. This is a right-handed frame (x × y = z).
class Display {
protected:
    uint32_t mWidth;
    uint32_t mHeight;
    double   mPixelSize;

public:
    Display(uint32_t aWidth, uint32_t aHeight, double aPixelSize)
        : mWidth(aWidth), mHeight(aHeight), mPixelSize(aPixelSize) {}   
    virtual ~Display() = default;

    Display(Display&&) = delete;
    Display(const Display&) = delete;
    void operator=(Display&&) = delete;
    void operator=(const Display&) = delete;

    virtual void render(const cv::Mat& aImage) const = 0;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DISPLAY_H
