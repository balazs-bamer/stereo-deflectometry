#ifndef DEFLECTOMETRY_CAMERA_H
#define DEFLECTOMETRY_CAMERA_H

#include "Ray.h"

#include <cstdint>
#include <Eigen/Core>
#include <opencv2/core/mat.hpp>


namespace deflectometry {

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
class Camera {
protected:
    uint32_t mWidth;
    uint32_t mHeight;
    double   mPixelSize;

public:
    Camera(uint32_t aWidth, uint32_t aHeight, double aPixelSize)
        : mWidth(aWidth), mHeight(aHeight), mPixelSize(aPixelSize) {}
    virtual ~Camera() = default;

    Camera(Camera&&) = delete;
    Camera(const Camera&) = delete;
    void operator=(Camera&&) = delete;
    void operator=(const Camera&) = delete;

    uint32_t getWidth() const { return mWidth; }
    uint32_t getHeight() const { return mHeight; }
    double getPixelSize() const { return mPixelSize; }

    // Physical camera: grabs a frame. Simulated camera: renders one from its own scene.
    virtual cv::Mat capture() = 0;

    // Measurement ray of each pixel position, in world coordinates.
    // Pixel positions are (column, row), the origin is the centre of the top-left pixel.
    virtual Rays pixelRays(const Eigen::Matrix2Xd& aPixels) const = 0;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_CAMERA_H
