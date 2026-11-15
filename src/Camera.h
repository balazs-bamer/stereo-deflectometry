#ifndef DEFLECTOMETRY_CAMERA_H
#define DEFLECTOMETRY_CAMERA_H

#include "Ray.h"

#include <cstdint>
#include <Eigen/Core>
#include <opencv2/core/mat.hpp>


namespace deflectometry {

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
