#ifndef DEFLECTOMETRY_CAMERA_H
#define DEFLECTOMETRY_CAMERA_H

#include <Eigen/Core>
#include <opencv2/core/mat.hpp>

#include "yamlHelpers.h"
#include "mathUtil.h"
#include "CameraPosition.h"
#include "Device.h"
#include "Ray.h"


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
class Camera : public Device {
protected:
    static constexpr char cYamlKeyPixelSize[]           = "pixelSize";
    static constexpr char cYamlKeyResolution[]          = "resolution";
    static constexpr char cYamlKeyCalibration[]         = "calibration";
    static constexpr char cYamlKeyVignetting[]          = "vignetting";
    static constexpr char cYamlKeyOuter[]               = "outer";
    static constexpr char cYamlKeyInner[]               = "inner";
    static constexpr char cYamlKeyConjugatePointDepth[] = "conjugatePointDepth";
    static constexpr char cYamlKeySpread[]              = "spread";
    static constexpr char cYamlKeyMiddle[]              = "middle";
    static constexpr char cYamlKeyLongEdge[]            = "longEdge";

    CameraPosition mPosition;
    PolynomApprox mVignettingOuter;
    PolynomApprox mVignettingInner;
    PolynomApprox mConjugatePointDepth;
    std::map<double, double> mSpreadMiddle;
    std::map<double, double> mSpreadLongEdge;

public:
    Camera(YAML::Node const& aNode);
    virtual ~Camera() = default;

    Camera(Camera&&) = delete;
    Camera(const Camera&) = delete;
    void operator=(Camera&&) = delete;
    void operator=(const Camera&) = delete;

    void setPosition(CameraPosition const& aPosition) { mPosition = aPosition; }

    // Physical camera: grabs a frame. Simulated camera: renders one from its own scene.
    virtual cv::Mat capture() = 0;

    // Measurement ray of each pixel position, in world coordinates.
    // Pixel positions are (column, row), the origin is the centre of the top-left pixel.
    virtual Rays pixelRays(const Eigen::Matrix2Xd& aPixels) const = 0;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_CAMERA_H
