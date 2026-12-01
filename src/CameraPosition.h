#ifndef DEFLECTOMETRY_CAMERAPOSITION_H
#define DEFLECTOMETRY_CAMERAPOSITION_H

#include <Eigen/Core>
#include <Eigen/Geometry>
#include "yamlHelpers.h"

namespace deflectometry {

class CameraPosition final {
private:
    static constexpr char cYamlKeyLocation[]  = "location";
    static constexpr char cYamlKeyDirection[] = "direction";

    // camera coordinates → display coordinates
    // mCameraToDisplay.translation() is the camera's origin in display coordinates.
    // mCameraToDisplay.linear().col(0), .col(1) and .col(2) are the camera's X (image right), Y (image down) and Z (optical axis) axes, as unit vectors in display coordinates.
    // This gives you the operations you need in both directions:
    // Points: T * p, for a single Vector3d or a whole Matrix3Xd with one point per column.
    // Directions and normals: T.linear() * d, which rotates without translating.
    Eigen::Isometry3d mCameraToDisplay;
    Eigen::Isometry3d mDisplayToCamera;  // display coordinates → camera coordinates

public:
    CameraPosition() : mCameraToDisplay(Eigen::Isometry3d::Identity()), mDisplayToCamera(Eigen::Isometry3d::Identity()) {}
    CameraPosition(YAML::Node const& aNode);

    CameraPosition(CameraPosition&&) = default;
    CameraPosition(const CameraPosition&) = default;
    CameraPosition& operator=(CameraPosition&&) = default;
    CameraPosition& operator=(const CameraPosition&) = default;

    Eigen::Vector3d getLocation()    const { return mCameraToDisplay.translation(); }
    Eigen::Vector3d getOpticalAxis() const { return mCameraToDisplay.linear().col(2); }
    Eigen::Isometry3d getCameraToDisplay() const { return mCameraToDisplay; }
    Eigen::Isometry3d getDisplayToCamera() const { return mDisplayToCamera; }
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_CAMERAPOSITION_H