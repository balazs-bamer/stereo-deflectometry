#ifndef DEFLECTOMETRY_COORDINATE_TRANSFORM_H
#define DEFLECTOMETRY_COORDINATE_TRANSFORM_H

#include "LinearAlgebra.h"
#include "yamlHelpers.h"


namespace deflectometry {

class CoordinateTransform final {
private:
    static constexpr char csYamlKeyLocation[]        = "location";
    static constexpr char csYamlKeyDirectionVector[] = "directionVector";

    // camera coordinates → display coordinates
    // mForward.translation() is for example the camera's origin in world coordinates.
    // mForward.linear().col(0), .col(1) and .col(2) are the camera's X (image right), Y (image down) and Z (optical axis) axes, as unit vectors in world coordinates.
    // This gives the operations in both directions:
    // Points: T * p, for a single Vector3d or a whole Matrix3Xd with one point per column.
    // Directions and normals: T.linear() * d, which rotates without translating.
    Eigen::Isometry3d mForward;
    Eigen::Isometry3d mBackward;
    
    // The forward transform of the constructor taking a location and a direction. False if aDirection is zero or
    // vertical.
    static bool lookAt(Eigen::Vector3d const& aLocation, Eigen::Vector3d const& aDirection, Eigen::Isometry3d& aForward);

public:
    CoordinateTransform() : mForward(Eigen::Isometry3d::Identity()), mBackward(Eigen::Isometry3d::Identity()) {}
    explicit CoordinateTransform(Eigen::Isometry3d const& aForward) : mForward(aForward), mBackward(aForward.inverse()) {}
    // The camera frame at aLocation looking along aDirection, which needn't be unit length, with no roll: the image's
    // top toward screen up. Throws std::invalid_argument if aDirection is zero or vertical.
    CoordinateTransform(Eigen::Vector3d const& aLocation, Eigen::Vector3d const& aDirection);
    // Reads location and directionVector, as the constructor above takes them.
    CoordinateTransform(YAML::Node const& aNode);

    CoordinateTransform(CoordinateTransform&&) = default;
    CoordinateTransform(const CoordinateTransform&) = default;
    CoordinateTransform& operator=(CoordinateTransform&&) = default;
    CoordinateTransform& operator=(const CoordinateTransform&) = default;

    Eigen::Vector3d getForwardLocation()    const { return mForward.translation(); }
    Eigen::Vector3d getForwardOpticalAxis() const { return mForward.linear().col(2); }
    Eigen::Vector3d getBackwardLocation()    const { return mBackward.translation(); }
    Eigen::Vector3d getBackwardOpticalAxis() const { return mBackward.linear().col(2); }
    Eigen::Isometry3d getForward() const { return mForward; }
    Eigen::Isometry3d getBackward() const { return mBackward; }

    // Writes what the YAML constructor reads, location and viewing direction, as one YAML map at the emitter's
    // current position. The constructor takes no roll about the optical axis yet, so a roll is lost.
    void exportTo(YAML::Emitter& aEmitter) const;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_CAMERAPOSITION_H
