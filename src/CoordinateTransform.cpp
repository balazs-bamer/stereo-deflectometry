#include <stdexcept>
#include <vector>
#include "CoordinateTransform.h"
#include "yamlHelpers.h"

namespace deflectometry {

bool CoordinateTransform::lookAt(Eigen::Vector3d const& aLocation, Eigen::Vector3d const& aDirection,
                                 Eigen::Isometry3d& aForward) {
    // roll: radians about the optical axis. Positive turns the image X axis toward Y,
    // which is clockwise seen from behind the camera.
    // up: the world direction that should appear at the top of the image. The default is screen up.
    double const roll = 0.0;
    Eigen::Vector3d const up = -Eigen::Vector3d::UnitY();
    if(!(aDirection.norm() > 0.)) {
        return false;
    }
    else {} // nothing to do
    Eigen::Vector3d const z = aDirection.normalized();
    Eigen::Vector3d const x = z.cross(up);
    if(x.norm() < 1e-6 * up.norm()) {
        return false;
    }
    else {} // nothing to do
    Eigen::Matrix3d axes;
    axes.col(0) = x.normalized();
    axes.col(1) = z.cross(axes.col(0));  // right-handed: X × Y = Z
    axes.col(2) = z;
    aForward = Eigen::Isometry3d::Identity();
    aForward.linear() = axes * Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitZ());  // roll about the camera's own Z
    aForward.translation() = aLocation;
    return true;
}

CoordinateTransform::CoordinateTransform(Eigen::Vector3d const& aLocation, Eigen::Vector3d const& aDirection) {
    if(!lookAt(aLocation, aDirection, mForward)) {
        throw std::invalid_argument("CoordinateTransform: the viewing direction is zero or vertical");
    }
    else {} // nothing to do
    mBackward = mForward.inverse();
}

CoordinateTransform::CoordinateTransform(YAML::Node const& aNode) {
    auto const nodeLocation  = requireKey(aNode, csYamlKeyLocation);
    auto const nodeDirection = requireKey(aNode, csYamlKeyDirectionVector);
    auto const rawLocation  = nodeLocation.as<std::vector<double>>();
    auto const rawDirection = nodeDirection.as<std::vector<double>>();

    if(rawLocation.size() != 3u) {
      throw YAML::RepresentationException(nodeLocation.Mark(), "CoordinateTransform::CoordinateTransform: location must have exactly 3 components");
    }
    else if(rawDirection.size() != 3u) {
      throw YAML::RepresentationException(nodeDirection.Mark(), "CoordinateTransform::CoordinateTransform: direction must have exactly 3 components");
    }
    else {} // nothing to do
    // direction: where the camera looks, in display coordinates (it doesn't need to be unit length).
    Eigen::Vector3d const location(rawLocation.data());
    Eigen::Vector3d const direction(rawDirection.data());
    if(!lookAt(location, direction, mForward)) {
        throw YAML::RepresentationException(nodeDirection.Mark(), "CoordinateTransform::CoordinateTransform: the viewing direction is zero or parallel to up");
    }
    else {} // nothing to do
    mBackward = mForward.inverse();
}

void CoordinateTransform::exportTo(YAML::Emitter& aEmitter) const {
    Eigen::Vector3d const location  = getForwardLocation();
    Eigen::Vector3d const direction = getForwardOpticalAxis();
    aEmitter << YAML::BeginMap
             << YAML::Key << csYamlKeyLocation  << YAML::Value << YAML::Flow << YAML::exactPrecision()
             << std::vector<double>{location.x(), location.y(), location.z()}
             << YAML::Key << csYamlKeyDirectionVector << YAML::Value << YAML::Flow << YAML::exactPrecision()
             << std::vector<double>{direction.x(), direction.y(), direction.z()}
             << YAML::EndMap;
}

}
