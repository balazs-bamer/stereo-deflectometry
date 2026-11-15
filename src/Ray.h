#ifndef DEFLECTOMETRY_RAY_H
#define DEFLECTOMETRY_RAY_H

#include <Eigen/Core>


namespace deflectometry {

// A batch of rays in world coordinates. Column i belongs to ray i, directions are unit vectors.
struct Rays {
    Eigen::Matrix3Xd origins;
    Eigen::Matrix3Xd directions;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_RAY_H
