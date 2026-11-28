#ifndef DEFLECTOMETRY_RAY_H
#define DEFLECTOMETRY_RAY_H

#include <Eigen/Core>


namespace deflectometry {

// A batch of rays in world coordinates. Column i belongs to ray i, directions are unit vectors.
// If profiling later shows the vector math matters, switch Ray.h to
// Eigen::Matrix<double, 3, Eigen::Dynamic, Eigen::RowMajor>. That is SoA in memory but keeps
// the 3×N interface (col(i), row(k), middleCols), so nothing else in the code changes. The cost
// is a transposing copy at the G+Smo boundary.
struct Rays {
    Eigen::Matrix3Xd origins;
    Eigen::Matrix3Xd directions;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_RAY_H
