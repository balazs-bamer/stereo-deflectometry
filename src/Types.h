#ifndef DEFLECTOMETRY_TYPES_H
#define DEFLECTOMETRY_TYPES_H

#include "CoordinateTransform.h"

#include <Eigen/Core>
#include <vector>
#include <unordered_map>


namespace deflectometry {

using Locations2d  = Eigen::Matrix2Xd;
using Locations3d  = Eigen::Matrix3Xd;
using Directions2d = Eigen::Matrix3Xd;
using Values       = std::vector<double>;

// A batch of rays in world coordinates. Column i belongs to ray i, directions are unit vectors.
// If profiling later shows the vector math matters, switch Ray.h to
// Eigen::Matrix<double, 3, Eigen::Dynamic, Eigen::RowMajor>. That is SoA in memory but keeps
// the 3×N interface (col(i), row(k), middleCols), so nothing else in the code changes. The cost
// is a transposing copy at the G+Smo boundary.
struct Rays {
    // 0 if irrelevant, otherwise the number of distinct origins, a beam from each one.
    // If equals the matrix lengths, only rays instead of beams.
    uint32_t     mStartCount;
    Locations3d  mOrigins;
    Directions2d mDirections;
};

struct Pixel {
    uint32_t mX;
    uint32_t mY;
};

struct PixelHash {
    std::size_t operator()(Pixel const& aPixel) const noexcept {
        return std::hash<uint32_t>{}(aPixel.mX) ^ (std::hash<uint32_t>{}(aPixel.mY) << 1);
    }
};

struct CameraLocations {
    CoordinateTransform                            mTransformCamera2world;
    Locations2d                                    mLocations;
    std::unordered_map<Pixel, uint32_t, PixelHash> mPixelToIndex;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_RAY_H
