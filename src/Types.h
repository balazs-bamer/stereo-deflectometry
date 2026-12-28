#ifndef DEFLECTOMETRY_TYPES_H
#define DEFLECTOMETRY_TYPES_H

#include "util/CoordinateTransform.h"
#include "util/LinearAlgebra.h"

#include <opencv2/core/mat.hpp>

#include <array>
#include <cstdint>
#include <vector>
#include <unordered_map>


namespace deflectometry {

class Camera;

using Locations2d  = Eigen::Matrix2Xd;
using Locations2dI = Eigen::Matrix2Xi;
using Locations3d  = Eigen::Matrix3Xd;
using Directions2d = Eigen::Matrix3Xd;
using Values       = std::vector<double>;

constexpr uint32_t gsCameraPositionCount = 2u;

using CameraPositions   = std::array<CoordinateTransform, gsCameraPositionCount>;
using ActualBlackImages = std::array<cv::Mat, gsCameraPositionCount>;
using Doubles           = std::array<double, gsCameraPositionCount>;

// A batch of rays in any coordinates. Column i belongs to ray i, directions are unit vectors.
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

// Where rays meet the display's emitting layer, from DisplaySimulated::getScreenHits(), one entry per ray in the order of
// the rays. It doesn't depend on what the display shows, so the simulated camera computes it once per pose, and every
// pattern only looks up the pixels.
struct ScreenHits {
    // In mPixels for a ray that sees no pixel of the panel.
    static constexpr int32_t csMissed = -1;

    // The pixel each ray sees, row · width + column of DisplayContent::mData, or csMissed.
    std::vector<int32_t> mPixels;
    // The simulated luminance falloff at each ray's viewing angle, the factor its pixel's luminance is seen with, 0 for
    // a missed ray. A float, to halve the cache: its relative error of 6·10⁻⁸ moves a bundle's centroid on the screen by
    // far less than a nanometre.
    std::vector<float>   mFalloffs;
};

// Pixels and their corresponding 2D locations in world coordinates. As in 3D, but z=0.
// The locations are in the same order as the pixels.
struct PixelLocations {
    Locations2d         mLocations;
    Locations2dI        mPixels;
};

using StereoPixelLocations = std::array<PixelLocations, gsCameraPositionCount>;

struct RealCameraInfo {
    CoordinateTransform mTransformCamera2world;
    PixelLocations      mPixelLocations;
};

// The colour mContent is shown in: the aiming pattern in white, everything measured or calibrated in green, the
// channel both use.
enum class ContentColor { White, Green };

struct DisplayContent {
    // The colour mContent is shown in, set by the function that rendered it.
    ContentColor mColor = ContentColor::Green;
    // What an ideal display shows: the intended relative luminance [0 : 1] of each pixel, CV_64FC1, mHeight rows and mWidth columns.
    cv::Mat      mData;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_TYPES_H
