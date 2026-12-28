#include "Mirror.h"
#include "DisplaySimulated.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>


namespace deflectometry {

namespace {

// One ray's search for its hit, see Mirror::reflect(). The ray parameter t is the distance from the origin.
struct Search {
    Eigen::Index mRay;
    double       mLower;    // the ray is above the surface here, g(t) >= 0, once mChecked
    double       mUpper;    // and below it here, g(t) <= 0
    double       mNext;     // where the next iteration evaluates
    bool         mChecked;  // false while the ray starts between the planes, until its start is known to be above
};

} // namespace

Rays Mirror::reflect(Rays const& aRaysInMirrorSpace, Surface const& aSurface, std::vector<bool>& aHit) const {
    Eigen::Index const count = aRaysInMirrorSpace.mDirections.cols();
    if(aRaysInMirrorSpace.mOrigins.cols() != count) {
        throw std::invalid_argument("Mirror::reflect: every ray needs its own origin");
    }
    else {} // nothing to do
    if(!(aSurface.mRadius > 0.) || !(aSurface.mLowest <= aSurface.mHighest)) {
        throw std::invalid_argument("Mirror::reflect: the surface needs a positive radius and lowest <= highest");
    }
    else {} // nothing to do
    aHit.assign(static_cast<std::size_t>(count), false);
    Locations3d         origins       = aRaysInMirrorSpace.mOrigins;     // the hit points replace them
    Directions2d        directions    = aRaysInMirrorSpace.mDirections;  // and the reflected directions these
    double const        radiusSquared = aSurface.mRadius * aSurface.mRadius;
    std::vector<Search> searches;
    for(Eigen::Index i = 0; i < count; ++i) {
        Eigen::Vector3d const origin    = origins.col(i);
        Eigen::Vector3d const direction = directions.col(i);
        if(direction.z() < 0.) {  // false for NaN too
            double const top    = (aSurface.mHighest - origin.z()) / direction.z();  // where it crosses the planes
            double const bottom = (aSurface.mLowest - origin.z()) / direction.z();
            if(bottom >= 0.) {
                double const          lower        = std::max(top, 0.);
                Eigen::Vector2d const start        = origin.head<2>();
                Eigen::Vector2d const along        = direction.head<2>();
                double const          alongSquared = along.squaredNorm();
                // The point of the stretch [lower : bottom] nearest to the aperture's axis.
                double nearest = lower;
                if(alongSquared > 0.) {
                    nearest = std::clamp(-start.dot(along) / alongSquared, lower, bottom);
                }
                else {} // nothing to do: the stretch is parallel to the axis
                if((start + nearest * along).squaredNorm() <= radiusSquared) {
                    bool const checked = origin.z() >= aSurface.mHighest;
                    searches.push_back({i, lower, bottom, checked ? .5 * (lower + bottom) : lower, checked});
                }
                else {} // nothing to do: the stretch stays outside the aperture
            }
            else {} // nothing to do: the planes are behind the ray
        }
        else {} // nothing to do: it travels away from the front or along it
    }
    Eigen::Matrix2Xd points;
    Eigen::VectorXd  heights;
    Eigen::Matrix2Xd gradients;
    for(uint32_t iteration = 0u; iteration < csReflectIterationsMax && !searches.empty(); ++iteration) {
        auto const active = static_cast<Eigen::Index>(searches.size());
        points.resize(2, active);
        for(Eigen::Index k = 0; k < active; ++k) {
            Search const&   search  = searches[static_cast<std::size_t>(k)];
            Eigen::Vector2d point   = origins.col(search.mRay).head<2>()
                                    + search.mNext * directions.col(search.mRay).head<2>();
            double const    squared = point.squaredNorm();
            if(squared > radiusSquared) {
                point *= aSurface.mRadius / std::sqrt(squared);
            }
            else {} // nothing to do
            points.col(k) = point;
        }
        aSurface.mEvaluate(points, heights, gradients);
        std::size_t kept = 0u;  // the searches that go on, moved to the front
        for(Eigen::Index k = 0; k < active; ++k) {
            Search                search    = searches[static_cast<std::size_t>(k)];
            Eigen::Vector3d const origin    = origins.col(search.mRay);
            Eigen::Vector3d const direction = directions.col(search.mRay);
            double const          t         = search.mNext;
            double const          height    = origin.z() + t * direction.z() - heights[k];  // g(t)
            double const          slope     = direction.z() - gradients.col(k).dot(direction.head<2>());  // d·N
            bool const            below     = !search.mChecked && height < -csReflectTolerance;  // at its start
            if(!std::isfinite(height) || !std::isfinite(slope) || below) {
                // nothing to do: it misses
            }
            else if(std::abs(height) <= csReflectTolerance) {
                Eigen::Vector3d const hit = origin + t * direction;
                if(hit.head<2>().squaredNorm() <= radiusSquared && slope < 0.) {
                    Eigen::Vector3d const normal = Eigen::Vector3d(-gradients(0, k), -gradients(1, k), 1.).normalized();
                    origins.col(search.mRay)    = hit;
                    directions.col(search.mRay) = direction - 2. * direction.dot(normal) * normal;
                    aHit[static_cast<std::size_t>(search.mRay)] = true;
                }
                else {} // nothing to do: outside the aperture or from behind, so it misses
            }
            else {
                search.mChecked = true;
                if(height > 0.) {
                    search.mLower = t;
                }
                else {
                    search.mUpper = t;
                }
                double const newton = t - height / slope;
                search.mNext = (slope < 0. && newton > search.mLower && newton < search.mUpper) ?
                               newton : .5 * (search.mLower + search.mUpper);
                searches[kept] = search;
                ++kept;
            }
        }
        searches.resize(kept);
    }
    // The searches left didn't converge, so their rays miss.
    Eigen::Isometry3d const forward = mTransform2world.getForward();
    return Rays{static_cast<uint32_t>(count), forward * origins, forward.linear() * directions};
}

ScreenHits Mirror::traceToScreen(Rays const& aRaysInMirrorSpace, Surface const& aSurface) const {
    auto const* const display = dynamic_cast<DisplaySimulated const*>(&mDisplay);
    if(display == nullptr) {
        throw std::logic_error("Mirror::reflectLight: only the simulated display shows the simulated camera anything");
    }
    else {} // nothing to do
    std::vector<bool> hit;
    return display->getScreenHits(reflect(aRaysInMirrorSpace, aSurface, hit));
}

Locations2d Mirror::traceToLocations(Rays const& aRaysInMirrorSpace, Surface const& aSurface) const {
    std::vector<bool>  hit;
    Rays const         reflected = reflect(aRaysInMirrorSpace, aSurface, hit);
    Eigen::Index const count     = reflected.mDirections.cols();
    auto const         hitCount  = static_cast<Eigen::Index>(std::count(hit.begin(), hit.end(), true));
    Locations2d        result    = Locations2d::Constant(2, count, std::numeric_limits<double>::quiet_NaN());
    if(hitCount > 0) {
        Rays onScreen{static_cast<uint32_t>(hitCount), Locations3d(3, hitCount), Directions2d(3, hitCount)};
        for(Eigen::Index i = 0, j = 0; i < count; ++i) {
            if(hit[static_cast<std::size_t>(i)]) {
                onScreen.mOrigins.col(j)    = reflected.mOrigins.col(i);
                onScreen.mDirections.col(j) = reflected.mDirections.col(i);
                ++j;
            }
            else {} // nothing to do
        }
        Locations2d const seen = mDisplay.getLocations(onScreen);
        if(seen.cols() != hitCount) {
            throw std::logic_error("Mirror::reflectLocations: Display::getLocations() must give one location per ray");
        }
        else {} // nothing to do
        for(Eigen::Index i = 0, j = 0; i < count; ++i) {
            if(hit[static_cast<std::size_t>(i)]) {
                result.col(i) = seen.col(j);
                ++j;
            }
            else {} // nothing to do
        }
    }
    else {} // nothing to do: the display isn't asked about nothing
    return result;
}

} // namespace deflectometry
