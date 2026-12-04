#ifndef DEFLECTOMETRY_MIRROR_H
#define DEFLECTOMETRY_MIRROR_H

#include "Types.h"

#include <Eigen/Core>
#include <Eigen/Geometry>


namespace deflectometry {

class Mirror {
protected:
    CoordinateTransform mTransform2world;

public:
    Mirror() = default;
    virtual ~Mirror() = default;

    Mirror(Mirror&&) = delete;
    Mirror(const Mirror&) = delete;
    void operator=(Mirror&&) = delete;
    void operator=(const Mirror&) = delete;

    void setTransform2world(CoordinateTransform const& aTransform) { mTransform2world = aTransform; }

    virtual Values      reflectLight(Rays& aRaysInCameraSpace) const = 0;
    virtual Locations2d reflectLocations(Rays& aRaysInCameraSpace) const = 0;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_MIRROR_H
