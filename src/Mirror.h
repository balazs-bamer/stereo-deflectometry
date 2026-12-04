#ifndef DEFLECTOMETRY_MIRROR_H
#define DEFLECTOMETRY_MIRROR_H

#include "Types.h"
#include "Display.h"

#include <Eigen/Core>
#include <Eigen/Geometry>


namespace deflectometry {

class Mirror {
protected:
    CoordinateTransform mTransform2world;
    Display const&      mDisplay;

public:
    Mirror(Display const& aDisplay) : mDisplay(aDisplay) {}
    virtual ~Mirror() = default;

    Mirror(Mirror&&) = delete;
    Mirror(const Mirror&) = delete;
    void operator=(Mirror&&) = delete;
    void operator=(const Mirror&) = delete;

    void setTransform2world(CoordinateTransform const& aTransform) { mTransform2world = aTransform; }
    CoordinateTransform const& getTransform2world() const { return mTransform2world; }

    virtual Values      reflectLight(Rays& aRaysInMirrorSpace) const = 0;
    virtual Locations2d reflectLocations(Rays& aRaysInMirrorSpace) const = 0;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_MIRROR_H
