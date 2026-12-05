#ifndef DEFLECTOMETRY_MIRROR_H
#define DEFLECTOMETRY_MIRROR_H

#include "Types.h"
#include "Display.h"

#include <Eigen/Core>
#include <Eigen/Geometry>


namespace deflectometry {

class Camera;

class Mirror {
protected:
    CoordinateTransform mTransform2world;
    Display            &mDisplay;

public:
    Mirror(Display &aDisplay) : mDisplay(aDisplay) {}
    virtual ~Mirror() = default;

    Mirror(Mirror&&) = delete;
    Mirror(const Mirror&) = delete;
    void operator=(Mirror&&) = delete;
    void operator=(const Mirror&) = delete;

    void setTransform2world(CoordinateTransform const& aTransform) { mTransform2world = aTransform; }
    CoordinateTransform const& getTransform2world() const { return mTransform2world; }

    // Calls Display::getPixels() internally.
    virtual Values      reflectLight(Rays const& aRaysInMirrorSpace) const = 0;

    // Calls Display::getLocations() internally.
    virtual Locations2d reflectLocations(Rays const& aRaysInMirrorSpace) const = 0;
   
    // Only in MirrorThbs. MirrorZernike is only used for reference in simulation.
    virtual void fit(StereoPixelLocations const& aEstimated, StereoPixelLocations const& aActual) = 0;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_MIRROR_H
