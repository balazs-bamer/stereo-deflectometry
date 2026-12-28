#ifndef DEFLECTOMETRY_MIRROR_H
#define DEFLECTOMETRY_MIRROR_H

#include "util/LinearAlgebra.h"
#include "Types.h"
#include "Display.h"
#include "Noise.h"

#include <cstdint>
#include <functional>
#include <vector>


namespace deflectometry {

class Camera;

class Mirror {
protected:
    // reflect() iterates until a ray's height over the surface is within this, in mm, and a ray that needs more
    // iterations than the most misses the mirror.
    static constexpr double   csReflectTolerance     = 1e-9;
    static constexpr uint32_t csReflectIterationsMax = 100u;

    // X horizontal and parallel to the screen, Y down the slope toward the display, Z roughly upwards.
    CoordinateTransform mTransform2world;
    Noise const        &mNoise;
    Display            &mDisplay;

public:
    Mirror(Noise const &aNoise, Display &aDisplay) : mNoise(aNoise), mDisplay(aDisplay) {}
    virtual ~Mirror() = default;

    Mirror(Mirror&&) = delete;
    Mirror(const Mirror&) = delete;
    void operator=(Mirror&&) = delete;
    void operator=(const Mirror&) = delete;

    void setTransform2world(CoordinateTransform const& aTransform) { mTransform2world = aTransform; }
    CoordinateTransform const& getTransform2world() const { return mTransform2world; }

    // Calls Display::getScreenHits() internally.
    virtual ScreenHits  reflectLight(Rays const& aRaysInMirrorSpace) const = 0;

    // Calls Display::getLocations() internally.
    virtual Locations2d reflectLocations(Rays const& aRaysInMirrorSpace) const = 0;

    // Write what the constructor of the subclass reads. exportTo() writes one YAML map at the emitter's current
    // position, exportEntries() only the keys and values, into the map open there.
    void exportTo(YAML::Emitter& aEmitter) const {
        aEmitter << YAML::BeginMap;
        exportEntries(aEmitter);
        aEmitter << YAML::EndMap;
    }
    virtual void exportEntries(YAML::Emitter& aEmitter) const = 0;

protected:
    // A surface as reflect() takes it, in the mirror frame: z = height(x, y) over the aperture, the disc of mRadius
    // around the frame's origin, with mLowest <= height <= mHighest all over the aperture.
    struct Surface {
        double mRadius;
        double mLowest;
        double mHighest;
        // The heights at the points in the columns of aPoints, x and y, all in the aperture, into aHeights, and their
        // gradients (dz/dx, dz/dy) into the columns of aGradients. reflect() calls it from the thread it runs on.
        std::function<void(Eigen::Matrix2Xd const& aPoints, Eigen::VectorXd& aHeights, Eigen::Matrix2Xd& aGradients)>
            mEvaluate;
    };

    // The rays of aRaysInMirrorSpace in world coordinates, as they leave the mirror of aSurface, and in aHit whether
    // each of them hit it. Every ray needs its own origin, so mOrigins must have as many columns as mDirections, else
    // std::invalid_argument. mStartCount isn't read.
    // - A ray hits where it meets the surface inside the aperture from the front, d·N < 0 with
    //   N = (-dz/dx, -dz/dy, 1), and goes on from there, reflected to d - 2(d·n)·n with n = N / |N|. Only a ray
    //   travelling toward -Z can hit.
    // - Every other ray goes on unchanged: the direct view, and a ray beside the mirror or through its edge or back,
    //   which aren't modelled.
    // - The ray's height over the surface, g(t) = p_z + t·d_z - height, changes sign between the planes z = mHighest
    //   and z = mLowest, so Newton's method is bracketed there, and bisection takes over where a Newton step would
    //   leave the bracket. A ray starting between the planes misses if it starts below the surface.
    // - A ray whose stretch between the planes stays outside the aperture's cylinder misses without evaluating the
    //   surface. The surface is evaluated only in the aperture: an iterate outside it is moved radially onto its edge.
    //   Each iteration evaluates the unconverged rays together.
    // Thread safe if aSurface.mEvaluate is.
    Rays        reflect(Rays const& aRaysInMirrorSpace, Surface const& aSurface, std::vector<bool>& aHit) const;

    // reflectLight() for aSurface: reflect(), then DisplaySimulated::getScreenHits(). std::logic_error if mDisplay
    // isn't the simulated display.
    ScreenHits  traceToScreen(Rays const& aRaysInMirrorSpace, Surface const& aSurface) const;

    // reflectLocations() for aSurface: reflect(), then Display::getLocations() for the rays that hit the mirror, one
    // column per ray in the order of the rays. A ray that misses the mirror gets NaN, and the display isn't asked about
    // it, so the direct view gives nothing here. std::logic_error if getLocations() doesn't give one location per ray
    // asked about.
    Locations2d traceToLocations(Rays const& aRaysInMirrorSpace, Surface const& aSurface) const;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_MIRROR_H
