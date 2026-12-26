#ifndef DEFLECTOMETRY_MIRROR_H
#define DEFLECTOMETRY_MIRROR_H

#include "util/LinearAlgebra.h"
#include "Types.h"
#include "Display.h"
#include "Noise.h"


namespace deflectometry {

class Camera;

class Mirror {
protected:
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

    // Calls Display::getPixels() internally.
    virtual Values      reflectLight(Rays const& aRaysInMirrorSpace) const = 0;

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
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_MIRROR_H
