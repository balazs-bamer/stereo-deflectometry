#ifndef DEFLECTOMETRY_NOISE_H
#define DEFLECTOMETRY_NOISE_H

#include "util/yamlHelpers.h"
#include <cstdint>


namespace deflectometry {

class Noise final {
private:
    static constexpr char csYamlKeySeed[] = "seed";

    uint32_t const mSeed;

public:
    // explicit, because the devices keep a reference to it: an implicit conversion from a YAML node would bind
    // that reference to a temporary.
    explicit Noise(YAML::Node const& aNode) : mSeed(readFinite<uint32_t>(aNode, csYamlKeySeed)) {
    }

    uint32_t getSeed() const { return mSeed; }

    // Writes what the constructor reads, as one YAML map at the emitter's current position.
    void exportTo(YAML::Emitter& aEmitter) const {
        aEmitter << YAML::BeginMap << YAML::Key << csYamlKeySeed << YAML::Value << mSeed << YAML::EndMap;
    }

    ~Noise() = default;
};

}

#endif 