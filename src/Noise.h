#ifndef DEFLECTOMETRY_NOISE_H
#define DEFLECTOMETRY_NOISE_H

#include "yamlHelpers.h"
#include <cstdint>


namespace deflectometry {

class Noise final {
private:
    static constexpr char csYamlKeySeed[] = "seed";

    uint32_t const mSeed;

public:
    // explicit, because the devices keep a reference to it: an implicit conversion from a YAML node would bind
    // that reference to a temporary.
    explicit Noise(YAML::Node const& aNode) : mSeed(requireKey(aNode, csYamlKeySeed).as<uint32_t>()) {
    }

    uint32_t getSeed() const { return mSeed; }

    ~Noise() = default;
};

}

#endif 