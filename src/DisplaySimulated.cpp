#include "DisplaySimulated.h"


namespace deflectometry {

DisplaySimulated::DisplaySimulated(YAML::Node const& aNode, Noise const& aNoise) : Display(aNode, aNoise) {
    if(aNode.contains(Display::csYamlKeySimulated)) {
        mSimulatedRead = true;
        Display::readFunctions(aNode[Display::csYamlKeySimulated], mSimulatedSurfaceDeviation,
                               mSimulatedGammaCorrection, mSimulatedLuminanceFalloff);
    }
    else {} // nothing to do
}

void DisplaySimulated::exportEntries(YAML::Emitter& aEmitter) const {
    Display::exportEntries(aEmitter);
    if(mSimulatedRead) {
        aEmitter << YAML::Key << Display::csYamlKeySimulated << YAML::Value << YAML::BeginMap;
        Display::exportFunctions(aEmitter, mSimulatedSurfaceDeviation, mSimulatedGammaCorrection,
                                 mSimulatedLuminanceFalloff);
        aEmitter << YAML::EndMap;
    }
    else {} // nothing to do
}

}