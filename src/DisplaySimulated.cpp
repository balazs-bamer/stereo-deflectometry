#include "DisplaySimulated.h"


namespace deflectometry {

DisplaySimulated::DisplaySimulated(YAML::Node const& aNode, Noise const& aNoise) : Display(aNode, aNoise) {
    if(aNode.contains(Display::csYamlKeySimulated)) {
        mSimulatedRead = true;
        Display::readFunctions(aNode[Display::csYamlKeySimulated], mSimulatedSurfaceDeviation,
                               mSimulatedTransferFunction, mSimulatedLuminanceFalloff);
    }
    else {} // nothing to do
}

void DisplaySimulated::exportEntries(YAML::Emitter& aEmitter) const {
    Display::exportEntries(aEmitter);
    if(mSimulatedRead) {
        aEmitter << YAML::Key << Display::csYamlKeySimulated << YAML::Value << YAML::BeginMap;
        Display::exportFunctions(aEmitter, mSimulatedSurfaceDeviation, mSimulatedTransferFunction,
                                 mSimulatedLuminanceFalloff);
        aEmitter << YAML::EndMap;
    }
    else {} // nothing to do
}

}