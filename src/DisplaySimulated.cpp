#include "DisplaySimulated.h"


namespace deflectometry {

DisplaySimulated::DisplaySimulated(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise)
    : Display(aNode, aWavelength, aNoise) {
#ifndef USE_CALIBRATION
    if(!aNode.contains(csYamlKeyCalibration)) {
        throw YAML::RepresentationException(aNode.Mark(),
                                            "Display: calibration is required in simulation without the calibration code");
    }
    else {} // nothing to do
#endif
    if(aNode.contains(Display::csYamlKeySimulated)) {
        mSimulatedRead = true;
        YAML::Node const nodeSimulated = aNode[Display::csYamlKeySimulated];
        Display::readModel(nodeSimulated, mSimulatedCoverThickness, mSimulatedSurfaceDeviation,
                           mSimulatedTransferFunction, mSimulatedLuminanceFalloff);
        auto const nodeBlackLevel = YAML::requireKey(nodeSimulated, csYamlKeyBlackLevel);
        mBlackLevel = nodeBlackLevel.as<double>();
        if(!(mBlackLevel >= 0. && mBlackLevel < 1.)) {
            throw YAML::RepresentationException(nodeBlackLevel.Mark(), "Display: blackLevel must be in [0 : 1)");
        }
        else {} // nothing to do
    }
    else {} // nothing to do
}

void DisplaySimulated::exportEntries(YAML::Emitter& aEmitter) const {
    Display::exportEntries(aEmitter);
    if(mSimulatedRead) {
        aEmitter << YAML::Key << Display::csYamlKeySimulated << YAML::Value << YAML::BeginMap
                 << YAML::Key << csYamlKeyBlackLevel << YAML::Value << YAML::exactPrecision() << mBlackLevel;
        Display::exportModel(aEmitter, mSimulatedCoverThickness, mSimulatedSurfaceDeviation, mSimulatedTransferFunction,
                             mSimulatedLuminanceFalloff);
        aEmitter << YAML::EndMap;
    }
    else {} // nothing to do
}

}
