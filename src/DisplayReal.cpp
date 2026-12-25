#include "DisplayReal.h"


namespace deflectometry {

DisplayReal::DisplayReal(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise)
    : Display(aNode, aWavelength, aNoise) {
    if(aNode.contains(csYamlKeySimulated)) {
        throw YAML::RepresentationException(aNode[csYamlKeySimulated].Mark(), "Display: simulated is only permitted in simulation");
    }
    else {} // nothing to do
    auto const nodeMonitor = YAML::requireKey(aNode, csYamlKeyMonitor);
    if(!nodeMonitor.IsMap()) {
        throw YAML::RepresentationException(nodeMonitor.Mark(),
                                            "Display: monitor must be a map of model and connector");
    }
    else {} // nothing to do
    mMonitorModel = readMonitorText(YAML::requireKey(nodeMonitor, csYamlKeyModel), csYamlKeyModel);
    if(nodeMonitor.contains(csYamlKeyConnector)) {
        mMonitorConnector = readMonitorText(nodeMonitor[csYamlKeyConnector], csYamlKeyConnector);
    }
    else {} // nothing to do
}

void DisplayReal::exportEntries(YAML::Emitter& aEmitter) const {
    Display::exportEntries(aEmitter);
    aEmitter << YAML::Key << csYamlKeyMonitor << YAML::Value << YAML::BeginMap
                << YAML::Key << csYamlKeyModel   << YAML::Value << mMonitorModel;
    if(!mMonitorConnector.empty()) {
        aEmitter << YAML::Key << csYamlKeyConnector << YAML::Value << mMonitorConnector;
    }
    else {} // nothing to do
    aEmitter << YAML::EndMap;
}

void DisplayReal::renderFringes(double const aFrequency, double const aPhase, bool const aWaveAlongX) {
    Display::renderFringes(aFrequency, aPhase, aWaveAlongX);
    // TODO show mContent on the screen
}

std::string DisplayReal::readMonitorText(YAML::Node const& aNode, char const* const aKey) {
    if(!aNode.IsScalar() || aNode.Scalar().empty()) {
        throw YAML::RepresentationException(aNode.Mark(),
                                            std::string("Display: monitor ") + aKey + " must be a text, not empty");
    }
    else {} // nothing to do
    return aNode.Scalar();
}

}