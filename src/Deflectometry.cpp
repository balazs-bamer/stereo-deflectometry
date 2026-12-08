#include "Deflectometry.h"
#include "CameraReal.h"
#include "CameraSimulated.h"
#include "MirrorThbs.h"
#include "DisplayReal.h"
#include "DisplaySimulated.h"
#include "PhaseMeasure3.h"

#ifdef USE_CALIBRATION
#include "MirrorZernike.h"
#include "PhaseMeasure7.h"
#include "PhaseMeasureDual.h"
#endif

#include "yamlHelpers.h"


namespace deflectometry {

Deflectometry::Deflectometry(YAML::Node const& aNode) {
    bool const simulation = requireKey(aNode, cYamlKeySimulation).as<bool>();

    auto const nodeNoise = requireKey(aNode, cYamlKeyNoise);
    mNoise = std::make_unique<Noise>(nodeNoise);

    auto const nodeDisplay = requireKey(aNode, cYamlKeyDisplay);
    if(simulation) {
        mDisplay = std::make_unique<DisplaySimulated>(nodeDisplay, *mNoise);
    } 
    else {
        mDisplay = std::make_unique<DisplayReal>(nodeDisplay, *mNoise);
    }

    auto const nodePhaseMeasure = requireKey(aNode, cYamlKeyPhaseMeasure);
    auto const nodePhaseMeasureType = requireKey(nodePhaseMeasure, cYamlKeyType);
    auto const phaseMeasureType = nodePhaseMeasureType.as<std::string>();
    if(phaseMeasureType == cPhaseMeasureType3) {
        mPhaseMeasure = std::make_unique<PhaseMeasure3>(nodePhaseMeasure, *mNoise, *mDisplay);
    }
#ifdef USE_CALIBRATION
    else if(phaseMeasureType == cPhaseMeasureType7) {
        mPhaseMeasure = std::make_unique<PhaseMeasure7>(nodePhaseMeasure, *mNoise, *mDisplay);
    }
    else if(phaseMeasureType == cPhaseMeasureTypeDual) {
        mPhaseMeasure = std::make_unique<PhaseMeasureDual>(nodePhaseMeasure, *mNoise, *mDisplay);
    }
#endif
    else {
        throw YAML::RepresentationException(nodePhaseMeasureType.Mark(), "Invalid phaseMeasure type.");
    }

    auto const nodeMirror = requireKey(aNode, cYamlKeyPhaseMeasure);
    if(simulation) {
        auto const nodeReference = requireKey(aNode, cYamlKeyReference);
        YAML::Node nodeInside;
        if(nodeInside = nodeReference[cYamlKeyThbs]) {
            mMirrorRef = std::make_unique<MirrorThbs>(nodeInside, *mNoise, *mDisplay);
        }
#ifdef USE_CALIBRATION
        else if(nodeInside = nodeReference[cYamlKeyZernike]) {
            mMirrorRef = std::make_unique<MirrorZernike>(nodeInside, *mNoise, *mDisplay);
        }
#endif        
        else {
            throw YAML::RepresentationException(nodeReference.Mark(), "Missing or invalid mirror format for simulation.");
        }
    }
    else {} // nothing to do
    auto const nodeFit = requireKey(aNode, cYamlKeyFit);
    if(nodeFit[cYamlKeyThbs]) {
        throw YAML::RepresentationException(nodeFit.Mark(), "THB definition is not allowed for the mirror to be measured.");
    }
    else {
        mMirrorFit = std::make_unique<MirrorThbs>(nodePhaseMeasure, *mNoise, *mDisplay);
    }

    std::array<std::unique_ptr<Camera>, 2u> mCameras;
    auto const nodeCamera = requireKey(aNode, cYamlKeyCamera);
    for(auto& camera : mCameras) {
        if(simulation) {
            camera = std::make_unique<CameraSimulated>(nodeCamera, *mNoise, *mMirrorRef, *mMirrorFit, *mDisplay);
        } 
        else {

        }
    }
// TODO    static constexpr char cYamlKeyCameraPositions[] = "cameraPositions";
// TODO    static constexpr char cYamlKeyMirrorPosition[]  = "mirrorPosition";
};

}