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

#include "util/yamlHelpers.h"

#include <cmath>
#include <format>
#include <stdexcept>
#include <thread>
#include <chrono>
#include <vector>


using namespace std::chrono_literals;

namespace deflectometry {

// TODO for camera and display construction, distinguish between calibration and real run.
Deflectometry::Deflectometry(YAML::Node const& aNode) {
    mSimulation = YAML::requireKey(aNode, csYamlKeySimulation).as<bool>();
    mWavelength = YAML::readFinite<double>(aNode, csYamlKeyWavelength);
    if(!(mWavelength > csColorLimitBlue && mWavelength < csColorLimitRed)) {
        throw YAML::RepresentationException(aNode[csYamlKeyWavelength].Mark(), "Wavelength must be in visible range.");
    }
    else {} // nothing to do

    YAML::Node const nodeThreads = aNode[csYamlKeyThreads];
    if(nodeThreads) {
        mThreadCount = nodeThreads.as<uint32_t>();  // rejects negative numbers too
        if(mThreadCount > csThreadCountMax) {
            throw YAML::RepresentationException(nodeThreads.Mark(), std::format(
                "threads: at most {}, 0 means one per core", csThreadCountMax));
        }
        else {} // nothing to do
    }
    else {} // nothing to do, one per core
    mThreadPool = std::make_unique<ThreadPool>(mThreadCount);

    auto const nodeNoise = YAML::requireKey(aNode, csYamlKeyNoise);
    mNoise = std::make_unique<Noise>(nodeNoise);

    auto const nodeDisplay = YAML::requireKey(aNode, csYamlKeyDisplay);
    if(mSimulation) {
        mDisplay = std::make_unique<DisplaySimulated>(nodeDisplay, mWavelength, *mNoise);
    }
    else {
        mDisplay = std::make_unique<DisplayReal>(nodeDisplay, mWavelength, *mNoise);
    }

    auto const nodeMirror = YAML::requireKey(aNode, csYamlKeyMirror);
    if(mSimulation) {
        auto const nodeReference = YAML::requireKey(nodeMirror, csYamlKeyReference);
        YAML::Node const nodeThbs = nodeReference[csYamlKeyThbSpline];
        YAML::Node const nodeZernike = nodeReference[csYamlKeyZernike];
        if(nodeThbs && nodeZernike) {
            throw YAML::RepresentationException(nodeReference.Mark(), "Only one mirror format is allowed for simulation.");
        }
        else {} // nothing to do
        if(nodeThbs) {
            YAML::requireKey(nodeThbs, csYamlKeySpline);
            mMirrorRef = std::make_unique<MirrorThbs>(nodeThbs, *mNoise, *mDisplay);
        }
#ifdef USE_CALIBRATION
        else if(nodeZernike) {
            mMirrorRef = std::make_unique<MirrorZernike>(nodeZernike, *mNoise, *mDisplay);
        }
#endif
        else {
            throw YAML::RepresentationException(nodeReference.Mark(), "Missing or invalid mirror format for simulation.");
        }
    }
    else {} // nothing to do
    auto const nodeFit = YAML::requireKey(nodeMirror, csYamlKeyFit);
    if(nodeFit.contains(csYamlKeySpline)) {
        throw YAML::RepresentationException(nodeFit.Mark(), "THB definition is not allowed for the mirror to be measured.");
    }
    else {
        mMirrorFit = std::make_unique<MirrorThbs>(nodeFit, *mNoise, *mDisplay);
    }

    auto const nodeCamera = YAML::requireKey(aNode, csYamlKeyCamera);
    if(mSimulation) {
        mCamera = std::make_unique<CameraSimulated>(nodeCamera, mWavelength, *mNoise, *mMirrorRef, *mMirrorFit, *mDisplay);
    }
    else {
        mCamera = std::make_unique<CameraReal>(nodeCamera, mWavelength, *mNoise, *mMirrorFit, *mDisplay);
    }
    mMirrorFit->setCamera(mCamera.get());

    auto const nodePhaseMeasure = YAML::requireKey(aNode, csYamlKeyPhaseMeasure);
    auto const nodePhaseMeasureType = YAML::requireKey(nodePhaseMeasure, csYamlKeyType);
    auto const phaseMeasureType = nodePhaseMeasureType.as<std::string>();
    if(phaseMeasureType == csPhaseMeasureType3) {
        mPhaseMeasure = std::make_unique<PhaseMeasure3>(nodePhaseMeasure, *mCamera, *mDisplay);
    }
#ifdef USE_CALIBRATION
    else if(phaseMeasureType == csPhaseMeasureType7) {
        mPhaseMeasure = std::make_unique<PhaseMeasure7>(nodePhaseMeasure, *mCamera, *mDisplay);
    }
    else if(phaseMeasureType == csPhaseMeasureTypeDual) {
        mPhaseMeasure = std::make_unique<PhaseMeasureDual>(nodePhaseMeasure, *mCamera, *mDisplay);
    }
#endif
    else {
        throw YAML::RepresentationException(nodePhaseMeasureType.Mark(), "Invalid phaseMeasure type.");
    }

    YAML::Node const nodePos = aNode[csYamlKeyCameraPositions];
    if(nodePos) {
        if(!nodePos.IsSequence() || nodePos.size() != gsCameraPositionCount) {
            throw YAML::RepresentationException(nodePos.Mark(), "Invalid camera positions.");
        }
        else {} // nothing to do
        for(uint32_t i = 0u; i < gsCameraPositionCount; ++i) {
            mCameraPositions[i] = CoordinateTransform(nodePos[i]);
        }
        if(mSimulation) {
            mMirrorFit->setCameraPositions(mCameraPositions);
        }
        else {} // only the targets to aim at, the measurement estimates the real poses from the direct view
        mHasCameraPositions = true;
    }
    else {} // nothing to do

    YAML::Node const nodeAmbientLight = aNode[csYamlKeyAmbientLight];
    if(mSimulation) {
        if(!nodeAmbientLight) {
            throw YAML::RepresentationException(aNode.Mark(), "Missing ambient light.");
        }
        else {} // nothing to do
        if(!nodeAmbientLight.IsSequence() || nodeAmbientLight.size() != gsCameraPositionCount) {
            throw YAML::RepresentationException(nodeAmbientLight.Mark(), "Invalid or missing ambient light.");
        }
        else {} // nothing to do
        // The camera's range must fit the display's, on the optical axis, where cos⁴ is 1. The display's luminance
        // falloff only lowers the signal.
        auto const&  camera  = dynamic_cast<CameraSimulated const&>(*mCamera);
        auto const&  display = dynamic_cast<DisplaySimulated const&>(*mDisplay);
        double const black   = display.getSimulatedLuminance(0.);
        double const white   = display.getSimulatedLuminance(1.);
        double const swing   = camera.getSignal(white - black);
        if(swing < csSignalSwingMin) {
            throw YAML::RepresentationException(nodeCamera.Mark(), std::format(
                "Camera: the fringes span only {:.3f} of full scale, at least {} is needed. Raise exposure or gain, "
                "the display's whiteLuminance, or open fStop.", swing, csSignalSwingMin));
        }
        else {} // nothing to do
        for(uint32_t i = 0u; i < gsCameraPositionCount; ++i) {
            mAmbientLights[i] = nodeAmbientLight[i].as<double>();
            if(!std::isfinite(mAmbientLights[i]) || mAmbientLights[i] < 0.) {
                throw YAML::RepresentationException(nodeAmbientLight[i].Mark(), "Ambient light must be finite and non-negative.");
            }
            else {} // nothing to do
            double const peak = camera.getSignal(white + mAmbientLights[i]);
            if(peak >= csSignalPeakMax) {
                throw YAML::RepresentationException(nodeAmbientLight[i].Mark(), std::format(
                    "Camera: display white with this ambient light gives {:.3f} of full scale, the shot noise needs it "
                    "below {}. Lower exposure or gain, the display's whiteLuminance, or close fStop.", peak, csSignalPeakMax));
            }
            else {} // nothing to do
        }
    }
    else if(nodeAmbientLight) {
        throw YAML::RepresentationException(nodeAmbientLight.Mark(), "Ambient light can't be set for real measurement.");
    }
    else {} // nothing to do

    CoordinateTransform mirrorPosition(requireKey(aNode, csYamlKeyMirrorPosition));
    mMirrorFit->setTransform2world(mirrorPosition);
    if(mMirrorRef) {
        mMirrorRef->setTransform2world(mirrorPosition);
    }
    else {} // nothing to do
}

void Deflectometry::exportTo(YAML::Emitter& aEmitter) const {
    // The constructor chooses these classes by keys, here the keys come back from the classes.
    char const* phaseMeasureType = nullptr;
    if(dynamic_cast<PhaseMeasure3 const*>(mPhaseMeasure.get()) != nullptr) {
        phaseMeasureType = csPhaseMeasureType3;
    }
#ifdef USE_CALIBRATION
    else if(dynamic_cast<PhaseMeasure7 const*>(mPhaseMeasure.get()) != nullptr) {
        phaseMeasureType = csPhaseMeasureType7;
    }
    else if(dynamic_cast<PhaseMeasureDual const*>(mPhaseMeasure.get()) != nullptr) {
        phaseMeasureType = csPhaseMeasureTypeDual;
    }
#endif
    else {
        throw std::logic_error("Deflectometry: no phaseMeasure type for this phase measurement class");
    }
    char const* referenceType = nullptr;
    if(!mMirrorRef) {
        // nothing to do, only simulation has a reference mirror
    }
    else if(dynamic_cast<MirrorThbs const*>(mMirrorRef.get()) != nullptr) {
        referenceType = csYamlKeyThbSpline;
    }
#ifdef USE_CALIBRATION
    else if(dynamic_cast<MirrorZernike const*>(mMirrorRef.get()) != nullptr) {
        referenceType = csYamlKeyZernike;
    }
#endif
    else {
        throw std::logic_error("Deflectometry: no reference key for this mirror class");
    }

    aEmitter << YAML::BeginMap
             << YAML::Key << csYamlKeySimulation << YAML::Value << mSimulation
             << YAML::Key << csYamlKeyWavelength << YAML::Value << YAML::exactPrecision() << mWavelength
             << YAML::Key << csYamlKeyThreads << YAML::Value << mThreadCount
             << YAML::Key << csYamlKeyNoise << YAML::Value;
    mNoise->exportTo(aEmitter);
    aEmitter << YAML::Key << csYamlKeyPhaseMeasure << YAML::Value << YAML::BeginMap
             << YAML::Key << csYamlKeyType << YAML::Value << phaseMeasureType;
    mPhaseMeasure->exportEntries(aEmitter);
    aEmitter << YAML::EndMap
             << YAML::Key << csYamlKeyCamera << YAML::Value;
    mCamera->exportTo(aEmitter);
    if(mHasCameraPositions) {
        aEmitter << YAML::Key << csYamlKeyCameraPositions << YAML::Value << YAML::BeginSeq;
        for(auto const& position : mCameraPositions) {
            position.exportTo(aEmitter);
        }
        aEmitter << YAML::EndSeq;
    }
    else {} // nothing to do
    if(mSimulation) {
        aEmitter << YAML::Key << csYamlKeyAmbientLight << YAML::Value << YAML::Flow << YAML::exactPrecision()
                 << std::vector<double>(mAmbientLights.begin(), mAmbientLights.end());
    }
    else {} // nothing to do
    aEmitter << YAML::Key << csYamlKeyMirrorPosition << YAML::Value;
    mMirrorFit->getTransform2world().exportTo(aEmitter);
    // The mirror node holds the reference mirror and the fit node of the measured one.
    aEmitter << YAML::Key << csYamlKeyMirror << YAML::Value << YAML::BeginMap;
    if(mMirrorRef) {
        aEmitter << YAML::Key << csYamlKeyReference << YAML::Value << YAML::BeginMap
                 << YAML::Key << referenceType << YAML::Value;
        mMirrorRef->exportTo(aEmitter);
        aEmitter << YAML::EndMap;
    }
    else {} // nothing to do
    aEmitter << YAML::Key << csYamlKeyFit << YAML::Value;
    mMirrorFit->exportTo(aEmitter);
    aEmitter << YAML::EndMap
             << YAML::Key << csYamlKeyDisplay << YAML::Value;
    mDisplay->exportTo(aEmitter);
    aEmitter << YAML::EndMap;
}

void Deflectometry::setCameraPosition(uint32_t const aIndex, CoordinateTransform const& aPosition) {
    if(!mSimulation) {
        throw std::logic_error("Deflectometry: only simulation sets the camera positions");
    }
    else {} // nothing to do
    mCameraPositions.at(aIndex) = aPosition;
    mMirrorFit->setCameraPositions(mCameraPositions);
    mHasCameraPositions = true;
}

AimingOverlay Deflectometry::getAimingOverlay(uint32_t const aIndex) const {
    constexpr uint32_t cRimPoints = 360u;
    CoordinateTransform const& target    = mCameraPositions.at(aIndex);
    auto const* const          reference = dynamic_cast<MirrorThbs const*>(mMirrorRef.get());
    MirrorThbs const&          rimSource = (reference != nullptr && reference->hasSurface()) ? *reference : *mMirrorFit;
    return computeAimingOverlay(*mCamera, *mDisplay, rimSource.getRim(cRimPoints),
                                mHasCameraPositions ? &target : nullptr);
}

cv::Mat Deflectometry::captureSimulated(uint32_t const aIndex) {
    if(!mSimulation) {
        throw std::logic_error("Deflectometry: only the simulated camera renders");
    }
    else {} // nothing to do
    mCamera->setTransform2world(mCameraPositions.at(aIndex));
    return mCamera->capture();
}

void Deflectometry::run(Observer& aObserver) {
    // The shares of the steps are guesses until the steps are implemented and timed.
    ProgressScope const whole(aObserver);

    ProgressScope const acquisition(whole, 0., .4);
    acquisition.message("Acquiring the fringe patterns");
    acquisition.step(0.);
    std::this_thread::sleep_for(400ms);
    // TODO display and capture the patterns of mPhaseMeasure, call acquisition.step() after each pattern
    acquisition.step(1.);

    ProgressScope const decoding(whole, .4, .5);
    decoding.message("Decoding the phases");
    std::this_thread::sleep_for(100ms);
    // TODO decode the phase maps, call decoding.step() after each camera position
    decoding.step(1.);

    ProgressScope const fit(whole, .5, 1.);
    fit.message("Fitting the mirror surface");
    std::this_thread::sleep_for(500ms);
    // TODO obtain camera positions for real run and set them to mCameraPositions, mMirrorFit
    // TODO fit, call fit.step() after each iteration
    fit.step(1.);
}

}
