#include "CameraSimulated.h"
#include "yamlHelpers.h"

#include <cstddef>
#include <string>

namespace deflectometry {

CameraSimulated::CameraSimulated(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise, Mirror& aMirrorRef,
                                 MirrorThbs& aMirrorFit, Display& aDisplay)
    : Camera(aNode, aWavelength, aNoise, aMirrorFit, aDisplay)
    , mMirrorRef(aMirrorRef) {
#ifndef USE_CALIBRATION
    if(!aNode.contains(csYamlKeyCalibration)) {
        throw YAML::RepresentationException(aNode.Mark(),
                                            "Camera: calibration is required in simulation without the calibration code");
    }
    else {} // nothing to do
#endif
    auto const nodeSimulated        = YAML::requireKey(aNode, csYamlKeySimulated);
    mResponsivityGiven = nodeSimulated.contains(csYamlKeyResponsivity);
    if(mResponsivityGiven) {
        auto const nodeResponsivity = nodeSimulated[csYamlKeyResponsivity];
        mResponsivity = nodeResponsivity.as<double>();
        if(!(std::isfinite(mResponsivity) && mResponsivity > 0.)) {
            throw YAML::RepresentationException(nodeResponsivity.Mark(), "Camera: responsivity must be positive");
        }
        else {} // nothing to do
    }
    else {
        double const pixelSide = mPixelSize * 1e-3;  // m, because lux is lumen per m²
        mResponsivity = pixelSide * pixelSide * mQuantumEfficiency * csPhotonsPerLumen;
    }
    auto const nodeLensTransmission = YAML::requireKey(nodeSimulated, csYamlKeyLensTransmission);
    mLensTransmission = nodeLensTransmission.as<double>();
    if(!(mLensTransmission > 0. && mLensTransmission <= 1.)) {
        throw YAML::RepresentationException(nodeLensTransmission.Mark(), "Camera: lensTransmission must be in (0 : 1]");
    }
    else {} // nothing to do
    auto const nodeTransferFunction = YAML::requireKey(nodeSimulated, csYamlKeyTransferFunction);
    mSimulatedTransferFunction = PolynomApprox(nodeTransferFunction);
    if(mSimulatedTransferFunction.getVariableCount() != 1u) {
        throw YAML::RepresentationException(nodeTransferFunction.Mark(), "Camera: simulated transferFunction must have one variable");
    }
    else {} // nothing to do
    YAML::Node const nodeFrontFromSensor = nodeSimulated[csYamlKeyFrontFromSensor];
    YAML::Node const nodeOpenFstop       = nodeSimulated[csYamlKeyOpenFstop];
    if(nodeSimulated.contains(csYamlKeyLens)) {
        YAML::Node const nodeLens = nodeSimulated[csYamlKeyLens];
        if(!nodeOpenFstop) {
            throw YAML::RepresentationException(nodeLens.Mark(), "Camera: lens needs an openFstop");
        }
        else {} // nothing to do
        mOpenFstop = nodeOpenFstop.as<double>();
        if(!(std::isfinite(mOpenFstop) && mOpenFstop > 0.)) {
            throw YAML::RepresentationException(nodeOpenFstop.Mark(), "Camera: openFstop must be positive");
        }
        else if(mFstop < mOpenFstop) {
            throw YAML::RepresentationException(nodeOpenFstop.Mark(), "Camera: fStop can't open the lens beyond openFstop");
        }
        else {} // nothing to do
        // The entrance pupil is the image of the stop through the surfaces before it, so its radius, which is
        // proportional to 1 / f-stop, is proportional to the stop radius.
        mLensElements = readLens(nodeLens, mOpenFstop / mFstop);
        if(!nodeFrontFromSensor) {
            throw YAML::RepresentationException(nodeLens.Mark(), "Camera: lens needs a frontFromSensor");
        }
        else {} // nothing to do
        mFrontFromSensor = nodeFrontFromSensor.as<double>();
        double lastSurface = 0.;  // distance of the last lens surface from the front vertex
        for(std::size_t i = 0u; i + 1u < mLensElements.size(); ++i) {
            lastSurface += mLensElements[i].mThickness;
        }
        if(!(mFrontFromSensor > lastSurface)) {
            throw YAML::RepresentationException(nodeFrontFromSensor.Mark(), "Camera: frontFromSensor must put the sensor behind the last lens surface");
        }
        else {} // nothing to do
    }
    else if(nodeFrontFromSensor) {
        throw YAML::RepresentationException(nodeFrontFromSensor.Mark(), "Camera: frontFromSensor needs a lens");
    }
    else if(nodeOpenFstop) {
        throw YAML::RepresentationException(nodeOpenFstop.Mark(), "Camera: openFstop needs a lens");
    }
    else {} // nothing to do
}

// The lens node is a sequence of surfaces and exactly one stop, in the order of goptical's Lens::add_surface()
// and Lens::add_stop() calls. The first one is at z = 0 of the lens frame, and every thickness is the distance
// to the next one, the last one to the exit plane. A surface:
//   roc:       radius of curvature, 0 for flat, otherwise at least the radius
//   radius:    radius of the circular aperture
//   thickness: distance to the next surface
//   material:  glass after the surface, until the next one. Without it, the environment, which is air.
// A stop: {stop: {radius: ..., thickness: ...}}, with the radius of the fully open lens, at openFstop. The actual
// radius is that times aStopScale.
// The simulated node also has frontFromSensor next to the lens: the distance of the front vertex, the first surface,
// from the sensor. It sets the focus, so the last thickness doesn't have to. And openFstop, the f-stop belonging
// to the stop radius of the lens node.
std::vector<CameraSimulated::LensElement> CameraSimulated::readLens(YAML::Node const& aNodeLens, double const aStopScale) {
    if(!aNodeLens.IsSequence() || aNodeLens.size() == 0u) {
        throw YAML::RepresentationException(aNodeLens.Mark(), "Camera: lens must be a non-empty sequence");
    }
    else {} // nothing to do
    auto readRadius = [](YAML::Node const& aNode) {
        YAML::Node const nodeRadius = YAML::requireKey(aNode, csYamlKeyRadius);
        double const     result     = nodeRadius.as<double>();
        if(!(result > 0.) || !std::isfinite(result)) {
            throw YAML::RepresentationException(nodeRadius.Mark(), "Camera: lens radius must be positive");
        }
        else {} // nothing to do
        return result;
    };
    auto readThickness = [](YAML::Node const& aNode) {
        YAML::Node const nodeThickness = YAML::requireKey(aNode, csYamlKeyThickness);
        double const     result        = nodeThickness.as<double>();
        if(!(result >= 0.) || !std::isfinite(result)) {
            throw YAML::RepresentationException(nodeThickness.Mark(), "Camera: lens thickness must not be negative");
        }
        else {} // nothing to do
        return result;
    };

    std::vector<LensElement> result;
    bool                     hasStop = false;
    for(auto const& nodeElement : aNodeLens) {
        if(nodeElement.contains(csYamlKeyStop)) {
            if(hasStop) {
                throw YAML::RepresentationException(nodeElement.Mark(), "Camera: lens can have only one stop");
            }
            else {} // nothing to do
            YAML::Node const nodeStop = nodeElement[csYamlKeyStop];
            LensElement      element;
            element.mStop       = true;
            element.mOpenRadius = readRadius(nodeStop);
            element.mRadius     = element.mOpenRadius * aStopScale;
            element.mThickness  = readThickness(nodeStop);
            result.push_back(element);
            hasStop = true;
        }
        else {
            LensElement      element;
            element.mRadius          = readRadius(nodeElement);
            YAML::Node const nodeRoc = YAML::requireKey(nodeElement, csYamlKeyRoc);
            element.mRoc             = nodeRoc.as<double>();
            if(!std::isfinite(element.mRoc) || (element.mRoc != 0. && std::abs(element.mRoc) < element.mRadius)) {
                throw YAML::RepresentationException(nodeRoc.Mark(), "Camera: lens roc must be 0 or at least the radius");
            }
            else {} // nothing to do
            if(nodeElement.contains(csYamlKeyMaterial)) {
                YAML::Node const nodeMaterial = nodeElement[csYamlKeyMaterial];
                YAML::Node const nodeType     = YAML::requireKey(nodeMaterial, csYamlKeyType);
                if(nodeType.as<std::string>() != cYamlValueAbbeVd) {
                    throw YAML::RepresentationException(nodeType.Mark(), "Camera: lens material type must be AbbeVd");
                }
                else {} // nothing to do
                YAML::Node const nodeNd = YAML::requireKey(nodeMaterial, csYamlKeyNd);
                YAML::Node const nodeVd = YAML::requireKey(nodeMaterial, csYamlKeyVd);
                double const     nd     = nodeNd.as<double>();
                double const     vd     = nodeVd.as<double>();
                if(!(nd >= 1.) || !std::isfinite(nd)) {
                    throw YAML::RepresentationException(nodeNd.Mark(), "Camera: lens material n_d must be at least 1");
                }
                else if(!(vd > 0.) || !std::isfinite(vd)) {
                    throw YAML::RepresentationException(nodeVd.Mark(), "Camera: lens material V_d must be positive");
                }
                else {} // nothing to do
                element.mHasMaterial = true;
                element.mNd          = nd;
                element.mVd          = vd;
            }
            else {} // nothing to do
            element.mThickness = readThickness(nodeElement);
            result.push_back(element);
        }
    }
    if(!hasStop) {
        throw YAML::RepresentationException(aNodeLens.Mark(), "Camera: lens needs a stop for fStop");
    }
    else {} // nothing to do
    return result;
}

// After what Camera writes, the simulated node: the responsivity if it was read, lensTransmission, then with a lens
// frontFromSensor, openFstop and the lens in the form readLens() reads, one flow map per element as in the blueprint.
// The stop gets its radius as read, at openFstop.
void CameraSimulated::exportEntries(YAML::Emitter& aEmitter) const {
    Camera::exportEntries(aEmitter);
    aEmitter << YAML::Key << csYamlKeySimulated << YAML::Value << YAML::BeginMap;
    if(mResponsivityGiven) {
        aEmitter << YAML::Key << csYamlKeyResponsivity << YAML::Value << YAML::exactPrecision() << mResponsivity;
    }
    else {} // nothing to do
    aEmitter << YAML::Key << csYamlKeyLensTransmission << YAML::Value << YAML::exactPrecision() << mLensTransmission
             << YAML::Key << csYamlKeyTransferFunction << YAML::Value;
    mSimulatedTransferFunction.exportTo(aEmitter);
    if(!mLensElements.empty()) {
        aEmitter << YAML::Key << csYamlKeyFrontFromSensor << YAML::Value << YAML::exactPrecision() << mFrontFromSensor
                 << YAML::Key << csYamlKeyOpenFstop << YAML::Value << YAML::exactPrecision() << mOpenFstop
                 << YAML::Key << csYamlKeyLens << YAML::Value << YAML::BeginSeq;
        for(auto const& element : mLensElements) {
            if(element.mStop) {
                aEmitter << YAML::Flow << YAML::BeginMap
                         << YAML::Key << csYamlKeyStop << YAML::Value << YAML::exactPrecision() << YAML::BeginMap
                         << YAML::Key << csYamlKeyRadius    << YAML::Value << element.mOpenRadius
                         << YAML::Key << csYamlKeyThickness << YAML::Value << element.mThickness
                         << YAML::EndMap
                         << YAML::EndMap;
            }
            else {
                aEmitter << YAML::Flow << YAML::exactPrecision() << YAML::BeginMap
                         << YAML::Key << csYamlKeyRoc       << YAML::Value << element.mRoc
                         << YAML::Key << csYamlKeyRadius    << YAML::Value << element.mRadius
                         << YAML::Key << csYamlKeyThickness << YAML::Value << element.mThickness;
                if(element.mHasMaterial) {
                    aEmitter << YAML::Key << csYamlKeyMaterial << YAML::Value << YAML::exactPrecision() << YAML::BeginMap
                             << YAML::Key << csYamlKeyType << YAML::Value << cYamlValueAbbeVd
                             << YAML::Key << csYamlKeyNd   << YAML::Value << element.mNd
                             << YAML::Key << csYamlKeyVd   << YAML::Value << element.mVd
                             << YAML::EndMap;
                }
                else {} // nothing to do
                aEmitter << YAML::EndMap;
            }
        }
        aEmitter << YAML::EndSeq;
    }
    else {} // nothing to do
    aEmitter << YAML::EndMap;
}

}
