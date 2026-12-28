#include "Camera.h"
#include "util/yamlHelpers.h"

#include <cmath>
#include <limits>
#include <vector>

namespace deflectometry {

Camera::Camera(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise, MirrorThbs& aMirrorFit,
               Display& aDisplay)
    : Device(aNode, aWavelength)
    , mNoise(aNoise)
    , mMirrorFit(aMirrorFit)
    , mDisplay(aDisplay) {
    updateTransform2mirror();  // mTransform2world is still the identity here
    mDirectCalibrationViewBand = YAML::readPositive<double>(aNode, csYamlKeyDcvb);
    if(mDirectCalibrationViewBand >= 0.8) {
        throw YAML::RepresentationException(aNode[csYamlKeyDcvb].Mark(), "Camera: directCalibrationViewBand must be in (0 : 0.8)");
    }
    else {} // nothing to do
    mFstop      = YAML::readPositive<double>(aNode, csYamlKeyFstop);
    mExposure   = YAML::readPositive<double>(aNode, csYamlKeyExposure);
    mGainDb     = YAML::readNonNegative<double>(aNode, csYamlKeyGain);
    mGainFactor = std::pow(10.0, mGainDb / 20.0);
    mFullWell   = YAML::readPositive<double>(aNode, csYamlKeyFullWell);
    mQuantumEfficiency = YAML::readPositive<double>(aNode, csYamlKeyQuantumEfficiency);
    if(mQuantumEfficiency > 1.0) {
        throw YAML::RepresentationException(aNode[csYamlKeyQuantumEfficiency].Mark(), "Camera: quantumEfficiency must be in (0 : 1]");
    }
    else {} // nothing to do
    if(aNode.contains(csYamlKeyFocalLength)) {
        mFocalLength = YAML::readPositive<double>(aNode, csYamlKeyFocalLength);
    }
    else {} // nothing to do
    if(aNode.contains(csYamlKeyCalibration)) {
        auto const nodeCalibration         = aNode[csYamlKeyCalibration];
        mCalibrationDate = Timestamp::read(YAML::requireKey(nodeCalibration, csYamlKeyDate));
        auto const nodeTransferFunction    = YAML::requireKey(nodeCalibration, csYamlKeyTransferFunction);
        auto const nodeVignetting          = YAML::requireKey(nodeCalibration, csYamlKeyVignetting);
        auto const nodeVignettingOuter     = YAML::requireKey(nodeVignetting, csYamlKeyOuter);
        auto const nodeVignettingInner     = YAML::requireKey(nodeVignetting, csYamlKeyInner);
        auto const nodeEntrancePupilX      = YAML::requireKey(nodeCalibration, csYamlKeyEntrancePupilX);
        auto const nodeEntrancePupilY      = YAML::requireKey(nodeCalibration, csYamlKeyEntrancePupilY);
        auto const nodeConjugatePointX     = YAML::requireKey(nodeCalibration, csYamlKeyConjugatePointX);
        auto const nodeConjugatePointY     = YAML::requireKey(nodeCalibration, csYamlKeyConjugatePointY);
        auto const nodeConjugatePointZ     = YAML::requireKey(nodeCalibration, csYamlKeyConjugatePointZ);
        mCorrectingTransferFunction = PolynomApprox(nodeTransferFunction);
        mVignettingOuter = PolynomApprox(nodeVignettingOuter);
        mVignettingInner = PolynomApprox(nodeVignettingInner);
        mEntrancePupilX  = PolynomApprox(nodeEntrancePupilX);
        mEntrancePupilY  = PolynomApprox(nodeEntrancePupilY);
        mConjugatePointX = PolynomApprox(nodeConjugatePointX);
        mConjugatePointY = PolynomApprox(nodeConjugatePointY);
        mConjugatePointZ = PolynomApprox(nodeConjugatePointZ);
        if(mCorrectingTransferFunction.getVariableCount() != 1u) {
            throw YAML::RepresentationException(nodeTransferFunction.Mark(), "Camera: transferFunction must have one variable");
        }
        else if(mVignettingOuter.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeVignettingOuter.Mark(), "Camera: vignetting outer must have two variables");
        }
        else if(mVignettingInner.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeVignettingInner.Mark(), "Camera: vignetting inner must have two variables");
        }
        else if(mEntrancePupilX.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeEntrancePupilX.Mark(), "Camera: entrancePupilX must have two variables");
        }
        else if(mEntrancePupilY.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeEntrancePupilY.Mark(), "Camera: entrancePupilY must have two variables");
        }
        else if(mConjugatePointX.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeConjugatePointX.Mark(), "Camera: conjugatePointX must have two variables");
        }
        else if(mConjugatePointY.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeConjugatePointY.Mark(), "Camera: conjugatePointY must have two variables");
        }
        else if(mConjugatePointZ.getVariableCount() != 2u) {
            throw YAML::RepresentationException(nodeConjugatePointZ.Mark(), "Camera: conjugatePointZ must have two variables");
        }
        else {} // nothing to do
        auto const nodeSpread         = YAML::requireKey(nodeCalibration, csYamlKeySpread);
        mSpreadMiddle   = YAML::readFinite<double>(nodeSpread, csYamlKeyMiddle);
        mSpreadLongEdge = YAML::readFinite<double>(nodeSpread, csYamlKeyLongEdge);
        mCalibrated = true;
    }
    else {} // nothing to do
}

bool Camera::project(Eigen::Vector3d const& aPoint, Eigen::Vector2d& aPixel) const {
    constexpr uint32_t cMaxIterations = 30u;
    constexpr uint32_t cMaxHalvings   = 20u;    // of a Newton step that doesn't get closer
    constexpr double   cTolerance     = 1e-9;   // the miss relative to the depth, in radians
    if(!mCalibrated || !(aPoint.z() > 0.)) {
        return false;
    }
    else {} // nothing to do
    double const        depth = aPoint.z();
    std::vector<double> variables(2u);  // reused, so the iteration doesn't allocate
    std::vector<double> gradient(2u);
    // The value of aPolynom at variables. Its gradient goes into aGradient, a row of a Jacobian.
    auto const evaluate = [&variables, &gradient](PolynomApprox const& aPolynom, auto&& aGradient) {
        double const result = aPolynom.evalWithGradient(variables, gradient);
        aGradient << gradient[0], gradient[1];
        return result;
    };
    // Where the ray of aSensor crosses the plane z = depth, minus aPoint, and its exact Jacobian over aSensor. The
    // ray starts at the entrance pupil crossing p = (x, y, 0) and passes through the conjugate point c, so with
    // r = depth / c_z the miss is p + (c - p)·r - aPoint, and its derivative is
    // p'·(1 - r) + c'·r - (c - p)·r·c_z' / c_z. False if the conjugate point isn't in front or the result isn't
    // finite.
    auto const getMiss = [&](Eigen::Vector2d const& aSensor, Eigen::Vector2d& aMiss, Eigen::Matrix2d& aJacobian) {
        variables[0] = aSensor.x();
        variables[1] = aSensor.y();
        Eigen::Vector2d    pupil;
        Eigen::Vector2d    conjugate;
        Eigen::Matrix2d    pupilJacobian;      // rows: the x and y of the point, columns: the sensor x and y
        Eigen::Matrix2d    conjugateJacobian;
        Eigen::RowVector2d conjugateZgradient;
        double const conjugateZ = evaluate(mConjugatePointZ, conjugateZgradient);
        pupil.x()     = evaluate(mEntrancePupilX,  pupilJacobian.row(0));
        pupil.y()     = evaluate(mEntrancePupilY,  pupilJacobian.row(1));
        conjugate.x() = evaluate(mConjugatePointX, conjugateJacobian.row(0));
        conjugate.y() = evaluate(mConjugatePointY, conjugateJacobian.row(1));
        double const ratio = depth / conjugateZ;
        aMiss     = pupil + (conjugate - pupil) * ratio - aPoint.head<2>();
        aJacobian = pupilJacobian * (1. - ratio) + conjugateJacobian * ratio
                  - (conjugate - pupil) * (ratio / conjugateZ) * conjugateZgradient;
        return conjugateZ > 0. && aMiss.allFinite() && aJacobian.allFinite();
    };
    Eigen::Vector2d sensor = Eigen::Vector2d::Zero();
    Eigen::Vector2d miss;
    Eigen::Matrix2d jacobian;
    if(!getMiss(sensor, miss, jacobian)) {
        return false;
    }
    else {} // nothing to do
    for(uint32_t iteration = 0u; iteration < cMaxIterations; ++iteration) {
        if(miss.norm() <= cTolerance * depth) {
            aPixel = Eigen::Vector2d(sensor.x() / mPixelSize + .5 * mWidth, sensor.y() / mPixelSize + .5 * mHeight);
            return true;
        }
        else {} // nothing to do
        double const determinant = jacobian(0, 0) * jacobian(1, 1) - jacobian(0, 1) * jacobian(1, 0);
        if(!(std::abs(determinant) > 0.)) {
            return false;
        }
        else {} // nothing to do
        Eigen::Vector2d const step(( jacobian(1, 1) * miss.x() - jacobian(0, 1) * miss.y()) / determinant,
                                   (-jacobian(1, 0) * miss.x() + jacobian(0, 0) * miss.y()) / determinant);
        double          scale = 1.;
        bool            closer = false;
        Eigen::Vector2d next;
        Eigen::Vector2d nextMiss;
        Eigen::Matrix2d nextJacobian;   // the accepted step's Jacobian serves the next iteration
        for(uint32_t halving = 0u; halving < cMaxHalvings && !closer; ++halving) {
            next   = sensor - scale * step;
            closer = getMiss(next, nextMiss, nextJacobian) && nextMiss.norm() < miss.norm();
            scale *= .5;
        }
        if(!closer) {
            return false;
        }
        else {} // nothing to do
        sensor   = next;
        miss     = nextMiss;
        jacobian = nextJacobian;
    }
    return false;
}

double Camera::getFocalLength() const {
    double result = mFocalLength;
    if(mCalibrated) {
        std::vector<double> const centre(2u, 0.);
        std::vector<double>       gradientX;
        std::vector<double>       gradientY;
        double const distance = mConjugatePointZ.eval(centre);
        mConjugatePointX.evalWithGradient(centre, gradientX);
        mConjugatePointY.evalWithGradient(centre, gradientY);
        double const magnification = .5 * (1. / gradientX[0] + 1. / gradientY[1]);
        if(distance > 0. && magnification > 0. && std::isfinite(distance) && std::isfinite(magnification)) {
            result = distance * magnification / (1. + magnification);
        }
        else {
            result = std::numeric_limits<double>::quiet_NaN();
        }
    }
    else {} // nothing to do
    return result;
}

void Camera::exportEntries(YAML::Emitter& aEmitter) const {
    Device::exportEntries(aEmitter);
    aEmitter << YAML::Key << csYamlKeyDcvb << YAML::Value << YAML::exactPrecision() << mDirectCalibrationViewBand;
    aEmitter << YAML::Key << csYamlKeyExposure << YAML::Value << YAML::exactPrecision() << mExposure;
    aEmitter << YAML::Key << csYamlKeyGain     << YAML::Value << YAML::exactPrecision() << mGainDb;
    aEmitter << YAML::Key << csYamlKeyFullWell << YAML::Value << YAML::exactPrecision() << mFullWell;
    aEmitter << YAML::Key << csYamlKeyQuantumEfficiency << YAML::Value << YAML::exactPrecision() << mQuantumEfficiency;
    aEmitter << YAML::Key << csYamlKeyFstop << YAML::Value << YAML::exactPrecision() << mFstop;
    if(mFocalLength > 0.) {
        aEmitter << YAML::Key << csYamlKeyFocalLength << YAML::Value << YAML::exactPrecision() << mFocalLength;
    }
    else {} // nothing to do
    if(mCalibrated) {
        aEmitter << YAML::Key << csYamlKeyCalibration << YAML::Value << YAML::BeginMap
                 << YAML::Key << csYamlKeyDate << YAML::Value << mCalibrationDate.toString()
                 << YAML::Key << csYamlKeyTransferFunction << YAML::Value;
        mCorrectingTransferFunction.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeyVignetting << YAML::Value << YAML::BeginMap
                 << YAML::Key << csYamlKeyOuter << YAML::Value;
        mVignettingOuter.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeyInner << YAML::Value;
        mVignettingInner.exportTo(aEmitter);
        aEmitter << YAML::EndMap
                 << YAML::Key << csYamlKeyEntrancePupilX << YAML::Value;
        mEntrancePupilX.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeyEntrancePupilY << YAML::Value;
        mEntrancePupilY.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeyConjugatePointX << YAML::Value;
        mConjugatePointX.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeyConjugatePointY << YAML::Value;
        mConjugatePointY.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeyConjugatePointZ << YAML::Value;
        mConjugatePointZ.exportTo(aEmitter);
        aEmitter << YAML::Key << csYamlKeySpread << YAML::Value << YAML::BeginMap
                 << YAML::Key << csYamlKeyMiddle   << YAML::Value << YAML::exactPrecision() << mSpreadMiddle
                 << YAML::Key << csYamlKeyLongEdge << YAML::Value << YAML::exactPrecision() << mSpreadLongEdge
                 << YAML::EndMap
                 << YAML::EndMap;
    }
    else {} // nothing to do
}

}
