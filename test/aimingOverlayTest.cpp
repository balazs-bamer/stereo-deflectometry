// Camera::project against the pinhole of the ideal test calibration, and inverting a calibration with distortion and
// an entrance pupil shift. Camera::getFocalLength from the calibration or, uncalibrated, from the focalLength key,
// which the simulation with the calibration code replaces with its traced lens's. Deflectometry::getAimingOverlay: the band edge and the centre, and the ghost of the test
// layout against an independent pinhole projection, the rim on the reference mirror's surface in simulation and in the
// vertex plane for real, the screen's bottom edge, which is all of the screen the cameras see, and the two
// positions mirroring each other. Real target poses are read and written back, and without them or without a camera
// calibration there is no ghost.

#include "Deflectometry.h"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>


namespace {

namespace fs = std::filesystem;

// The test files' layout and camera.
constexpr double cWidth        = 3840.;
constexpr double cHeight       = 2160.;
constexpr double cPixelSize    = 0.0029;
constexpr double cBand         = 0.3;
constexpr double cDomainX      = 5.568;          // the half span of the calibration polynomials' sensor x
constexpr double cDomainY      = 3.132;
constexpr double cConjugateX   = 109.426432773;  // conjugatePointX at the domain's edge
constexpr double cConjugateY   = 61.552368435;
constexpr double cConjugateZ   = 513.9;
constexpr double cScreenRight  = 1920. * 0.4845 / 2.;
constexpr double cScreenBottom = 1080. * 0.4845 / 2.;
constexpr double cRimRadius    = 80.;
constexpr double cRimSag       = cRimRadius * cRimRadius / 640.;  // of the reference paraboloid
constexpr uint32_t cRimPoints  = 360u;  // as Deflectometry::getAimingOverlay() takes them
// The image distance of the ideal calibration's pinhole: the sensor x over the angle's tangent.
constexpr double cImageDistance = cConjugateZ * cDomainX / cConjugateX;

YAML::Node load(std::string const& aName) {
  return YAML::LoadFile((fs::path(DEFLECTOMETRY_TEST_SOURCE_DIR) / aName).string());
}

// The pinhole of the ideal calibration at the pose aCamera2world: the world point aPoint in pixel coordinates.
Eigen::Vector2d projectPinhole(deflectometry::CoordinateTransform const& aCamera2world, Eigen::Vector3d const& aPoint) {
  Eigen::Vector3d const inCamera = aCamera2world.getBackward() * aPoint;
  return Eigen::Vector2d(inCamera.x() / inCamera.z() * cImageDistance / cPixelSize + cWidth / 2.,
                         inCamera.y() / inCamera.z() * cImageDistance / cPixelSize + cHeight / 2.);
}

// The rim point i of the test mirror in world coordinates, with aSag along the mirror normal.
Eigen::Vector3d getRimPoint(YAML::Node const& aRoot, uint32_t const aIndex, double const aSag) {
  deflectometry::CoordinateTransform const mirror(aRoot["mirrorPosition"]);
  double const angle = 2. * std::numbers::pi * aIndex / cRimPoints;
  return mirror.getForward() * Eigen::Vector3d(cRimRadius * std::cos(angle), cRimRadius * std::sin(angle), aSag);
}

// The overlay's rim is one closed polyline, the rim points in order, the first repeated at the end, each the pinhole's
// projection from position aPosition.
void expectRim(YAML::Node const& aRoot, deflectometry::AimingOverlay const& aOverlay, uint32_t const aPosition,
               double const aSag) {
  ASSERT_EQ(aOverlay.mMirrorRim.size(), 1u);
  deflectometry::Locations2d const& rim = aOverlay.mMirrorRim.front();
  ASSERT_EQ(rim.cols(), static_cast<Eigen::Index>(cRimPoints) + 1);
  EXPECT_LT((rim.col(0) - rim.col(cRimPoints)).norm(), 1e-12);
  deflectometry::CoordinateTransform const camera(aRoot["cameraPositions"][aPosition]);
  for(uint32_t i = 0u; i < cRimPoints; ++i) {
    Eigen::Vector2d const expected = projectPinhole(camera, getRimPoint(aRoot, i, aSag));
    EXPECT_LT((rim.col(i) - expected).norm(), 1e-4) << "point " << i;
  }
}

}

TEST(CameraProject, MatchesThePinholeOfTheIdealCalibration) {
  deflectometry::Deflectometry const experiment(load("idealSimulationPhase3ThbSpline.yaml"));
  deflectometry::Camera const& camera = experiment.getCamera();
  Eigen::Vector2d pixel;
  ASSERT_TRUE(camera.project(Eigen::Vector3d(0., 0., 500.), pixel));
  EXPECT_NEAR(pixel.x(), cWidth / 2., 1e-6);
  EXPECT_NEAR(pixel.y(), cHeight / 2., 1e-6);
  for(Eigen::Vector3d const point : {Eigen::Vector3d(10., -5., 500.), Eigen::Vector3d(-120., 80., 900.),
                                     Eigen::Vector3d(400., 300., 200.)}) {  // the last far outside the image
    ASSERT_TRUE(camera.project(point, pixel)) << point.transpose();
    EXPECT_NEAR(pixel.x(), point.x() / point.z() * cImageDistance / cPixelSize + cWidth / 2., 1e-4);
    EXPECT_NEAR(pixel.y(), point.y() / point.z() * cImageDistance / cPixelSize + cHeight / 2., 1e-4);
  }
  EXPECT_FALSE(camera.project(Eigen::Vector3d(0., 0., -500.), pixel));
  EXPECT_FALSE(camera.project(Eigen::Vector3d(10., 0., 0.), pixel));
}

// A cubic distortion along x and an entrance pupil crossing that moves with x: the projection finds the sensor point
// whose ray the test traces forward.
TEST(CameraProject, InvertsTheRayModel) {
  constexpr double cCubic      = 3.;    // conjugatePointX at the domain's edge, added by the cubic term
  constexpr double cPupilShift = 0.5;   // entrancePupilX at the domain's edge
  constexpr double cDepth      = 800.;  // of the traced points
  YAML::Node node = load("idealSimulationPhase3ThbSpline.yaml");
  YAML::Node calibration = node["camera"]["calibration"];
  calibration["conjugatePointX"]["degrees"]      = std::vector<int>{3, 0};
  calibration["conjugatePointX"]["coefficients"] = std::vector<double>{0., cConjugateX, 0., cCubic};
  calibration["entrancePupilX"]["degrees"]       = std::vector<int>{1, 0};
  calibration["entrancePupilX"]["coefficients"]  = std::vector<double>{0., cPupilShift};
  deflectometry::Deflectometry const experiment(node);
  deflectometry::Camera const& camera = experiment.getCamera();
  for(double const x : {-3.5, -1., 0., 0.7, 3.5}) {
    for(double const y : {-2.9, 0., 1.3, 2.9}) {
      double const          u = x / cDomainX;  // the polynomials' normed variables
      double const          v = y / cDomainY;
      Eigen::Vector3d const pupil(cPupilShift * u, 0., 0.);
      Eigen::Vector3d const conjugate(cConjugateX * u + cCubic * u * u * u, cConjugateY * v, cConjugateZ);
      Eigen::Vector3d const point = pupil + (conjugate - pupil) * (cDepth / cConjugateZ);
      Eigen::Vector2d       pixel;
      ASSERT_TRUE(camera.project(point, pixel)) << x << ", " << y;
      EXPECT_NEAR(pixel.x(), x / cPixelSize + cWidth / 2., 1e-4) << x << ", " << y;
      EXPECT_NEAR(pixel.y(), y / cPixelSize + cHeight / 2., 1e-4) << x << ", " << y;
    }
  }
}

// The ideal calibration images the object at the image centre from s = conjugatePointZ with the magnification
// m = cDomainX / cConjugateX, the same along y, so the thin-lens equation gives f = s·m / (1 + m), 24.88 mm. A
// calibrated camera derives it so, whatever its focalLength key says.
TEST(CameraFocalLength, IsDerivedFromTheCalibration) {
  double const magnification = cDomainX / cConjugateX;
  ASSERT_NEAR(cDomainY / cConjugateY, magnification, 1e-11);
  double const expected = cConjugateZ * magnification / (1. + magnification);
  EXPECT_NEAR(expected, 24.8829, 1e-4);
  for(std::string const name : {"idealSimulationPhase3ThbSpline.yaml", "idealRealPhase3ThbSpline.yaml"}) {
    YAML::Node node = load(name);
    node["camera"]["focalLength"] = 50.;
    deflectometry::Deflectometry const experiment(node);
    EXPECT_NEAR(experiment.getCamera().getFocalLength(), expected, 1e-9 * expected) << name;
  }
}

// An uncalibrated real camera has only the focalLength key: without it the focal length is unknown and not written,
// with it the typed-in value is used and written back. It must be a positive number.
TEST(CameraFocalLength, UncalibratedTakesTheKey) {
  YAML::Node node = load("idealRealPhase3ThbSpline.yaml");
  node["camera"].remove("calibration");
  ASSERT_FALSE(YAML::Node(node["camera"]).contains("focalLength"));  // a non-const [] would insert the key
  {
    deflectometry::Deflectometry const experiment(node);
    EXPECT_EQ(experiment.getCamera().getFocalLength(), 0.);
    YAML::Emitter emitter;
    experiment.exportTo(emitter);
    ASSERT_TRUE(emitter.good()) << emitter.GetLastError();
    EXPECT_FALSE(YAML::Load(emitter.c_str())["camera"]["focalLength"]);
  }
  node["camera"]["focalLength"] = 25.;
  {
    deflectometry::Deflectometry const experiment(node);
    EXPECT_EQ(experiment.getCamera().getFocalLength(), 25.);
    YAML::Emitter emitter;
    experiment.exportTo(emitter);
    ASSERT_TRUE(emitter.good()) << emitter.GetLastError();
    EXPECT_EQ(YAML::Load(emitter.c_str())["camera"]["focalLength"].as<double>(), 25.);
  }
  for(std::string const wrong : {"0", "-25", ".nan", ".inf", "x"}) {
    node["camera"]["focalLength"] = YAML::Load(wrong);
    EXPECT_THROW(deflectometry::Deflectometry const experiment(node), YAML::RepresentationException) << wrong;
  }
}

#ifdef USE_CALIBRATION
// The simulation traces its lens and writes that in place of the key. The test files hold the traced value, so they
// read back unchanged, and a wrong one is replaced. Without the calibration the camera reports the traced value.
TEST(CameraFocalLength, SimulationWritesTheTracedOne) {
  YAML::Node node = load("idealSimulationPhase3ThbSpline.yaml");
  double const traced = node["camera"]["focalLength"].as<double>();
  EXPECT_NEAR(traced, 24.8126, 1e-4);
  node["camera"]["focalLength"] = 50.;
  node["camera"].remove("calibration");
  deflectometry::Deflectometry const experiment(node);
  EXPECT_EQ(experiment.getCamera().getFocalLength(), traced);
  YAML::Emitter emitter;
  experiment.exportTo(emitter);
  ASSERT_TRUE(emitter.good()) << emitter.GetLastError();
  EXPECT_EQ(YAML::Load(emitter.c_str())["camera"]["focalLength"].as<double>(), traced);
}
#else
// Without the calibration code nothing traces the lens, so the simulation keeps and writes the key as read.
TEST(CameraFocalLength, SimulationKeepsTheKey) {
  YAML::Node node = load("idealSimulationPhase3ThbSpline.yaml");
  node["camera"]["focalLength"] = 50.;
  deflectometry::Deflectometry const experiment(node);
  YAML::Emitter emitter;
  experiment.exportTo(emitter);
  ASSERT_TRUE(emitter.good()) << emitter.GetLastError();
  EXPECT_EQ(YAML::Load(emitter.c_str())["camera"]["focalLength"].as<double>(), 50.);
}
#endif

// The band edge and the centre. The rim has the reference paraboloid's sag. In the image the cameras see only the
// screen's bottom edge, inside the band; a side edge comes only into the margin outside the image. Each traced point
// is on the screen's boundary.
TEST(AimingOverlay, SimulationGhostIsThePinholeProjection) {
  YAML::Node const root = load("idealSimulationPhase3ThbSpline.yaml");
  deflectometry::Deflectometry const experiment(root);
  for(uint32_t position = 0u; position < deflectometry::gsCameraPositionCount; ++position) {
    SCOPED_TRACE(position);
    deflectometry::AimingOverlay const overlay = experiment.getAimingOverlay(position);
    EXPECT_DOUBLE_EQ(overlay.mBandRow, cBand * cHeight);
    EXPECT_DOUBLE_EQ(overlay.mCentre.x(), cWidth / 2.);
    EXPECT_DOUBLE_EQ(overlay.mCentre.y(), cHeight / 2.);
    ASSERT_EQ(overlay.mGhostState, deflectometry::GhostState::Shown);
    expectRim(root, overlay, position, cRimSag);

    deflectometry::CoordinateTransform const camera(root["cameraPositions"][position]);
    ASSERT_FALSE(overlay.mScreenEdges.empty());
    uint32_t inside = 0u;
    for(deflectometry::Locations2d const& line : overlay.mScreenEdges) {
      for(Eigen::Index i = 0; i < line.cols(); ++i) {
        // Back along the pinhole's ray to the screen's plane.
        Eigen::Vector3d const direction = camera.getForward().linear()
                                        * Eigen::Vector3d((line(0, i) - cWidth / 2.) * cPixelSize / cImageDistance,
                                                          (line(1, i) - cHeight / 2.) * cPixelSize / cImageDistance, 1.);
        Eigen::Vector3d const origin = camera.getForwardLocation();
        Eigen::Vector3d const onScreen = origin - direction * (origin.z() / direction.z());
        EXPECT_LE(std::abs(onScreen.x()), cScreenRight + 1e-6) << i;
        EXPECT_LE(std::abs(onScreen.y()), cScreenBottom + 1e-6) << i;
        double const offBottom = std::abs(onScreen.y() - cScreenBottom);
        double const offSide   = std::abs(std::abs(onScreen.x()) - cScreenRight);
        EXPECT_LE(std::min(offBottom, offSide), 1e-6) << i;
        if(line(0, i) >= 0. && line(0, i) <= cWidth && line(1, i) >= 0. && line(1, i) <= cHeight) {
          ++inside;
          EXPECT_NEAR(onScreen.y(), cScreenBottom, 1e-6) << i;
          EXPECT_LT(line(1, i), overlay.mBandRow) << i;
        }
        else {} // nothing to do
      }
    }
    EXPECT_GT(inside, 50u);
  }
}

// The test file's positions mirror each other about x = 0, and so do their images: the rim point at angle θ from
// position 1 is where the one at π − θ is from position 0, mirrored about the centre column.
TEST(AimingOverlay, PositionsMirrorEachOther) {
  deflectometry::Deflectometry const experiment(load("idealSimulationPhase3ThbSpline.yaml"));
  deflectometry::AimingOverlay const first  = experiment.getAimingOverlay(0u);
  deflectometry::AimingOverlay const second = experiment.getAimingOverlay(1u);
  ASSERT_EQ(first.mMirrorRim.size(), 1u);
  ASSERT_EQ(second.mMirrorRim.size(), 1u);
  for(uint32_t i = 0u; i < cRimPoints; ++i) {
    uint32_t const mirrored = (cRimPoints + cRimPoints / 2u - i) % cRimPoints;
    EXPECT_NEAR(second.mMirrorRim.front()(0, mirrored), cWidth - first.mMirrorRim.front()(0, i), 1e-4) << i;
    EXPECT_NEAR(second.mMirrorRim.front()(1, mirrored), first.mMirrorRim.front()(1, i), 1e-4) << i;
  }
}

// Real: without camera positions there is nothing to aim at. With them they are the targets, written back, and the
// measured mirror has no surface yet, so its rim is in the vertex plane. Without a camera calibration nothing can
// project the ghost.
TEST(AimingOverlay, RealTargetsAreReadAndWrittenBack) {
  YAML::Node const simulation = load("idealSimulationPhase3ThbSpline.yaml");
  YAML::Node const original   = load("idealRealPhase3ThbSpline.yaml");
  ASSERT_FALSE(original["cameraPositions"]);
  {
    deflectometry::Deflectometry const experiment(original);
    EXPECT_FALSE(experiment.hasCameraPositions());
    deflectometry::AimingOverlay const overlay = experiment.getAimingOverlay(0u);
    EXPECT_EQ(overlay.mGhostState, deflectometry::GhostState::NoTargetPose);
    EXPECT_TRUE(overlay.mMirrorRim.empty());
    EXPECT_TRUE(overlay.mScreenEdges.empty());
    EXPECT_DOUBLE_EQ(overlay.mBandRow, cBand * cHeight);
  }
  YAML::Node targeted = YAML::Clone(original);
  targeted["cameraPositions"] = YAML::Clone(simulation["cameraPositions"]);
  deflectometry::Deflectometry experiment(targeted);
  EXPECT_TRUE(experiment.hasCameraPositions());
  EXPECT_THROW(experiment.setCameraPosition(0u, deflectometry::CoordinateTransform()), std::logic_error);
  for(uint32_t position = 0u; position < deflectometry::gsCameraPositionCount; ++position) {
    SCOPED_TRACE(position);
    deflectometry::AimingOverlay const overlay = experiment.getAimingOverlay(position);
    ASSERT_EQ(overlay.mGhostState, deflectometry::GhostState::Shown);
    expectRim(targeted, overlay, position, 0.);
  }
  YAML::Emitter emitter;
  experiment.exportTo(emitter);
  ASSERT_TRUE(emitter.good()) << emitter.GetLastError();
  YAML::Node const written = YAML::Load(emitter.c_str())["cameraPositions"];
  ASSERT_TRUE(written && written.IsSequence());
  ASSERT_EQ(written.size(), deflectometry::gsCameraPositionCount);
  for(uint32_t position = 0u; position < deflectometry::gsCameraPositionCount; ++position) {
    for(std::string const key : {"location", "directionVector"}) {
      std::vector<double> const read  = targeted["cameraPositions"][position][key].as<std::vector<double>>();
      std::vector<double> const wrote = written[position][key].as<std::vector<double>>();
      ASSERT_EQ(wrote.size(), 3u);
      for(size_t k = 0u; k < 3u; ++k) {  // the file's directions are unit length, as written
        EXPECT_NEAR(wrote[k], read[k], 1e-9 * (1. + std::abs(read[k]))) << position << " " << key;
      }
    }
  }

  YAML::Node uncalibrated = YAML::Clone(targeted);
  uncalibrated["camera"].remove("calibration");
  deflectometry::Deflectometry const blind(uncalibrated);
  deflectometry::AimingOverlay const overlay = blind.getAimingOverlay(0u);
  EXPECT_EQ(overlay.mGhostState, deflectometry::GhostState::NotCalibrated);
  EXPECT_TRUE(overlay.mMirrorRim.empty());
  EXPECT_TRUE(overlay.mScreenEdges.empty());
}

// An invalid position count is rejected in real configurations too.
TEST(AimingOverlay, RealTargetsMustBeTwo) {
  YAML::Node node = load("idealRealPhase3ThbSpline.yaml");
  YAML::Node one(YAML::NodeType::Sequence);
  one.push_back(YAML::Clone(load("idealSimulationPhase3ThbSpline.yaml")["cameraPositions"][0]));
  node["cameraPositions"] = one;
  EXPECT_THROW(deflectometry::Deflectometry{node}, YAML::RepresentationException);
}
