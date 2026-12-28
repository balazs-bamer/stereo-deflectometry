// MirrorThbs::reflectLight(), through Mirror::reflect() and DisplaySimulated::getScreenHits(). The test files'
// paraboloid reflects rays along its axis through its focus, and oblique ones at the setup's angle by its analytic
// normal, each to within a micron on the screen. A flat mirror's bound is one plane. The aperture ends at its radius,
// the rays that miss go on unreflected, the direct view among them, concurrent calls see what one thread sees, and the
// errors.

#include "DisplayReal.h"
#include "DisplaySimulated.h"
#include "MirrorThbs.h"
#include "Noise.h"
#include "util/ThreadPool.h"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>


namespace {

using deflectometry::MirrorThbs;
using deflectometry::Rays;
using deflectometry::ScreenHits;

constexpr double csWavelength = 0.00055;  // mm
constexpr int    csWidth      = 400;      // pixels of csPixelSize: the panel covers x in [−100 : 100), y in [−50 : 50)
constexpr int    csHeight     = 200;
constexpr double csPixelSize  = .5;       // mm
constexpr double csRadius     = 80.;      // mm, of the aperture
constexpr double csFocal      = 160.;     // mm, of the test files' paraboloid z = r² / (4 · csFocal)
constexpr double csDistance   = 300.;     // mm from the mirror's vertex to the screen
constexpr double csApproach   = 200.;     // mm, how far before the mirror the test rays start
constexpr double csMicron     = 1e-3;     // mm
constexpr double csOblique    = 71. * std::numbers::pi / 180.;  // the test setup's view, from the mirror's normal
constexpr double csTilt       = std::numbers::pi / 6.;          // of the mirror, so that oblique rays reach the screen

// The display's model, the same in the simulated and the calibration node: flat, without glass, and the
// luminanceFalloff 1 − θ / 2 of the viewing angle θ in radians, see falloff().
constexpr char csModel[] =
    "coverThickness: 0,"
    " surfaceDeviation: {degrees: [0, 0], xMins: [-100, -50], spanOriginals: [200, 100], coefficients: [0]},"
    " transferFunction: {degrees: [1], xMins: [0], spanOriginals: [1], coefficients: [0.5, 0.5]},"
    " luminanceFalloff: {degrees: [1], xMins: [0], spanOriginals: [2], coefficients: [0.5, -0.5]}";

// The display, simulated, or real with the monitor it needs.
YAML::Node displayNode(bool const aReal = false) {
  std::string const own = aReal ? std::string(", monitor: {model: Philips FTV}")
                                : std::string(", simulated: {blackLevel: 0, ") + csModel + "}";
  return YAML::Load("{resolution: [400, 200], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400,"
                    " settleTime: 0.1, bitDepth: 8, calibration: {date: 2026-12-05T18:49:57+01:00, " +
                    std::string(csModel) + "}" + own + "}");
}

double falloff(double const aViewing) {
  return 1. - .5 * aViewing;
}

// A mirror node with a spline of aDegree along x and y, both over aKnots, without refinement.
YAML::Node mirrorNode(std::vector<double> const& aKnots, int const aDegree, std::vector<double> const& aCoefficients) {
  YAML::Node spline;
  spline["validRadius"]  = csRadius;
  spline["degree"]       = std::vector<int>{aDegree, aDegree};
  spline["knots"]        = std::vector<std::vector<double>>{aKnots, aKnots};
  spline["refinedBoxes"] = YAML::Load("[]");
  spline["coefficients"] = aCoefficients;
  YAML::Node node;
  node["radius"] = csRadius;
  node["spline"] = spline;
  return node;
}

// The test files' paraboloid: cubic, 4 elements a side over [−80 : 80], which represent it exactly. A cubic
// B-spline's coefficient of x² is the blossom of x² at its basis function's inner knots, the mean of their products in
// pairs, and the tensor-product basis sums to 1, so z = (x² + y²) / (4f) takes the sums of the x and the y coefficient.
YAML::Node paraboloidNode() {
  std::vector<double> const knots{-80., -80., -80., -80., -40., 0., 40., 80., 80., 80., 80.};
  std::vector<double>       squares;
  for(std::size_t i = 0u; i + 4u < knots.size(); ++i) {
    double const a = knots[i + 1u];
    double const b = knots[i + 2u];
    double const c = knots[i + 3u];
    squares.push_back((a * b + a * c + b * c) / 3.);
  }
  std::vector<double> coefficients;
  for(double const y : squares) {
    for(double const x : squares) {  // x varies fastest, as in G+Smo's basis order
      coefficients.push_back((x + y) / (4. * csFocal));
    }
  }
  return mirrorNode(knots, 3, coefficients);
}

// The point of the paraboloid over (aX, aY), and its unit normal there, (−dz/dx, −dz/dy, 1) normalized.
Eigen::Vector3d onParaboloid(double const aX, double const aY) {
  return {aX, aY, (aX * aX + aY * aY) / (4. * csFocal)};
}

Eigen::Vector3d normalAt(Eigen::Vector3d const& aPoint) {
  return Eigen::Vector3d(-aPoint.x() / (2. * csFocal), -aPoint.y() / (2. * csFocal), 1.).normalized();
}

Eigen::Vector3d reflected(Eigen::Vector3d const& aDirection, Eigen::Vector3d const& aNormal) {
  return aDirection - 2. * aDirection.dot(aNormal) * aNormal;
}

// Downward, at csOblique from the mirror's normal, at aAzimuth from X toward Y.
Eigen::Vector3d oblique(double const aAzimuth) {
  return {std::sin(csOblique) * std::cos(aAzimuth), std::sin(csOblique) * std::sin(aAzimuth), -std::cos(csOblique)};
}

// One ray from aOrigin along aDirection, normalized here.
Rays ray(Eigen::Vector3d const& aOrigin, Eigen::Vector3d const& aDirection) {
  Rays result{1u, deflectometry::Locations3d(3, 1), deflectometry::Directions2d(3, 1)};
  result.mOrigins.col(0)    = aOrigin;
  result.mDirections.col(0) = aDirection.normalized();
  return result;
}

// The ray along aDirection that starts aApproach before aTarget.
Rays rayTo(Eigen::Vector3d const& aTarget, Eigen::Vector3d const& aDirection, double const aApproach = csApproach) {
  return ray(aTarget - aApproach * aDirection.normalized(), aDirection);
}

// The mirror's pose: the world's frame tilted by aTilt about X, its Y axis toward the screen, with the vertex
// csDistance before the screen's centre and moved by aShift.
Eigen::Isometry3d pose(double const aTilt, Eigen::Vector3d const& aShift = Eigen::Vector3d::Zero()) {
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.linear()          = Eigen::AngleAxisd(aTilt, Eigen::Vector3d::UnitX()).toRotationMatrix();
  result.translation()     = Eigen::Vector3d(0., 0., -csDistance) + aShift;
  return result;
}

// Expects aMirror, posed by aTilt, to send aRay on from aStart along aDirection, both in the mirror frame, to within a
// micron on the screen, and with the falloff of that direction. For that it moves the mirror so that the expected
// point falls a micron before and after a pixel's left edge, then its top edge, and expects the pixel on that side.
// That pixel is (csWidth / 2, csHeight / 2), whose top left corner is the screen's centre.
void expectGoesOn(MirrorThbs& aMirror, double const aTilt, Rays const& aRay, Eigen::Vector3d const& aStart,
                  Eigen::Vector3d const& aDirection) {
  Eigen::Isometry3d const posed     = pose(aTilt);
  Eigen::Vector3d const   start     = posed * aStart;
  Eigen::Vector3d const   direction = posed.linear() * aDirection.normalized();
  ASSERT_GT(direction.z(), 0.) << "it must travel into the screen";
  Eigen::Vector3d const   screen    = start - start.z() / direction.z() * direction;
  for(int const axis : {0, 1}) {
    for(int const side : {-1, 1}) {
      Eigen::Vector2d target(.5 * csPixelSize, .5 * csPixelSize);
      target[axis] = side * csMicron;
      aMirror.setTransform2world(deflectometry::CoordinateTransform(
          pose(aTilt, Eigen::Vector3d(target.x() - screen.x(), target.y() - screen.y(), 0.))));
      ScreenHits const hits   = aMirror.reflectLight(aRay);
      int const        column = csWidth / 2 - (axis == 0 && side < 0 ? 1 : 0);
      int const        row    = csHeight / 2 - (axis == 1 && side < 0 ? 1 : 0);
      ASSERT_EQ(hits.mPixels.size(), 1u);
      EXPECT_EQ(hits.mPixels[0], row * csWidth + column) << "axis " << axis << ", side " << side;
      EXPECT_NEAR(hits.mFalloffs[0], falloff(std::acos(direction.z())), 1e-6) << "axis " << axis << ", side " << side;
    }
  }
}

class MirrorThbsReflectLight : public testing::Test {
protected:
  deflectometry::Noise const      mNoise{YAML::Load("seed: 1")};
  deflectometry::DisplaySimulated mDisplay{displayNode(), csWavelength, mNoise};
  MirrorThbs                      mMirror{paraboloidNode(), mNoise, mDisplay};
};

// Rays along the axis meet the paraboloid at r² / (4f) and reflect through its focus. Also one that starts between the
// planes of the height bound, above the surface.
TEST_F(MirrorThbsReflectLight, ParaboloidFocusesRaysAlongItsAxis) {
  Eigen::Vector3d const              focus(0., 0., csFocal);
  Eigen::Vector3d const              down(0., 0., -1.);
  std::vector<Eigen::Vector2d> const points{{0., 0.}, {30., -20.}, {-55., 10.}, {5., 79.}, {-56., -56.}, {79.9, 0.}};
  for(Eigen::Vector2d const& point : points) {
    SCOPED_TRACE(testing::Message() << "at " << point.transpose());
    Eigen::Vector3d const hit = onParaboloid(point.x(), point.y());
    expectGoesOn(mMirror, 0., rayTo(hit, down), hit, focus - hit);
  }
  Eigen::Vector3d const hit = onParaboloid(30., -20.);
  ASSERT_LT(hit.z() + 10., 20.);  // the coefficients' maximum
  SCOPED_TRACE("starting between the planes");
  expectGoesOn(mMirror, 0., rayTo(hit, down, 10.), hit, focus - hit);
}

// Rays at the setup's 71° from the normal reflect by the analytic normal, from three sides. They are steeper than the
// paraboloid anywhere in the aperture, r / (2f) <= 0.25 < cot 71°, so the point aimed at is their only hit.
TEST_F(MirrorThbsReflectLight, ObliqueRaysReflectByTheNormal) {
  std::vector<Eigen::Vector2d> const points{{0., 0.}, {40., -30.}, {-60., 45.}, {0., -79.}, {0., 79.}, {79., 5.}};
  for(double const azimuth : {std::numbers::pi / 3., std::numbers::pi / 2., 2. * std::numbers::pi / 3.}) {
    for(Eigen::Vector2d const& point : points) {
      SCOPED_TRACE(testing::Message() << "azimuth " << azimuth << " at " << point.transpose());
      Eigen::Vector3d const hit       = onParaboloid(point.x(), point.y());
      Eigen::Vector3d const direction = oblique(azimuth);
      expectGoesOn(mMirror, csTilt, rayTo(hit, direction), hit, reflected(direction, normalAt(hit)));
    }
  }
}

// A flat mirror's coefficients are all the same, so the planes of its bound coincide, and the bracket is one point.
TEST_F(MirrorThbsReflectLight, FlatMirrorsBoundIsOnePlane) {
  constexpr double cHeight = 2.;
  MirrorThbs       flat(mirrorNode({-80., -80., 80., 80.}, 1, std::vector<double>(4u, cHeight)), mNoise, mDisplay);
  for(Eigen::Vector2d const& point : std::vector<Eigen::Vector2d>{{0., 0.}, {-50., 30.}, {20., 75.}}) {
    SCOPED_TRACE(testing::Message() << "at " << point.transpose());
    Eigen::Vector3d const hit(point.x(), point.y(), cHeight);
    Eigen::Vector3d const direction = oblique(std::numbers::pi / 2.);
    expectGoesOn(flat, csTilt, rayTo(hit, direction), hit, reflected(direction, Eigen::Vector3d::UnitZ()));
  }
}

// The aperture ends at its radius: a ray along the axis just inside reflects, one just outside goes on downward, away
// from the screen, and sees nothing.
TEST_F(MirrorThbsReflectLight, TheApertureEndsAtItsRadius) {
  Eigen::Vector3d const focus(0., 0., csFocal);
  Eigen::Vector3d const down(0., 0., -1.);
  for(double const angle : {0., 1., 2.5, 4.}) {
    SCOPED_TRACE(testing::Message() << "angle " << angle);
    Eigen::Vector2d const along(std::cos(angle), std::sin(angle));
    Eigen::Vector2d const in  = (csRadius - csMicron) * along;
    Eigen::Vector2d const out = (csRadius + csMicron) * along;
    Eigen::Vector3d const hit = onParaboloid(in.x(), in.y());
    expectGoesOn(mMirror, 0., rayTo(hit, down), hit, focus - hit);
    mMirror.setTransform2world(deflectometry::CoordinateTransform(pose(0.)));
    EXPECT_EQ(mMirror.reflectLight(rayTo(onParaboloid(out.x(), out.y()), down)).mPixels[0], ScreenHits::csMissed);
  }
}

// Rays that miss the mirror go on unreflected, and see the screen as they would without it. One beside the mirror, one
// over its rim that meets the surface only beyond the aperture, one that starts below the surface, between the planes
// of the bound, the direct view upward, and one through the mirror's back, which isn't modelled.
TEST_F(MirrorThbsReflectLight, MissesGoOnUnreflected) {
  Eigen::Vector3d const  along = oblique(std::numbers::pi / 2.);
  Eigen::Vector3d const  below(60., 0., 3.);
  ASSERT_LT(below.z(), onParaboloid(below.x(), below.y()).z());
  std::vector<Rays> const rays{rayTo(onParaboloid(95., 0.), along), rayTo(onParaboloid(0., 85.), along),
                               ray(below, along), ray({0., 0., 100.}, {0., .3, 1.}), ray({0., 0., -50.}, {0., .2, 1.})};
  for(std::size_t i = 0u; i < rays.size(); ++i) {
    SCOPED_TRACE(testing::Message() << "ray " << i);
    expectGoesOn(mMirror, csTilt, rays[i], rays[i].mOrigins.col(0), rays[i].mDirections.col(0));
  }
}

// Rays traced from many threads at once see what they see from one. Under ThreadSanitizer this also checks the tracing
// and the spline's evaluation for races. The mirror is moved so that the ray reflected at its vertex meets the screen's
// centre.
TEST_F(MirrorThbsReflectLight, ConcurrentCallsMatchSerial) {
  constexpr int      cSide  = 16;   // rays per side of a grid over the aperture and beyond
  constexpr uint32_t cChunk = 7u;
  constexpr uint32_t cCount = cSide * cSide;
  Eigen::Vector3d const fromVertex =
      pose(csTilt).linear() * reflected(oblique(std::numbers::pi / 2.), Eigen::Vector3d::UnitZ());
  Eigen::Vector3d const centre     = csDistance / fromVertex.z() * fromVertex;
  mMirror.setTransform2world(deflectometry::CoordinateTransform(pose(csTilt, {-centre.x(), -centre.y(), 0.})));
  Rays rays{cCount, deflectometry::Locations3d(3, cCount), deflectometry::Directions2d(3, cCount)};
  for(int i = 0; i < cSide; ++i) {
    for(int j = 0; j < cSide; ++j) {
      double const          step      = 180. / (cSide - 1);
      Eigen::Vector3d const direction = oblique(std::numbers::pi / 2. + .01 * (i - j));
      Rays const            one       = rayTo(onParaboloid(-90. + i * step, -90. + j * step), direction);
      rays.mOrigins.col(i * cSide + j)    = one.mOrigins.col(0);
      rays.mDirections.col(i * cSide + j) = one.mDirections.col(0);
    }
  }
  auto const trace = [&](uint32_t const aBegin, uint32_t const aEnd) {
    Rays const part{aEnd - aBegin, rays.mOrigins.middleCols(aBegin, aEnd - aBegin),
                    rays.mDirections.middleCols(aBegin, aEnd - aBegin)};
    return mMirror.reflectLight(part);
  };
  uint32_t const          chunks = (cCount + cChunk - 1u) / cChunk;
  std::vector<ScreenHits> serial;
  for(uint32_t k = 0u; k < chunks; ++k) {
    serial.push_back(trace(k * cChunk, std::min(cCount, (k + 1u) * cChunk)));
  }
  std::vector<ScreenHits>   concurrent(chunks);
  deflectometry::ThreadPool pool(4u);
  pool.forChunks(cCount, cChunk, [&](deflectometry::ThreadPool::Chunk const& aChunk) {
    concurrent[aChunk.mIndex] = trace(aChunk.mBegin, aChunk.mEnd);
  });
  std::size_t seen = 0u;
  for(uint32_t k = 0u; k < chunks; ++k) {
    EXPECT_EQ(concurrent[k].mPixels, serial[k].mPixels) << "chunk " << k;
    EXPECT_EQ(concurrent[k].mFalloffs, serial[k].mFalloffs) << "chunk " << k;
    for(int32_t const pixel : serial[k].mPixels) {
      seen += (pixel != ScreenHits::csMissed);
    }
  }
  EXPECT_GT(seen, 0u);
  EXPECT_LT(seen, cCount);
}

// Every ray needs its own origin, and no rays give no hits. A mirror without a surface, or with a real display, can't
// show the simulated camera anything.
TEST_F(MirrorThbsReflectLight, ErrorsAndNoRays) {
  Eigen::Vector3d const down(0., 0., -1.);
  Rays                  twoForThree{3u, deflectometry::Locations3d::Zero(3, 2), deflectometry::Directions2d(3, 3)};
  twoForThree.mDirections.colwise() = down;
  EXPECT_THROW(mMirror.reflectLight(twoForThree), std::invalid_argument);
  ScreenHits const none = mMirror.reflectLight(Rays{0u, deflectometry::Locations3d(3, 0),
                                                    deflectometry::Directions2d(3, 0)});
  EXPECT_TRUE(none.mPixels.empty());
  EXPECT_TRUE(none.mFalloffs.empty());
  Rays const                      valid = rayTo(onParaboloid(10., 10.), down);
  MirrorThbs const                bare(YAML::Load("{radius: 80}"), mNoise, mDisplay);
  EXPECT_THROW(bare.reflectLight(valid), std::logic_error);
  deflectometry::DisplayReal      real(displayNode(true), csWavelength, mNoise);
  MirrorThbs const                onReal(paraboloidNode(), mNoise, real);
  EXPECT_THROW(onReal.reflectLight(valid), std::logic_error);
  EXPECT_NO_THROW(mMirror.reflectLight(valid));
}

} // namespace
