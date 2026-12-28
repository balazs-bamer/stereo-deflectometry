// MirrorThbs::reflectLight(), through Mirror::reflect() and DisplaySimulated::getScreenHits(). The test files'
// paraboloid reflects rays along its axis through its focus, and oblique ones at the setup's angle by its analytic
// normal, each to within a micron on the screen. A flat mirror's bound is one plane. The aperture ends at its radius,
// the rays that miss go on unreflected, the direct view among them, concurrent calls see what one thread sees, and the
// errors. MirrorThbs::reflectLocations(), through Mirror::reflect() and Display::getLocations(), with a display whose
// calibrated screen is the plane z = 0: the paraboloid's locations, NaN for the rays that miss the mirror, which the
// display isn't asked about, the pixel of every ray from reflectLight() is the one at its location, and the errors.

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
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>


namespace {

using deflectometry::Locations2d;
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

// A simulated display whose calibrated screen is the plane z = 0, as its simulated one is: getLocations() gives where
// each ray meets it, NaN for a ray that doesn't travel into it. It keeps the rays it was asked about, and can answer
// one location too few.
class PlaneDisplay final : public deflectometry::DisplaySimulated {
public:
  using DisplaySimulated::DisplaySimulated;

  mutable std::vector<Eigen::Vector3d> mAsked;  // the directions of the rays asked about, in order
  bool                                 mShort = false;

  Locations2d getLocations(Rays const& aRaysInWorldSpace) const override {
    Eigen::Index const count = aRaysInWorldSpace.mDirections.cols() - (mShort ? 1 : 0);
    Locations2d        result(2, count);
    for(Eigen::Index i = 0; i < count; ++i) {
      Eigen::Vector3d const origin    = aRaysInWorldSpace.mOrigins.col(i);
      Eigen::Vector3d const direction = aRaysInWorldSpace.mDirections.col(i);
      mAsked.push_back(direction);
      result.col(i) = direction.z() > 0. ? Eigen::Vector2d((origin - origin.z() / direction.z() * direction).head<2>())
                                         : Eigen::Vector2d::Constant(std::numeric_limits<double>::quiet_NaN());
    }
    return result;
  }
};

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

// The rays of aRays, one after the other.
Rays join(std::vector<Rays> const& aRays) {
  Eigen::Index count = 0;
  for(Rays const& rays : aRays) {
    count += rays.mDirections.cols();
  }
  Rays         result{static_cast<uint32_t>(count), deflectometry::Locations3d(3, count),
                      deflectometry::Directions2d(3, count)};
  Eigen::Index next = 0;
  for(Rays const& rays : aRays) {
    result.mOrigins.middleCols(next, rays.mDirections.cols())    = rays.mOrigins;
    result.mDirections.middleCols(next, rays.mDirections.cols()) = rays.mDirections;
    next += rays.mDirections.cols();
  }
  return result;
}

// Where the ray leaving the mirror at aStart along aDirection, both in the mirror frame, meets the screen, for the
// mirror's pose aPose.
Eigen::Vector2d onScreen(Eigen::Isometry3d const& aPose, Eigen::Vector3d const& aStart,
                         Eigen::Vector3d const& aDirection) {
  Eigen::Vector3d const start     = aPose * aStart;
  Eigen::Vector3d const direction = aPose.linear() * aDirection;
  EXPECT_GT(direction.z(), 0.) << "it must travel into the screen";
  return (start - start.z() / direction.z() * direction).head<2>();
}

// The pixel at aLocation on the screen, ScreenHits::csMissed outside the panel.
int32_t pixelAt(Eigen::Vector2d const& aLocation) {
  auto const column = static_cast<int>(std::floor(aLocation.x() / csPixelSize + .5 * csWidth));
  auto const row    = static_cast<int>(std::floor(aLocation.y() / csPixelSize + .5 * csHeight));
  return (column >= 0 && column < csWidth && row >= 0 && row < csHeight) ? row * csWidth + column
                                                                         : ScreenHits::csMissed;
}

void expectNear(Locations2d const& aLocations, Eigen::Index const aColumn, Eigen::Vector2d const& aExpected) {
  constexpr double cTolerance = 1e-7;  // mm on the screen
  EXPECT_NEAR(aLocations(0, aColumn), aExpected.x(), cTolerance) << "ray " << aColumn;
  EXPECT_NEAR(aLocations(1, aColumn), aExpected.y(), cTolerance) << "ray " << aColumn;
}

class MirrorThbsReflectLight : public testing::Test {
protected:
  deflectometry::Noise const mNoise{YAML::Load("seed: 1")};
  PlaneDisplay               mDisplay{displayNode(), csWavelength, mNoise};
  MirrorThbs                 mMirror{paraboloidNode(), mNoise, mDisplay};
};

class MirrorThbsReflectLocations : public MirrorThbsReflectLight {};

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

// Rays along the axis reflect through the paraboloid's focus, and oblique ones at the setup's angle by its analytic
// normal, to where those meet the screen.
TEST_F(MirrorThbsReflectLocations, ParaboloidReflectsAsAnalytic) {
  Eigen::Vector3d const              focus(0., 0., csFocal);
  std::vector<Eigen::Vector2d> const axial{{0., 0.}, {30., -20.}, {-55., 10.}, {5., 79.}, {-56., -56.}, {79.9, 0.}};
  std::vector<Eigen::Vector2d> const slanted{{0., 0.}, {40., -30.}, {-60., 45.}, {0., -79.}, {0., 79.}, {79., 5.}};
  for(double const tilt : {0., csTilt}) {
    SCOPED_TRACE(testing::Message() << "tilt " << tilt);
    std::vector<Rays>            rays;
    std::vector<Eigen::Vector2d> expected;
    for(Eigen::Vector2d const& point : tilt == 0. ? axial : slanted) {
      Eigen::Vector3d const hit       = onParaboloid(point.x(), point.y());
      Eigen::Vector3d const direction = tilt == 0. ? Eigen::Vector3d(0., 0., -1.) : oblique(std::numbers::pi / 2.);
      rays.push_back(rayTo(hit, direction));
      expected.push_back(onScreen(pose(tilt), hit, tilt == 0. ? Eigen::Vector3d((focus - hit).normalized())
                                                              : reflected(direction, normalAt(hit))));
    }
    mMirror.setTransform2world(deflectometry::CoordinateTransform(pose(tilt)));
    Locations2d const locations = mMirror.reflectLocations(join(rays));
    ASSERT_EQ(locations.cols(), static_cast<Eigen::Index>(expected.size()));
    for(std::size_t i = 0u; i < expected.size(); ++i) {
      expectNear(locations, static_cast<Eigen::Index>(i), expected[i]);
    }
  }
}

// The rays that miss the mirror get NaN, and the display is asked only about the others, in their order. Misses: one
// beside the mirror, one over its rim that meets the surface only beyond the aperture, one along the axis just outside
// it, one starting below the surface, the direct view upward, and one through the mirror's back.
TEST_F(MirrorThbsReflectLocations, MissesGetNaNAndAreNotPassedOn) {
  Eigen::Vector3d const along = oblique(std::numbers::pi / 2.);
  Eigen::Vector3d const below(60., 0., 3.);
  ASSERT_LT(below.z(), onParaboloid(below.x(), below.y()).z());
  std::vector<Eigen::Vector3d> const targets{onParaboloid(0., 0.), onParaboloid(40., -30.)};
  Rays const rays = join({rayTo(onParaboloid(95., 0.), along), rayTo(targets[0], along),
                          rayTo(onParaboloid(0., 85.), along),
                          rayTo(onParaboloid(csRadius + csMicron, 0.), {0., 0., -1.}), ray(below, along),
                          rayTo(targets[1], along), ray({0., 0., 100.}, {0., .3, 1.}),
                          ray({0., 0., -50.}, {0., .2, 1.})});
  std::vector<int> const hitAt{-1, 0, -1, -1, -1, 1, -1, -1};  // the index into targets, -1 for a miss
  mMirror.setTransform2world(deflectometry::CoordinateTransform(pose(csTilt)));
  Locations2d const locations = mMirror.reflectLocations(rays);
  ASSERT_EQ(locations.cols(), static_cast<Eigen::Index>(hitAt.size()));
  for(std::size_t i = 0u; i < hitAt.size(); ++i) {
    auto const column = static_cast<Eigen::Index>(i);
    if(hitAt[i] >= 0) {
      Eigen::Vector3d const& target = targets[static_cast<std::size_t>(hitAt[i])];
      expectNear(locations, column, onScreen(pose(csTilt), target, reflected(along, normalAt(target))));
    }
    else {
      EXPECT_TRUE(std::isnan(locations(0, column)) && std::isnan(locations(1, column))) << "ray " << i;
    }
  }
  ASSERT_EQ(mDisplay.mAsked.size(), targets.size());
  for(std::size_t i = 0u; i < targets.size(); ++i) {
    Eigen::Vector3d const direction = pose(csTilt).linear() * reflected(along, normalAt(targets[i]));
    EXPECT_LT((mDisplay.mAsked[i] - direction).norm(), 1e-9) << "asked " << i;
  }
}

// Every ray that hits the mirror sees the pixel at its location from reflectLocations(), with the falloff of the
// reflected direction the display was asked about, and reflectLight() asks for no locations. The rays that miss the
// mirror see what the display shows them without it. The mirror is moved so that the ray reflected at the vertex meets
// the screen's centre. Rays within a nanometre of a pixel's edge are left out.
TEST_F(MirrorThbsReflectLocations, AgreesWithReflectLight) {
  Eigen::Vector3d const along      = oblique(std::numbers::pi / 2.);
  Eigen::Vector3d const fromVertex = pose(csTilt).linear() * reflected(along, Eigen::Vector3d::UnitZ());
  Eigen::Vector3d const centre     = csDistance / fromVertex.z() * fromVertex;
  mMirror.setTransform2world(deflectometry::CoordinateTransform(pose(csTilt, {-centre.x(), -centre.y(), 0.})));
  constexpr int     cSide = 14;  // rays per side of a grid over the aperture and beyond
  std::vector<Rays> grid;
  for(int i = 0; i < cSide; ++i) {
    for(int j = 0; j < cSide; ++j) {
      double const step = 180. / (cSide - 1);
      grid.push_back(rayTo(onParaboloid(-90. + i * step, -90. + j * step),
                           oblique(std::numbers::pi / 2. + .02 * (i - j))));
    }
  }
  Rays const       rays = join(grid);
  ScreenHits const hits = mMirror.reflectLight(rays);
  ASSERT_EQ(hits.mPixels.size(), static_cast<std::size_t>(rays.mDirections.cols()));
  ASSERT_TRUE(mDisplay.mAsked.empty()) << "reflectLight() doesn't ask for locations";
  Locations2d const locations = mMirror.reflectLocations(rays);  // the display keeps the reflected directions
  Eigen::Isometry3d const forward = mMirror.getTransform2world().getForward();
  std::size_t             reflectedSeen = 0u;
  std::size_t             missed        = 0u;
  std::size_t             asked         = 0u;
  for(Eigen::Index i = 0; i < rays.mDirections.cols(); ++i) {
    auto const index = static_cast<std::size_t>(i);
    if(std::isnan(locations(0, i))) {
      ++missed;
      Rays const       direct{1u, forward * rays.mOrigins.col(i), forward.linear() * rays.mDirections.col(i)};
      ScreenHits const alone = mDisplay.getScreenHits(direct);
      EXPECT_EQ(hits.mPixels[index], alone.mPixels[0]) << "ray " << i;
      EXPECT_NEAR(hits.mFalloffs[index], alone.mFalloffs[0], 1e-6) << "ray " << i;
    }
    else {
      ASSERT_LT(asked, mDisplay.mAsked.size());
      Eigen::Vector3d const direction = mDisplay.mAsked[asked];
      ++asked;
      Eigen::Vector2d const scaled = locations.col(i) / csPixelSize;
      double const          toEdge = (scaled - scaled.array().round().matrix()).cwiseAbs().minCoeff() * csPixelSize;
      if(toEdge > 1e-6) {
        int32_t const pixel = pixelAt(locations.col(i));
        EXPECT_EQ(hits.mPixels[index], pixel) << "ray " << i;
        if(pixel != ScreenHits::csMissed) {
          ++reflectedSeen;
          EXPECT_NEAR(hits.mFalloffs[index], falloff(std::acos(direction.z())), 1e-6) << "ray " << i;
        }
        else {} // nothing to do: off the panel
      }
      else {} // nothing to do: too near an edge to tell
    }
  }
  EXPECT_EQ(asked, mDisplay.mAsked.size());
  EXPECT_GT(reflectedSeen, 0u);
  EXPECT_GT(missed, 0u);
}

// Every ray needs its own origin, and no rays give no locations. A mirror without a surface can't reflect. Rays that
// all miss the mirror get NaN without a question to the display, and a display that doesn't answer every ray it's
// asked about is an error.
TEST_F(MirrorThbsReflectLocations, ErrorsAndNoHits) {
  Eigen::Vector3d const down(0., 0., -1.);
  Rays                  twoForThree{3u, deflectometry::Locations3d::Zero(3, 2), deflectometry::Directions2d(3, 3)};
  twoForThree.mDirections.colwise() = down;
  EXPECT_THROW(mMirror.reflectLocations(twoForThree), std::invalid_argument);
  EXPECT_EQ(mMirror.reflectLocations(join({})).cols(), 0);
  Rays const       hitting = rayTo(onParaboloid(10., 10.), down);
  MirrorThbs const bare(YAML::Load("{radius: 80}"), mNoise, mDisplay);
  EXPECT_THROW(bare.reflectLocations(hitting), std::logic_error);
  mDisplay.mShort = true;
  Locations2d const missed = mMirror.reflectLocations(rayTo(onParaboloid(95., 0.), down));
  ASSERT_EQ(missed.cols(), 1);
  EXPECT_TRUE(std::isnan(missed(0, 0)) && std::isnan(missed(1, 0)));
  EXPECT_TRUE(mDisplay.mAsked.empty());
  EXPECT_THROW(mMirror.reflectLocations(hitting), std::logic_error);
}

} // namespace
