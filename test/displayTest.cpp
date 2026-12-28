// Display::renderFringes into Display::mContent, renderAimingPattern set into it with Display::setContent, reading and writing the calibration node with its date,
// DisplaySimulated reading and writing the simulated node, the cover thickness in both, and DisplayReal rejecting it. Without the calibration code DisplaySimulated requires
// the calibration node, so the tests of other entries give one. DisplaySimulated::getScreenHits(): the pixel and the
// falloff each ray sees, the panel's edges, the misses, and the hit moved by the surface deviation and the cover glass.

#include "util/aimingPattern.h"
#include "DisplayReal.h"
#include "DisplaySimulated.h"
#include "Noise.h"

#include <gtest/gtest.h>
#include <opencv2/core.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>


namespace {

constexpr int    csWidth      = 8;
constexpr int    csHeight     = 4;
constexpr double csWavelength = 0.00055;  // mm

// The model of a simulated or a calibration node, without the braces: the cover thickness and the three functions.
// aGamma is the coefficient list of transferFunction, so the two nodes can differ.
std::string modelEntries(std::string const& aGamma, std::string const& aCoverThickness = "0.9") {
  return "coverThickness: " + aCoverThickness + ","
         " surfaceDeviation: {degrees: [0, 0], xMins: [-2, -1], spanOriginals: [4, 2], coefficients: [0]},"
         " transferFunction: {degrees: [1], xMins: [0], spanOriginals: [1], coefficients: " + aGamma + "},"
         " luminanceFalloff: {degrees: [0], xMins: [0], spanOriginals: [90], coefficients: [1]}";
}

// A calibration node: the date and the model.
std::string calibration(std::string const& aGamma) {
  return "{date: 2026-12-05T18:49:57+01:00, " + modelEntries(aGamma) + "}";
}

// A simulated node: the black level and the model.
std::string simulated(std::string const& aGamma, std::string const& aBlackLevel = "0") {
  return "{blackLevel: " + aBlackLevel + ", " + modelEntries(aGamma) + "}";
}

// A calibration entry to append to a display node, for the tests of the other entries.
std::string calibrationEntry() {
  return ", calibration: " + calibration("[0.5, 0.5]");
}

// The monitor entry the real display requires, to append to a display node. The simulated display ignores it.
constexpr char csMonitorEntry[] = ", monitor: {model: Philips FTV}";

class DisplayFringes : public ::testing::Test {
protected:
  deflectometry::Noise const       mNoise{YAML::Load("seed: 1")};
  deflectometry::DisplaySimulated  mDisplay{YAML::Load("{resolution: [8, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1, bitDepth: 8" +
                                                   calibrationEntry() + "}"), csWavelength, mNoise};

  // The expected value at pixel aIndex along a dimension of aSize pixels.
  static double expected(double const aFrequency, double const aPhase, int const aIndex, int const aSize) {
    return .5 + .5 * std::cos(2. * std::numbers::pi * aFrequency * (aIndex + .5) / aSize + aPhase);
  }
};

TEST_F(DisplayFringes, ContentHasTheResolutionAndStartsBlack) {
  cv::Mat const& content = mDisplay.getContent();
  EXPECT_EQ(content.cols, csWidth);
  EXPECT_EQ(content.rows, csHeight);
  EXPECT_EQ(content.type(), CV_64FC1);
  EXPECT_EQ(cv::countNonZero(content), 0);
}

TEST_F(DisplayFringes, AlongXVariesWithTheColumnOnly) {
  mDisplay.renderFringes(2., .3, true);
  cv::Mat const& content = mDisplay.getContent();
  for(int y = 0; y < csHeight; ++y) {
    for(int x = 0; x < csWidth; ++x) {
      EXPECT_DOUBLE_EQ(content.at<double>(y, x), expected(2., .3, x, csWidth)) << "x " << x << " y " << y;
    }
  }
}

TEST_F(DisplayFringes, AlongYVariesWithTheRowOnly) {
  mDisplay.renderFringes(1., -1., false);
  cv::Mat const& content = mDisplay.getContent();
  for(int y = 0; y < csHeight; ++y) {
    for(int x = 0; x < csWidth; ++x) {
      EXPECT_DOUBLE_EQ(content.at<double>(y, x), expected(1., -1., y, csHeight)) << "x " << x << " y " << y;
    }
  }
}

// Whole cycles across the display average to 0.5, and a phase shift of π inverts the pattern.
TEST_F(DisplayFringes, WholeCyclesAverageToHalfAndPiInverts) {
  mDisplay.renderFringes(3., .7, true);
  cv::Mat const first = mDisplay.getContent().clone();
  EXPECT_NEAR(cv::mean(first)[0], .5, 1e-12);
  mDisplay.renderFringes(3., .7 + std::numbers::pi, true);
  cv::Mat const sum = first + mDisplay.getContent();
  double minimum = 0.;
  double maximum = 0.;
  cv::minMaxLoc(sum, &minimum, &maximum);
  EXPECT_NEAR(minimum, 1., 1e-12);
  EXPECT_NEAR(maximum, 1., 1e-12);
}

TEST(Display, ZeroResolutionIsRejected) {
  deflectometry::Noise const noise(YAML::Load("seed: 1"));
  EXPECT_THROW(deflectometry::DisplaySimulated(YAML::Load("{resolution: [0, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1, bitDepth: 8" +
                                                           calibrationEntry() + "}"), csWavelength, noise),
               YAML::RepresentationException);
}

YAML::Node exported(deflectometry::Display const& aDisplay) {
  YAML::Emitter emitter;
  aDisplay.exportTo(emitter);
  return YAML::Load(emitter.c_str());
}

std::vector<double> gammaCoefficients(YAML::Node const& aNode) {
  return aNode["transferFunction"]["coefficients"].as<std::vector<double>>();
}

// The display supports only 8 bits for now. 10 and 16 are valid for a Device, but a display rejects them too.
TEST(Display, BitDepthIsReadCheckedAndWritten) {
  deflectometry::Noise const noise(YAML::Load("seed: 1"));
  auto const display = [](std::string const& aBitDepthEntry) {
    return YAML::Load("{resolution: [8, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1" + aBitDepthEntry +
                      calibrationEntry() + csMonitorEntry + "}");
  };
  deflectometry::DisplaySimulated const read(display(", bitDepth: 8"), csWavelength, noise);
  EXPECT_EQ(read.getBitDepth(), 8u);
  EXPECT_EQ(exported(read)["bitDepth"].as<uint32_t>(), 8u);
  for(std::string const wrong : {"0", "7", "10", "16", "17", "-1", "8.5"}) {
    EXPECT_THROW(deflectometry::DisplaySimulated(display(", bitDepth: " + wrong), csWavelength, noise),
                 YAML::RepresentationException) << "simulated " << wrong;
    EXPECT_THROW(deflectometry::DisplayReal(display(", bitDepth: " + wrong), csWavelength, noise),
                 YAML::RepresentationException) << "real " << wrong;
  }
  EXPECT_THROW(deflectometry::DisplaySimulated(display(""), csWavelength, noise), YAML::RepresentationException);
}

TEST(Display, BlackLevelIsReadCheckedAndWritten) {
  deflectometry::Noise const noise(YAML::Load("seed: 1"));
  std::string const          start = "{resolution: [8, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1, bitDepth: 8, simulated: ";
  deflectometry::DisplaySimulated const display(YAML::Load(start + simulated("[0.5, 0.5]", "0.001") + calibrationEntry() + "}"),
                                                csWavelength, noise);
  EXPECT_EQ(exported(display)["simulated"]["blackLevel"].as<double>(), 0.001);
  for(std::string const wrong : {"-0.001", "1", "1.5", ".nan", ".inf", "abc"}) {
    EXPECT_THROW(deflectometry::DisplaySimulated(YAML::Load(start + simulated("[0.5, 0.5]", wrong) + calibrationEntry() + "}"), csWavelength, noise),
                 YAML::RepresentationException) << wrong;
  }
  EXPECT_THROW(deflectometry::DisplaySimulated(YAML::Load(start + "{" + modelEntries("[0.5, 0.5]") + "}" + calibrationEntry() + "}"),
                                               csWavelength, noise),
               YAML::RepresentationException);
}

TEST(Display, ContrastAndBrightnessAreReadCheckedAndWritten) {
  deflectometry::Noise const noise(YAML::Load("seed: 1"));
  auto const display = [](std::string const& aContrast, std::string const& aBrightness, std::string const& aRest = "") {
    return YAML::Load("{resolution: [8, 4], pixelSize: 0.5, bitDepth: 8, settleTime: 0.1, whiteLuminance: 400, contrast: " + aContrast + ", brightness: " +
                      aBrightness + aRest + csMonitorEntry + "}");
  };
  // Written directly under the display, also without a calibration node.
  YAML::Node const out = exported(deflectometry::DisplayReal(display("37.5", "0"), csWavelength, noise));
  EXPECT_EQ(out["contrast"].as<double>(), 37.5);
  EXPECT_EQ(out["brightness"].as<double>(), 0.);
  EXPECT_EQ(out["whiteLuminance"].as<double>(), 400.);
  EXPECT_FALSE(out["calibration"]);
  // And not in the calibration node.
  YAML::Node const calibrated = exported(deflectometry::DisplayReal(display("37.5", "0", ", calibration: " +
                                                                            calibration("[0.5, 0.5]")), csWavelength, noise));
  EXPECT_EQ(calibrated["contrast"].as<double>(), 37.5);
  ASSERT_TRUE(calibrated["calibration"]);
  EXPECT_FALSE(calibrated["calibration"]["contrast"]);
  EXPECT_FALSE(calibrated["calibration"]["brightness"]);
  for(std::string const wrong : {"-1", ".nan", ".inf", "-.inf", "abc"}) {
    EXPECT_THROW(deflectometry::DisplayReal(display(wrong, "100"), csWavelength, noise), YAML::RepresentationException)
        << "contrast " << wrong;
    EXPECT_THROW(deflectometry::DisplaySimulated(display("50", wrong, calibrationEntry()), csWavelength, noise), YAML::RepresentationException)
        << "brightness " << wrong;
  }
  for(std::string const missing : {"contrast", "brightness"}) {
    YAML::Node node = display("50", "100");
    node.remove(missing);
    EXPECT_THROW(deflectometry::DisplayReal(node, csWavelength, noise), YAML::RepresentationException) << missing;
  }
}

// The settle time is required directly under the display, finite and non-negative, and written back there, by the
// real and the simulated display alike.
TEST(Display, SettleTimeIsRequiredCheckedAndWritten) {
  deflectometry::Noise const noise(YAML::Load("seed: 1"));
  auto const display = [](std::string const& aSettleTimeEntry, std::string const& aRest = "") {
    return YAML::Load("{resolution: [8, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, bitDepth: 8" + aSettleTimeEntry +
                      aRest + csMonitorEntry + "}");
  };
  deflectometry::DisplayReal const real(display(", settleTime: 0.25"), csWavelength, noise);
  EXPECT_EQ(real.getSettleTime(), .25);
  EXPECT_EQ(exported(real)["settleTime"].as<double>(), .25);
  YAML::Node const simulatedOut = exported(deflectometry::DisplaySimulated(display(", settleTime: 0", calibrationEntry()),
                                                                           csWavelength, noise));
  EXPECT_EQ(simulatedOut["settleTime"].as<double>(), 0.);
  ASSERT_TRUE(simulatedOut["calibration"]);
  EXPECT_FALSE(simulatedOut["calibration"]["settleTime"]);
  for(std::string const wrong : {"-0.1", ".nan", ".inf", "abc"}) {
    EXPECT_THROW(deflectometry::DisplayReal(display(", settleTime: " + wrong), csWavelength, noise), YAML::RepresentationException)
        << wrong;
  }
  EXPECT_THROW(deflectometry::DisplayReal(display(""), csWavelength, noise), YAML::RepresentationException);
}

TEST(Display, SimulatedAndCalibrationAreReadAndWritten) {
  deflectometry::Noise const            noise(YAML::Load("seed: 1"));
  deflectometry::DisplaySimulated const display(YAML::Load("{resolution: [8, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1, bitDepth: 8, simulated: " +
                                                           simulated("[0.25, 0.75]") + ", calibration: " +
                                                           calibration("[0.75, 0.25]") + "}"), csWavelength, noise);
  EXPECT_TRUE(display.isCalibrated());
  YAML::Node const out = exported(display);
  ASSERT_TRUE(out["simulated"]);
  ASSERT_TRUE(out["calibration"]);
  EXPECT_EQ(gammaCoefficients(out["simulated"]), (std::vector<double>{.25, .75}));
  EXPECT_EQ(gammaCoefficients(out["calibration"]), (std::vector<double>{.75, .25}));
}

TEST(Display, WrittenSimulatedReadsBackTheSame) {
  deflectometry::Noise const            noise(YAML::Load("seed: 1"));
  deflectometry::DisplaySimulated const first(YAML::Load("{resolution: [8, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1, bitDepth: 8, simulated: " +
                                                         simulated("[0.25, 0.75]") + calibrationEntry() + "}"), csWavelength, noise);
  YAML::Emitter firstEmitter;
  first.exportTo(firstEmitter);
  deflectometry::DisplaySimulated const second(YAML::Load(firstEmitter.c_str()), csWavelength, noise);
  YAML::Emitter secondEmitter;
  second.exportTo(secondEmitter);
  EXPECT_EQ(std::string(firstEmitter.c_str()), std::string(secondEmitter.c_str()));
}

TEST(Display, WithoutSimulatedNoneIsWritten) {
  deflectometry::Noise const            noise(YAML::Load("seed: 1"));
  deflectometry::DisplaySimulated const display(YAML::Load("{resolution: [8, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1, bitDepth: 8" +
                                                           calibrationEntry() + "}"), csWavelength, noise);
  EXPECT_FALSE(exported(display)["simulated"]);
}

TEST(Display, WithoutCalibrationNoneIsWritten) {
  deflectometry::Noise const       noise(YAML::Load("seed: 1"));
  deflectometry::DisplayReal const display(YAML::Load(std::string("{resolution: [8, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1, bitDepth: 8") +
                                                      csMonitorEntry + "}"), csWavelength, noise);
  EXPECT_FALSE(display.isCalibrated());
  EXPECT_FALSE(exported(display)["calibration"]);
}

// Without the calibration code nothing could calibrate a simulated display, so its calibration node is required.
TEST(Display, SimulatedNeedsCalibrationOnlyWithoutTheCalibrationCode) {
  deflectometry::Noise const noise(YAML::Load("seed: 1"));
  YAML::Node const           node = YAML::Load("{resolution: [8, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1, bitDepth: 8}");
#ifdef USE_CALIBRATION
  deflectometry::DisplaySimulated const display(node, csWavelength, noise);
  EXPECT_FALSE(display.isCalibrated());
  YAML::Node const out = exported(display);
  EXPECT_FALSE(out["simulated"]);
  EXPECT_FALSE(out["calibration"]);
#else
  EXPECT_THROW(deflectometry::DisplaySimulated(node, csWavelength, noise), YAML::RepresentationException);
#endif
}

TEST(Display, SimulatedFunctionsAreChecked) {
  deflectometry::Noise const noise(YAML::Load("seed: 1"));
  // transferFunction with two variables instead of one
  std::string const wrong = "{blackLevel: 0, coverThickness: 0.9, surfaceDeviation: {degrees: [0, 0], xMins: [-2, -1],"
                            " spanOriginals: [4, 2], coefficients: [0]},"
                            " transferFunction: {degrees: [0, 0], xMins: [0, 0], spanOriginals: [1, 1],"
                            " coefficients: [1]},"
                            " luminanceFalloff: {degrees: [0], xMins: [0], spanOriginals: [90], coefficients: [1]}}";
  EXPECT_THROW(deflectometry::DisplaySimulated(YAML::Load("{resolution: [8, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1, bitDepth: 8, simulated: " + wrong +
                                                          calibrationEntry() + "}"), csWavelength, noise),
               YAML::RepresentationException);
}

TEST(Display, CalibrationFunctionsAreChecked) {
  deflectometry::Noise const noise(YAML::Load("seed: 1"));
  // surfaceDeviation with one variable instead of two
  std::string const wrong = "{date: 2026-12-05T18:49:57+01:00, coverThickness: 0.9,"
                            " surfaceDeviation: {degrees: [0], xMins: [0], spanOriginals: [1], coefficients: [0]},"
                            " transferFunction: {degrees: [1], xMins: [0], spanOriginals: [1],"
                            " coefficients: [0.5, 0.5]},"
                            " luminanceFalloff: {degrees: [0], xMins: [0], spanOriginals: [90], coefficients: [1]}}";
  EXPECT_THROW(deflectometry::DisplaySimulated(YAML::Load("{resolution: [8, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1, bitDepth: 8, calibration: " + wrong +
                                                          "}"), csWavelength, noise),
               YAML::RepresentationException);
}

// The calibration node needs its date, written back as read. The simulated node has none.
TEST(Display, CalibrationDateIsRequiredCheckedAndWritten) {
  deflectometry::Noise const noise(YAML::Load("seed: 1"));
  auto const display = [](std::string const& aDateEntry) {
    return YAML::Load("{resolution: [8, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1, bitDepth: 8, calibration: {" +
                      aDateEntry + modelEntries("[0.5, 0.5]") + "}, simulated: " + simulated("[0.5, 0.5]") + "}");
  };
  deflectometry::DisplaySimulated const read(display("date: 2026-12-05T18:49:57-03:30, "), csWavelength, noise);
  EXPECT_EQ(read.getCalibrationDate().toString(), "2026-12-05T18:49:57-03:30");
  YAML::Node const out = exported(read);
  ASSERT_TRUE(out["calibration"]["date"]);
  EXPECT_EQ(out["calibration"]["date"].as<std::string>(), "2026-12-05T18:49:57-03:30");
  EXPECT_FALSE(out["simulated"]["date"]);
  EXPECT_THROW(deflectometry::DisplaySimulated(display(""), csWavelength, noise), YAML::RepresentationException);
  for(std::string const wrong : {"2026-12-05", "2026-12-05 18:49:57+01:00", "2026-02-29T18:49:57+01:00", "[1, 2]"}) {
    EXPECT_THROW(deflectometry::DisplaySimulated(display("date: " + wrong + ", "), csWavelength, noise),
                 YAML::RepresentationException) << wrong;
  }
}

// Both nodes need their own cover thickness, finite and non-negative, written back where it was read.
TEST(Display, CoverThicknessIsRequiredCheckedAndWritten) {
  deflectometry::Noise const noise(YAML::Load("seed: 1"));
  auto const display = [](std::string const& aSimulatedThickness, std::string const& aCalibrationThickness) {
    return YAML::Load("{resolution: [8, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1, bitDepth: 8,"
                      " simulated: {blackLevel: 0, " + modelEntries("[0.5, 0.5]", aSimulatedThickness) + "},"
                      " calibration: {date: 2026-12-05T18:49:57+01:00, " + modelEntries("[0.5, 0.5]", aCalibrationThickness) + "}}");
  };
  YAML::Node const out = exported(deflectometry::DisplaySimulated(display("1.1", "0"), csWavelength, noise));
  EXPECT_EQ(out["simulated"]["coverThickness"].as<double>(), 1.1);
  EXPECT_EQ(out["calibration"]["coverThickness"].as<double>(), 0.);
  for(std::string const wrong : {"-0.1", ".nan", ".inf", "abc"}) {
    EXPECT_THROW(deflectometry::DisplaySimulated(display(wrong, "0.9"), csWavelength, noise), YAML::RepresentationException)
        << "simulated " << wrong;
    EXPECT_THROW(deflectometry::DisplaySimulated(display("0.9", wrong), csWavelength, noise), YAML::RepresentationException)
        << "calibration " << wrong;
  }
  for(std::string const missing : {"simulated", "calibration"}) {
    YAML::Node node = display("0.9", "0.9");
    node[missing].remove("coverThickness");
    EXPECT_THROW(deflectometry::DisplaySimulated(node, csWavelength, noise), YAML::RepresentationException) << missing;
  }
}

TEST(Display, RealRejectsSimulated) {
  deflectometry::Noise const noise(YAML::Load("seed: 1"));
  EXPECT_NO_THROW(deflectometry::DisplayReal(YAML::Load("{resolution: [8, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1, bitDepth: 8, calibration: " +
                                                        calibration("[0.5, 0.5]") + csMonitorEntry + "}"), csWavelength, noise));
  EXPECT_THROW(deflectometry::DisplayReal(YAML::Load("{resolution: [8, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1, bitDepth: 8, simulated: " +
                                                     simulated("[0.5, 0.5]") + csMonitorEntry + "}"), csWavelength, noise),
               YAML::RepresentationException);
}

// The aiming pattern on the blueprint's display, 1920 x 1080 pixels of 0.4845 mm: only black and white, shown white.
// The 18 x 9 whole cells above the ruler band have their markers, but the F's cell right of the centre and above it,
// each detected where its id puts it. Fringes rendered after it are shown green.
TEST(DisplayAimingPattern, MarkersAreWhereTheirIdsPutThem) {
  using namespace deflectometry;
  deflectometry::Noise const noise(YAML::Load("seed: 1"));
  deflectometry::DisplaySimulated display(YAML::Load("{resolution: [1920, 1080], pixelSize: 0.4845, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1, bitDepth: 8" +
                                                     calibrationEntry() + "}"), csWavelength, noise);
  display.setContent(renderAimingPattern(display));
  EXPECT_EQ(display.getContentColor(), ContentColor::White);
  cv::Mat const& content = display.getContent();
  ASSERT_EQ(content.type(), CV_64FC1);
  EXPECT_EQ(cv::countNonZero(content != 0. & content != 1.), 0);
  cv::Mat gray;
  content.convertTo(gray, CV_8U, 255.);
  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int>                      ids;
  cv::aruco::ArucoDetector const detector(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_1000));
  detector.detectMarkers(gray, corners, ids);
  EXPECT_EQ(ids.size(), 18u * 9u - 1u);
  EXPECT_EQ(std::set<int>(ids.begin(), ids.end()).size(), ids.size());
  int const    cells  = 2 * gsAimingCellRange + 1;
  double const step   = gsAimingGridStep;
  double const margin = (step - gsAimingLineWidth - gsAimingMarkerSize - gsAimingLabelHeight) / 3.;
  for(std::size_t k = 0u; k < ids.size(); ++k) {
    int const i = ids[k] % cells - gsAimingCellRange;
    int const j = ids[k] / cells - gsAimingCellRange;
    EXPECT_TRUE(i >= -9 && i <= 8 && j >= -5 && j <= 3 && !(i == 0 && j == -1)) << "id " << ids[k];
    double const x = (i + .5) * step;
    double const y = j * step + .5 * gsAimingLineWidth + margin + .5 * gsAimingMarkerSize;
    cv::Point2f centre(0.f, 0.f);
    for(auto const& corner : corners[k]) {
      centre += .25f * corner;
    }
    // Within 2 pixels: the marker side is rounded to whole pixels per bit.
    EXPECT_NEAR(centre.x, x / .4845 + 960., 2.) << "id " << ids[k];
    EXPECT_NEAR(centre.y, y / .4845 + 540., 2.) << "id " << ids[k];
  }
  display.renderFringes(1., 0., true);
  EXPECT_EQ(display.getContentColor(), ContentColor::Green);
}

// A display too small for a grid cell still gets its ruler, and nothing breaks.
TEST_F(DisplayFringes, AimingPatternFitsATinyDisplay) {
  EXPECT_NO_THROW(mDisplay.setContent(deflectometry::renderAimingPattern(mDisplay)));
  EXPECT_EQ(mDisplay.getContentColor(), deflectometry::ContentColor::White);
  cv::Mat const& content = mDisplay.getContent();
  EXPECT_EQ(content.cols, csWidth);
  EXPECT_EQ(content.rows, csHeight);
  EXPECT_EQ(cv::countNonZero(content != 0. & content != 1.), 0);
}

// setContent takes only CV_64FC1 of the resolution, and copies it: rendering after it leaves the caller's matrix.
TEST_F(DisplayFringes, SetContentChecksAndCopies) {
  using deflectometry::ContentColor;
  using deflectometry::DisplayContent;
  EXPECT_THROW(mDisplay.setContent(DisplayContent{ContentColor::White, cv::Mat(csHeight, csWidth + 1, CV_64FC1, 0.)}),
               std::invalid_argument);
  EXPECT_THROW(mDisplay.setContent(DisplayContent{ContentColor::White, cv::Mat(csHeight + 1, csWidth, CV_64FC1, 0.)}),
               std::invalid_argument);
  EXPECT_THROW(mDisplay.setContent(DisplayContent{ContentColor::White, cv::Mat(csHeight, csWidth, CV_8UC1, 0.)}),
               std::invalid_argument);
  EXPECT_THROW(mDisplay.setContent(DisplayContent{ContentColor::White, cv::Mat()}), std::invalid_argument);
  EXPECT_EQ(mDisplay.getContentColor(), ContentColor::Green);
  EXPECT_EQ(cv::countNonZero(mDisplay.getContent()), 0);
  DisplayContent const given{ContentColor::White, cv::Mat(csHeight, csWidth, CV_64FC1, .25)};
  mDisplay.setContent(given);
  EXPECT_EQ(mDisplay.getContentColor(), ContentColor::White);
  EXPECT_EQ(cv::countNonZero(mDisplay.getContent() != .25), 0);
  mDisplay.renderFringes(1., 0., true);
  EXPECT_EQ(cv::countNonZero(given.mData != .25), 0);
}

constexpr double csPixelSize = .5;  // mm, of the displays of getScreenHits' tests

// A simulated display of csWidth × csHeight pixels of csPixelSize, so the panel covers x in [−2 : 2) and y in [−1 : 1).
// Its simulated node has aCoverThickness, the surfaceDeviation coefficients aDeviation of aDeviationDegrees over the
// panel, and the luminanceFalloff 1 − θ / 2 of the viewing angle θ in radians, see falloff().
YAML::Node pixelsNode(std::string const& aCoverThickness, std::string const& aDeviationDegrees = "[0, 0]",
                      std::string const& aDeviation = "[0]") {
  return YAML::Load("{resolution: [8, 4], pixelSize: 0.5, contrast: 50, brightness: 100, whiteLuminance: 400, settleTime: 0.1, bitDepth: 8,"
                    " simulated: {blackLevel: 0, coverThickness: " + aCoverThickness + ","
                    " surfaceDeviation: {degrees: " + aDeviationDegrees + ", xMins: [-2, -1], spanOriginals: [4, 2], coefficients: " + aDeviation + "},"
                    " transferFunction: {degrees: [1], xMins: [0], spanOriginals: [1], coefficients: [0.5, 0.5]},"
                    " luminanceFalloff: {degrees: [1], xMins: [0], spanOriginals: [2], coefficients: [0.5, -0.5]}}" +
                    calibrationEntry() + "}");
}

// The luminanceFalloff of pixelsNode(): normalized to [−1 : 1] over [0 : 2], 0.5 − 0.5 · (θ − 1).
double falloff(double const aViewing) {
  return 1. - .5 * aViewing;
}

// The centre of pixel (aColumn, aRow), on the plane z = 0.
Eigen::Vector3d pixelCentre(int const aColumn, int const aRow) {
  return {(aColumn + .5 - .5 * csWidth) * csPixelSize, (aRow + .5 - .5 * csHeight) * csPixelSize, 0.};
}

// Rays with an origin each, aOrigins[i] along aDirections[i], which are normalized here.
deflectometry::Rays makeRays(std::vector<Eigen::Vector3d> const& aOrigins, std::vector<Eigen::Vector3d> const& aDirections) {
  auto const          count = static_cast<Eigen::Index>(aOrigins.size());
  deflectometry::Rays rays{static_cast<uint32_t>(count), deflectometry::Locations3d(3, count),
                           deflectometry::Directions2d(3, static_cast<Eigen::Index>(aDirections.size()))};
  for(std::size_t i = 0u; i < aOrigins.size(); ++i) {
    rays.mOrigins.col(static_cast<Eigen::Index>(i)) = aOrigins[i];
  }
  for(std::size_t i = 0u; i < aDirections.size(); ++i) {
    rays.mDirections.col(static_cast<Eigen::Index>(i)) = aDirections[i].normalized();
  }
  return rays;
}

// One ray along aDirection through aTarget, starting 50 mm before it.
deflectometry::Rays rayThrough(Eigen::Vector3d const& aTarget, Eigen::Vector3d const& aDirection) {
  return makeRays({aTarget - 50. * aDirection.normalized()}, {aDirection});
}

// Rays from one point to every pixel centre see their pixel, row · width + column, with the falloff of their angle to
// the flat panel's normal.
TEST(DisplayPixels, RaysSeeTheirPixel) {
  deflectometry::Noise const            noise(YAML::Load("seed: 1"));
  deflectometry::DisplaySimulated const display(pixelsNode("0"), csWavelength, noise);
  Eigen::Vector3d const                 camera(.3, -.2, -50.);
  std::vector<Eigen::Vector3d>          origins;
  std::vector<Eigen::Vector3d>          directions;
  for(int row = 0; row < csHeight; ++row) {
    for(int column = 0; column < csWidth; ++column) {
      origins.push_back(camera);
      directions.push_back(pixelCentre(column, row) - camera);
    }
  }
  deflectometry::Rays const       rays = makeRays(origins, directions);
  deflectometry::ScreenHits const hits = display.getScreenHits(rays);
  ASSERT_EQ(hits.mPixels.size(), directions.size());
  ASSERT_EQ(hits.mFalloffs.size(), directions.size());
  for(std::size_t i = 0u; i < directions.size(); ++i) {
    EXPECT_EQ(hits.mPixels[i], static_cast<int32_t>(i)) << i;
    double const viewing = std::acos(rays.mDirections(2, static_cast<Eigen::Index>(i)));
    EXPECT_NEAR(hits.mFalloffs[i], falloff(viewing), 1e-6) << i;
  }
}

// Pixel column c covers [c, c + 1) in pixel units, so the left and top edges belong to the panel, the right and bottom
// ones don't.
TEST(DisplayPixels, EdgesAreHalfOpen) {
  deflectometry::Noise const            noise(YAML::Load("seed: 1"));
  deflectometry::DisplaySimulated const display(pixelsNode("0"), csWavelength, noise);
  Eigen::Vector3d const                 along(0., 0., 1.);
  std::vector<std::pair<Eigen::Vector3d, int32_t>> const cases{
      {{-2., -1., 0.}, 0}, {{1.999999, .999999, 0.}, csWidth * csHeight - 1},
      {{2., 0., 0.}, deflectometry::ScreenHits::csMissed}, {{0., 1., 0.}, deflectometry::ScreenHits::csMissed},
      {{-2.000001, 0., 0.}, deflectometry::ScreenHits::csMissed}, {{0., -1.000001, 0.}, deflectometry::ScreenHits::csMissed}};
  for(auto const& [target, pixel] : cases) {
    EXPECT_EQ(display.getScreenHits(rayThrough(target, along)).mPixels[0], pixel) << target.transpose();
  }
}

// A ray misses, with no pixel and no light, if it travels away from the screen or along it, starts behind it, meets it
// outside the panel, or isn't a number.
TEST(DisplayPixels, MissesSeeNothing) {
  deflectometry::Noise const            noise(YAML::Load("seed: 1"));
  deflectometry::DisplaySimulated const display(pixelsNode("0"), csWavelength, noise);
  double const                          nan = std::numeric_limits<double>::quiet_NaN();
  Eigen::Vector3d const                 front(0., 0., -10.);
  deflectometry::Rays const             rays = makeRays(
      {front, front, {0., 0., 10.}, front, {nan, 0., -10.}, front},
      {{0., 0., -1.}, {1., 0., 0.}, {0., 0., 1.}, Eigen::Vector3d(3., 0., 0.) - front, {0., 0., 1.}, {0., nan, 1.}});
  deflectometry::ScreenHits const hits = display.getScreenHits(rays);
  ASSERT_EQ(hits.mPixels.size(), 6u);
  for(std::size_t i = 0u; i < hits.mPixels.size(); ++i) {
    EXPECT_EQ(hits.mPixels[i], deflectometry::ScreenHits::csMissed) << i;
    EXPECT_EQ(hits.mFalloffs[i], 0.f) << i;
  }
}

// The falloff's variable is the viewing angle in radians: 0.6 rad gives 1 − 0.3.
TEST(DisplayPixels, FalloffTakesTheViewingAngleInRadians) {
  deflectometry::Noise const            noise(YAML::Load("seed: 1"));
  deflectometry::DisplaySimulated const display(pixelsNode("0"), csWavelength, noise);
  deflectometry::ScreenHits const       straight = display.getScreenHits(rayThrough(pixelCentre(4, 2), {0., 0., 1.}));
  deflectometry::ScreenHits const       oblique  = display.getScreenHits(rayThrough(pixelCentre(4, 2),
                                                                                {std::sin(.6), 0., std::cos(.6)}));
  EXPECT_EQ(straight.mPixels[0], 2 * csWidth + 4);
  EXPECT_EQ(oblique.mPixels[0], 2 * csWidth + 4);
  EXPECT_FLOAT_EQ(straight.mFalloffs[0], 1.f);
  EXPECT_FLOAT_EQ(oblique.mFalloffs[0], .7f);
}

// The hit is checked to 1 µm: rays aimed just inside both edges of column 3 must see it, those just outside them the
// neighbours. aColumnAt(x) is the column a ray sees that should meet the layer at x.
template<typename tColumnAt>
void expectHitWithinAMicron(tColumnAt const& aColumnAt) {
  double constexpr cLeft    = -.5;  // the left edge of column 3, its right edge is 0
  double constexpr cMicron  = 1e-3;
  EXPECT_EQ(aColumnAt(cLeft - cMicron), 2);
  EXPECT_EQ(aColumnAt(cLeft + cMicron), 3);
  EXPECT_EQ(aColumnAt(-cMicron), 3);
  EXPECT_EQ(aColumnAt(cMicron), 4);
}

// A layer 0.5 mm behind the plane z = 0 moves a ray at 45° by 0.5 mm, and a tilted layer tilts the normal the falloff
// is measured from.
TEST(DisplayPixels, DeviationMovesTheHitAndTiltsTheNormal) {
  deflectometry::Noise const            noise(YAML::Load("seed: 1"));
  deflectometry::DisplaySimulated const flat(pixelsNode("0"), csWavelength, noise);
  deflectometry::DisplaySimulated const deep(pixelsNode("0", "[0, 0]", "[0.5]"), csWavelength, noise);
  Eigen::Vector3d const                 diagonal(1., 0., 1.);
  EXPECT_EQ(flat.getScreenHits(rayThrough(pixelCentre(2, 1), diagonal)).mPixels[0], csWidth + 2);
  deflectometry::ScreenHits const       moved = deep.getScreenHits(rayThrough(pixelCentre(2, 1), diagonal));
  EXPECT_EQ(moved.mPixels[0], csWidth + 3);
  EXPECT_NEAR(moved.mFalloffs[0], falloff(std::numbers::pi / 4.), 1e-6);
  expectHitWithinAMicron([&](double const aX) {  // row 1
    return deep.getScreenHits(rayThrough({aX - .5, -.25, 0.}, diagonal)).mPixels[0] - csWidth;
  });
  // z = 0.01 · x: normalized x is x / 2, so the coefficient is 0.02.
  double constexpr                      slope = .01;
  deflectometry::DisplaySimulated const tilted(pixelsNode("0", "[1, 0]", "[0, 0.02]"), csWavelength, noise);
  // A ray at 45° through (p, y, 0) meets it at x = p / (1 − slope).
  expectHitWithinAMicron([&](double const aX) {  // row 2
    return tilted.getScreenHits(rayThrough({(1. - slope) * aX, .25, 0.}, diagonal)).mPixels[0] - 2 * csWidth;
  });
  deflectometry::ScreenHits const       straight = tilted.getScreenHits(rayThrough(pixelCentre(4, 2), {0., 0., 1.}));
  EXPECT_EQ(straight.mPixels[0], 2 * csWidth + 4);
  EXPECT_NEAR(straight.mFalloffs[0], falloff(std::atan(slope)), 1e-6);
  deflectometry::ScreenHits const       normal = tilted.getScreenHits(rayThrough(pixelCentre(4, 2), {-slope, 0., 1.}));
  EXPECT_EQ(normal.mPixels[0], 2 * csWidth + 4);
  EXPECT_NEAR(normal.mFalloffs[0], 1., 1e-6);
}

// 2 mm of glass of index 1.5: a ray at 45° meets the glass's top, refracts to asin(sin 45° / 1.5), and meets the layer
// 2 · tan of that further, not 2 · tan 45°. The falloff takes the angle in air. A straight ray isn't moved.
TEST(DisplayPixels, CoverGlassRefractsAtItsTop) {
  deflectometry::Noise const            noise(YAML::Load("seed: 1"));
  deflectometry::DisplaySimulated const bare(pixelsNode("0"), csWavelength, noise);
  deflectometry::DisplaySimulated const covered(pixelsNode("2"), csWavelength, noise);
  double constexpr                      thickness = 2.;
  double const                          incidence = std::numbers::pi / 4.;
  double const                          inGlass   = std::asin(std::sin(incidence) / 1.5);
  Eigen::Vector3d const                 target    = pixelCentre(3, 1);
  Eigen::Vector3d const                 top(target.x() - thickness * std::tan(inGlass), target.y(), -thickness);
  Eigen::Vector3d const                 direction(std::sin(incidence), 0., std::cos(incidence));
  deflectometry::ScreenHits const       refracted = covered.getScreenHits(rayThrough(top, direction));
  EXPECT_EQ(refracted.mPixels[0], csWidth + 3);
  EXPECT_NEAR(refracted.mFalloffs[0], falloff(incidence), 1e-6);
  expectHitWithinAMicron([&](double const aX) {  // row 1
    return covered.getScreenHits(rayThrough({aX - thickness * std::tan(inGlass), -.25, -thickness}, direction)).mPixels[0]
           - csWidth;
  });
  int const bareColumn = static_cast<int>(std::floor((top.x() + thickness) / csPixelSize + .5 * csWidth));
  ASSERT_NE(bareColumn, 3);
  EXPECT_EQ(bare.getScreenHits(rayThrough(top, direction)).mPixels[0], csWidth + bareColumn);
  EXPECT_EQ(covered.getScreenHits(rayThrough(pixelCentre(5, 2), {0., 0., 1.})).mPixels[0], 2 * csWidth + 5);
}

// Every ray needs its own origin. No rays give no hits.
TEST(DisplayPixels, OriginsMustMatchTheDirections) {
  deflectometry::Noise const            noise(YAML::Load("seed: 1"));
  deflectometry::DisplaySimulated const display(pixelsNode("0"), csWavelength, noise);
  Eigen::Vector3d const                 along(0., 0., 1.);
  EXPECT_THROW(display.getScreenHits(makeRays({{0., 0., -1.}, {0., 0., -1.}}, {along, along, along})), std::invalid_argument);
  deflectometry::ScreenHits const       none = display.getScreenHits(makeRays({}, {}));
  EXPECT_TRUE(none.mPixels.empty());
  EXPECT_TRUE(none.mFalloffs.empty());
}

} // namespace
