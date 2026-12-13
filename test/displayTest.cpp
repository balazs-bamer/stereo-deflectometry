// Display::renderFringes into Display::mContent.

#include "DisplaySimulated.h"
#include "Noise.h"

#include <gtest/gtest.h>
#include <opencv2/core.hpp>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <numbers>


namespace {

constexpr int csWidth  = 8;
constexpr int csHeight = 4;

class DisplayFringes : public ::testing::Test {
protected:
  deflectometry::Noise const       mNoise{YAML::Load("seed: 1")};
  deflectometry::DisplaySimulated  mDisplay{YAML::Load("{resolution: [8, 4], pixelSize: 0.5}"), mNoise};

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
  EXPECT_THROW(deflectometry::DisplaySimulated(YAML::Load("{resolution: [0, 4], pixelSize: 0.5}"), noise),
               YAML::RepresentationException);
}

} // namespace
