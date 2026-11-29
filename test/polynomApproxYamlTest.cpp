// Writes PolynomApprox objects with exportTo() and reads them back with the YAML::Node constructor,
// for one and two variables.

#include "mathUtil.h"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <string>
#include <vector>


namespace {

// Smooth functions sampled on a regular grid: f1(x) and f2(x, y).
struct Samples {
  std::vector<double> mX;
  std::vector<double> mY;
  std::vector<double> mF1;
  std::vector<double> mF2;
};

Samples makeSamples() {
  Samples result;
  for(int i = 0; i < 20; ++i) {
    for(int j = 0; j < 15; ++j) {
      double const x = 0.5 * i;         // [0, 9.5]
      double const y = -1.0 + 0.2 * j;  // [-1, 1.8]
      result.mX.push_back(x);
      result.mY.push_back(y);
      result.mF1.push_back(std::exp(-0.1 * x));
      result.mF2.push_back(std::exp(-0.1 * x) * (1.0 + 0.3 * y + 0.2 * y * y));
    }
  }
  return result;
}

std::string exported(PolynomApprox const& aApprox) {
  YAML::Emitter emitter;
  aApprox.exportTo(emitter);
  EXPECT_TRUE(emitter.good()) << emitter.GetLastError();
  return emitter.c_str();
}

// The read object must give bit-identical values, also slightly outside the sampled ranges.
void expectSameValues1(PolynomApprox const& aExpected, PolynomApprox const& aActual) {
  for(double x = -0.5; x <= 10.0; x += 0.37) {
    EXPECT_EQ(aExpected.eval(x), aActual.eval(x)) << "x = " << x;
    EXPECT_EQ(aExpected.eval({x}), aActual.eval({x})) << "x = " << x;
  }
}

void expectSameValues2(PolynomApprox const& aExpected, PolynomApprox const& aActual) {
  for(double x = -0.5; x <= 10.0; x += 0.37) {
    for(double y = -1.1; y <= 1.9; y += 0.13) {
      EXPECT_EQ(aExpected.eval({x, y}), aActual.eval({x, y})) << "x = " << x << ", y = " << y;
    }
  }
}

// Message of the exception the YAML constructor throws for the node under "approx", empty if none.
std::string readError(char const * const aYaml) {
  try {
    PolynomApprox approx(YAML::Load(aYaml)["approx"]);
  }
  catch(YAML::RepresentationException const& e) {
    return e.what();
  }
  return "";
}

bool contains(std::string const& aText, char const * const aPart) {
  return aText.find(aPart) != std::string::npos;
}

}


class PolynomApproxYaml : public testing::Test {
protected:
  Samples       mSamples = makeSamples();
  PolynomApprox mOne{mSamples.mF1, {PolynomApprox::Var(mSamples.mX, 5u)}};
  PolynomApprox mTwo{mSamples.mF2, {PolynomApprox::Var(mSamples.mX, 4u), PolynomApprox::Var(mSamples.mY, 2u)}};
};

TEST_F(PolynomApproxYaml, OneVariableRoundTrip) {
  ASSERT_LT(mOne.getRrmsError(), 1e-4);  // a real fit, not a degenerate one
  PolynomApprox const readBack(YAML::Load(exported(mOne)));
  expectSameValues1(mOne, readBack);
  EXPECT_EQ(exported(mOne), exported(readBack));
  EXPECT_EQ(mOne.getRrmsError(), readBack.getRrmsError());
}

TEST_F(PolynomApproxYaml, TwoVariableRoundTrip) {
  ASSERT_LT(mTwo.getRrmsError(), 1e-4);
  PolynomApprox const readBack(YAML::Load(exported(mTwo)));
  expectSameValues2(mTwo, readBack);
  EXPECT_EQ(exported(mTwo), exported(readBack));
  EXPECT_EQ(mTwo.getRrmsError(), readBack.getRrmsError());
}

TEST_F(PolynomApproxYaml, ReadsFromTheCurrentPointOfALargerTree) {
  YAML::Emitter emitter;
  emitter << YAML::BeginMap << YAML::Key << "camera" << YAML::Value << YAML::BeginMap
          << YAML::Key << "vignetting" << YAML::Value;
  mTwo.exportTo(emitter);
  emitter << YAML::Key << "list" << YAML::Value << YAML::BeginSeq;
  mOne.exportTo(emitter);
  mTwo.exportTo(emitter);
  emitter << YAML::EndSeq
          << YAML::Key << "after" << YAML::Value << 1
          << YAML::EndMap << YAML::EndMap;
  ASSERT_TRUE(emitter.good()) << emitter.GetLastError();

  YAML::Node const root = YAML::Load(emitter.c_str());
  expectSameValues2(mTwo, PolynomApprox(root["camera"]["vignetting"]));
  expectSameValues1(mOne, PolynomApprox(root["camera"]["list"][0]));
  expectSameValues2(mTwo, PolynomApprox(root["camera"]["list"][1]));
  EXPECT_EQ(root["camera"]["after"].as<int>(), 1);
}

TEST_F(PolynomApproxYaml, ExactWhateverTheEmitterPrecision) {
  YAML::Emitter emitter;
  emitter.SetDoublePrecision(3);
  emitter << YAML::BeginMap << YAML::Key << "one" << YAML::Value;
  mOne.exportTo(emitter);
  emitter << YAML::Key << "two" << YAML::Value;
  mTwo.exportTo(emitter);
  emitter << YAML::Key << "after" << YAML::Value << 1.23456789 << YAML::EndMap;
  ASSERT_TRUE(emitter.good()) << emitter.GetLastError();

  YAML::Node const root = YAML::Load(emitter.c_str());
  expectSameValues1(mOne, PolynomApprox(root["one"]));
  expectSameValues2(mTwo, PolynomApprox(root["two"]));
  EXPECT_EQ(root["after"].Scalar(), "1.23");  // the emitter's own setting applies again
}

TEST(PolynomApproxYamlEmpty, DefaultConstructedIsNull) {
  EXPECT_EQ(exported(PolynomApprox()), "~");
  EXPECT_EQ(exported(PolynomApprox(YAML::Load("~"))), "~");
}

// Hand-written input, each variable is normalized as t = spanStarts[v] + spanFactors[v] * (x - xMins[v]) / spanOriginals[v].
TEST(PolynomApproxYamlHandWritten, OneVariableWithoutRrmsError) {
  PolynomApprox const approx(YAML::Load(R"(
degrees:
  - 1
xMins: [0]
spanOriginals: [2]
spanFactors: [2]
spanStarts: [-1]
coefficients: [3, 5]  # 3 + 5 t, t = x - 1
)"));
  EXPECT_DOUBLE_EQ(approx.eval(3.0), 13.0);
  EXPECT_DOUBLE_EQ(approx.eval({0.0}), -2.0);
  EXPECT_TRUE(std::isnan(approx.getRrmsError()));  // optional key
}

TEST(PolynomApproxYamlHandWritten, TwoVariablesFirstExponentRunsFastest) {
  PolynomApprox const approx(YAML::Load(R"(
degrees: [1, 1]
xMins: [0, 0]
spanOriginals: [2, 2]
spanFactors: [2, 4]
spanStarts: [-1, 0]
coefficients: [1, 2, 3, 4]  # 1 + 2 t0 + 3 t1 + 4 t0 t1, t0 = x - 1, t1 = 2 y
)"));
  EXPECT_DOUBLE_EQ(approx.eval({3.0, 0.5}), 16.0);  // t0 = 2, t1 = 1
  EXPECT_DOUBLE_EQ(approx.eval({1.0, 1.0}), 7.0);   // t0 = 0, t1 = 2
}

TEST(PolynomApproxYamlErrors, ReportedWithPosition) {
  auto message = readError("approx:\n  degrees: [1]\n  xMins: [0]\n  spanOriginals: [1]\n  spanFactors: [2]\n  spanStarts: [-1]\n");
  EXPECT_TRUE(contains(message, "missing key coefficients") && contains(message, "line 2,")) << message;

  message = readError("approx: [1, 2]\n");
  EXPECT_TRUE(contains(message, "a map is expected") && contains(message, "line 1,")) << message;

  message = readError("approx:\n  degrees: [1, 2]\n  xMins: [0, 0]\n  spanOriginals: [1, 1]\n  spanFactors: [2, 2]\n  spanStarts: [-1, -1]\n"
                      "  coefficients: [1, 2, 3, 4, 5]\n");
  EXPECT_TRUE(contains(message, "number of coefficients") && contains(message, "line 7,")) << message;

  message = readError("approx:\n  degrees: [1, 2]\n  xMins: [0]\n  spanOriginals: [1, 1]\n  spanFactors: [2, 2]\n  spanStarts: [-1, -1]\n"
                      "  coefficients: [1, 2, 3, 4, 5, 6]\n");
  EXPECT_TRUE(contains(message, "xMins needs one entry per degree") && contains(message, "line 3,")) << message;

  message = readError("approx:\n  degrees: [1, 2]\n  xMins: [0, 0]\n  spanOriginals: [1]\n  spanFactors: [2, 2]\n  spanStarts: [-1, -1]\n"
                      "  coefficients: [1, 2, 3, 4, 5, 6]\n");
  EXPECT_TRUE(contains(message, "spanOriginals needs one entry per degree") && contains(message, "line 4,")) << message;

  message = readError("approx:\n  degrees: [1, 2]\n  xMins: [0, 0]\n  spanOriginals: [1, 1]\n  spanFactors: [2]\n  spanStarts: [-1, -1]\n"
                      "  coefficients: [1, 2, 3, 4, 5, 6]\n");
  EXPECT_TRUE(contains(message, "spanFactors needs one entry per degree") && contains(message, "line 5,")) << message;

  message = readError("approx:\n  degrees: [1, 2]\n  xMins: [0, 0]\n  spanOriginals: [1, 1]\n  spanFactors: [2, 2]\n  spanStarts: [-1]\n"
                      "  coefficients: [1, 2, 3, 4, 5, 6]\n");
  EXPECT_TRUE(contains(message, "spanStarts needs one entry per degree") && contains(message, "line 6,")) << message;

  message = readError("approx:\n  degrees: []\n  xMins: []\n  spanOriginals: []\n  spanFactors: []\n  spanStarts: []\n"
                      "  coefficients: [1]\n");
  EXPECT_TRUE(contains(message, "at least one variable")) << message;

  message = readError("approx:\n  degrees: [1]\n  xMins: [zero]\n  spanOriginals: [1]\n  spanFactors: [2]\n  spanStarts: [-1]\n"
                      "  coefficients: [1, 2]\n");
  EXPECT_TRUE(contains(message, "bad conversion") && contains(message, "line 3,")) << message;

  message = readError("approx:\n  degrees: [-1]\n  xMins: [0]\n  spanOriginals: [1]\n  spanFactors: [2]\n  spanStarts: [-1]\n"
                      "  coefficients: [1]\n");
  EXPECT_TRUE(contains(message, "bad conversion")) << message;

  message = readError("other: 1\n");
  EXPECT_TRUE(contains(message, "doesn't exist")) << message;
}
