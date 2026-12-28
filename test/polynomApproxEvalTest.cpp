// PolynomApprox::eval() against polynomials that the approximation represents exactly. The fit then
// reproduces them up to rounding, so any larger deviation comes from eval() or from the fit itself.
// evalWithGradient() and evalWithDerivative() against the analytic derivatives of the same polynomials, the
// coefficient layout and the spans on a polynomial read from YAML, and the same gradients after the fit and after
// reading it back.

#include "util/mathUtil.h"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <functional>
#include <latch>
#include <random>
#include <string>
#include <thread>
#include <vector>


namespace {

using Function = std::function<double(std::vector<double> const&)>;

struct Samples {
  std::vector<std::vector<double>> mX;  // one vector per variable
  std::vector<double>              mY;
};

// Uniform random points in [-1, 2] for each variable.
std::vector<std::vector<double>> makePoints(size_t const aVarCount, size_t const aCount, uint64_t const aSeed) {
  std::mt19937_64 rng(aSeed);
  std::uniform_real_distribution<double> uniform(-1.0, 2.0);
  std::vector<std::vector<double>> result(aCount);
  for(auto& point : result) {
    for(size_t v = 0u; v < aVarCount; ++v) {
      point.push_back(uniform(rng));
    }
  }
  return result;
}

Samples makeSamples(size_t const aVarCount, Function const& aFunction) {
  Samples result;
  result.mX.resize(aVarCount);
  for(auto const& point : makePoints(aVarCount, 500u, 11u)) {
    for(size_t v = 0u; v < aVarCount; ++v) {
      result.mX[v].push_back(point[v]);
    }
    result.mY.push_back(aFunction(point));
  }
  return result;
}

// Largest deviation of eval() from the function at the samples and at other points, relative to the largest value.
double maxRelativeError(PolynomApprox const& aApprox, Samples const& aSamples, Function const& aFunction) {
  auto points = makePoints(aSamples.mX.size(), 500u, 12u);
  for(size_t i = 0u; i < aSamples.mY.size(); ++i) {
    std::vector<double> point;
    for(auto const& x : aSamples.mX) {
      point.push_back(x[i]);
    }
    points.push_back(point);
  }
  double maxError = 0.0;
  double maxValue = 0.0;
  for(auto const& point : points) {
    double const expected = aFunction(point);
    maxError = std::max(maxError, std::abs(aApprox.eval(point) - expected));
    maxValue = std::max(maxValue, std::abs(expected));
  }
  return maxError / maxValue;
}

using Gradient = std::function<std::vector<double>(std::vector<double> const&)>;

// Largest deviation of evalWithGradient()'s gradient from aGradient at points over the samples' range, relative to the
// largest component. The value it gives must be eval()'s, bit for bit.
double maxRelativeGradientError(PolynomApprox const& aApprox, Gradient const& aGradient) {
  double maxError = 0.0;
  double maxValue = 0.0;
  std::vector<double> gradient;
  for(auto const& point : makePoints(aApprox.getVariableCount(), 500u, 14u)) {
    EXPECT_EQ(aApprox.evalWithGradient(point, gradient), aApprox.eval(point));
    auto const expected = aGradient(point);
    EXPECT_EQ(gradient.size(), expected.size());
    for(size_t v = 0u; v < expected.size() && v < gradient.size(); ++v) {
      maxError = std::max(maxError, std::abs(gradient[v] - expected[v]));
      maxValue = std::max(maxValue, std::abs(expected[v]));
    }
  }
  return maxError / maxValue;
}

constexpr double cTolerance = 1e-10;

}


TEST(PolynomApproxEval, OneVariable) {
  Function const f = [](std::vector<double> const& p) { return 1.0 - 2.0 * p[0] + 0.5 * p[0] * p[0] * p[0]; };
  auto const s = makeSamples(1u, f);
  PolynomApprox const approx(s.mY, {PolynomApprox::Var(s.mX[0], 3u)});
  EXPECT_LT(maxRelativeError(approx, s, f), cTolerance);
  EXPECT_LT(approx.getRrmsError(), cTolerance);
}

TEST(PolynomApproxEval, OneVariableDegreeZero) {
  Function const f = [](std::vector<double> const&) { return 2.5; };
  auto const s = makeSamples(1u, f);
  PolynomApprox const approx(s.mY, {PolynomApprox::Var(s.mX[0], 0u)});
  EXPECT_LT(maxRelativeError(approx, s, f), cTolerance);
  EXPECT_NEAR(approx.eval(0.5), 2.5, 2.5 * cTolerance);  // the one-variable shortcut
  EXPECT_LT(approx.getRrmsError(), cTolerance);
}

TEST(PolynomApproxEval, FirstVariableDegreeZero) {
  Function const f = [](std::vector<double> const& p) { return 1.0 + p[1] - 0.5 * p[1] * p[1]; };
  auto const s = makeSamples(2u, f);
  PolynomApprox const approx(s.mY, {PolynomApprox::Var(s.mX[0], 0u), PolynomApprox::Var(s.mX[1], 2u)});
  EXPECT_LT(maxRelativeError(approx, s, f), cTolerance);
  EXPECT_LT(approx.getRrmsError(), cTolerance);
}

TEST(PolynomApproxEval, MiddleVariableDegreeZero) {
  Function const f = [](std::vector<double> const& p) { return 1.0 + p[0] * p[0] + 3.0 * p[2] + p[0] * p[2]; };
  auto const s = makeSamples(3u, f);
  PolynomApprox const approx(s.mY, {PolynomApprox::Var(s.mX[0], 2u), PolynomApprox::Var(s.mX[1], 0u),
                                    PolynomApprox::Var(s.mX[2], 1u)});
  EXPECT_LT(maxRelativeError(approx, s, f), cTolerance);
  EXPECT_LT(approx.getRrmsError(), cTolerance);
}

// The fit's rrmsError against its definition, sqrt(sum (y - eval)^2 / sum y^2 / n), summed here in double.
TEST(PolynomApproxEval, RrmsErrorMatchesItsDefinition) {
  Function const f = [](std::vector<double> const& p) { return std::exp(p[0]) * (1.0 + 0.5 * std::sin(p[1])); };
  auto const s = makeSamples(2u, f);
  PolynomApprox const approx(s.mY, {PolynomApprox::Var(s.mX[0], 3u), PolynomApprox::Var(s.mX[1], 2u)});
  double diffs = 0.0;
  double desireds = 0.0;
  for(size_t i = 0u; i < s.mY.size(); ++i) {
    double const diff = s.mY[i] - approx.eval({s.mX[0][i], s.mX[1][i]});
    diffs += diff * diff;
    desireds += s.mY[i] * s.mY[i];
  }
  double const expected = std::sqrt(diffs / desireds / s.mY.size());
  ASSERT_GT(expected, 1e-6);  // not an exact fit, so rounding in the sums would show
  EXPECT_NEAR(approx.getRrmsError(), expected, expected * 1e-12);
}

TEST(PolynomApproxEval, TwoVariables) {
  Function const f = [](std::vector<double> const& p) {
    double const x = p[0], y = p[1];
    return 1.0 + x - y * y + 0.3 * x * x * y * y * y + 2.0 * x * y;
  };
  auto const s = makeSamples(2u, f);
  PolynomApprox const approx(s.mY, {PolynomApprox::Var(s.mX[0], 2u), PolynomApprox::Var(s.mX[1], 3u)});
  EXPECT_LT(maxRelativeError(approx, s, f), cTolerance);
  EXPECT_LT(approx.getRrmsError(), cTolerance);
}

// Different degrees per variable, so mixing up the exponent order of any two variables shows.
TEST(PolynomApproxEval, ThreeVariables) {
  Function const f = [](std::vector<double> const& p) {
    double const x = p[0], y = p[1], z = p[2];
    return 1.0 + 2.0 * x - 3.0 * y + 10.0 * y * y + 100.0 * z + 0.5 * x * y * y * z - 7.0 * x * z + 4.0 * y * z;
  };
  auto const s = makeSamples(3u, f);
  PolynomApprox const approx(s.mY, {PolynomApprox::Var(s.mX[0], 1u), PolynomApprox::Var(s.mX[1], 2u),
                                    PolynomApprox::Var(s.mX[2], 1u)});
  EXPECT_LT(maxRelativeError(approx, s, f), cTolerance);
  EXPECT_LT(approx.getRrmsError(), cTolerance);
}

TEST(PolynomApproxEval, FourVariables) {
  Function const f = [](std::vector<double> const& p) {
    double const x = p[0], y = p[1], z = p[2], w = p[3];
    return 1.0 + x + 2.0 * y - y * y + 3.0 * z - 4.0 * w + 0.25 * x * y * y * z * w + 5.0 * y * w - 6.0 * x * z
           + 0.1 * y * y * w;
  };
  auto const s = makeSamples(4u, f);
  PolynomApprox const approx(s.mY, {PolynomApprox::Var(s.mX[0], 1u), PolynomApprox::Var(s.mX[1], 2u),
                                    PolynomApprox::Var(s.mX[2], 1u), PolynomApprox::Var(s.mX[3], 1u)});
  EXPECT_LT(maxRelativeError(approx, s, f), cTolerance);
  EXPECT_LT(approx.getRrmsError(), cTolerance);
}

TEST(PolynomApproxGradient, OneVariable) {
  Function const f = [](std::vector<double> const& p) { return 1.0 - 2.0 * p[0] + 0.5 * p[0] * p[0] * p[0]; };
  auto const     derivative = [](double const x) { return -2.0 + 1.5 * x * x; };
  auto const     s = makeSamples(1u, f);
  PolynomApprox const approx(s.mY, {PolynomApprox::Var(s.mX[0], 3u)});
  EXPECT_LT(maxRelativeGradientError(approx, [&](std::vector<double> const& p) {
    return std::vector<double>{derivative(p[0])};
  }), cTolerance);
  for(double const x : {-1.0, -0.3, 0.0, 0.7, 2.0}) {  // the one-variable shortcut
    double result = 0.0;
    EXPECT_EQ(approx.evalWithDerivative(x, result), approx.eval(x)) << x;
    EXPECT_NEAR(result, derivative(x), 4.0 * cTolerance) << x;  // |f'| is at most 4 on [-1, 2]
  }
}

TEST(PolynomApproxGradient, ThreeVariables) {
  Function const f = [](std::vector<double> const& p) {
    double const x = p[0], y = p[1], z = p[2];
    return 1.0 + 2.0 * x - 3.0 * y + 10.0 * y * y + 100.0 * z + 0.5 * x * y * y * z - 7.0 * x * z + 4.0 * y * z;
  };
  auto const s = makeSamples(3u, f);
  PolynomApprox const approx(s.mY, {PolynomApprox::Var(s.mX[0], 1u), PolynomApprox::Var(s.mX[1], 2u),
                                    PolynomApprox::Var(s.mX[2], 1u)});
  EXPECT_LT(maxRelativeGradientError(approx, [](std::vector<double> const& p) {
    double const x = p[0], y = p[1], z = p[2];
    return std::vector<double>{2.0 + 0.5 * y * y * z - 7.0 * z, -3.0 + 20.0 * y + x * y * z + 4.0 * z,
                               100.0 + 0.5 * x * y * y - 7.0 * x + 4.0 * y};
  }), cTolerance);
}

TEST(PolynomApproxGradient, FourVariables) {
  Function const f = [](std::vector<double> const& p) {
    double const x = p[0], y = p[1], z = p[2], w = p[3];
    return 1.0 + x + 2.0 * y - y * y + 3.0 * z - 4.0 * w + 0.25 * x * y * y * z * w + 5.0 * y * w - 6.0 * x * z
           + 0.1 * y * y * w;
  };
  auto const s = makeSamples(4u, f);
  PolynomApprox const approx(s.mY, {PolynomApprox::Var(s.mX[0], 1u), PolynomApprox::Var(s.mX[1], 2u),
                                    PolynomApprox::Var(s.mX[2], 1u), PolynomApprox::Var(s.mX[3], 1u)});
  EXPECT_LT(maxRelativeGradientError(approx, [](std::vector<double> const& p) {
    double const x = p[0], y = p[1], z = p[2], w = p[3];
    return std::vector<double>{1.0 + 0.25 * y * y * z * w - 6.0 * z,
                               2.0 - 2.0 * y + 0.5 * x * y * z * w + 5.0 * w + 0.2 * y * w,
                               3.0 + 0.25 * x * y * y * w - 6.0 * x,
                               -4.0 + 0.25 * x * y * y * z + 5.0 * y + 0.1 * y * y};
  }), cTolerance);
}

// A variable of degree 0 has a derivative of exactly 0, the others aren't disturbed by it. A constant has none at all.
TEST(PolynomApproxGradient, DegreeZeroVariablesHaveNone) {
  Function const f = [](std::vector<double> const& p) { return 1.0 + p[0] * p[0] + 3.0 * p[2] + p[0] * p[2]; };
  auto const s = makeSamples(3u, f);
  PolynomApprox const approx(s.mY, {PolynomApprox::Var(s.mX[0], 2u), PolynomApprox::Var(s.mX[1], 0u),
                                    PolynomApprox::Var(s.mX[2], 1u)});
  EXPECT_LT(maxRelativeGradientError(approx, [](std::vector<double> const& p) {
    return std::vector<double>{2.0 * p[0] + p[2], 0.0, 3.0 + p[0]};
  }), cTolerance);
  std::vector<double> gradient;
  for(auto const& point : makePoints(3u, 20u, 15u)) {
    approx.evalWithGradient(point, gradient);
    EXPECT_EQ(gradient[1], 0.0);
  }
  PolynomApprox const constant = PolynomApprox::constant(3u, 2.5);
  EXPECT_EQ(constant.evalWithGradient({0.3, -7.0, 1e6}, gradient), 2.5);
  EXPECT_EQ(gradient, (std::vector<double>{0.0, 0.0, 0.0}));
}

// A polynomial read from YAML, with spans of the display's size: the first variable's exponent runs fastest in the
// coefficients, and the derivative by x is the one by the normalized u times 2 / span.
TEST(PolynomApproxGradient, FollowsTheCoefficientLayoutAndTheSpans) {
  double const xMin = -461.694444, xSpan = 923.388887, yMin = -259.597866, ySpan = 519.195732;
  std::vector<double> const c{0.3, -0.2, 0.7, 0.4, 0.15, -0.6};  // c00, c10, c20, c01, c11, c21: u's exponent first
  PolynomApprox const approx(YAML::Load("{degrees: [2, 1], xMins: [-461.694444, -259.597866],"
                                        " spanOriginals: [923.388887, 519.195732],"
                                        " coefficients: [0.3, -0.2, 0.7, 0.4, 0.15, -0.6]}"));
  std::vector<double> gradient;
  for(double const x : {-461.694444, -100.0, 0.0, 250.5, 461.694443}) {
    for(double const y : {-259.597866, -3.0, 120.25, 259.597866}) {
      double const u = -1.0 + 2.0 * (x - xMin) / xSpan;
      double const v = -1.0 + 2.0 * (y - yMin) / ySpan;
      double const value = c[0] + c[1] * u + c[2] * u * u + v * (c[3] + c[4] * u + c[5] * u * u);
      double const dx    = (c[1] + 2.0 * c[2] * u + v * (c[4] + 2.0 * c[5] * u)) * 2.0 / xSpan;
      double const dy    = (c[3] + c[4] * u + c[5] * u * u) * 2.0 / ySpan;
      EXPECT_NEAR(approx.evalWithGradient({x, y}, gradient), value, 1e-14) << x << ' ' << y;
      EXPECT_NEAR(gradient[0], dx, 1e-17) << x << ' ' << y;  // the derivatives are about 10⁻³
      EXPECT_NEAR(gradient[1], dy, 1e-17) << x << ' ' << y;
    }
  }
}

// The gradient is derived from the coefficients, so a fit and its YAML give the same one, bit for bit. The YAML has
// only the keys it had before the gradient: nothing of it is written.
TEST(PolynomApproxGradient, ReadFromYamlAsAfterTheFit) {
  Function const f = [](std::vector<double> const& p) {
    return std::exp(0.3 * p[0]) * (1.0 + 0.5 * std::sin(p[1]));  // not exact, so every coefficient counts
  };
  auto const s = makeSamples(2u, f);
  PolynomApprox const fitted(s.mY, {PolynomApprox::Var(s.mX[0], 4u), PolynomApprox::Var(s.mX[1], 3u)});
  YAML::Emitter emitter;
  fitted.exportTo(emitter);
  ASSERT_TRUE(emitter.good()) << emitter.GetLastError();
  YAML::Node const written = YAML::Load(emitter.c_str());
  ASSERT_EQ(written.size(), 5u);
  for(std::string const key : {"degrees", "xMins", "spanOriginals", "coefficients", "rrmsError"}) {
    EXPECT_TRUE(written[key]) << key;
  }
  PolynomApprox const read(written);
  std::vector<double> fittedGradient;
  std::vector<double> readGradient;
  for(auto const& point : makePoints(2u, 50u, 16u)) {
    EXPECT_EQ(fitted.evalWithGradient(point, fittedGradient), read.evalWithGradient(point, readGradient));
    EXPECT_EQ(fittedGradient, readGradient);
  }
}

// Several threads evaluate the same objects at once, values and gradients. Each thread takes them in turn, so its
// scratch serves objects with different variable counts and degrees one after the other. Every thread does the same
// arithmetic as the serial reference, so the results must match it exactly.
TEST(PolynomApproxEval, ConcurrentEvaluationMatchesSerial) {
  Function const f = [](std::vector<double> const& p) {
    double result = 1.0;
    for(size_t v = 0u; v < p.size(); ++v) {
      result += std::sin(1.0 + v + p[v]) * (1.0 + 0.1 * v * p[0]);
    }
    return result;
  };
  using Var = PolynomApprox::Var;
  auto const s1 = makeSamples(1u, f);
  auto const s2 = makeSamples(2u, f);
  auto const s3 = makeSamples(3u, f);
  auto const s4 = makeSamples(4u, f);
  std::vector<PolynomApprox> const approxes{  // the largest first, then smaller and larger ones mixed
    PolynomApprox(s4.mY, {Var(s4.mX[0], 2u), Var(s4.mX[1], 5u), Var(s4.mX[2], 1u), Var(s4.mX[3], 3u)}),
    PolynomApprox(s1.mY, {Var(s1.mX[0], 6u)}),
    PolynomApprox(s3.mY, {Var(s3.mX[0], 1u), Var(s3.mX[1], 2u), Var(s3.mX[2], 7u)}),
    PolynomApprox(s2.mY, {Var(s2.mX[0], 3u), Var(s2.mX[1], 4u)}),
  };
  std::vector<std::vector<std::vector<double>>> points;  // per object
  std::vector<std::vector<double>> expected;
  std::vector<std::vector<std::vector<double>>> expectedGradients;  // per object and point
  for(auto const& approx : approxes) {
    points.push_back(makePoints(approx.getVariableCount(), 200u, 13u));
    expected.emplace_back();
    expectedGradients.emplace_back();
    for(auto const& point : points.back()) {
      expected.back().push_back(approx.eval(point));
      expectedGradients.back().emplace_back();
      approx.evalWithGradient(point, expectedGradients.back().back());
    }
  }

  constexpr uint32_t cThreadCount = 8u;
  constexpr uint32_t cRounds      = 20u;
  std::atomic<uint32_t> mismatches = 0u;
  std::latch start(cThreadCount);
  std::vector<std::jthread> threads;
  for(uint32_t t = 0u; t < cThreadCount; ++t) {
    threads.emplace_back([&]() {
      start.arrive_and_wait();  // all of them evaluate at the same time
      uint32_t            local = 0u;
      std::vector<double> gradient;
      for(uint32_t round = 0u; round < cRounds; ++round) {
        for(size_t i = 0u; i < 200u; ++i) {
          for(size_t k = 0u; k < approxes.size(); ++k) {
            local += (approxes[k].eval(points[k][i]) != expected[k][i]);
            local += (approxes[k].evalWithGradient(points[k][i], gradient) != expected[k][i]);
            local += (gradient != expectedGradients[k][i]);
          }
        }
      }
      mismatches += local;
    });
  }
  threads.clear();  // joins them
  EXPECT_EQ(mismatches, 0u);
}
