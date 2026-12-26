// PolynomApprox::eval() against polynomials that the approximation represents exactly. The fit then
// reproduces them up to rounding, so any larger deviation comes from eval() or from the fit itself.

#include "util/mathUtil.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <random>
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
