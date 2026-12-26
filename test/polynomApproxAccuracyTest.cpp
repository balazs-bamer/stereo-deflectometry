// Accuracy of PolynomApprox fits for 1 to 4 variables and degrees up to 40.
//
// Every case is fitted twice:
// - exact: a polynomial with random Chebyshev coefficients up to the fitted degrees. The fit could
//   reproduce it exactly, so any error comes from conditioning and rounding.
// - smooth: g(u) = exp(u / 2) / (1 + u^2 / 5) per variable, multiplied over the variables, a smooth
//   function like a vignetting profile. In the cases with one high-degree variable, the other variables
//   get the quadratic 1 + 0.3 u + 0.1 u^2 instead, which their degree 2 represents exactly.
// u is the variable mapped to [-1, 1]. Every variable has its own domain. The samples are a tensor grid
// with 2 (degree + 1) equidistant points per variable. The error is the largest deviation at 2000 random
// points of the domain, relative to the largest function value there.
//
// The enabled tests check a subset that runs in a few seconds. DISABLED_Sweep prints the full assessment
// table and takes about 5 minutes:
//   polynomApproxAccuracyTest --gtest_also_run_disabled_tests --gtest_filter='*Sweep*'
//
// Sweep results with span 1.0 (GCC 15, -O3, x86-64), relative errors:
// - exact: grows with the sum of the degrees S, nearly independent of the number of variables:
//   S = 10: 3e-13, S = 20: 1e-9, S = 25: 3e-8, S = 30: 5e-6, S = 34: 1e-3, from S = 36 on lost (O(1)).
//   That is the limit of the monomial basis, the samples were enough.
// - smooth: about 0.2 * 4.2^-d for degree d per smooth variable: d = 10: 1e-7, d = 15: 1e-10, d = 20: 1e-13.
//   From about degree 22 on it stays between 1e-15 and 1e-13 up to degree 40, for any number of variables.
//   With span 1.2 it rose again instead, to 2e-12 for one variable and 6e-10 for two at degree 40.
// - fit time, both fits of a case: 2 x 20 degrees 0.7 s, 2 x 40: 46 s, 3 x 10: 25 s, 4 x 5: 43 s.

#include "util/mathUtil.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <numeric>
#include <random>
#include <string>
#include <vector>


namespace {

struct Domain {
  double mLow;
  double mHigh;
};

constexpr Domain cDomains[] = {{0.0, 10.0}, {-1.0, 2.0}, {5.0, 6.0}, {-3.0, -1.0}};

double toUnit(double const aX, size_t const aVariable) {
  auto const& domain = cDomains[aVariable];
  return 2.0 * (aX - domain.mLow) / (domain.mHigh - domain.mLow) - 1.0;
}

struct Case {
  std::vector<uint32_t> mDegrees;
  int                   mHighVariable = -1;  // >= 0: the only variable of high degree, the others have degree 2
};

struct Result {
  size_t mCoefficients;
  size_t mSamples;
  double mExactError;
  double mSmoothError;
  double mSeconds;
};

class Target final {
private:
  Case const&         mCase;
  std::vector<double> mChebyshev;  // coefficients, first variable's index running fastest

public:
  Target(Case const& aCase, size_t const aCoefficients) : mCase(aCase), mChebyshev(aCoefficients) {
    std::mt19937_64 rng(42u);
    std::uniform_real_distribution<double> uniform(-1.0, 1.0);
    for(auto& c : mChebyshev) {
      c = uniform(rng);
    }
  }

  double exact(std::vector<double> const& aX) const {
    std::vector<std::vector<double>> t;  // T_k(u) per variable
    for(size_t v = 0u; v < aX.size(); ++v) {
      double const u = toUnit(aX[v], v);
      std::vector<double> values{1.0, u};
      for(uint32_t k = 2u; k <= mCase.mDegrees[v]; ++k) {
        values.push_back(2.0 * u * values[k - 1u] - values[k - 2u]);
      }
      t.push_back(values);
    }
    double result = 0.0;
    for(size_t i = 0u; i < mChebyshev.size(); ++i) {
      size_t rest = i;
      double term = mChebyshev[i];
      for(size_t v = 0u; v < aX.size(); ++v) {
        term *= t[v][rest % (mCase.mDegrees[v] + 1u)];
        rest /= mCase.mDegrees[v] + 1u;
      }
      result += term;
    }
    return result;
  }

  double smooth(std::vector<double> const& aX) const {
    double result = 1.0;
    for(size_t v = 0u; v < aX.size(); ++v) {
      double const u = toUnit(aX[v], v);
      bool const quadratic = (mCase.mHighVariable >= 0 && static_cast<size_t>(mCase.mHighVariable) != v);
      result *= quadratic ? 1.0 + 0.3 * u + 0.1 * u * u : std::exp(0.5 * u) / (1.0 + 0.2 * u * u);
    }
    return result;
  }
};

PolynomApprox fit(std::vector<std::vector<double>> const& aX, std::vector<double> const& aY, std::vector<uint32_t> const& aDegrees) {
  using Var = PolynomApprox::Var;
  switch(aDegrees.size()) {
    case 1u:
      return PolynomApprox(aY, {Var(aX[0], aDegrees[0])});
    case 2u:
      return PolynomApprox(aY, {Var(aX[0], aDegrees[0]), Var(aX[1], aDegrees[1])});
    case 3u:
      return PolynomApprox(aY, {Var(aX[0], aDegrees[0]), Var(aX[1], aDegrees[1]), Var(aX[2], aDegrees[2])});
    default:
      return PolynomApprox(aY, {Var(aX[0], aDegrees[0]), Var(aX[1], aDegrees[1]), Var(aX[2], aDegrees[2]),
                                Var(aX[3], aDegrees[3])});
  }
}

Result measure(Case const& aCase) {
  size_t const varCount = aCase.mDegrees.size();
  size_t coefficients = 1u;
  std::vector<size_t> gridSizes;
  for(auto const degree : aCase.mDegrees) {
    coefficients *= degree + 1u;
    gridSizes.push_back(2u * (degree + 1u));
  }
  Target const target(aCase, coefficients);

  std::vector<std::vector<double>> x(varCount);
  std::vector<double> yExact;
  std::vector<double> ySmooth;
  std::vector<size_t> index(varCount, 0u);
  bool more = true;
  while(more) {  // all grid points, first variable's index running fastest
    std::vector<double> point;
    for(size_t v = 0u; v < varCount; ++v) {
      auto const& domain = cDomains[v];
      point.push_back(domain.mLow + (domain.mHigh - domain.mLow) * index[v] / (gridSizes[v] - 1u));
      x[v].push_back(point.back());
    }
    yExact.push_back(target.exact(point));
    ySmooth.push_back(target.smooth(point));
    more = false;
    for(size_t v = 0u; v < varCount && !more; ++v) {
      if(++index[v] < gridSizes[v]) {
        more = true;
      }
      else {
        index[v] = 0u;
      }
    }
  }

  auto const start = std::chrono::steady_clock::now();
  PolynomApprox const exactApprox = fit(x, yExact, aCase.mDegrees);
  PolynomApprox const smoothApprox = fit(x, ySmooth, aCase.mDegrees);
  double const seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

  std::mt19937_64 rng(7u);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  double exactError = 0.0, exactMax = 0.0, smoothError = 0.0, smoothMax = 0.0;
  for(int i = 0; i < 2000; ++i) {
    std::vector<double> point;
    for(size_t v = 0u; v < varCount; ++v) {
      point.push_back(cDomains[v].mLow + (cDomains[v].mHigh - cDomains[v].mLow) * uniform(rng));
    }
    double const exact = target.exact(point);
    double const smooth = target.smooth(point);
    exactError = std::max(exactError, std::abs(exactApprox.eval(point) - exact));
    exactMax = std::max(exactMax, std::abs(exact));
    smoothError = std::max(smoothError, std::abs(smoothApprox.eval(point) - smooth));
    smoothMax = std::max(smoothMax, std::abs(smooth));
  }
  return Result{coefficients, yExact.size(), exactError / exactMax, smoothError / smoothMax, seconds};
}

Case equal(size_t const aVarCount, uint32_t const aDegree) {
  return Case{std::vector<uint32_t>(aVarCount, aDegree), -1};
}

Case oneHigh(size_t const aVarCount, uint32_t const aDegree, int const aHighVariable) {
  Case result{std::vector<uint32_t>(aVarCount, 2u), aHighVariable};
  result.mDegrees[aHighVariable] = aDegree;
  return result;
}

// Bounds about 7 to 100 times above the sweep results in the header, so they hold on other compilers
// and machines, but catch a lost order of magnitude or a broken fit.
// aDegreeSum is the sum of the degrees of the case. No bound above 34, where the exact polynomial is lost.
double exactBound(uint32_t const aDegreeSum) {
  return aDegreeSum <= 34u ? std::pow(10.0, -13.5 + aDegreeSum / 3.0) : INFINITY;
}

// aDegree is the lowest degree of the smooth variables, aSmoothVariables their count.
double smoothBound(uint32_t const aDegree, size_t const aSmoothVariables) {
  return std::max(2.0 * aSmoothVariables * std::pow(4.2, -static_cast<double>(aDegree)), 1e-12);
}

void check(Case const& aCase) {
  auto const result = measure(aCase);
  bool const oneHighVariable = aCase.mHighVariable >= 0;
  uint32_t const degreeSum = std::accumulate(aCase.mDegrees.begin(), aCase.mDegrees.end(), 0u);
  uint32_t const smoothDegree = oneHighVariable ? aCase.mDegrees[aCase.mHighVariable]
                                                : *std::min_element(aCase.mDegrees.begin(), aCase.mDegrees.end());
  std::string label;
  for(auto const degree : aCase.mDegrees) {
    label += std::to_string(degree) + " ";
  }
  EXPECT_LE(result.mExactError, exactBound(degreeSum)) << "exact polynomial, degrees " << label;
  EXPECT_LE(result.mSmoothError, smoothBound(smoothDegree, oneHighVariable ? 1u : aCase.mDegrees.size()))
    << "smooth function, degrees " << label;
}

}


TEST(PolynomApproxAccuracy, OneVariableDegrees1To40) {
  for(uint32_t d = 1u; d <= 40u; ++d) {
    check(equal(1u, d));
  }
}

TEST(PolynomApproxAccuracy, TwoVariablesEqualDegrees) {
  for(uint32_t const d : {1u, 2u, 5u, 10u, 15u, 20u}) {
    check(equal(2u, d));
  }
}

TEST(PolynomApproxAccuracy, ThreeVariablesEqualDegrees) {
  for(uint32_t const d : {1u, 2u, 4u, 6u}) {
    check(equal(3u, d));
  }
}

TEST(PolynomApproxAccuracy, FourVariablesEqualDegrees) {
  for(uint32_t const d : {1u, 2u, 3u}) {
    check(equal(4u, d));
  }
}

// Degrees up to 40 also with more variables. The high-degree variable is the first one, evaluated by
// Horner's rule, or the last one, evaluated through its powers.
TEST(PolynomApproxAccuracy, OneHighDegreeVariable) {
  for(uint32_t const d : {10u, 20u, 30u, 40u}) {
    check(oneHigh(2u, d, 0));
    check(oneHigh(2u, d, 1));
  }
  for(uint32_t const d : {10u, 25u, 40u}) {
    check(oneHigh(3u, d, 0));
    check(oneHigh(3u, d, 2));
  }
  check(oneHigh(4u, 8u, 0));
  check(oneHigh(4u, 8u, 3));
}

TEST(PolynomApproxAccuracy, DISABLED_Sweep) {
  std::printf("%-5s %-12s %7s %7s %10s %10s %8s\n", "vars", "degrees", "coeffs", "samples", "exact", "smooth", "seconds");
  auto print = [](Case const& aCase) {
    auto const r = measure(aCase);
    std::string label;
    for(size_t v = 0u; v < aCase.mDegrees.size(); ++v) {
      label += (v ? "," : "") + std::to_string(aCase.mDegrees[v]);
    }
    std::printf("%-5zu %-12s %7zu %7zu %10.2e %10.2e %8.2f\n", aCase.mDegrees.size(), label.c_str(), r.mCoefficients,
                r.mSamples, r.mExactError, r.mSmoothError, r.mSeconds);
    std::fflush(stdout);
  };
  std::vector<uint32_t> const degrees{1u, 2u, 3u, 4u, 5u, 6u, 8u, 10u, 12u, 15u, 20u, 25u, 30u, 35u, 40u};
  for(uint32_t d = 1u; d <= 40u; ++d) {
    print(equal(1u, d));
  }
  for(size_t varCount = 2u; varCount <= 4u; ++varCount) {
    for(auto const d : degrees) {
      if(std::pow(d + 1.0, varCount) <= 1681.0) {  // up to 41 x 41 coefficients
        print(equal(varCount, d));
      }
      else {} // nothing to do
    }
  }
  for(size_t varCount = 2u; varCount <= 4u; ++varCount) {
    for(auto const d : degrees) {
      print(oneHigh(varCount, d, 0));
      print(oneHigh(varCount, d, static_cast<int>(varCount) - 1));
    }
  }
}
