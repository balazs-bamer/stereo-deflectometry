#ifndef MATHUTIL_H
#define MATHUTIL_H

#include "LinearAlgebra.h"
#include <functional>
#include <cassert>
#include <limits>
#include <vector>
#include <array>

#include "yamlHelpers.h"


double signum(double const aValue);

template<class Func>
double binarySearch(double const aLower, double const aUpper, double const aEpsilon, Func& aLambda) {
  bool signLower = aLambda(aLower);
  double lower = aLower;
  double upper = aUpper;
  double result = (lower + upper) / 2.0;
  while(upper - lower > aEpsilon) {
    bool now = aLambda(result);
    if(now == signLower) {
      lower = result;
    }
    else {
      upper = result;
    }
    result = (lower + upper) / 2.0;
  }
  return result;
}

// https://extremelearning.com.au/unreasonable-effectiveness-of-quasirandom-sequences/
class QuasiRandom final {
private:
  std::vector<double> mAlphas;
  double              mIndex;

public:
  QuasiRandom(uint32_t aDims, uint32_t aSeed = 1u) : mIndex(aSeed) {
    auto lambda = [aDims](double const aValue){ return std::pow(aValue, aDims + 1.0) > aValue + 1.0; };
    auto const root = binarySearch<>(1.0, 2.0, 1e-12, lambda);
    auto next = 1.0 / root;
    for(uint32_t i = 0u; i < aDims; ++i) {
      mAlphas.push_back(next);
      next /= root;
    }
  }

  void reset(uint32_t aSeed = 1u) { mIndex = aSeed; }

  double draw() {
    assert(mAlphas.size() == 1u);
    return std::fmod(mIndex++ * mAlphas[0u], 1.0);
  }

  void draw(std::vector<double>& aResult) {
    assert(aResult.size() >= mAlphas.size());
    std::transform(mAlphas.cbegin(), mAlphas.cend(), aResult.begin(), [this](double const aAlpha){ return std::fmod(mIndex * aAlpha, 1.0); });
    ++mIndex;
  }

  std::vector<double> operator()() {
    std::vector<double> result(mAlphas.size(), 0.0);
    draw(result);
    return result;
  }
};

class Polynomial final {
private:
  std::vector<double> mCoeffs;

public:
  Polynomial() = default;
  Polynomial(std::vector<double> const& aCoeffs) : mCoeffs(aCoeffs) {}

  Polynomial& operator=(std::vector<double> const& aCoeffs) {
    mCoeffs = aCoeffs;
    return *this;
  }

  double operator()(double const aX) const {
    double result = 0.0;
    auto it = mCoeffs.crbegin();
    if(it != mCoeffs.crend()) {
      result += *it;
      ++it;
      while(it != mCoeffs.crend()) {
        result *= aX;
        result += *it;
        ++it;
      }
    }
    else {} // nothing to do
    return result;
  }
};

// Recommended maximum degrees, from the span 1.0 sweep in test/polynomApproxAccuracyTest.cpp:
//
// Variables | Max degree per variable    | Coefficients | Worst-case error           | Smooth test function     | Time per fit
//           |                            |              | (exact polynomial)         |                          |
// ----------+----------------------------+--------------+----------------------------+--------------------------+---------------
// 1         | 20, at most 25             | 21           | 7e-10 (3e-8 at 25)         | 1e-13                    | negligible
// 2         | 12, up to 15 for smooth    | 169 (256)    | 5e-9 (4e-7 at 15)          | 1e-8 (1e-10 at 15)       | 0.03 s (0.1 s)
//           | data                       |              |                            |                          |
// 3         | 6-8                        | 343-729      | 3e-12 to 1e-9              | 7e-5 to 4e-6             | 0.3-2 s
// 4         | 3-4                        | 256-625      | below 1e-12                | 7e-3 to 2e-3             | 0.2-2.5 s
//
// The limits come from three rules of thumb:
// - About 20 per variable: a smooth function converges until roughly degree 20-22, then stays at
//   1e-15 to 1e-13, so going higher buys nothing.
// - A degree sum of about 25: the worst case is data that really needs every coefficient, such as data
//   with strong high-order content. There the error grows with the sum of all degrees: about 3e-8 at 25
//   and 5e-6 at 30, and the fit is useless from about 36 on. This is why two variables should stay at
//   12-15 each, not 20.
// - About 700 coefficients: with 3-4 variables, cost decides before accuracy does. The coefficient count
//   grows as (degree + 1)^variables, and the grid as (2 (degree + 1))^variables. Four variables at
//   degree 5 already take about 20 s per fit.
// If only one of 3-4 variables needs a high degree, give it that degree and keep the others low. Degrees
// (20, 2, 2, 2), for example, gave 8e-14 on the smooth function, 1e-7 in the worst case, and about 2 s
// per fit.
// These numbers are for grid samples with 2 (degree + 1) points per variable and no measurement noise.
// The smooth column comes from one test function, so how much degree the data needs depends on how
// smooth it is.
class PolynomApprox final {
public:
  struct Var {
    double const * const mSamples;
    uint32_t const       mDegree;

    Var(double const * const aSamples, uint32_t const aDegree) : mSamples(aSamples), mDegree(aDegree) {}
    Var(std::vector<double> const& aSamples, uint32_t const aDegree) : mSamples(aSamples.data()), mDegree(aDegree) {}  // aDegree < 2*sqrt(aSamples.size()) for well-conditioned polynoms.
  };

private:
  static constexpr double          csSpanXfactor = 2.0;
  static constexpr double          csSpanXstart = -1.0;
  uint32_t                         mTotalCoeffCount;
  uint32_t                         mVariableCount;
  std::vector<uint32_t>            mCumulativeCoeffCounts;
  std::vector<uint32_t>            mDegrees;               // For all the outer vectors, the variables follow each other as in the API parameter list.
  std::vector<double>              mXmins;                 // The first variable will be expanded directly using Horner's rule.
  std::vector<double>              mSpanOriginals;
  Eigen::VectorXd                  mCoefficients;
  // The partial derivatives, in the layout of mCoefficients: column v holds the coefficients of the derivative by
  // variable v, with the chain factor of normalize() in them, so they evaluate like mCoefficients and give it in the
  // variable's own unit. The highest power of variable v has no term there, so its entries are 0. computeGradient()
  // derives them whenever the coefficients are set: by the fit, from YAML and in constant(). Never written to YAML.
  Eigen::MatrixXd                  mGradientCoefficients;
  double                           mRrmsError;    // https://stats.stackexchange.com/questions/413209/is-there-something-like-a-root-mean-square-relative-error-rmsre-or-what-is-t

  // Scratch for eval() and evalWithGradient(), just to avoid re-allocating it for each evaluation. Each thread has its
  // own copy, shared by all the objects, so they are thread safe. They grow it on entry to fit the object at hand and
  // never shrink it, so after the first calls in a thread nothing allocates.
  static thread_local std::vector<uint32_t>            sActualExponents;
  static thread_local std::vector<std::vector<double>> sActualPowers;

public:
  PolynomApprox() : mTotalCoeffCount(0u), mVariableCount(0u) {}
  PolynomApprox(uint32_t const aSampleCount, double const * const aSamplesY, std::initializer_list<Var> aVarsX);

  PolynomApprox(std::vector<double> const& aSamplesY, std::initializer_list<Var> aVarsX) : PolynomApprox(aSamplesY.size(), aSamplesY.data(), aVarsX) {}

  // Reads what exportTo() wrote, from the node at the current point of the tree, e.g. root["camera"]["vignetting"].
  // A null node gives an empty object, like the default constructor. rrmsError is optional (NaN when absent),
  // the other keys are required. Throws YAML::RepresentationException, with line and column for parsed input,
  // for a missing node or key, or sizes that don't fit together. yaml-cpp's own exceptions report wrong value types.
  explicit PolynomApprox(YAML::Node const& aNode);

  // The constant aValue as a function of aVariableCount variables: degree 0 in each, so it needs no samples.
  // Throws std::invalid_argument if aVariableCount is 0.
  static PolynomApprox constant(uint32_t const aVariableCount, double const aValue);

  PolynomApprox(PolynomApprox const&) = default;
  PolynomApprox(PolynomApprox &&) = default;
  PolynomApprox& operator=(PolynomApprox const&) = default;
  PolynomApprox& operator=(PolynomApprox &&) = default;

  double getRrmsError() const { return mRrmsError; }
  uint32_t getVariableCount() const { return mVariableCount; }

  double eval(std::initializer_list<double> const& aVariables) const {
    std::vector<double> variables;  // Hope they fit in the default reserve. Probably yes.
    for(auto d : aVariables) {
      variables.push_back(d);
    }
    return eval(variables);
  }

  double eval(std::vector<double> const& aVariables) const;

  double eval(double const aX) const { return evalFirst(normalize(aX, 0u), mCoefficients.data()); }

  // The value as eval() gives it, and in aGradient the partial derivatives by each variable, in the variables' own
  // units. They are the polynomial's exact derivatives, not finite differences, so they are as accurate as the value.
  // aGradient gets the variable count, which doesn't allocate once it has it. Thread safe, like eval().
  double evalWithGradient(std::vector<double> const& aVariables, std::vector<double>& aGradient) const;

  // One variable: the value as eval(double) gives it, and in aDerivative its derivative.
  double evalWithDerivative(double const aX, double& aDerivative) const {
    double const normalized = normalize(aX, 0u);
    aDerivative = evalFirst(normalized, mGradientCoefficients.data());
    return evalFirst(normalized, mCoefficients.data());
  }

  // Writes everything eval() needs as one YAML map at the emitter's current position: the document
  // root, a sequence element or the value after a Key. A default constructed object is written as null.
  // Doubles get max_digits10 significant digits, so they read back exactly, whatever precision the
  // emitter is set to. That setting applies again afterwards. The coefficients are listed with the first
  // variable's exponent running fastest, then the second variable's and so on. The coefficient counts
  // are left out, they follow from the degrees. Check aEmitter.good() when the document is complete.
  void exportTo(YAML::Emitter& aEmitter) const;

private:
  double normalize(double const aX, uint32_t const aIndex) const { return csSpanXstart + csSpanXfactor * (aX - mXmins[aIndex]) / mSpanOriginals[aIndex]; }

  // Fills mGradientCoefficients from mCoefficients, the degrees and the spans.
  void computeGradient();

  // Checks the variable count, fills the scratch powers of every variable but the first, and returns the first one
  // normalized, for evalPrepared(). Throws std::invalid_argument for a wrong count.
  double preparePowers(std::vector<double> const& aVariables) const;

  // The aCount polynomials whose coefficients follow each other from aSets, each in the layout of mCoefficients, at the
  // point preparePowers() prepared, into aResults. One pass over the coefficient blocks serves them all.
  void evalPrepared(double const aNormalized0, double const * const aSets, uint32_t const aCount,
                    double * const aResults) const;

  // Horner's rule in the first variable over the coefficients of one block, from aBlock.
  double evalFirst(double const aNormalized0, double const * const aBlock) const;
};

// From Numerical recipes 3rd edition, 5.7
// aFunc takes x and h separately, and returns f(x-h), f(x+h)
template<class Func, class Real=double>
std::pair<Real, Real> ridders(Func &aFunc, Real const aH, const Real aX) {
  std::pair<Real, Real> pair;
  auto& [result, error] = pair;
  constexpr int ntab = 5;
  const Real con = 1.4, con2 = con * con;
  const Real safe = 2.0;
  Real errt, fac, hh;
  std::array<Real, ntab * ntab> a;
  if(aH <= 0.0) {
    throw("h must be positive in ridders.");
  }
  else {} // nothing to do
  hh = aH;
  auto [low, high] = aFunc(aX, hh);
  result = a[0] = (high - low) / (2.0 * hh);
if(std::isnan(low) || std::isnan(high) || std::isinf(low) || std::isinf(high)) {
  aFunc(aX, hh);
}
  error = std::numeric_limits<Real>::max();
  for(int i = 1; i < ntab; i++) {
    hh /= con;
    auto [low, high] = aFunc(aX, hh);
if(std::isnan(low) || std::isnan(high) || std::isinf(low) || std::isinf(high)) {
  aFunc(aX, hh);
}
    if(low == high) {  // on purpose, check for too small step
      break;
    }
    else {} // nothing to do
    a[i]=(high - low) / (2.0 * hh);
    fac = con2;
    for(int j = 1; j <= i; j++) {
      a[j * ntab + i] = (a[(j-1) * ntab + i] * fac - a[(j-1) * ntab + i-1]) / (fac - 1.0);
      fac = con2 * fac;
      errt = std::max(std::abs(a[j * ntab + i] - a[(j-1) * ntab + i]), std::abs(a[j * ntab + i] - a[(j-1) * ntab + i-1]));
      if (errt <= error) {
        error = errt;
        result = a[j * ntab + i];
      }
    }
    if(std::abs(a[i * ntab + i] - a[(i-1) * ntab + i-1]) >= safe * error) {
      break;
    }
    else {} // nothing to do
  }
  return pair;
}

// Starts with relative h=0.05, which is a good guess for derivatives less than 1 in absolute value.
template<class Func, class Real=double>
std::pair<Real, Real> ridders(Func &aFunc, Real const aX = std::nan("")) {
  static constexpr Real cHendFactor = 1e-8;
  static constexpr Real cErrorFactor = 1e-5;
  auto[low, high] = aFunc(aX, std::nan(""));
  // For logarithmic scale, only low is populated, it is the actual value.
  // For linear, also only low, and it is the range length.
  Real h = low;
  if(std::isnan(low)) {
    throw std::invalid_argument("The ridders callback should either return a valid range length or the location to derive at.");
  }
  else {} // nothing to do
  Real const cHfactor = 0.02 + (h > 1 ? 0 : std::exp(-0.2 - h * 2311111));
  Real const hEnd = h * cHendFactor;
  Real const errorEnd = h * cErrorFactor;
  h *= cHfactor;
  std::pair<Real, Real> result(std::nan(""), std::numeric_limits<Real>::max());
  while(result.second > errorEnd && h > hEnd) {
    result = ridders(aFunc, h, aX);
    h /= 10.0;
  }
if(std::isnan(result.first) || std::isinf(result.first)) {
  aFunc(aX, std::nan(""));
}
  return result;
}

#endif // MATHUTIL_H
