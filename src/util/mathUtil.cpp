#include "mathUtil.h"
#include "yamlHelpers.h"
#include <algorithm>
#include <cstddef>
#include <numeric>
#include <stdexcept>
#include <string>


double signum(double const aValue) {
  return std::copysign(1.0f, aValue);
}

thread_local std::vector<uint32_t>            PolynomApprox::sActualExponents;
thread_local std::vector<std::vector<double>> PolynomApprox::sActualPowers;

PolynomApprox::PolynomApprox(uint32_t const aSampleCount, double const * const aSamplesY, std::initializer_list<PolynomApprox::Var> aVarsX) {
  mTotalCoeffCount = 1u;
  for(auto &var : aVarsX) {
    mTotalCoeffCount *= var.mDegree + 1u;
  }
  mVariableCount = aVarsX.size();
  Eigen::MatrixXd vandermonde = Eigen::MatrixXd::Ones(aSampleCount, 1u);
  for(auto &var : aVarsX) {
    mDegrees.push_back(var.mDegree);
    if(mCumulativeCoeffCounts.empty()) {
      mCumulativeCoeffCounts.push_back(var.mDegree + 1u);
    }
    else {
      mCumulativeCoeffCounts.push_back((var.mDegree + 1u) * mCumulativeCoeffCounts.back());
    }
    auto minmax = std::minmax_element(var.mSamples, var.mSamples + aSampleCount);
    mXmins.push_back(*minmax.first);
    mSpanOriginals.push_back(*minmax.second - *minmax.first);

    Eigen::MatrixXd increment(aSampleCount, var.mDegree + 1u);
    for(uint32_t i = 0u; i < aSampleCount; ++i) {
      for(uint32_t j = 0u; j <= var.mDegree; ++j) {
        increment(i, j) = ::pow(normalize(var.mSamples[i], mDegrees.size() - 1u), j);
      }
    }
    Eigen::MatrixXd previous = vandermonde;
    uint32_t colsPrev = previous.cols();
    uint32_t colsIncr = increment.cols();
    vandermonde = Eigen::MatrixXd(aSampleCount, colsPrev * colsIncr);
    for(uint32_t r = 0u; r < aSampleCount; ++r) {
      for(uint32_t i = 0u; i < colsIncr; ++i) {
        for(uint32_t p = 0u; p < colsPrev; ++p) {
          vandermonde(r, i * colsPrev + p) = previous(r, p) * increment(r, i);
        }
      }
    }
  }
  Eigen::VectorXd y = Eigen::VectorXd::Map(aSamplesY, aSampleCount);
  mCoefficients = vandermonde.bdcSvd<Eigen::ComputeThinU | Eigen::ComputeThinV>().solve(y);  // most accurate method according to https://eigen.tuxfamily.org/dox/group__LeastSquares.html

  double diffs = 0.0;
  double desireds = 0.0;
  std::vector<double> x;
  for(uint32_t i = 0u; i < aSampleCount; ++i) {
    x.clear();
    for(auto &var : aVarsX) {
      x.push_back(var.mSamples[i]);
    }
    auto desired = aSamplesY[i];
    auto diff = desired - eval(x);
    diffs += diff * diff;
    desireds += desired * desired;
  }
  mRrmsError = (desireds > 0.0 ? std::sqrt(diffs / desireds / aSampleCount) : 0.0);
  computeGradient();
}

PolynomApprox::PolynomApprox(YAML::Node const& aNode) : mTotalCoeffCount(0u), mVariableCount(0u) {
  if(!aNode.IsDefined()) {  // has no position in the input
    throw YAML::RepresentationException(aNode.Mark(), "PolynomApprox: the node doesn't exist, check the key leading to it");
  }
  else if(aNode.IsNull()) {
    // exportTo() wrote a default constructed object, nothing to read
  }
  else if(!aNode.IsMap()) {
    throw YAML::RepresentationException(aNode.Mark(), "PolynomApprox: a map is expected");
  }
  else {
    auto const degrees      = YAML::requireKey(aNode, "degrees");
    auto const xMins        = YAML::requireKey(aNode, "xMins");
    auto const spans        = YAML::requireKey(aNode, "spanOriginals");
    auto const coefficients = YAML::requireKey(aNode, "coefficients");
    mDegrees       = degrees.as<std::vector<uint32_t>>();
    mXmins         = xMins.as<std::vector<double>>();
    mSpanOriginals = spans.as<std::vector<double>>();
    auto const coeffs = coefficients.as<std::vector<double>>();
    auto const rrmsError = aNode["rrmsError"];
    mRrmsError     = rrmsError ? rrmsError.as<double>() : std::nan("");  // informative only

    mVariableCount = mDegrees.size();
    if(mVariableCount == 0u) {
      throw YAML::RepresentationException(degrees.Mark(), "PolynomApprox: at least one variable is needed");
    }
    else if(mXmins.size() != mVariableCount) {
      throw YAML::RepresentationException(xMins.Mark(), "PolynomApprox: xMins needs one entry per degree");
    }
    else if(mSpanOriginals.size() != mVariableCount) {
      throw YAML::RepresentationException(spans.Mark(), "PolynomApprox: spanOriginals needs one entry per degree");
    }
    else {} // nothing to do
    uint64_t expected = 1u;
    for(auto const degree : mDegrees) {  // saturates above the actual count, so it can't overflow
      expected = std::min<uint64_t>(expected * (degree + 1ull), coeffs.size() + 1ull);
    }
    if(expected != coeffs.size()) {
      throw YAML::RepresentationException(coefficients.Mark(),
        "PolynomApprox: the number of coefficients must be the product of (degree + 1) over the variables");
    }
    else {} // nothing to do

    for(auto const degree : mDegrees) {  // the derived fields, as in the fitting constructor
      mCumulativeCoeffCounts.push_back((degree + 1u) * (mCumulativeCoeffCounts.empty() ? 1u : mCumulativeCoeffCounts.back()));
    }
    mCoefficients = Eigen::VectorXd::Map(coeffs.data(), coeffs.size());
    mTotalCoeffCount = coeffs.size();
    computeGradient();
  }
}

PolynomApprox PolynomApprox::constant(uint32_t const aVariableCount, double const aValue) {
  if(aVariableCount == 0u) {
    throw std::invalid_argument("PolynomApprox::constant: at least one variable is needed");
  }
  else {} // nothing to do
  PolynomApprox result;
  result.mTotalCoeffCount = 1u;
  result.mVariableCount   = aVariableCount;
  for(uint32_t i = 0u; i < aVariableCount; ++i) {
    // The fields as the YAML constructor derives them. A span of 1 keeps normalize() finite, degree 0 ignores it.
    result.mDegrees.push_back(0u);
    result.mXmins.push_back(0.0);
    result.mSpanOriginals.push_back(1.0);
    result.mCumulativeCoeffCounts.push_back(1u);
  }
  result.mCoefficients = Eigen::VectorXd::Constant(1, aValue);
  result.mRrmsError    = 0.0;
  result.computeGradient();
  return result;
}

// The coefficient of the exponents (e_0, …, e_n−1) is at Σ e_k · stride_k, stride_k = Π_{j<k} (degree_j + 1). With the
// normalized u_v = −1 + 2 (x_v − xMin_v) / span_v, the derivative of c · Π u_k^e_k by x_v is c · e_v · u_v^(e_v − 1) ·
// Π_{k≠v} u_k^e_k · 2 / span_v. So the derivative's coefficient at exponent e_v is (e_v + 1) · 2 / span_v times the
// coefficient at e_v + 1, one stride further, and the highest exponent gets none.
void PolynomApprox::computeGradient() {
  mGradientCoefficients = Eigen::MatrixXd::Zero(mTotalCoeffCount, mVariableCount);
  for(uint32_t v = 0u; v < mVariableCount; ++v) {
    uint32_t const stride = (v == 0u ? 1u : mCumulativeCoeffCounts[v - 1u]);
    uint32_t const degree = mDegrees[v];
    for(uint32_t i = 0u; i < mTotalCoeffCount; ++i) {
      uint32_t const exponent = (i / stride) % (degree + 1u);
      if(exponent < degree) {  // the span is used only here, so degree 0 tolerates a span of 0
        mGradientCoefficients(i, v) = (exponent + 1.0) * csSpanXfactor / mSpanOriginals[v] * mCoefficients[i + stride];
      }
      else {} // nothing to do, the highest power has no term in the derivative
    }
  }
}

double PolynomApprox::eval(std::vector<double> const& aVariables) const {
  double const normalized0 = preparePowers(aVariables);
  double       result      = 0.0;
  evalPrepared(normalized0, mCoefficients.data(), 1u, &result);
  return result;
}

// aVariables isn't read after preparePowers(), so aGradient may be the same vector.
double PolynomApprox::evalWithGradient(std::vector<double> const& aVariables, std::vector<double>& aGradient) const {
  double const normalized0 = preparePowers(aVariables);
  double       result      = 0.0;
  evalPrepared(normalized0, mCoefficients.data(), 1u, &result);
  aGradient.resize(mVariableCount);
  evalPrepared(normalized0, mGradientCoefficients.data(), mVariableCount, aGradient.data());
  return result;
}

double PolynomApprox::preparePowers(std::vector<double> const& aVariables) const {
  if(aVariables.size() != mVariableCount) {
    throw std::invalid_argument("eval: variable count mismatch.");
  }
  else {} // nothing to do
  if(sActualPowers.size() < mVariableCount) {  // grows only, so the inner vectors keep their capacity
    sActualPowers.resize(mVariableCount);
    sActualExponents.resize(mVariableCount);
  }
  else {} // nothing to do
  double actualNormalized0 = 0.0;
  auto arg = aVariables.begin();
  for(uint32_t v = 0u; v < mVariableCount; ++v) {
    auto normalized = normalize(*arg, v);
    auto& actualPowers = sActualPowers[v];
    if(v == 0u) {
      actualNormalized0 = normalized;
    }
    else {
      if(actualPowers.size() <= mDegrees[v]) {
        actualPowers.resize(mDegrees[v] + 1u);
      }
      else {} // nothing to do
      double actual = 1.0;
      for(uint32_t e = 0u; e <= mDegrees[v]; ++e) {
        actualPowers[e] = actual;
        actual *= normalized;
      }
    }
    ++arg;
  }
  return actualNormalized0;
}

void PolynomApprox::evalPrepared(double const aNormalized0, double const * const aSets, uint32_t const aCount,
                                 double * const aResults) const {
  std::fill_n(aResults, aCount, 0.0);
  uint32_t degree0 = mDegrees[0];
  std::fill_n(sActualExponents.begin(), mVariableCount, 0u);  // the rest may belong to a larger object's last call
  for(uint32_t i = 0u; i < mTotalCoeffCount; i += degree0 + 1u) {
    double rest = 1.0;
    for(uint32_t v = 1u; v < mVariableCount; ++v) {
      rest *= sActualPowers[v][sActualExponents[v]];
    }
    for(uint32_t k = 0u; k < aCount; ++k) {
      aResults[k] += rest * evalFirst(aNormalized0, aSets + static_cast<std::size_t>(k) * mTotalCoeffCount + i);
    }
    // Next block of coefficients: as in the fitting constructor, the second variable's exponent runs
    // fastest, then the third one's and so on. The first variable is handled inside the block by Horner.
    for(uint32_t v = 1u; v < mVariableCount; ++v) {
      if(++sActualExponents[v] <= mDegrees[v]) {
        break;
      }
      else {
        sActualExponents[v] = 0u;
      }
    }
  }
}

void PolynomApprox::exportTo(YAML::Emitter& aEmitter) const {
  if(mTotalCoeffCount == 0u) {  // default constructed, the other fields are unset
    aEmitter << YAML::Null;
  }
  else {
    // A local precision lasts for one scalar or one group. Set once before BeginMap, it would be lost
    // after the first nested sequence, because yaml-cpp restores the global settings whenever a group ends.
    auto const exact = YAML::DoublePrecision(std::numeric_limits<double>::max_digits10);
    aEmitter << YAML::BeginMap
             << YAML::Key << "degrees"       << YAML::Value << YAML::Flow << mDegrees
             << YAML::Key << "xMins"         << YAML::Value << YAML::Flow << exact << mXmins
             << YAML::Key << "spanOriginals" << YAML::Value << YAML::Flow << exact << mSpanOriginals
             << YAML::Key << "coefficients"  << YAML::Value << YAML::Flow << exact << YAML::BeginSeq;
    for(Eigen::Index i = 0; i < mCoefficients.size(); ++i) {
      aEmitter << mCoefficients[i];
    }
    aEmitter << YAML::EndSeq
             << YAML::Key << "rrmsError" << YAML::Value << exact << mRrmsError
             << YAML::EndMap;
  }
}

double PolynomApprox::evalFirst(double const aNormalized0, double const * const aBlock) const {
  double result = aBlock[mDegrees[0]];
  for(uint32_t i = mDegrees[0]; i > 0u; --i) {  // no iteration for degree 0
    result = result * aNormalized0 + aBlock[i - 1u];
  }
  return result;
}
