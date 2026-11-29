#include "mathUtil.h"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <numeric>
#include <stdexcept>
#include <string>


namespace {

YAML::Node requireKey(YAML::Node const& aMap, char const * const aKey) {
  YAML::Node result = aMap[aKey];
  if(!result) {
    throw YAML::RepresentationException(aMap.Mark(), std::string("PolynomApprox: missing key ") + aKey);
  }
  else {} // nothing to do
  return result;
}

}


double signum(double const aValue) {
  return std::copysign(1.0f, aValue);
}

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
    auto span = getXspan(var.mDegree);
    mSpanFactors.push_back(span * 2.0);
    mSpanStarts.push_back(-span);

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

  for(uint32_t i = 0u; i < mVariableCount; ++i) {
    mActualExponents.push_back(0u);
    mActualPowers.emplace_back(mDegrees[i] + 1u, 0.0);
  }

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
}

PolynomApprox::PolynomApprox(YAML::Node const& aNode) : mTotalCoeffCount(0u) {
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
    auto const degrees      = requireKey(aNode, "degrees");
    auto const xMins        = requireKey(aNode, "xMins");
    auto const spans        = requireKey(aNode, "spanOriginals");
    auto const spanFactors  = requireKey(aNode, "spanFactors");
    auto const spanStarts   = requireKey(aNode, "spanStarts");
    auto const coefficients = requireKey(aNode, "coefficients");
    mDegrees       = degrees.as<std::vector<uint32_t>>();
    mXmins         = xMins.as<std::vector<double>>();
    mSpanOriginals = spans.as<std::vector<double>>();
    mSpanFactors   = spanFactors.as<std::vector<double>>();
    mSpanStarts    = spanStarts.as<std::vector<double>>();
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
    else if(mSpanFactors.size() != mVariableCount) {
      throw YAML::RepresentationException(spanFactors.Mark(), "PolynomApprox: spanFactors needs one entry per degree");
    }
    else if(mSpanStarts.size() != mVariableCount) {
      throw YAML::RepresentationException(spanStarts.Mark(), "PolynomApprox: spanStarts needs one entry per degree");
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
      mActualExponents.push_back(0u);
      mActualPowers.emplace_back(degree + 1u, 0.0);
    }
    mCoefficients = Eigen::VectorXd::Map(coeffs.data(), coeffs.size());
    mTotalCoeffCount = coeffs.size();
  }
}

double PolynomApprox::eval(std::vector<double> const& aVariables) const {
  if(aVariables.size() != mVariableCount) {
    throw std::invalid_argument("eval: variable count mismatch.");
  }
  else {} // nothing to do
  double actualNormalized0 = 0.0;
  auto arg = aVariables.begin();
  for(uint32_t v = 0u; v < mVariableCount; ++v) {
    auto normalized = normalize(*arg, v);
    auto& actualPowers = mActualPowers[v];
    if(v == 0u) {
      actualNormalized0 = normalized;
    }
    else {
      double actual = 1.0;
      for(uint32_t e = 0u; e <= mDegrees[v]; ++e) {
        actualPowers[e] = actual;
        actual *= normalized;
      }
    }
    ++arg;
  }
  double result = 0.0;
  uint32_t degree0 = mDegrees[0];
  std::fill(mActualExponents.begin(), mActualExponents.end(), 0u);
  for(uint32_t i = 0u; i < mTotalCoeffCount; i += degree0 + 1u) {
    double rest = 1.0;
    for(uint32_t v = 1u; v < mVariableCount; ++v) {
      rest *= mActualPowers[v][mActualExponents[v]];
    }
    result += rest * eval(actualNormalized0, i);
    // Next block of coefficients: as in the fitting constructor, the second variable's exponent runs
    // fastest, then the third one's and so on. The first variable is handled inside the block by Horner.
    for(uint32_t v = 1u; v < mVariableCount; ++v) {
      if(++mActualExponents[v] <= mDegrees[v]) {
        break;
      }
      else {
        mActualExponents[v] = 0u;
      }
    }
  }
  return result;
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
             << YAML::Key << "spanFactors"   << YAML::Value << YAML::Flow << exact << mSpanFactors
             << YAML::Key << "spanStarts"    << YAML::Value << YAML::Flow << exact << mSpanStarts
             << YAML::Key << "coefficients"  << YAML::Value << YAML::Flow << exact << YAML::BeginSeq;
    for(Eigen::Index i = 0; i < mCoefficients.size(); ++i) {
      aEmitter << mCoefficients[i];
    }
    aEmitter << YAML::EndSeq
             << YAML::Key << "rrmsError" << YAML::Value << exact << mRrmsError
             << YAML::EndMap;
  }
}

double PolynomApprox::eval(double const aX, uint32_t const aOffset) const {
  auto view = mCoefficients.data() + aOffset;
  double result = view[mDegrees[0]];
  for(uint32_t i = mDegrees[0]; i > 0u; --i) {  // no iteration for degree 0
    result = result * aX + view[i - 1u];
  }
  return result;
}
