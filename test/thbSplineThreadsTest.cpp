// G+Smo's THB spline evaluated from the ThreadPool, as the renderer and the fit will: the surface's values and
// derivatives, and the basis functions, their derivatives, which of them are active and the level at a point. The
// spline has three levels, so the evaluation goes through the refinement tree and the truncation. The points include
// knot lines and level boundaries. Each test compares the concurrent results with the serial ones, which shows gross
// races in any build. Configured with -DDEFLECTOMETRY_SANITIZER=thread, ThreadSanitizer also sees every memory access
// inside G+Smo and Eigen, and a data race fails the test with exit code 66.

#include "util/LinearAlgebra.h"
#include "util/ThreadPool.h"

#include "gsHSplines/gsTHBSpline.h"
#include "gsHSplines/gsTHBSplineBasis.h"
#include "gsNurbs/gsKnotVector.h"
#include "gsNurbs/gsTensorBSplineBasis.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>


namespace {

using deflectometry::ThreadPool;
using Chunk   = ThreadPool::Chunk;
using Matrix  = gismo::gsMatrix<real_t>;
using Indices = gismo::gsMatrix<index_t>;
using Spline  = gismo::gsTHBSpline<2, real_t>;
using Basis   = gismo::gsTHBSplineBasis<2, real_t>;

constexpr uint32_t cThreadCount = 8u;
constexpr uint32_t cChunkSize   = 16u;  // points per batch evaluation
constexpr uint32_t cRounds      = 2u;   // the loop again, so the threads meet at other points
constexpr real_t   cRadius      = 80.;  // mm, as the test files' reference mirror
constexpr real_t   cGridStep    = 10.;  // mm, the element size of level 2

// The test files' cubic knots on [-80, 80], 4 elements per direction, refined twice in the middle and once off the
// centre, across the boundary of level 1, with random coefficients. Built before the threads start, as MirrorThbs
// builds its spline in its constructor.
Spline makeSpline() {
  std::vector<real_t> const knotValues{-80., -80., -80., -80., -40., 0., 40., 80., 80., 80., 80.};
  gismo::gsKnotVector<real_t> const knots(knotValues, 3);
  gismo::gsTensorBSplineBasis<2, real_t> const tensorBasis(knots, knots);
  Basis basis(tensorBasis);
  // [level, lowerX, lowerY, upperX, upperY] in elements of that level, as in the YAML files: level 1 has 8 elements
  // per direction, level 2 has 16.
  basis.refineElements({1, 2, 2, 6, 6,     // the middle half, [-40, 40]²
                        2, 6, 6, 10, 10,   // its middle half, [-20, 20]²
                        2, 9, 3, 13, 7});  // [10, 50] x [-50, -10], partly outside level 1
  std::mt19937_64 generator(7u);
  std::uniform_real_distribution<real_t> uniform(-1., 1.);
  Matrix coefs(basis.size(), 1);
  for(index_t i = 0; i < coefs.rows(); ++i) {
    coefs(i, 0) = uniform(generator);
  }
  return Spline(basis, coefs);
}

// Random points over the support, then every point of the level-2 grid, which lie on knot lines and level boundaries.
Matrix makePoints() {
  constexpr index_t cRandomCount = 256;
  constexpr index_t cGridCount   = static_cast<index_t>(2. * cRadius / cGridStep) + 1;
  Matrix result(2, cRandomCount + cGridCount * cGridCount);
  std::mt19937_64 generator(11u);
  std::uniform_real_distribution<real_t> uniform(-cRadius, cRadius);
  for(index_t i = 0; i < cRandomCount; ++i) {
    result(0, i) = uniform(generator);
    result(1, i) = uniform(generator);
  }
  for(index_t y = 0; y < cGridCount; ++y) {
    for(index_t x = 0; x < cGridCount; ++x) {
      result(0, cRandomCount + y * cGridCount + x) = -cRadius + x * cGridStep;
      result(1, cRandomCount + y * cGridCount + x) = -cRadius + y * cGridStep;
    }
  }
  return result;
}

// Everything evaluated for the points of one chunk, in the order computed.
struct Results {
  std::vector<Matrix>  mValues;
  std::vector<Indices> mIndices;
  std::vector<index_t> mLevels;
};

// The surface for the chunk's points as one batch, then point by point: the height, its gradient and its second
// derivatives.
Results evaluateSurface(Spline const& aSpline, Matrix const& aPoints, Chunk const& aChunk) {
  Results result;
  Matrix const batch = aPoints.middleCols(aChunk.mBegin, aChunk.mEnd - aChunk.mBegin);
  for(index_t i = -1; i < batch.cols(); ++i) {  // -1: all of them at once
    Matrix const points = (i < 0 ? batch : Matrix(batch.col(i)));
    Matrix value;
    Matrix gradient;
    Matrix second;
    aSpline.eval_into(points, value);
    aSpline.deriv_into(points, gradient);
    aSpline.deriv2_into(points, second);
    result.mValues.push_back(value);
    result.mValues.push_back(gradient);
    result.mValues.push_back(second);
  }
  return result;
}

// The basis for the chunk's points, as the fit's Jacobian needs it: the active functions, their values, first and
// second derivatives as one batch and together, and the level at each point.
Results evaluateBasis(Basis const& aBasis, Matrix const& aPoints, Chunk const& aChunk) {
  Results result;
  Matrix const batch = aPoints.middleCols(aChunk.mBegin, aChunk.mEnd - aChunk.mBegin);
  Indices active;
  Matrix  values;
  Matrix  derivatives;
  std::vector<Matrix> all;
  aBasis.active_into(batch, active);
  aBasis.eval_into(batch, values);
  aBasis.deriv_into(batch, derivatives);
  aBasis.evalAllDers_into(batch, 2, all);
  result.mIndices.push_back(active);
  result.mValues.push_back(values);
  result.mValues.push_back(derivatives);
  result.mValues.insert(result.mValues.end(), all.begin(), all.end());
  for(index_t i = 0; i < batch.cols(); ++i) {
    result.mLevels.push_back(aBasis.getLevelAtPoint(batch.col(i)));
  }
  return result;
}

template<typename tMatrix>
bool same(std::vector<tMatrix> const& aOne, std::vector<tMatrix> const& aOther) {
  if(aOne.size() != aOther.size()) {
    return false;
  }
  else {} // nothing to do
  for(std::size_t i = 0u; i < aOne.size(); ++i) {
    if(aOne[i].rows() != aOther[i].rows() || aOne[i].cols() != aOther[i].cols() ||
       !(aOne[i].array() == aOther[i].array()).all()) {
      return false;
    }
    else {} // nothing to do
  }
  return true;
}

bool same(Results const& aOne, Results const& aOther) {
  return same(aOne.mValues, aOther.mValues) && same(aOne.mIndices, aOther.mIndices) && aOne.mLevels == aOther.mLevels;
}

// Runs aEvaluate for every chunk of the points, first serially, then cRounds times from the pool, and counts the
// chunks whose concurrent results differ from the serial ones in any bit.
template<typename tEvaluate>
uint32_t countDifferences(Matrix const& aPoints, tEvaluate const& aEvaluate) {
  auto const count      = static_cast<uint32_t>(aPoints.cols());
  auto const chunkCount = (count + cChunkSize - 1u) / cChunkSize;
  std::vector<Results> serial;
  for(uint32_t i = 0u; i < chunkCount; ++i) {
    serial.push_back(aEvaluate(Chunk{i, i * cChunkSize, std::min((i + 1u) * cChunkSize, count), 0u}));
  }
  ThreadPool pool(cThreadCount);
  std::atomic<uint32_t> differences = 0u;
  for(uint32_t round = 0u; round < cRounds; ++round) {
    pool.forChunks(count, cChunkSize, [&](Chunk const& aChunk) {
      differences += !same(aEvaluate(aChunk), serial[aChunk.mIndex]);
    });
  }
  return differences;
}

}


TEST(ThbSplineThreads, TheSplineHasThreeLevels) {
  Spline const spline = makeSpline();
  EXPECT_EQ(spline.basis().maxLevel(), 2u);
  EXPECT_GT(spline.basis().numTruncated(), 0u);
}

TEST(ThbSplineThreads, SurfaceMatchesSerial) {
  Spline const spline = makeSpline();
  Matrix const points = makePoints();
  EXPECT_EQ(countDifferences(points, [&](Chunk const& aChunk) { return evaluateSurface(spline, points, aChunk); }), 0u);
}

TEST(ThbSplineThreads, BasisMatchesSerial) {
  Spline const spline = makeSpline();
  Basis const& basis  = spline.basis();
  Matrix const points = makePoints();
  EXPECT_EQ(countDifferences(points, [&](Chunk const& aChunk) { return evaluateBasis(basis, points, aChunk); }), 0u);
}
