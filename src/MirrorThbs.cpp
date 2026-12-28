#include "MirrorThbs.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>


namespace deflectometry {

namespace {

// The refinement as [level, lowerX, lowerY, upperX, upperY] boxes, as the constructor reads them: for each level from
// 1 up, the region refined to at least that level, as rectangles of that level's elements, merged along x, then y.
// A leaf of G+Smo's refinement tree is aligned to the grid of its own level, so an element of a level lies either in
// one coarser leaf or entirely in leaves of that level or finer. The region is therefore made of whole elements, and
// a finer leaf that covers only part of an element still marks all of it. The boxes depend only on the level of each
// element, not on how G+Smo split its tree, which differs between a basis and the one rebuilt from its boxes.
std::vector<std::array<index_t, 5>> getRefinedBoxes(gismo::gsTHBSplineBasis<2, real_t> const& aBasis) {
    std::vector<std::array<index_t, 5>> result;
    auto const& tree     = aBasis.tree();
    int         maxLevel = 0;
    for(auto leaf = tree.beginLeafIterator(); leaf.good(); leaf.next()) {
        // The corners come in the leaf's own level, by shifting them down from the finest level.
        if(!leaf.isAligned()) {
            throw std::logic_error("MirrorThbs: a refined leaf is not aligned to the grid of its level");
        }
        else {} // nothing to do
        maxLevel = std::max(maxLevel, leaf.level());
    }
    for(int level = 1; level <= maxLevel; ++level) {
        index_t const     countX = static_cast<index_t>(aBasis.tensorLevel(0).knots(0).numElements()) << level;
        index_t const     countY = static_cast<index_t>(aBasis.tensorLevel(0).knots(1).numElements()) << level;
        std::vector<char> marked(static_cast<size_t>(countX) * countY, 0);  // 1: refined to this level, 2: in a box
        auto              at     = [&marked, countX](index_t const aX, index_t const aY) -> char& {
            return marked[static_cast<size_t>(aY) * countX + aX];
        };
        for(auto leaf = tree.beginLeafIterator(); leaf.good(); leaf.next()) {
            if(leaf.level() >= level) {
                int const     shift  = leaf.level() - level;
                index_t const round  = (index_t{1} << shift) - 1;  // the upper corner rounds up
                auto const    lower  = leaf.lowerCorner();
                auto const    upper  = leaf.upperCorner();
                for(index_t y = lower[1] >> shift; y < (upper[1] + round) >> shift; ++y) {
                    for(index_t x = lower[0] >> shift; x < (upper[0] + round) >> shift; ++x) {
                        at(x, y) = 1;
                    }
                }
            }
            else {} // nothing to do
        }
        for(index_t y = 0; y < countY; ++y) {
            index_t x = 0;
            while(x < countX) {
                if(at(x, y) == 1) {
                    index_t xEnd = x;
                    while(xEnd < countX && at(xEnd, y) == 1) {
                        ++xEnd;
                    }
                    auto rowIsFree = [&at, x, xEnd](index_t const aY) {
                        for(index_t i = x; i < xEnd; ++i) {
                            if(at(i, aY) != 1) {
                                return false;
                            }
                            else {} // nothing to do
                        }
                        return true;
                    };
                    index_t yEnd = y + 1;
                    while(yEnd < countY && rowIsFree(yEnd)) {
                        ++yEnd;
                    }
                    for(index_t j = y; j < yEnd; ++j) {
                        for(index_t i = x; i < xEnd; ++i) {
                            at(i, j) = 2;
                        }
                    }
                    result.push_back({level, x, y, xEnd, yEnd});
                    x = xEnd;
                }
                else {
                    ++x;
                }
            }
        }
    }
    return result;
}

} // namespace

MirrorThbs::MirrorThbs(YAML::Node const& aNode, Noise const& aNoise, Display& aDisplay) : Mirror(aNoise, aDisplay) {
    mRadius = YAML::readPositive<double>(aNode, csYamlKeyRadius);
    auto const nodeSpline    = aNode[csYamlKeySpline];
    if(nodeSpline) {
        auto const nodeValidRadius  = YAML::requireKey(nodeSpline, csYamlKeyValidRadius);
        auto const nodeDegree       = YAML::requireKey(nodeSpline, csYamlKeyDegree);
        auto const nodeKnots        = YAML::requireKey(nodeSpline, csYamlKeyKnots);
        auto const nodeBoxes        = YAML::requireKey(nodeSpline, csYamlKeyRefinedBoxes);
        auto const nodeCoefficients = YAML::requireKey(nodeSpline, csYamlKeyCoefficients);

        auto const validRadius = nodeValidRadius.as<double>();
        auto const degrees     = nodeDegree.as<std::vector<uint32_t>>();
        if(validRadius <= 0.0 || validRadius > mRadius) {
            throw YAML::RepresentationException(nodeValidRadius.Mark(), "MirrorThbs: validRadius must be positive and at most the radius");
        }
        else if(degrees.size() != cDimension || degrees[0] == 0u || degrees[1] == 0u) {
            throw YAML::RepresentationException(nodeDegree.Mark(), "MirrorThbs: degree must be two positive integers, for x and y");
        }
        else if(!nodeKnots.IsSequence() || nodeKnots.size() != cDimension) {
            throw YAML::RepresentationException(nodeKnots.Mark(), "MirrorThbs: knots must be two sequences, for x and y");
        }
        else {} // nothing to do

        // The knots, repeated according to multiplicity. The spline must cover the aperture.
        std::vector<gismo::gsKnotVector<real_t>> knotVectors;
        for(short i = 0; i < cDimension; ++i) {
            auto const nodeAxis = nodeKnots[i];
            auto const knots    = nodeAxis.as<std::vector<real_t>>();
            auto const degree   = degrees[i];
            if(knots.size() < 2u * (degree + 1u)) {
                throw YAML::RepresentationException(nodeAxis.Mark(), "MirrorThbs: knots need at least 2 * (degree + 1) = " +
                                                                    std::to_string(2u * (degree + 1u)) + " values");
            }
            else {} // nothing to do
            for(size_t j = 0u; j < knots.size(); ++j) {
                if(!std::isfinite(knots[j]) || (j > 0u && knots[j] < knots[j - 1u])) {
                    throw YAML::RepresentationException(nodeAxis.Mark(), "MirrorThbs: knots must be finite and non-decreasing");
                }
                else {} // nothing to do
            }
            if(knots[degree] > -mRadius || knots[knots.size() - degree - 1u] < mRadius) {
                throw YAML::RepresentationException(nodeAxis.Mark(), "MirrorThbs: the knots must cover [-radius, radius]");
            }
            else {} // nothing to do
            knotVectors.emplace_back(knots, static_cast<short_t>(degree));
        }
        gismo::gsTensorBSplineBasis<cDimension, real_t> const tensorBasis(knotVectors[0], knotVectors[1]);
        gismo::gsTHBSplineBasis<cDimension, real_t>           basis(tensorBasis);

        // Each box is [level, lowerX, lowerY, upperX, upperY], element indices on the grid of that level, which has
        // 2^level times as many elements per direction as level 0. G+Smo only warns about boxes outside the grid.
        constexpr size_t     cBoxLength = 2u * cDimension + 1u;
        std::vector<index_t> boxes;
        if(!nodeBoxes.IsSequence()) {
            throw YAML::RepresentationException(nodeBoxes.Mark(), "MirrorThbs: refinedBoxes must be a sequence, possibly empty");
        }
        else {} // nothing to do
        for(auto const& nodeBox : nodeBoxes) {
            auto const box = nodeBox.as<std::vector<index_t>>();
            if(box.size() != cBoxLength) {
                throw YAML::RepresentationException(nodeBox.Mark(), "MirrorThbs: a refined box must be [level, lowerX, lowerY, upperX, upperY]");
            }
            else if(box[0] < 1 || box[0] > static_cast<index_t>(basis.tree().getIndexLevel())) {
                throw YAML::RepresentationException(nodeBox.Mark(), "MirrorThbs: a refined box level must be between 1 and " +
                                                                    std::to_string(basis.tree().getIndexLevel()));
            }
            else {} // nothing to do
            for(short i = 0; i < cDimension; ++i) {
                auto const elementCount = static_cast<index_t>(tensorBasis.knots(i).numElements()) << box[0];
                auto const lower        = box[1 + i];
                auto const upper        = box[1 + cDimension + i];
                if(lower < 0 || lower >= upper || upper > elementCount) {
                    throw YAML::RepresentationException(nodeBox.Mark(), "MirrorThbs: a refined box needs 0 <= lower < upper <= " +
                                                                        std::to_string(elementCount) + " on its level");
                }
                else {} // nothing to do
            }
            boxes.insert(boxes.end(), box.begin(), box.end());
        }
        if(!boxes.empty()) {
            basis.refineElements(boxes);
        }
        else {} // nothing to do

        auto const coefficients = nodeCoefficients.as<std::vector<real_t>>();
        if(coefficients.size() != static_cast<size_t>(basis.size())) {
            throw YAML::RepresentationException(nodeCoefficients.Mark(), "MirrorThbs: this basis needs " +
                                                                        std::to_string(basis.size()) + " coefficients");
        }
        else {} // nothing to do
        gismo::gsMatrix<real_t> coefs(basis.size(), 1);
        for(index_t i = 0; i < basis.size(); ++i) {
            if(!std::isfinite(coefficients[i])) {
                throw YAML::RepresentationException(nodeCoefficients.Mark(), "MirrorThbs: coefficients must be finite");
            }
            else {} // nothing to do
            coefs(i, 0) = coefficients[i];
        }

        mValidRadius = validRadius;
        mSurface     = gismo::gsTHBSpline<cDimension, real_t>(basis, coefs);
    }
    else {} // nothing to do
}

Locations3d MirrorThbs::getRim(uint32_t const aCount) const {
    constexpr double cSupportSlack = 1e-9;  // mm, the edge may touch the spline's support
    gismo::gsMatrix<real_t> parameters(cDimension, aCount);
    for(uint32_t i = 0u; i < aCount; ++i) {
        double const angle = 2. * std::numbers::pi * i / aCount;
        parameters(0, i) = mRadius * std::cos(angle);
        parameters(1, i) = mRadius * std::sin(angle);
    }
    Locations3d rim(3, aCount);
    rim.topRows<2>() = parameters;
    rim.row(2).setZero();
    if(hasSurface()) {
        gismo::gsMatrix<real_t> const support = mSurface.support();  // the lower corner, then the upper one
        bool covered = true;
        for(short v = 0; v < cDimension && covered; ++v) {
            covered = parameters.row(v).minCoeff() >= support(v, 0) - cSupportSlack
                   && parameters.row(v).maxCoeff() <= support(v, 1) + cSupportSlack;
        }
        if(covered) {
            rim.row(2) = mSurface.eval(parameters);
        }
        else {} // nothing to do
    }
    else {} // nothing to do
    return mTransform2world.getForward() * rim;
}

ScreenHits MirrorThbs::reflectLight(Rays const& aRaysInMirrorSpace) const {
    return traceToScreen(aRaysInMirrorSpace, getTraceSurface());
}

Locations2d MirrorThbs::reflectLocations(Rays const& aRaysInMirrorSpace) const {
    return traceToLocations(aRaysInMirrorSpace, getTraceSurface());
}

Mirror::Surface MirrorThbs::getTraceSurface() const {
    if(!hasSurface()) {
        throw std::logic_error("MirrorThbs: the mirror has no surface to reflect with");
    }
    else {} // nothing to do
    gismo::gsMatrix<real_t> const& coefficients = mSurface.coefs();
    auto const evaluate = [this](Eigen::Matrix2Xd const& aPoints, Eigen::VectorXd& aHeights,
                                 Eigen::Matrix2Xd& aGradients) {
        // Both in one pass over the basis, 4.8 times as fast as eval_into() and deriv_into() in a debug build. It is
        // the basis's evalAllDers_into() and active_into(), which thbSplineThreadsTest checks from the pool.
        gismo::gsMatrix<real_t> const        points(aPoints);
        std::vector<gismo::gsMatrix<real_t>> valuesAndDerivatives;  // 1 × N, then dz/dx and dz/dy × N
        mSurface.evalAllDers_into(points, 1, valuesAndDerivatives);
        aHeights   = valuesAndDerivatives[0].row(0).transpose();
        aGradients = valuesAndDerivatives[1];
    };
    return Surface{mRadius, coefficients.minCoeff(), coefficients.maxCoeff(), evaluate};
}

void MirrorThbs::exportEntries(YAML::Emitter& aEmitter) const {
    aEmitter << YAML::Key << csYamlKeyRadius << YAML::Value << YAML::exactPrecision() << mRadius;
    if(hasSurface()) {
        auto const& basis       = mSurface.basis();
        auto const& tensorBasis = basis.tensorLevel(0);
        aEmitter << YAML::Key << csYamlKeySpline << YAML::Value << YAML::BeginMap
                 << YAML::Key << csYamlKeyValidRadius << YAML::Value << YAML::exactPrecision() << mValidRadius
                 << YAML::Key << csYamlKeyDegree << YAML::Value << YAML::Flow << YAML::BeginSeq;
        for(short i = 0; i < cDimension; ++i) {
            aEmitter << tensorBasis.degree(i);
        }
        aEmitter << YAML::EndSeq
                 << YAML::Key << csYamlKeyKnots << YAML::Value << YAML::BeginSeq;
        for(short i = 0; i < cDimension; ++i) {
            aEmitter << YAML::Flow << YAML::exactPrecision() << YAML::BeginSeq;
            for(auto const knot : tensorBasis.knots(i)) {  // repeated according to multiplicity, as read
                aEmitter << knot;
            }
            aEmitter << YAML::EndSeq;
        }
        aEmitter << YAML::EndSeq
                 << YAML::Key << csYamlKeyRefinedBoxes << YAML::Value << YAML::BeginSeq;
        for(auto const& box : getRefinedBoxes(basis)) {
            aEmitter << YAML::Flow << YAML::BeginSeq;
            for(auto const value : box) {
                aEmitter << value;
            }
            aEmitter << YAML::EndSeq;
        }
        aEmitter << YAML::EndSeq
                 << YAML::Key << csYamlKeyCoefficients << YAML::Value << YAML::Flow << YAML::exactPrecision()
                 << YAML::BeginSeq;
        for(index_t i = 0; i < mSurface.coefs().rows(); ++i) {
            aEmitter << mSurface.coefs()(i, 0);
        }
        aEmitter << YAML::EndSeq
                 << YAML::EndMap;
    }
    else {} // nothing to do
}

} // namespace deflectometry
