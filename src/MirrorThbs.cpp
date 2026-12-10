#include "MirrorThbs.h"

#include <cmath>
#include <string>
#include <vector>


namespace deflectometry {

MirrorThbs::MirrorThbs(YAML::Node const& aNode, Noise const& aNoise, Display& aDisplay) : Mirror(aNoise, aDisplay) {
    if(aNode.contains(csYamlKeyFit)) {
        readFit(aNode[csYamlKeyFit]);
    }
    else {} // nothing to do
}

// The spline is rebuilt the way it was made: knot vectors, tensor B-spline basis, THB basis, refinement with
// all the boxes, then the coefficients, which are in G+Smo's basis order of exactly this basis.
void MirrorThbs::readFit(YAML::Node const& aNode) {
    auto const nodeRadius = YAML::requireKey(aNode, csYamlKeyRadius);
    mRadius = nodeRadius.as<double>();
    if(mRadius <= 0.0 || !std::isfinite(mRadius)) {
        throw YAML::RepresentationException(nodeRadius.Mark(), "MirrorThbs: fit radius must be positive");
    }
    auto const nodeThbSpline    = aNode[csYamlKeyThbSpline];
    if(nodeThbSpline) {
        auto const nodeValidRadius  = YAML::requireKey(nodeThbSpline, csYamlKeyValidRadius);
        auto const nodeDegree       = YAML::requireKey(nodeThbSpline, csYamlKeyDegree);
        auto const nodeKnots        = YAML::requireKey(nodeThbSpline, csYamlKeyKnots);
        auto const nodeBoxes        = YAML::requireKey(nodeThbSpline, csYamlKeyRefinedBoxes);
        auto const nodeCoefficients = YAML::requireKey(nodeThbSpline, csYamlKeyCoefficients);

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

} // namespace deflectometry
