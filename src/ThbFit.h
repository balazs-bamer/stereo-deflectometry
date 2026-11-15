#ifndef DEFLECTOMETRY_THBFIT_H
#define DEFLECTOMETRY_THBFIT_H

#include "Mirror.h"
#include "Ray.h"

#include <cstdint>
#include <memory>
#include <vector>
#include <Eigen/Core>


namespace deflectometry {

// Measurement data of one camera: ray i must reflect to screen point i.
struct Correspondences {
    Rays             rays;         // camera measurement rays, world coordinates
    Eigen::Matrix3Xd screenPoints; // decoded screen points, world coordinates
    Eigen::VectorXd  weights;      // per ray, e.g. from the fringe modulation
};


// Fits a THB spline height field to the correspondences of one or more cameras.
class ThbFit {
protected:
    uint32_t mDegree;
    uint32_t mKnotIntervalsX; // level 0 knot intervals over the domain
    uint32_t mKnotIntervalsY;
    double   mSmoothing;      // weight of the thin-plate energy

public:
    ThbFit(uint32_t aDegree, uint32_t aKnotIntervalsX, uint32_t aKnotIntervalsY, double aSmoothing)
        : mDegree(aDegree), mKnotIntervalsX(aKnotIntervalsX), mKnotIntervalsY(aKnotIntervalsY),
          mSmoothing(aSmoothing) {}
    virtual ~ThbFit() = default;

    ThbFit(ThbFit&&) = delete;
    ThbFit(const ThbFit&) = delete;
    void operator=(ThbFit&&) = delete;
    void operator=(const ThbFit&) = delete;

    // aInitial gives the pose, the domain and the starting surface. aViews has one entry per camera.
    virtual std::unique_ptr<Mirror> fit(const Mirror& aInitial,
                                        const std::vector<Correspondences>& aViews) const = 0;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_THBFIT_H
