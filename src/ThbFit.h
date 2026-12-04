#ifndef DEFLECTOMETRY_THBFIT_H
#define DEFLECTOMETRY_THBFIT_H

#include "Types.h"
#include "Mirror.h"

#include <cstdint>
#include <memory>
#include <vector>
#include <Eigen/Core>


namespace deflectometry {

/* Measurement data of one camera: ray i must reflect to screen point i.
struct Correspondences {
    Rays             rays;         // camera measurement rays, world coordinates
    Eigen::Matrix3Xd screenPoints; // decoded screen points, world coordinates
    Eigen::VectorXd  weights;      // per ray, e.g. from the fringe modulation
};*/


// Fits a THB spline height field to the correspondences of one or more cameras.
class ThbFit {
protected:

public:
    ThbFit() = default;
    virtual ~ThbFit() = default;

    ThbFit(ThbFit&&) = delete;
    ThbFit(const ThbFit&) = delete;
    void operator=(ThbFit&&) = delete;
    void operator=(const ThbFit&) = delete;

    virtual void todoRemove() = 0;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_THBFIT_H
