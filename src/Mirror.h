#ifndef DEFLECTOMETRY_MIRROR_H
#define DEFLECTOMETRY_MIRROR_H

#include "Ray.h"

#include <Eigen/Core>
#include <Eigen/Geometry>


namespace deflectometry {

// Ray-mirror intersections. Column (or element) i belongs to ray i.
struct Hits {
    Eigen::Array<bool, Eigen::Dynamic, 1> valid; // false where the ray misses the domain
    Eigen::VectorXd  t;                          // hit point = origin + t * direction
    Eigen::Matrix3Xd points;                     // world coordinates
    Eigen::Matrix3Xd normals;                    // unit, world coordinates, on the +z side of the mirror frame
};


// Height field z = f(x, y) in the mirror frame, defined over mDomain.
class Mirror {
protected:
    Eigen::Isometry3d   mPose;   // mirror frame -> world
    Eigen::AlignedBox2d mDomain; // (x, y) extent in the mirror frame

public:
    Mirror(const Eigen::Isometry3d& aPose, const Eigen::AlignedBox2d& aDomain)
        : mPose(aPose), mDomain(aDomain) {}
    virtual ~Mirror() = default;

    Mirror(Mirror&&) = delete;
    Mirror(const Mirror&) = delete;
    void operator=(Mirror&&) = delete;
    void operator=(const Mirror&) = delete;

    const Eigen::Isometry3d& getPose() const { return mPose; }
    const Eigen::AlignedBox2d& getDomain() const { return mDomain; }

    // Heights f(x, y) at mirror frame positions.
    virtual Eigen::VectorXd height(const Eigen::Matrix2Xd& aXy) const = 0;

    // Gradients (f_x, f_y) at mirror frame positions.
    virtual Eigen::Matrix2Xd gradient(const Eigen::Matrix2Xd& aXy) const = 0;

    // Intersections of world rays with the surface.
    virtual Hits intersect(const Rays& aRays) const = 0;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_MIRROR_H
