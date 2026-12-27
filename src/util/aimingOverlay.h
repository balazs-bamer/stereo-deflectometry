#ifndef DEFLECTOMETRY_AIMING_OVERLAY_H
#define DEFLECTOMETRY_AIMING_OVERLAY_H

#include "Types.h"

#include <vector>


namespace deflectometry {

class Camera;
class Display;

// Whether an AimingOverlay has a ghost, and if not, why.
enum class GhostState {
    Shown,          // computed, though it may lie outside the image
    NoTargetPose,   // there is no pose to aim at
    NotCalibrated   // the camera has no calibration to project with
};

// The lines drawn over the camera image while aiming the camera, in its continuous pixel coordinates, see
// Camera::project().
struct AimingOverlay {
    double                   mBandRow    = 0.;  // the lower edge of the direct calibration view band
    Eigen::Vector2d          mCentre     = Eigen::Vector2d::Zero();  // of the image
    GhostState               mGhostState = GhostState::NoTargetPose;
    // The ghost: the mirror rim and the screen's edges, seen directly, as the camera model images them from the target
    // pose. Each outline is closed, and comes as polylines, one point per column. An outline is split where it can't
    // be projected or lies further outside the image than a quarter of its size, and is empty if all of it does.
    std::vector<Locations2d> mMirrorRim;
    std::vector<Locations2d> mScreenEdges;
};

// The overlay for aiming aCamera at the pose aCamera2world, or without a ghost if it is nullptr. aRim is the mirror's
// rim in world coordinates, as MirrorThbs::getRim() gives it. The screen is aDisplay's emitting area in the plane
// z = 0, its cover glass ignored. Nothing hides anything: the mirror doesn't hide the screen behind it.
AimingOverlay computeAimingOverlay(Camera const& aCamera, Display const& aDisplay, Locations3d const& aRim,
                                   CoordinateTransform const* const aCamera2world);

}

#endif
