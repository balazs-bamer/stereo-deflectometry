#include "aimingOverlay.h"
#include "Camera.h"
#include "Display.h"

#include <algorithm>
#include <array>


namespace deflectometry {

namespace {

// Projects the closed outline aLoop, in camera coordinates, and splits it into polylines of the points that project
// to at most aMargin outside the image.
std::vector<Locations2d> traceLoop(Camera const& aCamera, Locations3d const& aLoop, double const aMargin) {
    Eigen::Index const    count  = aLoop.cols();
    double const          width  = aCamera.getWidth();
    double const          height = aCamera.getHeight();
    std::vector<bool>     kept(static_cast<size_t>(count), false);
    Locations2d           pixels(2, count);
    for(Eigen::Index i = 0; i < count; ++i) {
        Eigen::Vector2d pixel = Eigen::Vector2d::Zero();
        kept[i] = aCamera.project(aLoop.col(i), pixel)
               && pixel.x() >= -aMargin * width  && pixel.x() <= (1. + aMargin) * width
               && pixel.y() >= -aMargin * height && pixel.y() <= (1. + aMargin) * height;
        pixels.col(i) = pixel;
    }
    std::vector<Locations2d> result;
    Eigen::Index gap = 0;  // the polylines start after a point that isn't kept, so none crosses the loop's start
    while(gap < count && kept[gap]) {
        ++gap;
    }
    if(gap == count) {  // all kept: once round, closed
        Locations2d closed(2, count + 1);
        closed.leftCols(count) = pixels;
        closed.col(count)      = pixels.col(0);
        result.push_back(closed);
    }
    else {
        std::vector<Eigen::Index> run;
        for(Eigen::Index step = 1; step <= count; ++step) {
            Eigen::Index const i = (gap + step) % count;
            if(kept[i]) {
                run.push_back(i);
            }
            else {} // nothing to do
            if((!kept[i] || step == count) && run.size() >= 2u) {
                Locations2d line(2, static_cast<Eigen::Index>(run.size()));
                for(size_t k = 0u; k < run.size(); ++k) {
                    line.col(static_cast<Eigen::Index>(k)) = pixels.col(run[k]);
                }
                result.push_back(line);
            }
            else {} // nothing to do
            if(!kept[i]) {
                run.clear();
            }
            else {} // nothing to do
        }
    }
    return result;
}

}

AimingOverlay computeAimingOverlay(Camera const& aCamera, Display const& aDisplay, Locations3d const& aRim,
                                   CoordinateTransform const* const aCamera2world) {
    constexpr double cMargin           = .25;  // of the image size, how far outside it the ghost is still traced
    constexpr int    cPointsPerEdgeMin = 50;
    constexpr double cEdgeStep         = 4.;   // mm between the traced points of the screen's edges
    AimingOverlay result;
    result.mBandRow = aCamera.getDirectCalibrationViewBand() * aCamera.getHeight();
    result.mCentre  = Eigen::Vector2d(.5 * aCamera.getWidth(), .5 * aCamera.getHeight());
    if(aCamera2world == nullptr) {
        result.mGhostState = GhostState::NoTargetPose;
    }
    else if(!aCamera.isCalibrated()) {
        result.mGhostState = GhostState::NotCalibrated;
    }
    else {
        result.mGhostState = GhostState::Shown;
        Eigen::Isometry3d const toCamera = aCamera2world->getBackward();
        result.mMirrorRim = traceLoop(aCamera, toCamera * aRim, cMargin);
        double const right  = .5 * aDisplay.getWidth() * aDisplay.getPixelSize();
        double const bottom = .5 * aDisplay.getHeight() * aDisplay.getPixelSize();
        // Clockwise as seen from the front, from the top left corner, each edge without its end corner.
        std::array<Eigen::Vector3d, 5> const corners{Eigen::Vector3d(-right, -bottom, 0.),
                                                     Eigen::Vector3d( right, -bottom, 0.),
                                                     Eigen::Vector3d( right,  bottom, 0.),
                                                     Eigen::Vector3d(-right,  bottom, 0.),
                                                     Eigen::Vector3d(-right, -bottom, 0.)};
        std::vector<Eigen::Vector3d> loop;
        for(size_t edge = 0u; edge + 1u < corners.size(); ++edge) {
            Eigen::Vector3d const from = corners[edge];
            Eigen::Vector3d const to   = corners[edge + 1u];
            int const points = std::max(cPointsPerEdgeMin, static_cast<int>((to - from).norm() / cEdgeStep));
            for(int i = 0; i < points; ++i) {
                loop.push_back(from + (to - from) * (static_cast<double>(i) / points));
            }
        }
        Locations3d screen(3, static_cast<Eigen::Index>(loop.size()));
        for(size_t i = 0u; i < loop.size(); ++i) {
            screen.col(static_cast<Eigen::Index>(i)) = loop[i];
        }
        result.mScreenEdges = traceLoop(aCamera, toCamera * screen, cMargin);
    }
    return result;
}

}
