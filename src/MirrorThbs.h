#ifndef DEFLECTOMETRY_MIRRORTHBS_H
#define DEFLECTOMETRY_MIRRORTHBS_H

#include "Mirror.h"
#include "gsHSplines/gsTHBSpline.h"


namespace deflectometry {

class MirrorThbs : public Mirror {
public:
    explicit MirrorThbs(Display &aDisplay) : Mirror(aDisplay) {}

    Values      reflectLight(Rays const& aRaysInMirrorSpace) const override;
    Locations2d reflectLocations(Rays const& aRaysInMirrorSpace) const override;
    void        fit() override;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_MIRRORTHBS_H
