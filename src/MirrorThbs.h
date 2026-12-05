#ifndef DEFLECTOMETRY_MIRRORTHBS_H
#define DEFLECTOMETRY_MIRRORTHBS_H

#include "Mirror.h"


namespace deflectometry {

// G+Smo headers must not be included here, nor in any file that includes this one: Mirror.h brings in
// Eigen 5, and G+Smo's own Eigen 3.4 uses the same include guards (see src/CMakeLists.txt).
// THB spline needs to stay behind a forward-declared implementation class, defined in a source file
// that includes only G+Smo and standard headers.
class MirrorThbs : public Mirror {
public:
    explicit MirrorThbs(Display &aDisplay) : Mirror(aDisplay) {}

    Values      reflectLight(Rays const& aRaysInMirrorSpace) const override;
    Locations2d reflectLocations(Rays const& aRaysInMirrorSpace) const override;
    void        fit() override;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_MIRRORTHBS_H
