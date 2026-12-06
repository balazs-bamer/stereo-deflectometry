#ifndef DEFLECTOMETRY_DEFLECTOMETRY_H
#define DEFLECTOMETRY_DEFLECTOMETRY_H

#include "Types.h"
#include "Camera.h"
#include "MirrorThbs.h"
#include "Display.h"
#include "PhaseMeasure.h"

#include <memory>


namespace deflectometry {

class Deflectometry {
private:
    std::array<std::unique_ptr<Camera>, 2u> mCameras;
    std::unique_ptr<Mirror>                 mMirrorRef;
    std::unique_ptr<MirrorThbs>             mMirrorFit;
    std::unique_ptr<Display>                mDisplay;
    std::unique_ptr<PhaseMeasure>           mPhaseMeasure;

public:
    Deflectometry(YAML::Node const& aNode);
    void run();
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DEFLECTOMETRY_H