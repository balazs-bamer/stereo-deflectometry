#ifndef DEFLECTOMETRY_DEFLECTOMETRY_H
#define DEFLECTOMETRY_DEFLECTOMETRY_H

#include "Types.h"
#include "Camera.h"
#include "Mirror.h"
#include "Display.h"
#include "PhaseMeasure.h"

#include <memory>


namespace deflectometry {

class Deflectometry {
private:
    std::unique_ptr<Camera>       mCamera;
    std::unique_ptr<Mirror>       mMirror;
    std::unique_ptr<Display>      mDisplay;
    std::unique_ptr<PhaseMeasure> mPhaseMeasure;

public:
    Deflectometry(YAML::Node const& aNode);
    void run();
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DEFLECTOMETRY_H