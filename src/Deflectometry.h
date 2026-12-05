#ifndef DEFLECTOMETRY_DEFLECTOMETRY_H
#define DEFLECTOMETRY_DEFLECTOMETRY_H

#include "Types.h"
#include "Camera.h"
#include "Mirror.h"
#include "Display.h"
#include "PhaseMeasure.h"

namespace deflectometry {

class Deflectometry {
private:
    Camera  mCamera;
    Mirror  mMirror;
    Display mDisplay;

public:
    Deflectometry(YAML::Node const& aNode);
    void run();
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DEFLECTOMETRY_H