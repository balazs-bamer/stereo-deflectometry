#ifndef DEFLECTOMETRY_PHASEMEASURE3_H
#define DEFLECTOMETRY_PHASEMEASURE3_H

#include "PhaseMeasure.h"


namespace deflectometry {

class PhaseMeasure3 : public PhaseMeasure {
public:
    PhaseMeasure3(YAML::Node const& aNode, Camera& aCamera, Display& aDisplay)
        : PhaseMeasure(aNode, aCamera, aDisplay) {}
    virtual ~PhaseMeasure3() = default;

    RealCameraInfo getRealCameraInfo() override { return {}; } // TODO
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_PHASEMEASURE3_H
