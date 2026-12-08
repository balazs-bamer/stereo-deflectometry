#ifndef DEFLECTOMETRY_DEFLECTOMETRY_H
#define DEFLECTOMETRY_DEFLECTOMETRY_H

#include "Types.h"
#include "Camera.h"
#include "MirrorThbs.h"
#include "Display.h"
#include "PhaseMeasure.h"

#include <memory>


namespace deflectometry {

class Deflectometry final {
private:
    static constexpr char cYamlKeySimulation[]      = "simulation";
    static constexpr char cYamlKeyNoise[]           = "noise";
    static constexpr char cYamlKeyPhaseMeasure[]    = "phaseMeasure";
    static constexpr char cYamlKeyType[]            = "type";
    static constexpr char cPhaseMeasureType3[]      = "3";
    static constexpr char cPhaseMeasureType7[]      = "7";
    static constexpr char cPhaseMeasureTypeDual[]   = "dual";
    static constexpr char cYamlKeyCamera[]          = "camera";
    static constexpr char cYamlKeyCameraPositions[] = "cameraPositions";
    static constexpr char cYamlKeyMirrorPosition[]  = "mirrorPosition";
    static constexpr char cYamlKeyMirror[]          = "mirror";
    static constexpr char cYamlKeyReference[]       = "reference";
    static constexpr char cYamlKeyZernike[]         = "zernike";
    static constexpr char cYamlKeyThbs[]            = "thbSpline";
    static constexpr char cYamlKeyFit[]             = "fit";
    static constexpr char cYamlKeyDisplay[]         = "display";

    std::unique_ptr<Noise>                  mNoise;
    std::unique_ptr<Display>                mDisplay;
    std::unique_ptr<PhaseMeasure>           mPhaseMeasure;
    std::unique_ptr<Mirror>                 mMirrorRef;
    std::unique_ptr<MirrorThbs>             mMirrorFit;
    std::array<std::unique_ptr<Camera>, 2u> mCameras;
    bool                                    mSimulation;

public:
    Deflectometry(YAML::Node const& aNode);

    void run();
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DEFLECTOMETRY_H