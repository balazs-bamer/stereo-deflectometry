#include "Deflectometry.h"
#include "CameraReal.h"
#include "CameraSimulated.h"
#include "MirrorThbs.h"
#include "DisplayReal.h"
#include "DisplaySimulated.h"
#include "PhaseMeasure3.h"

#ifdef USE_CALIBRATION
#include "MirrorZernike.h"
#include "PhaseMeasure7.h"
#include "PhaseMeasureDual.h"
#endif


namespace deflectometry {

Deflectometry::Deflectometry(YAML::Node const& aNode) {

}

}