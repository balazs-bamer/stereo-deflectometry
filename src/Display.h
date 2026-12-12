#ifndef DEFLECTOMETRY_DISPLAY_H
#define DEFLECTOMETRY_DISPLAY_H

#include "yamlHelpers.h"
#include "mathUtil.h"
#include "Device.h"
#include "Noise.h"
#include "Types.h"

#include <opencv2/core/mat.hpp>


namespace deflectometry {

// The world coordinate system is tied to the display,
// with +x right, +y down and +z into the screen, away from the viewer.
// The origin is at the centre of the top-left pixel. This is a right-handed frame (x × y = z).
class Display : public Device {
protected:
    static constexpr char csYamlKeySurfaceDeviation[] = "surfaceDeviation";
    static constexpr char csYamlKeyGammaCorrection[]  = "gammaCorrection";
    static constexpr char csYamlKeyLuminanceFalloff[] = "luminanceFalloff";
    
    Noise const&  mNoise;
    PolynomApprox mSurfaceDeviation;
    PolynomApprox mGammaCorrection;
    PolynomApprox mLuminanceFalloff;

public:
    Display(YAML::Node const& aNode, Noise const& aNoise);
    virtual ~Display() = default;

    Display(Display&&) = delete;
    Display(const Display&) = delete;
    void operator=(Display&&) = delete;
    void operator=(const Display&) = delete;

    void exportEntries(YAML::Emitter& aEmitter) const override;

    virtual Values      getPixels(Rays const& aRaysInWorldSpace) const = 0;
    virtual Locations2d getLocations(Rays const& aRaysInWorldSpace) const = 0;

    // Frequency in cycles per display dimension determined by aAlongX, phase in radians.
    // Used for camera calibration and for phase measuring.
    virtual void        renderFringes(double const aFrequency, double const aPhase, bool const aAlongX) = 0;
    virtual void        renderCameraCalibrationSpot(double const aWorldX, double const aWorldY, double const aRadius) = 0;
    // TODO consider a rectangular point array pattern.
    virtual void        renderGammaCalibrationPattern() = 0;
    virtual void        renderLuminanceFalloffCalibrationPattern() = 0;
    virtual void        renderSurfaceDeviationCalibrationPattern() = 0;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DISPLAY_H
