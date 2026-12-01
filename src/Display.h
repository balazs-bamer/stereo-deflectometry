#ifndef DEFLECTOMETRY_DISPLAY_H
#define DEFLECTOMETRY_DISPLAY_H

#include <opencv2/core/mat.hpp>

#include "yamlHelpers.h"
#include "mathUtil.h"
#include "Device.h"
#include "Ray.h"


namespace deflectometry {

// The world coordinate system is tied to the display,
// with +x right, +y down and +z into the screen, away from the viewer.
// The origin is at the centre of the top-left pixel. This is a right-handed frame (x × y = z).
class Display : public Device {
protected:
    static constexpr char cYamlKeySurfaceDeviation[] = "surfaceDeviation";
    static constexpr char cYamlKeyGammaCorrection[]  = "gammaCorrection";
    static constexpr char cYamlKeyLuminanceFalloff[] = "luminanceFalloff";
    
    PolynomApprox mSurfaceDeviation;
    PolynomApprox mGammaCorrection;
    PolynomApprox mLuminanceFalloff;

public:
    Display(YAML::Node const& aNode);
    virtual ~Display() = default;

    Display(Display&&) = delete;
    Display(const Display&) = delete;
    void operator=(Display&&) = delete;
    void operator=(const Display&) = delete;

    virtual void render(const cv::Mat& aImage) const = 0;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DISPLAY_H
