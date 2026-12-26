#ifndef DEFLECTOMETRY_DEVICE_H
#define DEFLECTOMETRY_DEVICE_H

#include "util/Timestamp.h"

#include <yaml-cpp/yaml.h>

#include <cstdint>


namespace deflectometry {

class Device {
protected:
    static constexpr char csYamlKeyPixelSize[]        = "pixelSize";
    static constexpr char csYamlKeyResolution[]       = "resolution";
    static constexpr char csYamlKeyBitDepth[]         = "bitDepth";
    static constexpr char csYamlKeyCalibration[]      = "calibration";
    static constexpr char csYamlKeyDate[]             = "date";  // in the calibration node
    static constexpr uint32_t csBitDepthMin           =  8u;
    static constexpr uint32_t csBitDepthMax           = 16u;

    uint32_t  mWidth;
    uint32_t  mHeight;
    double    mPixelSize; // mm
    // The effective wavelength in mm: the display white weighted by the camera's sensitivity. The top-level wavelength
    // key, read by Deflectometry, because camera and display must use the same one. The camera's diffraction blur and
    // the simulated lens's refraction depend on it, later the display's cover glass too.
    double    mWavelength;
    // Bits per pixel of the camera image, or per colour channel of the display, 8..16. The display supports only 8
    // for now.
    uint32_t  mBitDepth;
    bool      mCalibrated = false;
    // When the calibration node was made, required in it. Only meaningful if mCalibrated.
    Timestamp mCalibrationDate;

public:
    // aWavelength is the effective wavelength in mm, positive. It isn't part of aNode, nor written by exportTo().
    Device(YAML::Node const& aNode, double const aWavelength);
    virtual ~Device() = default;

    Device(Device&&) = delete;
    Device(const Device&) = delete;
    void operator=(Device&&) = delete;
    void operator=(const Device&) = delete;

    uint32_t getWidth()      const { return mWidth; }
    uint32_t getHeight()     const { return mHeight; }
    double   getPixelSize()  const { return mPixelSize; }
    double   getWavelength() const { return mWavelength; }
    uint32_t getBitDepth()   const { return mBitDepth; }
    bool     isCalibrated()  const { return mCalibrated; }
    // Only meaningful if isCalibrated().
    Timestamp const& getCalibrationDate() const { return mCalibrationDate; }

    // Write what the constructors read. exportTo() writes one YAML map at the emitter's current position,
    // exportEntries() only the keys and values, into the map open there. A subclass adds its own keys in
    // exportEntries(), after those of its base class.
    void         exportTo(YAML::Emitter& aEmitter) const;
    virtual void exportEntries(YAML::Emitter& aEmitter) const;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DEVICE_H
