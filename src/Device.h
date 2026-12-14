#ifndef DEFLECTOMETRY_DEVICE_H
#define DEFLECTOMETRY_DEVICE_H

#include <yaml-cpp/yaml.h>

#include <cstdint>


namespace deflectometry {

class Device {
protected:
    static constexpr char csYamlKeyPixelSize[]        = "pixelSize";
    static constexpr char csYamlKeyResolution[]       = "resolution";
    static constexpr char csYamlKeyBitDepth[]         = "bitDepth";
    static constexpr char csYamlKeyCalibration[]      = "calibration";
    static constexpr uint32_t csMaxBitDepth           = 16u;

    uint32_t mWidth;
    uint32_t mHeight;
    double   mPixelSize; // mm
    uint32_t mBitDepth;  // bits per pixel of the camera image, or per colour channel of the display, 1..16
    bool     mCalibrated = false;

public:
    Device(YAML::Node const& aNode);
    virtual ~Device() = default;

    Device(Device&&) = delete;
    Device(const Device&) = delete;
    void operator=(Device&&) = delete;
    void operator=(const Device&) = delete;

    uint32_t getWidth()     const { return mWidth; }
    uint32_t getHeight()    const { return mHeight; }
    double   getPixelSize() const { return mPixelSize; }
    uint32_t getBitDepth()  const { return mBitDepth; }
    bool     isCalibrated() const { return mCalibrated; }

    // Write what the constructors read. exportTo() writes one YAML map at the emitter's current position,
    // exportEntries() only the keys and values, into the map open there. A subclass adds its own keys in
    // exportEntries(), after those of its base class.
    void         exportTo(YAML::Emitter& aEmitter) const;
    virtual void exportEntries(YAML::Emitter& aEmitter) const;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DEVICE_H
