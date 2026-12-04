#ifndef DEFLECTOMETRY_DEVICE_H
#define DEFLECTOMETRY_DEVICE_H

#include <yaml-cpp/yaml.h>

#include <cstdint>


namespace deflectometry {

class Device {
protected:
    static constexpr char cYamlKeyPixelSize[]        = "pixelSize";
    static constexpr char cYamlKeyResolution[]       = "resolution";
    static constexpr char cYamlKeyCalibration[]      = "calibration";

    uint32_t mWidth;
    uint32_t mHeight;
    double   mPixelSize;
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
    bool     isCalibrated() const { return mCalibrated; }

};

} // namespace deflectometry

#endif // DEFLECTOMETRY_DEVICE_H
