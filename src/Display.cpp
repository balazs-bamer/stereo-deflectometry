#include "Display.h"
#include "yamlHelpers.h"

#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/aruco_dictionary.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>
#include <string>
#include <vector>

namespace deflectometry {

Display::Display(YAML::Node const& aNode, double const aWavelength, Noise const& aNoise)
    : Device(aNode, aWavelength)
    , mNoise(aNoise) {
    if(mWidth == 0u || mHeight == 0u) {
        throw YAML::RepresentationException(aNode[csYamlKeyResolution].Mark(), "Display: resolution must be positive");
    }
    else {} // nothing to do
    if(mBitDepth != csBitDepthMin) {
        auto const nodeBitDepth = YAML::requireKey(aNode, csYamlKeyBitDepth);
        throw YAML::RepresentationException(nodeBitDepth.Mark(), "Display: no other bit depth supported now than " +
                                                                 std::to_string(csBitDepthMin));
    }
    else {} // nothing to do
    mContrast   = readNonNegative(aNode, csYamlKeyContrast);
    mBrightness = readNonNegative(aNode, csYamlKeyBrightness);
    auto const nodeWhiteLuminance = YAML::requireKey(aNode, csYamlKeyWhiteLuminance);
    mWhiteLuminance = nodeWhiteLuminance.as<double>();
    if(!(std::isfinite(mWhiteLuminance) && mWhiteLuminance > 0.)) {
        throw YAML::RepresentationException(nodeWhiteLuminance.Mark(), "Display: whiteLuminance must be positive");
    }
    else {} // nothing to do
    mSettleTime = readNonNegative(aNode, csYamlKeySettleTime);
    mContent = cv::Mat(static_cast<int>(mHeight), static_cast<int>(mWidth), CV_64FC1, cv::Scalar(0.));
    if(aNode.contains(csYamlKeyCalibration)) {
        YAML::Node const nodeCalibration = aNode[csYamlKeyCalibration];
        mCalibrationDate = Timestamp::read(YAML::requireKey(nodeCalibration, csYamlKeyDate));
        readModel(nodeCalibration, mCalibratedCoverThickness, mCalibratedSurfaceDeviation, mCorrectingTransferFunction,
                  mCorrectingLuminanceFalloff);
        mCalibrated = true;
    }
    else {} // nothing to do
}

double Display::readNonNegative(YAML::Node const& aNode, char const* const aKey) {
    auto const   nodeSetting = YAML::requireKey(aNode, aKey);
    double const result      = nodeSetting.as<double>();
    if(!(std::isfinite(result) && result >= 0.)) {
        throw YAML::RepresentationException(nodeSetting.Mark(), std::string("Display: ") + aKey + " must be finite and non-negative");
    }
    else {} // nothing to do
    return result;
}

void Display::exportEntries(YAML::Emitter& aEmitter) const {
    Device::exportEntries(aEmitter);
    aEmitter << YAML::Key << csYamlKeyContrast       << YAML::Value << YAML::exactPrecision() << mContrast
             << YAML::Key << csYamlKeyBrightness     << YAML::Value << YAML::exactPrecision() << mBrightness
             << YAML::Key << csYamlKeyWhiteLuminance << YAML::Value << YAML::exactPrecision() << mWhiteLuminance
             << YAML::Key << csYamlKeySettleTime     << YAML::Value << YAML::exactPrecision() << mSettleTime;
    if(mCalibrated) {
        aEmitter << YAML::Key << csYamlKeyCalibration << YAML::Value << YAML::BeginMap
                 << YAML::Key << csYamlKeyDate << YAML::Value << mCalibrationDate.toString();
        exportModel(aEmitter, mCalibratedCoverThickness, mCalibratedSurfaceDeviation, mCorrectingTransferFunction,
                    mCorrectingLuminanceFalloff);
        aEmitter << YAML::EndMap;
    }
    else {} // nothing to do
}

void Display::readModel(YAML::Node const& aNode, double& aCoverThickness, PolynomApprox& aSurfaceDeviation,
                        PolynomApprox& aTransferFunction, PolynomApprox& aLuminanceFalloff) {
    aCoverThickness = readNonNegative(aNode, csYamlKeyCoverThickness);
    auto const nodeSurfaceDeviation = YAML::requireKey(aNode, csYamlKeySurfaceDeviation);
    auto const nodeTransferFunction  = YAML::requireKey(aNode, csYamlKeyTransferFunction);
    auto const nodeLuminanceFalloff = YAML::requireKey(aNode, csYamlKeyLuminanceFalloff);
    aSurfaceDeviation = PolynomApprox(nodeSurfaceDeviation);
    aTransferFunction  = PolynomApprox(nodeTransferFunction);
    aLuminanceFalloff = PolynomApprox(nodeLuminanceFalloff);
    if(aSurfaceDeviation.getVariableCount() != 2u) {
        throw YAML::RepresentationException(nodeSurfaceDeviation.Mark(), "Display: surfaceDeviation must have two variables");
    }
    else if(aTransferFunction.getVariableCount() != 1u) {
        throw YAML::RepresentationException(nodeTransferFunction.Mark(), "Display: transferFunction must have one variable");
    }
    else if(aLuminanceFalloff.getVariableCount() != 1u) {
        throw YAML::RepresentationException(nodeLuminanceFalloff.Mark(), "Display: luminanceFalloff must have one variable");
    }
    else {} // nothing to do
}

void Display::exportModel(YAML::Emitter& aEmitter, double const aCoverThickness, PolynomApprox const& aSurfaceDeviation,
                          PolynomApprox const& aTransferFunction, PolynomApprox const& aLuminanceFalloff) {
    aEmitter << YAML::Key << csYamlKeyCoverThickness   << YAML::Value << YAML::exactPrecision() << aCoverThickness
             << YAML::Key << csYamlKeySurfaceDeviation << YAML::Value;
    aSurfaceDeviation.exportTo(aEmitter);
    aEmitter << YAML::Key << csYamlKeyTransferFunction << YAML::Value;
    aTransferFunction.exportTo(aEmitter);
    aEmitter << YAML::Key << csYamlKeyLuminanceFalloff << YAML::Value;
    aLuminanceFalloff.exportTo(aEmitter);
}

void Display::renderFringes(double const aFrequency, double const aPhase, bool const aWaveAlongX) {
    mContentColor = ContentColor::Green;
    int const    size      = aWaveAlongX ? mContent.cols : mContent.rows;
    double const phaseStep = 2. * std::numbers::pi * aFrequency / size;
    if(aWaveAlongX) {
        // The first row, copied to the others.
        auto* const first = mContent.ptr<double>(0);
        for(int x = 0; x < size; ++x) {
            first[x] = .5 + .5 * std::cos(phaseStep * (x + .5) + aPhase);
        }
        for(int y = 1; y < mContent.rows; ++y) {
            mContent.row(0).copyTo(mContent.row(y));
        }
    }
    else {
        for(int y = 0; y < size; ++y) {
            mContent.row(y).setTo(.5 + .5 * std::cos(phaseStep * (y + .5) + aPhase));
        }
    }
}

// Drawn on 8 bits, black on white, without antialiasing, so every pixel is 0 or 1.
void Display::renderAimingPattern() {
    // A cell holds a marker and a label under it, with equal space above, between and below them.
    static_assert(csAimingGridStep - csAimingLineWidth > csAimingMarkerSize + csAimingLabelHeight);
    constexpr int    cMarkerModules  = 6;    // DICT_4X4 markers: 4 bits and a black border on each side
    constexpr double cTickStep       = 10.;  // mm between the ruler's ticks
    constexpr double cMinLabelPixels = 7.;   // smaller digits can't be read, they are left out

    double const pitch     = mPixelSize;
    double const right     = .5 * mWidth * pitch;  // the screen edges in world coordinates
    double const left      = -right;
    double const bottom    = .5 * mHeight * pitch;
    double const top       = -bottom;
    double const rulerTop  = bottom - csAimingRulerHeight;
    double const step      = csAimingGridStep;
    double const lineWidth = csAimingLineWidth;
    double const clear     = step - lineWidth;  // the inside of a cell
    double const margin    = (clear - csAimingMarkerSize - csAimingLabelHeight) / 3.;
    cv::Mat1b    canvas(static_cast<int>(mHeight), static_cast<int>(mWidth), uchar{255});

    // The pixel edge nearest to a world coordinate: pixel column c covers [c, c + 1).
    auto const column = [&](double const aX) { return static_cast<int>(std::lround(aX / pitch + .5 * mWidth)); };
    auto const row    = [&](double const aY) { return static_cast<int>(std::lround(aY / pitch + .5 * mHeight)); };
    // Blackens the rectangle between the world corners, at least one pixel wide and high. cv::rectangle clips it.
    auto const fill = [&](double const aX0, double const aY0, double const aX1, double const aY1) {
        int const firstColumn = column(aX0);
        int const firstRow    = row(aY0);
        cv::rectangle(canvas, cv::Rect(firstColumn, firstRow, std::max(1, column(aX1) - firstColumn),
                                       std::max(1, row(aY1) - firstRow)), cv::Scalar(0), cv::FILLED);
    };
    int const  font      = cv::FONT_HERSHEY_SIMPLEX;
    int const  thickness = std::max(1, static_cast<int>(std::lround(csAimingLabelHeight / pitch / 8.)));
    bool const labelled  = csAimingLabelHeight / pitch >= cMinLabelPixels;
    // The font scale giving aText csAimingLabelHeight high, smaller if it would be wider than aWidth mm.
    auto const scaleFor = [&](std::string const& aText, double const aWidth) {
        int            baseline = 0;
        cv::Size const size     = cv::getTextSize(aText, font, 1., thickness, &baseline);
        return std::min(csAimingLabelHeight / pitch / size.height, aWidth / pitch / size.width);
    };
    // Writes aText centred on x = aX, with the bottom of its digits at y = aY.
    auto const write = [&](std::string const& aText, double const aScale, double const aX, double const aY) {
        int            baseline = 0;
        cv::Size const size     = cv::getTextSize(aText, font, aScale, thickness, &baseline);
        cv::putText(canvas, aText, cv::Point(column(aX) - size.width / 2, row(aY)), font, aScale, cv::Scalar(0),
                    thickness, cv::LINE_8);
    };

    if(rulerTop > top) {
        // The grid, the vertical lines down to the ruler band, the horizontal ones above it.
        for(int k = static_cast<int>(std::ceil(left / step)); k * step <= right; ++k) {
            double const width = k == 0 ? 2. * lineWidth : lineWidth;
            fill(k * step - .5 * width, top, k * step + .5 * width, rulerTop);
        }
        for(int k = static_cast<int>(std::ceil(top / step)); k * step < rulerTop; ++k) {
            double const width = k == 0 ? 2. * lineWidth : lineWidth;
            fill(left, k * step - .5 * width, right, k * step + .5 * width);
        }
        fill(left, rulerTop - .5 * lineWidth, right, rulerTop + .5 * lineWidth);

        // The whole cells above the ruler band, i and j as in the marker ids.
        std::vector<cv::Point> cells;
        for(int j = static_cast<int>(std::ceil(top / step)); (j + 1) * step <= rulerTop; ++j) {
            for(int i = static_cast<int>(std::ceil(left / step)); (i + 1) * step <= right; ++i) {
                cells.emplace_back(i, j);
            }
        }
        auto const label = [step](cv::Point const& aCell) {
            return std::format("{:g},{:g}", aCell.x * step / 10., aCell.y * step / 10.);
        };
        double labelScale = 0.;
        for(auto const& cell : cells) {
            double const scale = scaleFor(label(cell), clear - 2. * margin);
            labelScale = labelScale == 0. ? scale : std::min(labelScale, scale);
        }
        cv::aruco::Dictionary const dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_1000);
        int const side = cMarkerModules * std::max(1, static_cast<int>(std::lround(csAimingMarkerSize / pitch /
                                                                                   cMarkerModules)));
        cv::Rect const whole(0, 0, canvas.cols, canvas.rows);
        cv::Mat        marker;
        for(auto const& cell : cells) {
            double const centre = (cell.x + .5) * step;
            if(cell == cv::Point(0, -1)) {
                // The F, its height that of the marker and the label together.
                double const height = clear - 2. * margin;
                double const width  = .6 * height;
                double const stroke = height / 6.;
                double const x      = centre - .5 * width;
                double const y      = -.5 * (step + height);
                fill(x, y, x + stroke, y + height);
                fill(x, y, x + width, y + stroke);
                fill(x, y + .5 * (height - stroke), x + .8 * width, y + .5 * (height + stroke));
            }
            else {
                double const cellTop = cell.y * step + .5 * lineWidth;
                if(std::abs(cell.x) <= csAimingCellRange && std::abs(cell.y) <= csAimingCellRange) {
                    int const      id = (cell.y + csAimingCellRange) * (2 * csAimingCellRange + 1) + cell.x +
                                        csAimingCellRange;
                    cv::Rect const where(column(centre - .5 * csAimingMarkerSize), row(cellTop + margin), side, side);
                    if((where & whole) == where) {
                        dictionary.generateImageMarker(id, side, marker);
                        marker.copyTo(canvas(where));
                    }
                    else {} // nothing to do, it doesn't fit
                }
                else {} // nothing to do, beyond the ids
                if(labelled) {
                    write(label(cell), labelScale, centre, cellTop + clear - margin);
                }
                else {} // nothing to do
            }
        }
    }
    else {} // nothing to do, the screen is too small for anything but the ruler

    // The ruler: ticks up from the bottom edge, the numbers above the longest ones.
    double const tick       = csAimingRulerHeight / 8.;
    int const    firstTick  = static_cast<int>(std::ceil(left / cTickStep));
    double       rulerScale = 0.;
    for(int k = firstTick; k * cTickStep <= right; ++k) {
        if(k % 10 == 0) {
            double const scale = scaleFor(std::format("{:g}", k * cTickStep / 10.), 8. * cTickStep);
            rulerScale = rulerScale == 0. ? scale : std::min(rulerScale, scale);
        }
        else {} // nothing to do
    }
    for(int k = firstTick; k * cTickStep <= right; ++k) {
        double const x      = k * cTickStep;
        double const length = k % 10 == 0 ? 3. * tick : k % 5 == 0 ? 2. * tick : tick;
        double const width  = k % 5 == 0 ? lineWidth : .4 * lineWidth;
        fill(x - .5 * width, bottom - length, x + .5 * width, bottom);
        if(k % 10 == 0 && labelled) {
            write(std::format("{:g}", x / 10.), rulerScale, x, bottom - length - .5 * tick);
        }
        else {} // nothing to do
    }

    canvas.convertTo(mContent, CV_64F, 1. / 255.);
    mContentColor = ContentColor::White;
}

}
