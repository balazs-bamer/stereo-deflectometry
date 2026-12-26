#include "imageConversion.h"

#include "Display.h"

#include "DataObject/dataobj.h"

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>


namespace deflectometry::gui {

QImage toQImage(const ito::DataObject& aImage, int aBits) {
    if (aImage.getDims() < 2 || aImage.getNumPlanes() < 1) {
        return QImage();
    }
    const cv::Mat& plane = *aImage.getCvPlaneMat(0);
    cv::Mat gray; // 8 bits
    switch (aImage.getType()) {
    case ito::tUInt8:
        gray = plane;
        break;
    case ito::tUInt16:
        plane.convertTo(gray, CV_8U, 1.0 / (1 << (std::clamp(aBits, 8, 16) - 8)));
        break;
    case ito::tRGBA32: {
        // b, g, r, a in memory, like Format_ARGB32. A plugin may leave the alpha unset, so it is dropped.
        const QImage colour(plane.data, plane.cols, plane.rows, static_cast<qsizetype>(plane.step),
                            QImage::Format_ARGB32);
        return colour.convertToFormat(QImage::Format_RGB32);
    }
    case ito::tComplex64:
    case ito::tComplex128:
        return QImage();
    default:
        cv::normalize(plane, gray, 0, 255, cv::NORM_MINMAX, CV_8U);
        break;
    }
    return QImage(gray.data, gray.cols, gray.rows, static_cast<qsizetype>(gray.step), QImage::Format_Grayscale8).copy();
}


QImage toQImage(const cv::Mat& aImage, int aBits) {
    if (aImage.empty() || aImage.channels() != 1) {
        return QImage();
    }
    cv::Mat gray; // 8 bits
    switch (aImage.depth()) {
    case CV_8U:
        gray = aImage;
        break;
    case CV_16U:
        aImage.convertTo(gray, CV_8U, 1.0 / (1 << (std::clamp(aBits, 8, 16) - 8)));
        break;
    case CV_32F:
    case CV_64F:
        aImage.convertTo(gray, CV_8U, 255.0); // saturates outside [0 : 1]
        break;
    default:
        return QImage();
    }
    return QImage(gray.data, gray.cols, gray.rows, static_cast<qsizetype>(gray.step), QImage::Format_Grayscale8).copy();
}


QImage toDisplayImage(const deflectometry::Display& aDisplay) {
    const cv::Mat& content = aDisplay.getContent();
    const bool     green   = aDisplay.getContentColor() == deflectometry::ContentColor::Green;
    QImage         result(content.cols, content.rows, QImage::Format_RGB32);
    for (int y = 0; y < content.rows; ++y) {
        const double* const source = content.ptr<double>(y);
        QRgb* const         target = reinterpret_cast<QRgb*>(result.scanLine(y));
        for (int x = 0; x < content.cols; ++x) {
            const int code = std::clamp(static_cast<int>(std::lround(source[x] * 255.0)), 0, 255);
            target[x]      = green ? qRgb(0, code, 0) : qRgb(code, code, code);
        }
    }
    return result;
}

} // namespace deflectometry::gui
