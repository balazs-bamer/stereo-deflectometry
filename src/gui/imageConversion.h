#ifndef DEFLECTOMETRY_GUI_IMAGE_CONVERSION_H
#define DEFLECTOMETRY_GUI_IMAGE_CONVERSION_H

#include <opencv2/core/mat.hpp>

#include <QImage>

namespace ito {
class DataObject;
}

namespace deflectometry {
class Display;
}


namespace deflectometry::gui {

// The first plane of an image as a QImage to show. uint16 is shown by its aBits significant bits, other number types
// are stretched from their minimum to their maximum. Null for an empty or complex image.
QImage toQImage(const ito::DataObject& aImage, int aBits);

// A simulated camera image as a QImage to show: 8 bits as they are, 16 bits by their aBits significant bits, floating
// point as the camera output normed into [0 : 1]. Null for an empty image or another type.
QImage toQImage(const cv::Mat& aImage, int aBits);

// The display's content as an image of its pixels: the codes of the content in [0 : 1], 8 bits as the display
// supports, in grey levels if the content is white, in the green channel if green. The display calibration's
// pre-compensation isn't applied yet.
QImage toDisplayImage(const deflectometry::Display& aDisplay);

} // namespace deflectometry::gui

#endif // DEFLECTOMETRY_GUI_IMAGE_CONVERSION_H
