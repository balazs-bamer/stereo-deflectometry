#ifndef DEFLECTOMETRY_GUI_IMAGE_VIEW_H
#define DEFLECTOMETRY_GUI_IMAGE_VIEW_H

#include <QColor>
#include <QImage>
#include <QList>
#include <QPolygonF>
#include <QScrollArea>
#include <QSize>

class QDoubleSpinBox;
class QLabel;
class QResizeEvent;
class QWidget;


namespace deflectometry::gui {

// Shows an image resized by a ratio up to 1, keeping its aspect ratio, with scroll bars when it is larger than the
// view. The smallest ratio fits the image into the view, and a ratio at the smallest follows the size of the view.
// Lines can be drawn over it.
class ImageView final : public QScrollArea {
public:
    // A line drawn over the image, in continuous pixel coordinates: pixel (c, r) covers [c, c + 1) × [r, r + 1).
    struct OverlayLine {
        QPolygonF    mPoints;
        QColor       mColor;
        Qt::PenStyle mStyle = Qt::SolidLine;
    };

private:
    static constexpr int    csRatioDecimals = 3;
    static constexpr double csRatioUnit     = 0.001; // the last decimal
    static constexpr double csOverlayWidth  = 1.5;   // pixels of the view, whatever the ratio

    QLabel*            mPicture; // the resized image, the scrolled widget
    QDoubleSpinBox*    mRatio;   // laid out by the owner, under the view
    QLabel*            mSize;
    QImage             mImage;
    QList<OverlayLine> mOverlay;
    QSize              mOverlaySize;
    bool               mOverlayShown = true;

public:
    explicit ImageView(QWidget* aParent);

    QDoubleSpinBox* getRatio() const { return mRatio; }
    QLabel*         getSize() const { return mSize; }

    void setImage(const QImage& aImage);

    // Lines to draw over the image, in pixel coordinates of an image of aSize. They are scaled to the image shown, so
    // they fit an image of another size only if its aspect ratio is the same. Drawn at the view's resolution, so they
    // stay thin when the image is shrunk. Kept until the next call, also over the next images.
    void setOverlay(const QList<OverlayLine>& aLines, const QSize& aSize);

    void showOverlay(bool aShown);

    // The next image fits into the view again.
    void clear();

protected:
    void resizeEvent(QResizeEvent* aEvent) override;

private:
    void fit();

    void render();
};

} // namespace deflectometry::gui

#endif // DEFLECTOMETRY_GUI_IMAGE_VIEW_H
