#ifndef DEFLECTOMETRY_GUI_IMAGE_VIEW_H
#define DEFLECTOMETRY_GUI_IMAGE_VIEW_H

#include <QImage>
#include <QScrollArea>

class QDoubleSpinBox;
class QLabel;
class QResizeEvent;
class QWidget;


namespace deflectometry::gui {

// Shows an image resized by a ratio up to 1, keeping its aspect ratio, with scroll bars when it is larger than the
// view. The smallest ratio fits the image into the view, and a ratio at the smallest follows the size of the view.
class ImageView final : public QScrollArea {
private:
    static constexpr int    csRatioDecimals = 3;
    static constexpr double csRatioUnit     = 0.001; // the last decimal

    QLabel*         mPicture; // the resized image, the scrolled widget
    QDoubleSpinBox* mRatio;   // laid out by the owner, under the view
    QLabel*         mSize;
    QImage          mImage;

public:
    explicit ImageView(QWidget* aParent);

    QDoubleSpinBox* getRatio() const { return mRatio; }
    QLabel*         getSize() const { return mSize; }

    void setImage(const QImage& aImage);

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
