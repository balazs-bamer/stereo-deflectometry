#include "ImageView.h"

#include <QDoubleSpinBox>
#include <QLabel>
#include <QPainter>
#include <QPen>
#include <QPixmap>
#include <QResizeEvent>
#include <QSignalBlocker>
#include <QSize>

#include <algorithm>
#include <cmath>


namespace deflectometry::gui {

ImageView::ImageView(QWidget* aParent)
    : QScrollArea(aParent)
    , mPicture(new QLabel)
    , mRatio(new QDoubleSpinBox(aParent))
    , mSize(new QLabel(aParent)) {
    setAlignment(Qt::AlignCenter);
    setWidget(mPicture); // takes it over
    mRatio->setDecimals(csRatioDecimals);
    mRatio->setRange(1.0, 1.0);
    mRatio->setSingleStep(0.05);
    mRatio->setToolTip("From fitting the image into the view up to 1");
    connect(mRatio, &QDoubleSpinBox::valueChanged, this, [this]() { render(); });
}


void ImageView::setImage(const QImage& aImage) {
    const bool resized = aImage.size() != mImage.size();
    mImage = aImage;
    if (resized) {
        mSize->setText(QString("%1 x %2").arg(mImage.width()).arg(mImage.height()));
        fit();
    }
    render();
}


void ImageView::setOverlay(const QList<OverlayLine>& aLines, const QSize& aSize) {
    mOverlay     = aLines;
    mOverlaySize = aSize;
    render();
}


void ImageView::showOverlay(bool aShown) {
    mOverlayShown = aShown;
    render();
}


void ImageView::clear() {
    mImage = QImage();
    mPicture->clear();
    mPicture->resize(0, 0);
    mSize->clear();
    const QSignalBlocker blocker(mRatio);
    mRatio->setRange(1.0, 1.0);
}


void ImageView::resizeEvent(QResizeEvent* aEvent) {
    QScrollArea::resizeEvent(aEvent);
    fit();
    render();
}


void ImageView::fit() {
    if (mImage.isNull()) {
        return;
    }
    const QSize  view    = maximumViewportSize(); // without scroll bars
    const double fitting = std::min({1.0, static_cast<double>(view.width()) / mImage.width(),
                                     static_cast<double>(view.height()) / mImage.height()});
    // Rounded down, so the image stays inside the view, without scroll bars.
    const double smallest    = std::max(csRatioUnit, std::floor(fitting / csRatioUnit) * csRatioUnit);
    const bool   followsView = mRatio->value() <= mRatio->minimum();
    const QSignalBlocker blocker(mRatio);
    mRatio->setMinimum(smallest); // raises a smaller value
    if (followsView) {
        mRatio->setValue(smallest);
    }
}


void ImageView::render() {
    if (mImage.isNull()) {
        return;
    }
    const double ratio = mRatio->value();
    QImage       shown =
        ratio >= 1.0 ? mImage
                     : mImage.scaled(std::max(1, static_cast<int>(std::floor(mImage.width() * ratio))),
                                     std::max(1, static_cast<int>(std::floor(mImage.height() * ratio))),
                                     Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
    if (mOverlayShown && !mOverlay.isEmpty() && !mOverlaySize.isEmpty()) {
        shown = shown.convertToFormat(QImage::Format_RGB32); // a grey image can't take colours
        QPainter painter(&shown);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.scale(static_cast<double>(shown.width()) / mOverlaySize.width(),
                      static_cast<double>(shown.height()) / mOverlaySize.height());
        for (const OverlayLine& line : mOverlay) {
            QPen pen(line.mColor, csOverlayWidth, line.mStyle);
            pen.setCosmetic(true); // the width in pixels of the view
            painter.setPen(pen);
            painter.drawPolyline(line.mPoints);
        }
    }
    mPicture->setPixmap(QPixmap::fromImage(shown));
    mPicture->resize(shown.size());
}

} // namespace deflectometry::gui
