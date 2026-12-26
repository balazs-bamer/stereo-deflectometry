#include "AimDialog.h"
#include "DisplayWindow.h"
#include "ImageView.h"
#include "exceptionText.h"
#include "imageConversion.h"
#include "itomPlugin.h"

#include "util/aimingPattern.h"
#include "CameraReal.h"
#include "util/CoordinateTransform.h"
#include "Deflectometry.h"
#include "Display.h"
#include "DisplayReal.h"

#include "AddInManager/addInManager.h"

#include <opencv2/core/mat.hpp>

#include <QApplication>
#include <QByteArray>
#include <QComboBox>
#include <QCursor>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGuiApplication>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QMetaObject>
#include <QPushButton>
#include <QScreen>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSplitter>
#include <QStatusBar>
#include <QVBoxLayout>
#include <QWidget>

#include <algorithm>
#include <cmath>
#include <exception>
#include <numbers>


namespace deflectometry::gui {

namespace {

// Pan and tilt of a viewing direction in world coordinates, in degrees. Pan turns right about the vertical, 0 looks
// straight at the screen. Tilt looks down from horizontal. The world's y points down, its z into the screen.
void getPanTilt(const Eigen::Vector3d& aDirection, double& aPan, double& aTilt) {
    constexpr double cDegrees = 180.0 / std::numbers::pi;
    aPan  = std::atan2(aDirection.x(), aDirection.z()) * cDegrees;
    aTilt = std::atan2(aDirection.y(), std::hypot(aDirection.x(), aDirection.z())) * cDegrees;
}


Eigen::Vector3d getDirection(double aPan, double aTilt) {
    constexpr double cRadians = std::numbers::pi / 180.0;
    const double     pan      = aPan * cRadians;
    const double     tilt     = aTilt * cRadians;
    return Eigen::Vector3d(std::cos(tilt) * std::sin(pan), std::sin(tilt), std::cos(tilt) * std::cos(pan));
}

} // namespace


AimDialog::AimDialog(QWidget* aParent, ito::AddInManager& aAddInManager, deflectometry::Deflectometry& aExperiment)
    : QDialog(aParent)
    , mAddInManager(aAddInManager)
    , mExperiment(aExperiment)
    , mBody(new QWidget(this))
    , mError(new QLabel(this))
    , mPosition(new QComboBox(mBody))
    , mStatus(new QLabel(mBody))
    , mImageView(new ImageView(mBody)) {
    setWindowTitle("Aim cameras");
    resize(1200, 800);

    for (uint32_t i = 0; i < deflectometry::gsCameraPositionCount; ++i) {
        mPosition->addItem(QString::number(i + 1));
    }
    mStatus->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred); // a long message must not widen the strip
    auto* strip = new QHBoxLayout;
    strip->addWidget(new QLabel("Camera position", mBody));
    strip->addWidget(mPosition);
    strip->addSpacing(20);
    strip->addWidget(mStatus, 1);

    auto* controls = new QHBoxLayout;
    controls->addWidget(new QLabel("Ratio", mBody));
    controls->addWidget(mImageView->getRatio());
    controls->addWidget(mImageView->getSize());
    controls->addStretch(1);
    auto* imagePanel  = new QWidget(mBody);
    auto* imageLayout = new QVBoxLayout(imagePanel);
    imageLayout->setContentsMargins(0, 0, 0, 0);
    imageLayout->addWidget(mImageView, 1);
    imageLayout->addLayout(controls);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, this);
    buttons->button(QDialogButtonBox::Close)->setAutoDefault(false); // Enter in a field must not close
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);

    mError->setWordWrap(true);
    mError->setTextFormat(Qt::PlainText);
    mError->setTextInteractionFlags(Qt::TextSelectableByMouse); // the model and connector may be copied
    mError->setAlignment(Qt::AlignLeft | Qt::AlignTop);
    mError->hide();

    auto* layout = new QVBoxLayout(mBody);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->addLayout(strip);
    if (mExperiment.isSimulation()) {
        mPan  = makeAngleBox(180.0, "Turns right about the vertical, 0 looks straight at the screen");
        mTilt = makeAngleBox(csTiltLimit, "Looks down from horizontal");
        mPan->setWrapping(true);
        mLocation = new QLabel(mBody);
        mLocation->setToolTip("The entrance pupil centre in world coordinates");
        auto* pose = new QWidget(mBody);
        auto* form = new QFormLayout(pose);
        form->addRow("Pan, degrees", mPan);
        form->addRow("Tilt, degrees", mTilt);
        form->addRow("Location, mm", mLocation);
        auto* region = new QSplitter(Qt::Horizontal, mBody);
        region->addWidget(pose);
        region->addWidget(imagePanel);
        region->setStretchFactor(1, 1); // the image gets the extra space
        region->setSizes({300, 900});
        layout->addWidget(region, 1);
        connect(mPan, &QDoubleSpinBox::valueChanged, this, [this]() { changeDirection(); });
        connect(mTilt, &QDoubleSpinBox::valueChanged, this, [this]() { changeDirection(); });
    }
    else {
        layout->addWidget(imagePanel, 1);
    }
    auto* outer = new QVBoxLayout(this);
    outer->addWidget(mBody, 1);
    outer->addWidget(mError, 1);
    outer->addWidget(buttons);

    connect(mPosition, &QComboBox::currentIndexChanged, this, [this]() { choosePosition(); });
    if (mExperiment.isSimulation()) {
        choosePosition();
    }
    else {
        activate();
    }
}


AimDialog::~AimDialog() {
    release();
}


void AimDialog::fail(const QString& aError) {
    if (mFailed) {
        return;
    }
    deactivate();
    mFailed = true;
    mBody->hide();
    mError->setText(aError);
    mError->show();
}


void AimDialog::reject() {
    deactivate();
    QDialog::reject();
}


QDoubleSpinBox* AimDialog::makeAngleBox(double aLimit, const QString& aToolTip) {
    auto* box = new QDoubleSpinBox(this);
    box->setDecimals(3);
    box->setRange(-aLimit, aLimit);
    box->setSingleStep(0.1);
    box->setKeyboardTracking(false); // a number being typed is no direction yet
    box->setToolTip(aToolTip);
    return box;
}


uint32_t AimDialog::getPosition() const {
    return static_cast<uint32_t>(std::max(0, mPosition->currentIndex()));
}


void AimDialog::choosePosition() {
    if (!mExperiment.isSimulation()) {
        if (mGrabber != nullptr) {
            showResult(QString("Aim the camera at position %1").arg(getPosition() + 1), ito::retOk);
        }
        return;
    }
    const deflectometry::CoordinateTransform& position  = mExperiment.getCameraPosition(getPosition());
    const Eigen::Vector3d                     location  = position.getForwardLocation();
    double                                    pan       = 0.0;
    double                                    tilt      = 0.0;
    getPanTilt(position.getForwardOpticalAxis(), pan, tilt);
    {
        const QSignalBlocker panBlocker(mPan);
        const QSignalBlocker tiltBlocker(mTilt);
        mPan->setValue(pan);
        mTilt->setValue(tilt);
    }
    mLocation->setText(QString("%1, %2, %3")
                           .arg(location.x(), 0, 'f', 1)
                           .arg(location.y(), 0, 'f', 1)
                           .arg(location.z(), 0, 'f', 1));
    render();
}


void AimDialog::changeDirection() {
    const uint32_t        index    = getPosition();
    const Eigen::Vector3d location = mExperiment.getCameraPosition(index).getForwardLocation();
    mExperiment.setCameraPosition(index, deflectometry::CoordinateTransform(
                                             location, getDirection(mPan->value(), mTilt->value())));
    mPosesChanged = true;
    render();
}


void AimDialog::render() {
    cv::Mat image;
    try {
        image = mExperiment.captureSimulated(getPosition());
    }
    catch (const std::exception& exception) {
        mImageView->clear();
        const QByteArray message = describeException(exception).toLatin1();
        showResult("Rendering failed", ito::RetVal(ito::retError, 0, message.constData()));
        return;
    }
    const QImage shown = toQImage(image, static_cast<int>(mExperiment.getCamera().getBitDepth()));
    if (shown.isNull()) {
        mImageView->clear();
        showResult(image.empty() ? "The simulated camera can't render images yet"
                                 : "This image type can't be shown",
                   ito::retOk);
    }
    else {
        mImageView->setImage(shown);
        showResult(QString("Position %1 rendered").arg(getPosition() + 1), ito::retOk);
    }
}


void AimDialog::activate() {
    const auto&       camera = dynamic_cast<const deflectometry::CameraReal&>(mExperiment.getCamera());
    const QString     name   = QString::fromStdString(camera.getPlugin());
    QApplication::setOverrideCursor(QCursor(Qt::WaitCursor));
    ito::AddInDataIO* grabber = nullptr;
    ito::RetVal       result  = openGrabber(mAddInManager, name, QString::fromStdString(camera.getId()), grabber);
    if (!result.containsError()) {
        result += applySettings(*grabber, camera.getSettings());
        if (!result.containsError()) {
            result += callPlugin(*grabber, "startDevice");
        }
        if (result.containsError()) {
            mAddInManager.closeAddIn(grabber, nullptr); // a failure here would hide why it didn't start
        }
        else {
            mGrabber = grabber;
            mCapture = std::make_unique<Capture>(
                *mGrabber, true, [this](const QImage& aImage) { mImageView->setImage(aImage); },
                [this](const ito::RetVal& aError) { captureFailed(aError); });
            mCapture->setBits(getBits(*mGrabber));
        }
    }
    QApplication::restoreOverrideCursor();
    showResult(result.containsError() ? QString("%1 not active").arg(name)
                                      : QString("%1 active, aim the camera at position %2")
                                            .arg(name)
                                            .arg(getPosition() + 1),
               result);
}


void AimDialog::deactivate() {
    if (mGrabber == nullptr) {
        return;
    }
    const QString     name   = mGrabber->getBasePlugin()->objectName();
    const ito::RetVal result = release();
    if (result.containsError()) {
        showResult(QString("Closing %1 failed").arg(name), result);
    }
}


ito::RetVal AimDialog::release() {
    if (mGrabber == nullptr) {
        return ito::retOk;
    }
    QApplication::setOverrideCursor(QCursor(Qt::WaitCursor));
    mCapture.reset(); // waits for an image being acquired
    ito::RetVal result = callPlugin(*mGrabber, "stopDevice");
    result += mAddInManager.closeAddIn(mGrabber, nullptr);
    QApplication::restoreOverrideCursor();
    mGrabber = nullptr; // after a failure itom keeps it, in an undefined state
    mImageView->clear();
    return result;
}


void AimDialog::captureFailed(const ito::RetVal& aError) {
    QMetaObject::invokeMethod(this, [this, aError]() { showResult("Capture failed", aError); },
                              Qt::QueuedConnection);
}


void AimDialog::showResult(const QString& aState, const ito::RetVal& aResult) {
    if (mFailed) {
        return;
    }
    QString text = aState;
    if (aResult.containsWarningOrError() && aResult.hasErrorMessage()) {
        text += QString(": %1").arg(QString::fromLatin1(aResult.errorMessage()));
    }
    mStatus->setText(text);
    mStatus->setToolTip(text);
    if (aResult.containsError()) {
        QMessageBox box(QMessageBox::Critical, windowTitle(), text, QMessageBox::Ok, this);
        box.setTextFormat(Qt::PlainText);
        box.exec();
    }
}


void aimCameras(QMainWindow& aWindow, ito::AddInManager& aAddInManager, deflectometry::Deflectometry& aExperiment,
                std::unique_ptr<DisplayWindow>& aDisplayWindow) {
    deflectometry::Display& display = aExperiment.getDisplay();
    try {
        display.setContent(deflectometry::renderAimingPattern(display));
    }
    catch (const std::exception& exception) {
        QMessageBox box(QMessageBox::Critical, "Aim cameras",
                        QString("Could not render the aiming pattern\n\n%1").arg(describeException(exception)),
                        QMessageBox::Ok, &aWindow);
        box.setTextFormat(Qt::PlainText);
        box.exec();
        return;
    }
    const auto* const real   = dynamic_cast<const deflectometry::DisplayReal*>(&display);
    QScreen*          screen = nullptr;
    QString           error;
    if (real != nullptr) {
        screen = findDisplayScreen(*real, aWindow.screen(), error);
    }
    if (!error.isEmpty()) {
        QMessageBox box(QMessageBox::Critical, "Aim cameras",
                        QString("Could not show the aiming pattern\n\n%1").arg(error), QMessageBox::Ok, &aWindow);
        box.setTextFormat(Qt::PlainText);
        box.setTextInteractionFlags(Qt::TextSelectableByMouse); // the model and connector may be copied
        box.exec();
        return;
    }
    if (aDisplayWindow == nullptr || aDisplayWindow->isSimulation() != aExperiment.isSimulation()) {
        aDisplayWindow = std::make_unique<DisplayWindow>(aExperiment.isSimulation());
    }
    aDisplayWindow->showContent(display, screen);
    AimDialog dialog(&aWindow, aAddInManager, aExperiment);
    dialog.setWindowModality(Qt::WindowModal); // the display window stays usable
    if (screen != nullptr) {
        // Before Qt moves the display window to another screen.
        const QString described = describeScreen(*screen);
        QObject::connect(qApp, &QGuiApplication::screenRemoved, &dialog,
                         [&dialog, &aDisplayWindow, screen, described](QScreen* aRemoved) {
                             if (aRemoved == screen) {
                                 aDisplayWindow->hide();
                                 dialog.fail(QString("The display's monitor %1 has been disconnected or switched off.")
                                                 .arg(described));
                             }
                         });
        // Disconnected when the screen goes.
        QObject::connect(screen, &QScreen::geometryChanged, &dialog,
                         [&dialog, &aDisplayWindow, &aWindow, real]() {
                             QString changed;
                             findDisplayScreen(*real, aWindow.screen(), changed);
                             if (!changed.isEmpty()) {
                                 aDisplayWindow->hide();
                                 dialog.fail(changed);
                             }
                         });
    }
    dialog.exec();
    aDisplayWindow->close();
    if (dialog.havePosesChanged()) {
        aWindow.statusBar()->showMessage("Camera positions changed, File/Save keeps them");
    }
}

} // namespace deflectometry::gui
