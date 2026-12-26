#include "TryVideoDialog.h"
#include "ImageView.h"
#include "ParameterForm.h"
#include "itomPlugin.h"

#include "AddInManager/addInManager.h"
#include "common/addInInterface.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QCursor>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QMetaObject>
#include <QPushButton>
#include <QSharedPointer>
#include <QSizePolicy>
#include <QSplitter>
#include <QVBoxLayout>
#include <QWidget>

#include <utility>


namespace deflectometry::gui {

TryVideoDialog::TryVideoDialog(QWidget* aParent, ito::AddInManager& aAddInManager)
    : QDialog(aParent)
    , mAddInManager(aAddInManager)
    , mPluginSelector(new QComboBox(this))
    , mCameraLabel(new QLabel(this))
    , mCameraField(new QLineEdit(this))
    , mStatus(new QLabel(this))
    , mParameterForm(new ParameterForm(
          this, [this](const ito::ParamBase& aValue, const ito::RetVal& aCheck) { setParameter(aValue, aCheck); }))
    , mImageView(new ImageView(this))
    , mContinuous(new QCheckBox("Continuous", this))
    , mCaptureButton(new QPushButton("Capture", this)) {
    setWindowTitle("Try video");
    resize(1200, 800);

    // The grabber plugins itom has loaded, in its order. The first entry activates none.
    mPluginSelector->addItem(csNoPlugin);
    for (QObject* object : *mAddInManager.getDataIOList()) {
        const auto* const plugin = qobject_cast<ito::AddInInterfaceBase*>(object);
        if (plugin != nullptr && (plugin->getType() & ito::typeGrabber)) {
            mPluginSelector->addItem(object->objectName());
            mPluginSelector->setItemData(mPluginSelector->count() - 1, plugin->getDescription(), Qt::ToolTipRole);
        }
    }
    mStatus->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred); // a long message must not widen the strip

    auto* strip = new QHBoxLayout;
    strip->addWidget(new QLabel("Plugin", this));
    strip->addWidget(mPluginSelector);
    strip->addSpacing(20);
    strip->addWidget(mCameraLabel);
    strip->addWidget(mCameraField, 1);
    strip->addSpacing(20);
    strip->addWidget(mStatus, 2);

    mContinuous->setToolTip("Capture continuously, or a still image by the Capture button");
    mCaptureButton->setToolTip("Capture a still image");
    mCaptureButton->setAutoDefault(false); // Enter in a text field must not capture
    auto* controls = new QHBoxLayout;
    controls->addWidget(new QLabel("Ratio", this));
    controls->addWidget(mImageView->getRatio());
    controls->addWidget(mImageView->getSize());
    controls->addSpacing(20);
    controls->addWidget(mContinuous);
    controls->addWidget(mCaptureButton);
    controls->addStretch(1);

    auto* imagePanel  = new QWidget(this);
    auto* imageLayout = new QVBoxLayout(imagePanel);
    imageLayout->setContentsMargins(0, 0, 0, 0);
    imageLayout->addWidget(mImageView, 1);
    imageLayout->addLayout(controls);

    auto* videoRegion = new QSplitter(Qt::Horizontal, this);
    videoRegion->addWidget(mParameterForm);
    videoRegion->addWidget(imagePanel);
    videoRegion->setStretchFactor(1, 1); // the image gets the extra space
    videoRegion->setSizes({350, 850});

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, this);
    // Not a default button: Enter in the camera field applies the camera and must not close the dialog.
    buttons->button(QDialogButtonBox::Close)->setAutoDefault(false);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);

    auto* layout = new QVBoxLayout(this);
    layout->addLayout(strip);
    layout->addWidget(videoRegion, 1);
    layout->addWidget(buttons);

    connect(mPluginSelector, &QComboBox::currentIndexChanged, this, [this]() { choosePlugin(); });
    connect(mCameraField, &QLineEdit::returnPressed, this, [this]() {
        deactivate();
        activate();
    });
    connect(mContinuous, &QCheckBox::toggled, this, [this](bool aContinuous) {
        if (mCapture != nullptr) {
            mCapture->setContinuous(aContinuous);
        }
        updateCaptureControls();
    });
    connect(mCaptureButton, &QPushButton::clicked, this, [this]() {
        if (mCapture != nullptr) {
            mCapture->requestStill();
        }
    });
    choosePlugin();
}


TryVideoDialog::~TryVideoDialog() {
    release();
}


void TryVideoDialog::reject() {
    deactivate();
    QDialog::reject();
}


bool TryVideoDialog::getSelectedPlugin(int& aIndex, QVector<ito::Param>*& aMandatory,
                                       QVector<ito::Param>*& aOptional) const {
    aIndex = -1;
    return mPluginSelector->currentIndex() > 0 &&
           !mAddInManager.getInitParams(mPluginSelector->currentText(), ito::typeDataIO, &aIndex, aMandatory,
                                        aOptional).containsError() &&
           aIndex >= 0;
}


void TryVideoDialog::choosePlugin() {
    deactivate();
    int                  index     = -1;
    QVector<ito::Param>* mandatory = nullptr;
    QVector<ito::Param>* optional  = nullptr;
    const ito::Param*    parameter = nullptr;
    if (getSelectedPlugin(index, mandatory, optional)) {
        parameter = getCameraParameter(*mandatory, *optional);
    }
    mCameraLabel->setText(parameter != nullptr ? QString::fromLatin1(parameter->getName()) : QString("Camera"));
    mCameraField->setText(parameter != nullptr ? getValueText(*parameter) : QString());
    mCameraField->setToolTip(parameter != nullptr ? QString::fromLatin1(parameter->getInfo()) : QString());
    mCameraField->setEnabled(parameter != nullptr);
    activate();
}


void TryVideoDialog::activate() {
    int                  index     = -1;
    QVector<ito::Param>* mandatory = nullptr;
    QVector<ito::Param>* optional  = nullptr;
    if (!getSelectedPlugin(index, mandatory, optional)) {
        updateCaptureControls();
        showResult("No plugin active", ito::retOk);
        return;
    }
    const QString name = mPluginSelector->currentText();
    QApplication::setOverrideCursor(QCursor(Qt::WaitCursor));
    ito::AddInDataIO* grabber = nullptr;
    ito::RetVal       result  = openGrabber(mAddInManager, name, mCameraField->text(), grabber);
    if (!result.containsError()) {
        // The plugin emits in its own thread, so the parameters come queued.
        mBits            = 8; // until they come
        auto connections = std::make_unique<QObject>();
        connect(grabber, &ito::AddInBase::parametersChanged, connections.get(),
                [this](const QMap<QString, ito::Param>& aParameters) { showParameters(aParameters); });
        QMetaObject::invokeMethod(grabber, "sendParameterRequest", Qt::QueuedConnection);
        result += callPlugin(*grabber, "startDevice");
        if (result.containsError()) {
            mParameterForm->clear();
            mAddInManager.closeAddIn(grabber, nullptr); // a failure here would hide why it didn't start
        }
        else {
            mGrabber     = grabber;
            mConnections = std::move(connections);
            mCapture     = std::make_unique<Capture>(
                *mGrabber, mContinuous->isChecked(),
                [this](const QImage& aImage) { mImageView->setImage(aImage); },
                [this](const ito::RetVal& aError) { captureFailed(aError); });
            mCapture->setBits(mBits);
        }
    }
    QApplication::restoreOverrideCursor();
    updateCaptureControls();
    showResult(QString(result.containsError() ? "%1 not active" : "%1 active").arg(name), result);
}


void TryVideoDialog::deactivate() {
    if (mGrabber == nullptr) {
        return;
    }
    // The selector may show the next one already.
    const QString     name   = mGrabber->getBasePlugin()->objectName();
    const ito::RetVal result = release();
    if (result.containsError()) {
        showResult(QString("Closing %1 failed").arg(name), result);
    }
}


ito::RetVal TryVideoDialog::release() {
    if (mGrabber == nullptr) {
        return ito::retOk;
    }
    QApplication::setOverrideCursor(QCursor(Qt::WaitCursor));
    mCapture.reset();     // waits for an image being acquired
    mConnections.reset(); // drops the parameters on their way
    ito::RetVal result = callPlugin(*mGrabber, "stopDevice");
    result += mAddInManager.closeAddIn(mGrabber, nullptr);
    QApplication::restoreOverrideCursor();
    mGrabber = nullptr; // after a failure itom keeps it, in an undefined state
    mParameterForm->clear();
    mImageView->clear();
    updateCaptureControls();
    return result;
}


void TryVideoDialog::showParameters(const QMap<QString, ito::Param>& aParameters) {
    mParameterForm->setParameters(aParameters);
    const auto bpp = aParameters.constFind("bpp");
    if (bpp != aParameters.cend() && bpp->getType() == ito::ParamBase::Int) {
        mBits = bpp->getVal<int>();
        if (mCapture != nullptr) {
            mCapture->setBits(mBits);
        }
    }
}


void TryVideoDialog::setParameter(const ito::ParamBase& aValue, const ito::RetVal& aCheck) {
    if (mGrabber == nullptr) {
        return;
    }
    ito::RetVal result = aCheck;
    if (!result.containsError()) {
        const QSharedPointer<ito::ParamBase> value(new ito::ParamBase(aValue));
        QApplication::setOverrideCursor(QCursor(Qt::WaitCursor));
        result += callPlugin(*mGrabber, "setParam", Q_ARG(QSharedPointer<ito::ParamBase>, value));
        QApplication::restoreOverrideCursor();
    }
    const QString name = QString::fromLatin1(aValue.getName());
    showResult(QString(result.containsError() ? "%1 not set" : "%1 set").arg(name), result);
    if (mGrabber != nullptr) {
        QMetaObject::invokeMethod(mGrabber, "sendParameterRequest", Qt::QueuedConnection);
    }
}


void TryVideoDialog::captureFailed(const ito::RetVal& aError) {
    QMetaObject::invokeMethod(
        this,
        [this, aError]() {
            mContinuous->setChecked(false);
            showResult("Capture failed", aError);
        },
        Qt::QueuedConnection);
}


void TryVideoDialog::updateCaptureControls() {
    mContinuous->setEnabled(mCapture != nullptr);
    mCaptureButton->setEnabled(mCapture != nullptr && !mContinuous->isChecked());
}


void TryVideoDialog::showResult(const QString& aState, const ito::RetVal& aResult) {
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

} // namespace deflectometry::gui
