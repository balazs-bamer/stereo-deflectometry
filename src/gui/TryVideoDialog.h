#ifndef DEFLECTOMETRY_GUI_TRY_VIDEO_DIALOG_H
#define DEFLECTOMETRY_GUI_TRY_VIDEO_DIALOG_H

#include "Capture.h"

#include "common/param.h"
#include "common/retVal.h"

#include <QDialog>
#include <QMap>
#include <QObject>
#include <QString>
#include <QVector>

#include <memory>

class QCheckBox;
class QComboBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QWidget;

namespace ito {
class AddInDataIO;
class AddInManager;
}


namespace deflectometry::gui {

class ImageView;
class ParameterForm;

// Tools/Try video: tries the video of an itom grabber plugin. The strip on top chooses the plugin and its camera.
// Below it, the plugin's parameters are on the left and the image on the right, with its size and the capture controls
// under it. At most one plugin instance is active: changing the plugin or the camera closes it and opens the new one,
// closing the dialog closes it. An active plugin is started, and captures on request or continuously.
class TryVideoDialog final : public QDialog {
private:
    static constexpr char csNoPlugin[] = "(none)";

    ito::AddInManager&       mAddInManager;
    QComboBox*               mPluginSelector; // the widgets are children of the dialog
    QLabel*                  mCameraLabel;    // the name of the init parameter the camera field sets
    QLineEdit*               mCameraField;
    QLabel*                  mStatus;
    ParameterForm*           mParameterForm;
    ImageView*               mImageView;
    QCheckBox*               mContinuous;
    QPushButton*             mCaptureButton;
    ito::AddInDataIO*        mGrabber = nullptr; // the active plugin instance, started
    std::unique_ptr<QObject> mConnections;       // context of the connections to it, deleting it drops their calls
    int                      mBits = 8;          // its bpp parameter
    std::unique_ptr<Capture> mCapture;           // from it

public:
    TryVideoDialog(QWidget* aParent, ito::AddInManager& aAddInManager);

    // Without a report, the dialog is going. Normally reject() has closed the instance already.
    ~TryVideoDialog() override;

    TryVideoDialog(TryVideoDialog&&) = delete;
    TryVideoDialog(const TryVideoDialog&) = delete;
    void operator=(TryVideoDialog&&) = delete;
    void operator=(const TryVideoDialog&) = delete;

    // The Close button, Esc and the window's close button.
    void reject() override;

private:
    // The selected plugin's index in itom's list and its init parameters. False for none.
    bool getSelectedPlugin(int& aIndex, QVector<ito::Param>*& aMandatory, QVector<ito::Param>*& aOptional) const;

    // Closes the active plugin, then shows what the new one takes as camera and opens it.
    void choosePlugin();

    // Opens the selected plugin with the camera from the field, the other init parameters at their defaults, and starts
    // it. A plugin that can't start is closed again.
    void activate();

    // Stops the capture, then stops and closes the active plugin instance.
    void deactivate();

    // deactivate() without a report.
    ito::RetVal release();

    // The parameters of the active plugin, after a request and after it has changed one.
    void showParameters(const QMap<QString, ito::Param>& aParameters);

    // A value from the parameter form, checked. The form then shows the plugin's values, so a refused one is reset.
    void setParameter(const ito::ParamBase& aValue, const ito::RetVal& aCheck);

    // Continuous capture has stopped already. The report comes after the capture has handed over the error.
    void captureFailed(const ito::RetVal& aError);

    void updateCaptureControls();

    // Shows the state and a warning in the strip, an error also in a message box.
    void showResult(const QString& aState, const ito::RetVal& aResult);
};

} // namespace deflectometry::gui

#endif // DEFLECTOMETRY_GUI_TRY_VIDEO_DIALOG_H
