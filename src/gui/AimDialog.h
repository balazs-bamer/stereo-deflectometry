#ifndef DEFLECTOMETRY_GUI_AIM_DIALOG_H
#define DEFLECTOMETRY_GUI_AIM_DIALOG_H

#include "Capture.h"

#include "common/retVal.h"

#include <QDialog>
#include <QString>

#include <cstdint>
#include <memory>

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QMainWindow;
class QWidget;

namespace ito {
class AddInDataIO;
class AddInManager;
}

namespace deflectometry {
class Deflectometry;
}


namespace deflectometry::gui {

class DisplayWindow;
class ImageView;

// Tools/Aim cameras: the camera's image while the display window shows the aiming pattern, to point the camera at each
// of its two positions. The strip on top chooses the position. Real: the configuration's camera, its plugin opened
// with its id and settings and started, captures continuously. Closing the dialog closes it. Simulation: the simulated
// camera renders from the chosen position, whose pan and tilt are on the left. They change the experiment, File/Save
// keeps them. If the display can't show the pattern any more, the dialog shows only why, and Close.
class AimDialog final : public QDialog {
private:
    static constexpr double csTiltLimit = 89.9; // the camera frame needs a direction that isn't vertical

    ito::AddInManager&            mAddInManager;
    deflectometry::Deflectometry& mExperiment;
    QWidget*                      mBody; // the widgets are children of the dialog
    QLabel*                       mError;
    QComboBox*                    mPosition;
    QLabel*                       mStatus;
    ImageView*                    mImageView;
    QDoubleSpinBox*               mPan          = nullptr; // simulation only
    QDoubleSpinBox*               mTilt         = nullptr;
    QLabel*                       mLocation     = nullptr;
    bool                          mPosesChanged = false;
    bool                          mFailed       = false;
    ito::AddInDataIO*             mGrabber      = nullptr; // real only: the camera's plugin instance, started
    std::unique_ptr<Capture>      mCapture;                // from it

public:
    // The display shows the pattern already.
    AimDialog(QWidget* aParent, ito::AddInManager& aAddInManager, deflectometry::Deflectometry& aExperiment);

    // Without a report, the dialog is going. Normally reject() has closed the plugin instance already.
    ~AimDialog() override;

    AimDialog(AimDialog&&) = delete;
    AimDialog(const AimDialog&) = delete;
    void operator=(AimDialog&&) = delete;
    void operator=(const AimDialog&) = delete;

    bool havePosesChanged() const { return mPosesChanged; }

    // The display can't show the pattern any more: closes the camera and shows only aError, and Close. Once.
    void fail(const QString& aError);

    // The Close button, Esc and the window's close button.
    void reject() override;

private:
    QDoubleSpinBox* makeAngleBox(double aLimit, const QString& aToolTip);

    uint32_t getPosition() const;

    void choosePosition();

    // Simulation: the new pan or tilt of the chosen position, at its location.
    void changeDirection();

    // Simulation: renders the chosen position's image. In the GUI thread for now, a worker thread will do it once the
    // simulated camera renders.
    void render();

    // Real: opens the camera's plugin with its id, sets its settings and starts it, then captures continuously. A
    // plugin that can't start is closed again.
    void activate();

    // Stops the capture, then stops and closes the plugin instance.
    void deactivate();

    // deactivate() without a report.
    ito::RetVal release();

    // The capture has stopped already. The report comes after the capture has handed over the error.
    void captureFailed(const ito::RetVal& aError);

    // Shows the state and a warning in the strip, an error also in a message box. Nothing once failed.
    void showResult(const QString& aState, const ito::RetVal& aResult);
};


// Tools/Aim cameras: the display gets the aiming pattern and its window shows it, then the modal dialog shows the
// camera. The display window closes with the dialog. A real display needs its monitor, see findDisplayScreen(). Without
// it, a message box tells why, and neither window opens. If it goes away or changes its resolution while the dialog is
// open, the display window is hidden and the dialog shows only why.
void aimCameras(QMainWindow& aWindow, ito::AddInManager& aAddInManager, deflectometry::Deflectometry& aExperiment,
                std::unique_ptr<DisplayWindow>& aDisplayWindow);

} // namespace deflectometry::gui

#endif // DEFLECTOMETRY_GUI_AIM_DIALOG_H
