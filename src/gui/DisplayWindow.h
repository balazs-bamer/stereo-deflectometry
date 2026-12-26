#ifndef DEFLECTOMETRY_GUI_DISPLAY_WINDOW_H
#define DEFLECTOMETRY_GUI_DISPLAY_WINDOW_H

#include <QImage>
#include <QString>
#include <QWidget>

class QKeyEvent;
class QPaintEvent;
class QScreen;

namespace deflectometry {
class Display;
class DisplayReal;
}


namespace deflectometry::gui {

// A screen for messages: its connector, model and size, e.g. "DP-5: Philips FTV, 1920 x 1080 pixels".
QString describeScreen(const QScreen& aScreen);

// The screen of the real display: the one monitor matching the display's monitor node, its model and, if given, its
// connector. Qt lists only the monitors that are connected and switched on, but a monitor in standby that stays
// connected can't be told from one that is on. The monitor must show the display's resolution in device pixels, and
// not the main window, on aMainScreen, which the full screen display window would cover. Otherwise returns nullptr and
// the reason in aError.
QScreen* findDisplayScreen(const deflectometry::DisplayReal& aDisplay, const QScreen* aMainScreen, QString& aError);


// The display taking part in the optical system, a window that is not modal and doesn't keep the application running.
// Real: frameless and full screen on the display's monitor, pixel for pixel. Esc closes it. Simulation: an ordinary
// window showing what the simulated display shows. The content is fitted into the window, keeping its aspect ratio.
class DisplayWindow final : public QWidget {
private:
    bool   mSimulation;
    QImage mImage;

public:
    explicit DisplayWindow(bool aSimulation);

    DisplayWindow(DisplayWindow&&) = delete;
    DisplayWindow(const DisplayWindow&) = delete;
    void operator=(DisplayWindow&&) = delete;
    void operator=(const DisplayWindow&) = delete;

    bool isSimulation() const { return mSimulation; }

    // Shows the display's content, on top. Real: full screen on aScreen, from findDisplayScreen(). Simulation: aScreen
    // isn't used.
    void showContent(const deflectometry::Display& aDisplay, QScreen* aScreen);

protected:
    void paintEvent(QPaintEvent* aEvent) override;

    void keyPressEvent(QKeyEvent* aEvent) override;
};

} // namespace deflectometry::gui

#endif // DEFLECTOMETRY_GUI_DISPLAY_WINDOW_H
