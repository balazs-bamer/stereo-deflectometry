#include "DisplayWindow.h"
#include "imageConversion.h"

#include "Display.h"
#include "DisplayReal.h"
#include "../util/log.h"

#include <QGuiApplication>
#include <QKeyEvent>
#include <QList>
#include <QPaintEvent>
#include <QPainter>
#include <QPointF>
#include <QRectF>
#include <QScreen>
#include <QSize>
#include <QSizeF>


namespace deflectometry::gui {

namespace {

QSize getDevicePixels(const QScreen& aScreen) {
    return (QSizeF(aScreen.size()) * aScreen.devicePixelRatio()).toSize();
}

} // namespace


QString describeScreen(const QScreen& aScreen) {
    const QSize   pixels = getDevicePixels(aScreen);
    const QString model  = aScreen.model().isEmpty() ? QString("no model reported") : aScreen.model();
    return QString("%1: %2, %3 x %4 pixels")
        .arg(aScreen.name(), model, QString::number(pixels.width()), QString::number(pixels.height()));
}


QScreen* findDisplayScreen(const deflectometry::DisplayReal& aDisplay, const QScreen* aMainScreen, QString& aError) {
    Log::i(lt::guiI) << "Desired monitor model: " << aDisplay.getMonitorModel();
    Log::i(lt::guiI) << "Desired monitor connector: " << aDisplay.getMonitorConnector();
    const QString model     = QString::fromStdString(aDisplay.getMonitorModel());
    const QString connector = QString::fromStdString(aDisplay.getMonitorConnector());
    const QString wanted =
        connector.isEmpty() ? QString("'%1'").arg(model) : QString("'%1' on %2").arg(model, connector);
    QList<QScreen*> matches;
    QString         connected;
    for (QScreen* const screen : QGuiApplication::screens()) {
        connected += QString("\n    %1").arg(describeScreen(*screen));
        Log::i(lt::guiI) << "found model: " << screen->model().toLatin1().data() << " connector: " << screen->name().toLatin1().data();
        if (screen->model() == model && (connector.isEmpty() || screen->name() == connector)) {
            matches.append(screen);
        }
    }
    const QString list = QString("\n\nThe monitor node of the display in the configuration names its model and "
                                 "connector. The connected monitors, by connector:%1")
                             .arg(connected);
    const QSize resolution(static_cast<int>(aDisplay.getWidth()), static_cast<int>(aDisplay.getHeight()));
    QScreen*    result = nullptr;
    if (matches.isEmpty()) {
        aError = QString("The display's monitor %1 isn't connected, or it is switched off.%2").arg(wanted, list);
    }
    else if (matches.size() > 1) {
        aError = QString("%1 monitors are %2, the connector in the display's monitor node must tell them apart.%3")
                     .arg(QString::number(matches.size()), wanted, list);
    }
    else if (getDevicePixels(*matches.front()) != resolution) {
        aError = QString("The display's monitor %1 doesn't show the display's %2 x %3 pixels. Set its resolution in "
                         "the system's display settings.")
                     .arg(describeScreen(*matches.front()), QString::number(resolution.width()),
                          QString::number(resolution.height()));
    }
    else if (matches.front() == aMainScreen) {
        aError = QString("The main window is on the display's monitor %1, the display window would cover it. Move "
                         "the main window to another monitor.")
                     .arg(describeScreen(*matches.front()));
    }
    else {
        result = matches.front();
        Log::i(lt::guiI) << "using model: " << result->model().toLatin1().data() << " connector: " << result->name().toLatin1().data();
    }
    return result;
}


DisplayWindow::DisplayWindow(bool aSimulation) : mSimulation(aSimulation) {
    setAttribute(Qt::WA_QuitOnClose, false);
    setWindowTitle(aSimulation ? "Display, simulated" : "Display");
    resize(960, 540);
    if (!aSimulation) {
        setWindowFlag(Qt::FramelessWindowHint, true);
        setCursor(Qt::BlankCursor);
    }
}


void DisplayWindow::showContent(const deflectometry::Display& aDisplay, QScreen* aScreen) {
    mImage = toDisplayImage(aDisplay);
    if (mSimulation) {
        show();
    }
    else {
        setScreen(aScreen);
        setGeometry(aScreen->geometry());
        showFullScreen();
    }
    raise();
    update();
}


void DisplayWindow::paintEvent(QPaintEvent* /*aEvent*/) {
    QPainter painter(this);
    painter.fillRect(rect(), Qt::black);
    if (mImage.isNull()) {
        return;
    }
    // In device pixels, so a screen of the display's resolution shows it pixel for pixel, even if Qt scales.
    mImage.setDevicePixelRatio(devicePixelRatioF());
    const QSizeF original = mImage.deviceIndependentSize();
    const QSizeF fitted   = original.scaled(QSizeF(size()), Qt::KeepAspectRatio);
    const QRectF target(QPointF((width() - fitted.width()) / 2.0, (height() - fitted.height()) / 2.0), fitted);
    painter.setRenderHint(QPainter::SmoothPixmapTransform, fitted != original);
    painter.drawImage(target, mImage);
}


void DisplayWindow::keyPressEvent(QKeyEvent* aEvent) {
    if (aEvent->key() == Qt::Key_Escape && isFullScreen()) {
        close();
    }
    else {
        QWidget::keyPressEvent(aEvent);
    }
}

} // namespace deflectometry::gui
