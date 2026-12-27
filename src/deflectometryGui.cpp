// Stereo deflectometry application: a Qt main window on top of itom's plugin manager.
// No Python: only the itom libraries (AddInManager, DataObject, common, plot) are used.
// The windows, dialogs and their helpers are in gui/.

#include "Camera.h"
#include "Deflectometry.h"
#include "Display.h"
#include "Mirror.h"
#include "PhaseMeasure.h"
#include "util/log.h"

// Defines the itom API function table in this translation unit (exactly one per executable). Before any other itom
// header, the gui headers include them too: the first inclusion of apiFunctionsInc.h decides.
#define ITOM_IMPORT_API
#include "common/apiFunctionsInc.h"
#undef ITOM_IMPORT_API

#include "gui/AimDialog.h"
#include "gui/DisplayWindow.h"
#include "gui/Runner.h"
#include "gui/TryVideoDialog.h"
#include "gui/aboutDialog.h"
#include "gui/configurationFile.h"
#include "gui/itomPlugin.h"

#include "AddInManager/addInManager.h"
#include "FigureOrganizer/designerWidgetOrganizer.h"
#include "FigureOrganizer/standaloneGraphApi.h"

#include <QAction>
#include <QApplication>
#include <QDir>
#include <QIcon>
#include <QKeySequence>
#include <QMainWindow>
#include <QMenu>
#include <QMenuBar>
#include <QScreen>
#include <QSize>
#include <QStandardPaths>
#include <QStatusBar>
#include <QString>

#include <memory>
#include <type_traits>


// Our classes live in a namespace: X11 (via Qt GUI headers) declares a global ::Display.
static_assert(std::is_abstract_v<deflectometry::Camera>);
static_assert(std::is_abstract_v<deflectometry::Display>);
static_assert(std::is_abstract_v<deflectometry::Mirror>);
static_assert(std::is_abstract_v<deflectometry::PhaseMeasure>);


int main(int aArgc, char* aArgv[]) {
    initLog("deflectometryGui.log");
    Log::i(lt::sysI) << "deflectometryGui";

    using namespace deflectometry::gui;

    QApplication application(aArgc, aArgv);
    QApplication::setApplicationName("Deflectometry");
    // Every window's icon: the logo, see gui/icons/makeLogo.py. The window manager picks the size it shows.
    QIcon icon;
    for(const int size : {16, 24, 32, 48, 64, 128, 256}) {
        icon.addFile(QString(":/icons/logo-%1.png").arg(size), QSize(size, size));
    }
    QApplication::setWindowIcon(icon);

    QMainWindow window;
    window.setWindowTitle("Stereo deflectometry");
    window.resize(1000, 650);
    // Centred on the primary screen. The frame is unknown before the window is shown, so this centres the window
    // without it, a few pixels off.
    if(const QScreen* screen = QGuiApplication::primaryScreen()) {
        window.move(screen->availableGeometry().center() - window.rect().center());
    }
    else {} // nothing to do

    // itom settings: plugin parameters, plot settings, user colour maps.
    const QString settingsDir = QStandardPaths::writableLocation(QStandardPaths::AppConfigLocation);
    QDir().mkpath(settingsDir);
    const QString settingsFile = QDir(settingsDir).filePath("itom.ini");

    // Plugin dock widgets (camera toolboxes etc.) are docked into the main window passed here.
    // The plugins reach the plots and colour palettes through the graph API table.
    ito::AddInManager* addInManager = ito::AddInManager::createInstance(
        settingsFile, ito::StandaloneGraphApi::getApiFunctionsGraph(), &window, nullptr);
    ito::ITOM_API_FUNCS = addInManager->getItomApiFuncsPtr();
    addInManager->setTimeOuts(csPluginInitTimeout, csPluginTimeout);

    // Loads the plot plugins and colour palettes, before the plugins that may use them.
    ito::RetVal graphApiResult;
    ito::StandaloneGraphApi graphApi(graphApiResult, settingsFile, DEFLECTOMETRY_ITOM_DESIGNER_DIR,
                                     ito::ITOM_API_FUNCS, &window);

    ito::RetVal loadResult = addInManager->scanAddInDir(DEFLECTOMETRY_ITOM_PLUGIN_DIR);
    loadResult += graphApiResult;
    const QString loadSummary =
        describeLoadResult(*addInManager, loadResult, *graphApi.getDesignerWidgetOrganizer());

    // Created by File/Open.
    std::unique_ptr<deflectometry::Deflectometry> experiment;
    // The display taking part in the optical system, created by Tools/Aim cameras.
    std::unique_ptr<DisplayWindow> displayWindow;

    // Main menu. View is still empty.
    QMenu* fileMenu = window.menuBar()->addMenu("&File");
    QAction* openAction = fileMenu->addAction("&Open...");
    openAction->setShortcut(QKeySequence::Open);
    QAction* saveAction = fileMenu->addAction("&Save...");
    saveAction->setShortcut(QKeySequence::Save);
    fileMenu->addSeparator();
    QAction* quitAction = fileMenu->addAction("&Quit");
    quitAction->setShortcut(QKeySequence::Quit);
    QObject::connect(quitAction, &QAction::triggered, &application, &QApplication::quit);
    QMenu* runMenu = window.menuBar()->addMenu("&Run");
    QAction* startAction = runMenu->addAction("&Start");
    startAction->setShortcut(Qt::Key_F5);
    QAction* cancelAction = runMenu->addAction("&Cancel");
    cancelAction->setShortcut(Qt::SHIFT | Qt::Key_F5);
    QMenu* toolsMenu = window.menuBar()->addMenu("&Tools");
    QAction* tryVideoAction = toolsMenu->addAction("Try &video...");
    QAction* aimAction = toolsMenu->addAction("&Aim cameras...");

    // Save, Start and Aim cameras need an experiment, from File/Open. The GUI thread must not touch the experiment
    // while it runs.
    const auto updateActions = [&experiment, openAction, saveAction, startAction, cancelAction,
                                aimAction](bool aRunning) {
        openAction->setEnabled(!aRunning);
        saveAction->setEnabled(experiment != nullptr && !aRunning);
        startAction->setEnabled(experiment != nullptr && !aRunning);
        cancelAction->setEnabled(aRunning);
        aimAction->setEnabled(experiment != nullptr && !aRunning);
    };
    updateActions(false);
    Runner runner(window, *cancelAction, updateActions);

    QObject::connect(openAction, &QAction::triggered, &window, [&window, &experiment, &displayWindow, updateActions]() {
        const deflectometry::Deflectometry* const previous = experiment.get();
        openConfiguration(window, experiment);
        if (experiment.get() != previous) {
            displayWindow.reset(); // it shows the previous experiment's display
        }
        updateActions(false);
    });
    QObject::connect(saveAction, &QAction::triggered, &window, [&window, &experiment]() {
        if (experiment) {
            saveConfiguration(window, *experiment);
        }
    });
    QObject::connect(startAction, &QAction::triggered, &window, [&experiment, &runner]() {
        if (experiment) {
            runner.start(*experiment);
        }
    });
    QObject::connect(cancelAction, &QAction::triggered, &window, [&runner]() { runner.cancel(); });
    QObject::connect(tryVideoAction, &QAction::triggered, &window, [&window, addInManager]() {
        TryVideoDialog dialog(&window, *addInManager);
        dialog.exec();
    });
    QObject::connect(aimAction, &QAction::triggered, &window, [&window, &experiment, &displayWindow, addInManager]() {
        if (experiment) {
            aimCameras(window, *addInManager, *experiment, displayWindow);
        }
    });
    window.menuBar()->addMenu("&View");
    QMenu* helpMenu = window.menuBar()->addMenu("&Help");
    QAction* aboutAction = helpMenu->addAction("&About");
    QObject::connect(aboutAction, &QAction::triggered, &window, [&window, addInManager, loadSummary]() {
        showAboutDialog(&window, *addInManager, loadSummary);
    });

    window.statusBar()->showMessage("No configuration loaded, use File/Open");
    window.show();
    const int result = application.exec();

    // A run still going is cancelled and waited for. The display window and the experiment go next, the latter may use
    // itom plugins. Then figures showing live images release their cameras, then the plugin instances (and their dock
    // widgets) are closed, all before the main window is destroyed.
    runner.stop();
    displayWindow.reset();
    experiment.reset();
    graphApi.closeAllFigures();
    ito::AddInManager::closeInstance();
    doneLog();
    return result;
}
