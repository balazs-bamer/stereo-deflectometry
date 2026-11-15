// Stereo deflectometry application: a Qt main window on top of itom's plugin manager.
// No Python: only the itom libraries (AddInManager, DataObject, common, plot) are used.

#include "Camera.h"
#include "Display.h"
#include "Mirror.h"
#include "PhaseMeasure.h"
#include "Ray.h"
#include "ThbFit.h"

// Defines the itom API function table in this translation unit (exactly one per executable).
#define ITOM_IMPORT_API
#include "common/apiFunctionsInc.h"
#undef ITOM_IMPORT_API

#include "AddInManager/addInManager.h"
#include "AddInManager/pluginModel.h"
#include "FigureOrganizer/designerWidgetOrganizer.h"
#include "FigureOrganizer/standaloneGraphApi.h"

#include <QApplication>
#include <QDir>
#include <QHeaderView>
#include <QMainWindow>
#include <QStandardPaths>
#include <QStatusBar>
#include <QString>
#include <QTreeView>

#include <type_traits>


// Our classes live in a namespace: X11 (via Qt GUI headers) declares a global ::Display.
static_assert(std::is_abstract_v<deflectometry::Camera>);
static_assert(std::is_abstract_v<deflectometry::Display>);
static_assert(std::is_abstract_v<deflectometry::Mirror>);
static_assert(std::is_abstract_v<deflectometry::PhaseMeasure>);
static_assert(std::is_abstract_v<deflectometry::ThbFit>);


namespace {

int countLoadErrors(const QList<ito::PluginLoadStatus>& aStatuses) {
    int errors = 0;
    for (const ito::PluginLoadStatus& status : aStatuses) {
        for (const auto& message : status.messages) {
            if (message.first & ito::plsfError) {
                ++errors;
            }
        }
    }
    return errors;
}


QString describeLoadResult(ito::AddInManager& aAddInManager, const ito::RetVal& aLoadResult,
                           ito::DesignerWidgetOrganizer& aPlotPlugins) {
    const int errors = countLoadErrors(aAddInManager.getPluginLoadStatus()) +
                       countLoadErrors(aPlotPlugins.getPluginLoadStatus());
    QString text = QString("%1 plugins and %2 plot plugins loaded, %3 load errors")
        .arg(aAddInManager.getTotalNumAddIns())
        .arg(aPlotPlugins.getPossibleFigureClasses(0, 0, 0).size()) // all of them
        .arg(errors);
    if (aLoadResult.containsError()) {
        text += QString(" (%1)").arg(QString::fromLatin1(aLoadResult.errorMessage()));
    }
    return text;
}

} // namespace


int main(int aArgc, char* aArgv[]) {
    QApplication application(aArgc, aArgv);
    QApplication::setApplicationName("Deflectometry");

    QMainWindow window;
    window.setWindowTitle("Stereo deflectometry");
    window.resize(1000, 650);

    // itom settings: plugin parameters, plot settings, user colour maps.
    const QString settingsDir = QStandardPaths::writableLocation(QStandardPaths::AppConfigLocation);
    QDir().mkpath(settingsDir);
    const QString settingsFile = QDir(settingsDir).filePath("itom.ini");

    // Plugin dock widgets (camera toolboxes etc.) are docked into the main window passed here.
    // The plugins reach the plots and colour palettes through the graph API table.
    ito::AddInManager* addInManager = ito::AddInManager::createInstance(
        settingsFile, ito::StandaloneGraphApi::getApiFunctionsGraph(), &window, nullptr);
    ito::ITOM_API_FUNCS = addInManager->getItomApiFuncsPtr();
    addInManager->setTimeOuts(30000, 5000);

    // Loads the plot plugins and colour palettes, before the plugins that may use them.
    ito::RetVal graphApiResult;
    ito::StandaloneGraphApi graphApi(graphApiResult, settingsFile, DEFLECTOMETRY_ITOM_DESIGNER_DIR,
                                     ito::ITOM_API_FUNCS, &window);

    ito::RetVal loadResult = addInManager->scanAddInDir(DEFLECTOMETRY_ITOM_PLUGIN_DIR);
    loadResult += graphApiResult;

    // The model is filled by now, so the view reads its complete state.
    auto* pluginView = new QTreeView(&window);
    pluginView->setModel(addInManager->getPluginModel());
    pluginView->header()->setSectionResizeMode(QHeaderView::ResizeToContents);
    window.setCentralWidget(pluginView);
    window.statusBar()->showMessage(
        describeLoadResult(*addInManager, loadResult, *graphApi.getDesignerWidgetOrganizer()));

    window.show();
    const int result = application.exec();

    // Figures showing live images release their cameras first, then the plugin instances (and
    // their dock widgets) are closed, all before the main window is destroyed.
    graphApi.closeAllFigures();
    ito::AddInManager::closeInstance();
    return result;
}
