// Stereo deflectometry application: a Qt main window on top of itom's plugin manager.
// No Python: only the itom libraries (AddInManager, DataObject, common) are used.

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

#include <QApplication>
#include <QHeaderView>
#include <QMainWindow>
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

QString describeLoadResult(ito::AddInManager& aAddInManager, const ito::RetVal& aScanResult) {
    int errors = 0;
    for (const ito::PluginLoadStatus& status : aAddInManager.getPluginLoadStatus()) {
        for (const auto& message : status.messages) {
            if (message.first & ito::plsfError) {
                ++errors;
            }
        }
    }

    QString text = QString("%1 plugins loaded, %2 load errors")
        .arg(aAddInManager.getTotalNumAddIns())
        .arg(errors);
    if (aScanResult.containsError()) {
        text += QString(" (%1)").arg(QString::fromLatin1(aScanResult.errorMessage()));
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

    // Plugin dock widgets (camera toolboxes etc.) are docked into the main window passed here.
    ito::AddInManager* addInManager =
        ito::AddInManager::createInstance(QString(), nullptr, &window, nullptr);
    ito::ITOM_API_FUNCS = addInManager->getItomApiFuncsPtr();
    addInManager->setTimeOuts(30000, 5000);

    const ito::RetVal scanResult = addInManager->scanAddInDir(DEFLECTOMETRY_ITOM_PLUGIN_DIR);

    // The model is filled by now, so the view reads its complete state.
    auto* pluginView = new QTreeView(&window);
    pluginView->setModel(addInManager->getPluginModel());
    pluginView->header()->setSectionResizeMode(QHeaderView::ResizeToContents);
    window.setCentralWidget(pluginView);
    window.statusBar()->showMessage(describeLoadResult(*addInManager, scanResult));

    window.show();
    const int result = application.exec();

    // Closes the plugin instances (and their dock widgets) before the main window is destroyed.
    ito::AddInManager::closeInstance();
    return result;
}
