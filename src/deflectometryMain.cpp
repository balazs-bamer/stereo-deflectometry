// Stereo deflectometry application: a Qt main window on top of itom's plugin manager.
// No Python: only the itom libraries (AddInManager, DataObject, common, plot) are used.

#include "Camera.h"
#include "Deflectometry.h"
#include "Display.h"
#include "Mirror.h"
#include "PhaseMeasure.h"

#include <yaml-cpp/yaml.h>

// Defines the itom API function table in this translation unit (exactly one per executable).
#define ITOM_IMPORT_API
#include "common/apiFunctionsInc.h"
#undef ITOM_IMPORT_API

#include "AddInManager/addInManager.h"
#include "AddInManager/pluginModel.h"
#include "FigureOrganizer/designerWidgetOrganizer.h"
#include "FigureOrganizer/standaloneGraphApi.h"

#include <QAction>
#include <QApplication>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QHeaderView>
#include <QKeySequence>
#include <QLabel>
#include <QMainWindow>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QSaveFile>
#include <QStandardPaths>
#include <QStatusBar>
#include <QString>
#include <QTextStream>
#include <QTreeView>
#include <QVBoxLayout>

#ifdef __GNUG__
#include <cxxabi.h>
#endif

#include <cstdlib>
#include <exception>
#include <memory>
#include <type_traits>
#include <typeinfo>


// Our classes live in a namespace: X11 (via Qt GUI headers) declares a global ::Display.
static_assert(std::is_abstract_v<deflectometry::Camera>);
static_assert(std::is_abstract_v<deflectometry::Display>);
static_assert(std::is_abstract_v<deflectometry::Mirror>);
static_assert(std::is_abstract_v<deflectometry::PhaseMeasure>);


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


// Help/About: the itom plugins found and the summary of loading them.
void showAboutDialog(QWidget* aParent, ito::AddInManager& aAddInManager, const QString& aLoadSummary) {
    QDialog dialog(aParent);
    dialog.setWindowTitle("About Stereo deflectometry");
    dialog.resize(1000, 650);
    auto* layout = new QVBoxLayout(&dialog);

    auto* pluginView = new QTreeView(&dialog);
    pluginView->setModel(aAddInManager.getPluginModel());
    pluginView->header()->setSectionResizeMode(QHeaderView::ResizeToContents);
    layout->addWidget(pluginView);
    layout->addWidget(new QLabel(aLoadSummary, &dialog));

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, &dialog);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);
    dialog.exec();
}


// The dynamic type of an exception. It often tells more than the message: YAML::TypedBadConversion<bool>
// against "bad conversion".
QString getTypeName(const std::exception& aException) {
    const char* const name = typeid(aException).name();
#ifdef __GNUG__
    int status = -1;
    char* const demangled = abi::__cxa_demangle(name, nullptr, nullptr, &status);
    const QString result = QString::fromLatin1(status == 0 ? demangled : name);
    std::free(demangled);
    return result;
#else
    return QString::fromLatin1(name);
#endif
}


QString describeException(const std::exception& aException) {
    return QString("%1\nException: %2").arg(QString::fromLocal8Bit(aException.what()), getTypeName(aException));
}


// The line of the YAML file an exception points to, with its number. Empty if it has no position.
// yaml-cpp counts lines from 0, its messages from 1.
QString getSourceLine(const QString& aFileName, const YAML::Mark& aMark) {
    QString result;
    QFile file(aFileName);
    if (!aMark.is_null() && aMark.line >= 0 && file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        QTextStream stream(&file);
        for (int i = 0; i < aMark.line && !stream.atEnd(); ++i) {
            stream.readLine();
        }
        if (!stream.atEnd()) {
            result = QString("Line %1: %2").arg(aMark.line + 1).arg(stream.readLine());
        }
    }
    return result;
}


// Builds the deflectometry experiment from a YAML configuration. Returns the error: the exception's message,
// its type and the YAML line it points to. Empty on success. On failure aExperiment stays as it was.
QString loadConfiguration(const QString& aFileName, std::unique_ptr<deflectometry::Deflectometry>& aExperiment) {
    QString error;
    try {
        const YAML::Node root = YAML::LoadFile(QFile::encodeName(aFileName).toStdString());
        aExperiment = std::make_unique<deflectometry::Deflectometry>(root);
    }
    catch (const YAML::Exception& exception) {
        error = describeException(exception);
        const QString line = getSourceLine(aFileName, exception.mark);
        if (!line.isEmpty()) {
            error += "\n" + line;
        }
    }
    catch (const std::exception& exception) {
        error = describeException(exception);
    }
    catch (...) {
        error = "Unknown exception, not derived from std::exception";
    }
    return error;
}


// File/Open: chooses a YAML configuration and builds the deflectometry experiment from it.
void openConfiguration(QMainWindow& aWindow, std::unique_ptr<deflectometry::Deflectometry>& aExperiment) {
    // Like itom's File/Open: starts in the current directory, which follows the last chosen file, and
    // keeps the last filter.
    static QString selectedFilter;
    const QString fileName = QFileDialog::getOpenFileName(
        &aWindow, "Open configuration", QDir::currentPath(), "YAML files (*.yaml *.yml);;All files (*)",
        &selectedFilter);
    if (fileName.isEmpty()) {
        return;
    }
    QDir::setCurrent(QFileInfo(fileName).path());

    const QString error = loadConfiguration(fileName, aExperiment);
    if (error.isEmpty()) {
        aWindow.setWindowTitle(QString("Stereo deflectometry - %1").arg(QFileInfo(fileName).fileName()));
        aWindow.statusBar()->showMessage(QString("Loaded %1").arg(fileName));
    }
    else {
        aWindow.statusBar()->showMessage(QString("Could not load %1").arg(fileName));
        QMessageBox box(QMessageBox::Critical, "Open configuration",
                        QString("Could not create the deflectometry experiment from\n%1\n\n%2").arg(fileName, error),
                        QMessageBox::Ok, &aWindow);
        box.setTextFormat(Qt::PlainText); // the YAML line may look like rich text
        box.exec();
    }
}


// Writes the deflectometry experiment as YAML. Returns the error, empty on success. QSaveFile replaces the file
// only when everything is written, so on failure an existing file stays as it was.
QString writeConfiguration(const QString& aFileName, const deflectometry::Deflectometry& aExperiment) {
    QString error;
    try {
        YAML::Emitter emitter;
        aExperiment.exportTo(emitter);
        if (!emitter.good()) {
            error = QString("YAML emitter: %1").arg(QString::fromStdString(emitter.GetLastError()));
        }
        else {
            QSaveFile file(aFileName);
            const qint64 size = static_cast<qint64>(emitter.size());
            if (!file.open(QIODevice::WriteOnly | QIODevice::Text) || file.write(emitter.c_str(), size) != size ||
                file.write("\n", 1) != 1 || !file.commit()) { // the emitter doesn't end the last line
                error = file.errorString();
            }
        }
    }
    catch (const std::exception& exception) {
        error = describeException(exception);
    }
    catch (...) {
        error = "Unknown exception, not derived from std::exception";
    }
    return error;
}


// File/Save: chooses a file name and writes the deflectometry experiment there.
void saveConfiguration(QMainWindow& aWindow, const deflectometry::Deflectometry& aExperiment) {
    // Like itom's Save As: starts in the current directory, which follows the last chosen file, and keeps the
    // last filter. The dialog asks before overwriting a file.
    static QString selectedFilter;
    const QString fileName = QFileDialog::getSaveFileName(
        &aWindow, "Save configuration", QDir::currentPath(), "YAML files (*.yaml *.yml);;All files (*)",
        &selectedFilter);
    if (fileName.isEmpty()) {
        return;
    }
    QDir::setCurrent(QFileInfo(fileName).path());

    const QString error = writeConfiguration(fileName, aExperiment);
    if (error.isEmpty()) {
        aWindow.setWindowTitle(QString("Stereo deflectometry - %1").arg(QFileInfo(fileName).fileName()));
        aWindow.statusBar()->showMessage(QString("Saved %1").arg(fileName));
    }
    else {
        aWindow.statusBar()->showMessage(QString("Could not save %1").arg(fileName));
        QMessageBox box(QMessageBox::Critical, "Save configuration",
                        QString("Could not write the deflectometry experiment to\n%1\n\n%2").arg(fileName, error),
                        QMessageBox::Ok, &aWindow);
        box.setTextFormat(Qt::PlainText);
        box.exec();
    }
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
    const QString loadSummary =
        describeLoadResult(*addInManager, loadResult, *graphApi.getDesignerWidgetOrganizer());

    // Created by File/Open.
    std::unique_ptr<deflectometry::Deflectometry> experiment;

    // Main menu. Run, Tools and View are still empty.
    QMenu* fileMenu = window.menuBar()->addMenu("&File");
    QAction* openAction = fileMenu->addAction("&Open...");
    openAction->setShortcut(QKeySequence::Open);
    QAction* saveAction = fileMenu->addAction("&Save...");
    saveAction->setShortcut(QKeySequence::Save);
    saveAction->setEnabled(false); // until File/Open has created an experiment
    QObject::connect(openAction, &QAction::triggered, &window, [&window, &experiment, saveAction]() {
        openConfiguration(window, experiment);
        saveAction->setEnabled(experiment != nullptr);
    });
    QObject::connect(saveAction, &QAction::triggered, &window, [&window, &experiment]() {
        if (experiment) {
            saveConfiguration(window, *experiment);
        }
    });
    fileMenu->addSeparator();
    QAction* quitAction = fileMenu->addAction("&Quit");
    quitAction->setShortcut(QKeySequence::Quit);
    QObject::connect(quitAction, &QAction::triggered, &application, &QApplication::quit);
    window.menuBar()->addMenu("&Run");
    window.menuBar()->addMenu("&Tools");
    window.menuBar()->addMenu("&View");
    QMenu* helpMenu = window.menuBar()->addMenu("&Help");
    QAction* aboutAction = helpMenu->addAction("&About");
    QObject::connect(aboutAction, &QAction::triggered, &window, [&window, addInManager, loadSummary]() {
        showAboutDialog(&window, *addInManager, loadSummary);
    });

    window.statusBar()->showMessage("No configuration loaded, use File/Open");
    window.show();
    const int result = application.exec();

    // The experiment goes first, it may use itom plugins. Then figures showing live images release their
    // cameras, then the plugin instances (and their dock widgets) are closed, all before the main
    // window is destroyed.
    experiment.reset();
    graphApi.closeAllFigures();
    ito::AddInManager::closeInstance();
    return result;
}
