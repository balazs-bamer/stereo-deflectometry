// Stereo deflectometry application: a Qt main window on top of itom's plugin manager.
// No Python: only the itom libraries (AddInManager, DataObject, common, plot) are used.

#include "Camera.h"
#include "Deflectometry.h"
#include "Display.h"
#include "Mirror.h"
#include "PhaseMeasure.h"
#include "Progress.h"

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
#include <QProgressBar>
#include <QSaveFile>
#include <QStandardPaths>
#include <QStatusBar>
#include <QString>
#include <QTextStream>
#include <QThread>
#include <QTimer>
#include <QToolButton>
#include <QTreeView>
#include <QVBoxLayout>

#ifdef __GNUG__
#include <cxxabi.h>
#endif

#include <cstdlib>
#include <exception>
#include <functional>
#include <memory>
#include <type_traits>
#include <typeinfo>
#include <utility>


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


// Runs the experiment in a worker thread and shows its progress in the status bar, with a Cancel button.
// The GUI thread must stay free: the bar and Cancel must respond, and later the worker will drive the display and
// the cameras, which live in the GUI thread, with blocking calls. The GUI thread must not touch the experiment
// while isRunning(), so the caller disables File/Open and File/Save meanwhile, in aOnStateChange.
class Runner final {
private:
    static constexpr int csProgressSteps    = 1000;
    static constexpr int csPollMilliseconds = 100;

    QMainWindow&                                  mWindow;
    std::function<void(bool aRunning)>            mOnStateChange;
    QProgressBar*                                 mProgressBar; // owned by the status bar
    QToolButton*                                  mCancelButton;
    QTimer                                        mTimer;       // polls mProgress, also the context of the connections
    std::unique_ptr<deflectometry::ProgressState> mProgress;    // one per run
    std::unique_ptr<QThread>                      mThread;
    // Written by the worker, read after QThread::wait().
    bool                                          mWasCancelled = false;
    QString                                       mError;

public:
    Runner(QMainWindow& aWindow, QAction& aCancelAction, std::function<void(bool aRunning)> aOnStateChange)
        : mWindow(aWindow)
        , mOnStateChange(std::move(aOnStateChange))
        , mProgressBar(new QProgressBar(&aWindow))
        , mCancelButton(new QToolButton(&aWindow)) {
        mProgressBar->setRange(0, csProgressSteps);
        mProgressBar->setMaximumWidth(250);
        mProgressBar->hide();
        mCancelButton->setDefaultAction(&aCancelAction);
        mCancelButton->hide();
        aWindow.statusBar()->addPermanentWidget(mProgressBar);
        aWindow.statusBar()->addPermanentWidget(mCancelButton);
        QObject::connect(&mTimer, &QTimer::timeout, &mTimer, [this]() { poll(); });
    }

    // Only waits: the widgets may be gone already. Call stop() before, while the window exists.
    ~Runner() {
        if (isRunning()) {
            mProgress->cancel();
            mThread->wait();
        }
    }

    Runner(Runner&&) = delete;
    Runner(const Runner&) = delete;
    void operator=(Runner&&) = delete;
    void operator=(const Runner&) = delete;

    bool isRunning() const { return mThread != nullptr; }

    void start(deflectometry::Deflectometry& aExperiment) {
        if (isRunning()) {
            return;
        }
        mProgress = std::make_unique<deflectometry::ProgressState>();
        mWasCancelled = false;
        mError.clear();
        mThread.reset(QThread::create([this, &aExperiment, &progress = *mProgress]() {
            try {
                aExperiment.run(progress);
            }
            catch (const deflectometry::Cancelled&) {
                mWasCancelled = true;
            }
            catch (const std::exception& exception) {
                mError = describeException(exception);
            }
            catch (...) {
                mError = "Unknown exception, not derived from std::exception";
            }
        }));
        // Queued, so finish() runs in the GUI thread. The context mTimer drops it if this Runner is gone.
        QObject::connect(mThread.get(), &QThread::finished, &mTimer, [this]() { finish(); });
        mProgressBar->setValue(0);
        mProgressBar->show();
        mCancelButton->show();
        mWindow.statusBar()->showMessage("Running");
        mThread->start();
        mTimer.start(csPollMilliseconds);
        mOnStateChange(true);
    }

    // The run stops at its next check.
    void cancel() {
        if (mProgress) {
            mProgress->cancel();
            mWindow.statusBar()->showMessage("Cancelling...");
        }
    }

    // Cancels the run and waits for the worker, so the experiment can be destroyed. For shutdown.
    void stop() {
        if (isRunning()) {
            mProgress->cancel();
            endRun();
            mWindow.statusBar()->showMessage("Run stopped");
        }
    }

private:
    // Waits for the worker to end, then shows the idle state.
    void endRun() {
        mThread->wait(); // QThread::finished comes just before the thread ends
        mThread.reset(); // a queued finish() then finds nothing to do
        mProgress.reset();
        mTimer.stop();
        mProgressBar->hide();
        mCancelButton->hide();
        mOnStateChange(false);
    }

    void poll() {
        if (mProgress) {
            mProgressBar->setValue(qRound(mProgress->getProgress() * csProgressSteps));
            if (!mProgress->cancelled()) {
                mWindow.statusBar()->showMessage(QString::fromStdString(mProgress->getMessage()));
            }
        }
    }

    void finish() {
        if (!isRunning()) {
            return;
        }
        endRun();
        if (mWasCancelled) {
            mWindow.statusBar()->showMessage("Run cancelled");
        }
        else if (!mError.isEmpty()) {
            mWindow.statusBar()->showMessage("Run failed");
            QMessageBox box(QMessageBox::Critical, "Run", QString("The run failed\n\n%1").arg(mError),
                            QMessageBox::Ok, &mWindow);
            box.setTextFormat(Qt::PlainText);
            box.exec();
        }
        else {
            mWindow.statusBar()->showMessage("Run finished");
        }
    }
};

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

    // Main menu. Tools and View are still empty.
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

    // Save and Start need an experiment, from File/Open. The GUI thread must not touch the experiment while it runs.
    const auto updateActions = [&experiment, openAction, saveAction, startAction, cancelAction](bool aRunning) {
        openAction->setEnabled(!aRunning);
        saveAction->setEnabled(experiment != nullptr && !aRunning);
        startAction->setEnabled(experiment != nullptr && !aRunning);
        cancelAction->setEnabled(aRunning);
    };
    updateActions(false);
    Runner runner(window, *cancelAction, updateActions);

    QObject::connect(openAction, &QAction::triggered, &window, [&window, &experiment, updateActions]() {
        openConfiguration(window, experiment);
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

    // A run still going is cancelled and waited for. The experiment goes next, it may use itom plugins. Then figures
    // showing live images release their cameras, then the plugin instances (and their dock widgets) are closed, all
    // before the main window is destroyed.
    runner.stop();
    experiment.reset();
    graphApi.closeAllFigures();
    ito::AddInManager::closeInstance();
    return result;
}
