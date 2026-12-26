// Stereo deflectometry application: a Qt main window on top of itom's plugin manager.
// No Python: only the itom libraries (AddInManager, DataObject, common, plot) are used.

#include "aimingPattern.h"
#include "Camera.h"
#include "CameraReal.h"
#include "CoordinateTransform.h"
#include "Deflectometry.h"
#include "Display.h"
#include "DisplayReal.h"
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
#include "DataObject/dataobj.h"
#include "FigureOrganizer/standaloneGraphApi.h"
#include "common/addInInterface.h"
#include "common/paramMeta.h"
#include "common/sharedStructuresQt.h"

#include <opencv2/core.hpp>

#include <QAction>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QCursor>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGuiApplication>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QImage>
#include <QKeyEvent>
#include <QKeySequence>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QPaintEvent>
#include <QPainter>
#include <QPixmap>
#include <QProgressBar>
#include <QPushButton>
#include <QRegularExpression>
#include <QResizeEvent>
#include <QSaveFile>
#include <QScreen>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSplitter>
#include <QStandardPaths>
#include <QStatusBar>
#include <QString>
#include <QStringList>
#include <QTextStream>
#include <QThread>
#include <QTimer>
#include <QToolButton>
#include <QTreeView>
#include <QVBoxLayout>

#ifdef __GNUG__
#include <cxxabi.h>
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <exception>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <thread>
#include <type_traits>
#include <typeinfo>
#include <utility>
#include <vector>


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


// Timeouts of itom plugin calls in milliseconds: opening and closing a plugin, and any other call. A plugin working
// longer sets its alive flag regularly.
constexpr int csPluginInitTimeout = 30000;
constexpr int csPluginTimeout     = 5000;


// Calls a slot of a plugin, which runs in its own thread, and waits for it. The semaphore is the slot's last argument.
// In the GUI thread, events other than user input are processed meanwhile, as itom's AddInManager does.
template <typename... Args>
ito::RetVal callPlugin(ito::AddInBase& aPlugin, const char* aSlot, Args&&... aArgs) {
    ItomSharedSemaphoreLocker locker(new ItomSharedSemaphore());
    if (!QMetaObject::invokeMethod(&aPlugin, aSlot, std::forward<Args>(aArgs)...,
                                   Q_ARG(ItomSharedSemaphore*, locker.getSemaphore()))) {
        return ito::RetVal::format(ito::retError, 0, "Could not call %s of the plugin", aSlot);
    }
    const bool inGuiThread = QThread::currentThread() == QCoreApplication::instance()->thread();
    while (!(inGuiThread ? locker->waitAndProcessEvents(csPluginTimeout, QEventLoop::ExcludeUserInputEvents)
                         : locker->wait(csPluginTimeout))) {
        if (!aPlugin.isAlive()) {
            return ito::RetVal::format(ito::retError, 0, "Timeout calling %s of the plugin", aSlot);
        }
    }
    return locker->returnValue;
}


// The init parameter choosing the camera: the plugin's first one, mandatory before optional, e.g. cameraNumber for
// OpenCVGrabber and V4L2. Null if the plugin has none, or one a text can't give. The others keep their defaults, so
// FileGrabber, whose first is fileFilter and which needs sourceFolder too, can't be opened this way.
const ito::Param* getCameraParameter(const QVector<ito::Param>& aMandatory, const QVector<ito::Param>& aOptional) {
    const QVector<ito::Param>& parameters = aMandatory.isEmpty() ? aOptional : aMandatory;
    if (parameters.isEmpty()) {
        return nullptr;
    }
    switch (parameters.first().getType()) {
    case ito::ParamBase::Char:
    case ito::ParamBase::Int:
    case ito::ParamBase::Double:
    case ito::ParamBase::String:
        return &parameters.first();
    default:
        return nullptr;
    }
}


QString getNumberText(int aValue) {
    return QString::number(aValue);
}


QString getNumberText(double aValue) {
    return QString::number(aValue, 'g', 15); // 15 significant digits survive the way back
}


template <typename T>
QString getListText(const T* aValues, int aCount) {
    QStringList texts;
    for (int i = 0; i < aCount; ++i) {
        texts << getNumberText(aValues[i]);
    }
    return texts.join(", ");
}


// The value of a number, string or number list parameter as text.
QString getValueText(const ito::Param& aParameter) {
    switch (aParameter.getType()) {
    case ito::ParamBase::Char:
        return getNumberText(aParameter.getVal<char>());
    case ito::ParamBase::Int:
        return getNumberText(aParameter.getVal<int>());
    case ito::ParamBase::Double:
        return getNumberText(aParameter.getVal<double>());
    case ito::ParamBase::IntArray:
        return getListText(aParameter.getVal<int*>(), aParameter.getLen());
    case ito::ParamBase::DoubleArray:
        return getListText(aParameter.getVal<double*>(), aParameter.getLen());
    default:
        return QString::fromLatin1(aParameter.getVal<char*>()); // itom strings are Latin-1
    }
}


// Reads a list like "0, 0, 640, 480", each item by aRead(item, isNumber). False if an item is no number.
template <typename T, typename Read>
bool readList(const QString& aText, Read aRead, std::vector<T>& aValues) {
    static const QRegularExpression separators("[,;\\s]+");
    for (const QString& item : aText.split(separators, Qt::SkipEmptyParts)) {
        bool isNumber = false;
        aValues.push_back(aRead(item, isNumber));
        if (!isNumber) {
            return false;
        }
    }
    return true;
}


// Sets aValue, a copy of aParameter, from aText, and checks it against the parameter's range or choices.
ito::RetVal setValueFromText(const ito::Param& aParameter, const QString& aText, ito::ParamBase& aValue) {
    bool isNumber = true;
    switch (aParameter.getType()) {
    case ito::ParamBase::Char: {
        const int value = aText.trimmed().toInt(&isNumber);
        isNumber = isNumber && value >= std::numeric_limits<char>::min() && value <= std::numeric_limits<char>::max();
        aValue.setVal<char>(static_cast<char>(value));
        break;
    }
    case ito::ParamBase::Int:
        aValue.setVal<int>(aText.trimmed().toInt(&isNumber));
        break;
    case ito::ParamBase::Double:
        aValue.setVal<double>(aText.trimmed().toDouble(&isNumber));
        break;
    case ito::ParamBase::IntArray: {
        std::vector<int> values;
        isNumber = readList(aText, [](const QString& aItem, bool& aIsNumber) { return aItem.toInt(&aIsNumber); },
                            values);
        aValue.setVal<int*>(values.data(), static_cast<int>(values.size()));
        break;
    }
    case ito::ParamBase::DoubleArray: {
        std::vector<double> values;
        isNumber = readList(aText, [](const QString& aItem, bool& aIsNumber) { return aItem.toDouble(&aIsNumber); },
                            values);
        aValue.setVal<double*>(values.data(), static_cast<int>(values.size()));
        break;
    }
    default:
        aValue.setVal<const char*>(aText.toLatin1().constData());
        break;
    }
    if (!isNumber) {
        return ito::RetVal::format(ito::retError, 0, "%s: '%s' is not a valid number or list of numbers",
                                   aParameter.getName(), aText.toLatin1().constData());
    }
    return apiValidateParam(aParameter, aValue, false, true);
}


// Opens the grabber plugin aName, its camera init parameter (see getCameraParameter()) set from aCamera, the others at
// their defaults. It isn't started. On failure aGrabber stays null.
ito::RetVal openGrabber(ito::AddInManager& aAddInManager, const QString& aName, const QString& aCamera,
                        ito::AddInDataIO*& aGrabber) {
    aGrabber = nullptr;
    int                  index     = -1;
    QVector<ito::Param>* mandatory = nullptr;
    QVector<ito::Param>* optional  = nullptr;
    ito::RetVal          result    = aAddInManager.getInitParams(aName, ito::typeDataIO, &index, mandatory, optional);
    if (result.containsError() || index < 0) {
        return result.containsError()
                   ? result
                   : ito::RetVal::format(ito::retError, 0, "No plugin %s", aName.toLatin1().constData());
    }
    QVector<ito::ParamBase> mandatoryValues(mandatory->cbegin(), mandatory->cend());
    QVector<ito::ParamBase> optionalValues(optional->cbegin(), optional->cend());
    const ito::Param* const parameter = getCameraParameter(*mandatory, *optional);
    if (parameter != nullptr) {
        ito::ParamBase& value = mandatoryValues.isEmpty() ? optionalValues.first() : mandatoryValues.first();
        result += setValueFromText(*parameter, aCamera, value);
    }
    if (!result.containsError()) {
        ito::AddInDataIO* grabber = nullptr;
        result += aAddInManager.initAddIn(index, aName, &grabber, &mandatoryValues, &optionalValues, false, nullptr);
        if (!result.containsError()) { // else initAddIn has closed it
            aGrabber = grabber;
        }
    }
    return result;
}


// Sets the camera-specific settings of a configuration, name and value as text, on an opened grabber. Each value is
// checked against the plugin's parameter of that name.
ito::RetVal applySettings(ito::AddInDataIO& aGrabber, const std::map<std::string, std::string>& aSettings) {
    ito::RetVal result;
    for (const auto& [name, text] : aSettings) {
        const QSharedPointer<ito::Param> parameter(new ito::Param(name.c_str()));
        ito::RetVal setting = callPlugin(aGrabber, "getParam", Q_ARG(QSharedPointer<ito::Param>, parameter));
        if (!setting.containsError()) {
            const QSharedPointer<ito::ParamBase> value(new ito::ParamBase(*parameter));
            setting += setValueFromText(*parameter, QString::fromStdString(text), *value);
            if (!setting.containsError()) {
                setting += callPlugin(aGrabber, "setParam", Q_ARG(QSharedPointer<ito::ParamBase>, value));
            }
        }
        result += setting;
    }
    return result;
}


// The significant bits of the grabber's images, its bpp parameter, or 8 without it.
int getBits(ito::AddInDataIO& aGrabber) {
    const QSharedPointer<ito::Param> parameter(new ito::Param("bpp"));
    const ito::RetVal result = callPlugin(aGrabber, "getParam", Q_ARG(QSharedPointer<ito::Param>, parameter));
    return !result.containsError() && parameter->getType() == ito::ParamBase::Int ? parameter->getVal<int>() : 8;
}


// The first plane of an image as a QImage to show. uint16 is shown by its aBits significant bits, other number types
// are stretched from their minimum to their maximum. Null for an empty or complex image.
QImage toQImage(const ito::DataObject& aImage, int aBits) {
    if (aImage.getDims() < 2 || aImage.getNumPlanes() < 1) {
        return QImage();
    }
    const cv::Mat& plane = *aImage.getCvPlaneMat(0);
    cv::Mat gray; // 8 bits
    switch (aImage.getType()) {
    case ito::tUInt8:
        gray = plane;
        break;
    case ito::tUInt16:
        plane.convertTo(gray, CV_8U, 1.0 / (1 << (std::clamp(aBits, 8, 16) - 8)));
        break;
    case ito::tRGBA32: {
        // b, g, r, a in memory, like Format_ARGB32. A plugin may leave the alpha unset, so it is dropped.
        const QImage colour(plane.data, plane.cols, plane.rows, static_cast<qsizetype>(plane.step),
                            QImage::Format_ARGB32);
        return colour.convertToFormat(QImage::Format_RGB32);
    }
    case ito::tComplex64:
    case ito::tComplex128:
        return QImage();
    default:
        cv::normalize(plane, gray, 0, 255, cv::NORM_MINMAX, CV_8U);
        break;
    }
    return QImage(gray.data, gray.cols, gray.rows, static_cast<qsizetype>(gray.step), QImage::Format_Grayscale8).copy();
}


// A simulated camera image as a QImage to show: 8 bits as they are, 16 bits by their aBits significant bits, floating
// point as the camera output normed into [0 : 1]. Null for an empty image or another type.
QImage toQImage(const cv::Mat& aImage, int aBits) {
    if (aImage.empty() || aImage.channels() != 1) {
        return QImage();
    }
    cv::Mat gray; // 8 bits
    switch (aImage.depth()) {
    case CV_8U:
        gray = aImage;
        break;
    case CV_16U:
        aImage.convertTo(gray, CV_8U, 1.0 / (1 << (std::clamp(aBits, 8, 16) - 8)));
        break;
    case CV_32F:
    case CV_64F:
        aImage.convertTo(gray, CV_8U, 255.0); // saturates outside [0 : 1]
        break;
    default:
        return QImage();
    }
    return QImage(gray.data, gray.cols, gray.rows, static_cast<qsizetype>(gray.step), QImage::Format_Grayscale8).copy();
}


// Acquires images from a started grabber plugin in a thread of its own, continuously or one on request, and hands the
// newest one to the GUI thread. The plugin runs in its own thread, so waiting for it here keeps the GUI responsive.
class Capture final {
public:
    using ImageHandler = std::function<void(const QImage& aImage)>;
    using ErrorHandler = std::function<void(const ito::RetVal& aError)>;

private:
    // Continuous capture starts at most 100 images per second. The V4L2 plugin doesn't wait for a new image of the
    // camera, it would give the same one about a thousand times per second.
    static constexpr std::chrono::milliseconds csMinPeriod{10};

    ito::AddInDataIO&       mGrabber;
    ImageHandler            mOnImage;
    ErrorHandler            mOnError;
    QObject                 mContext;   // in the GUI thread, the calls posted to it go with it
    std::atomic<int>        mBits{8};   // of uint16 images
    std::mutex              mMutex;     // guards the members below
    std::condition_variable mWake;
    bool                    mStop       = false;
    bool                    mContinuous = false;
    bool                    mStill      = false; // a still image is requested
    bool                    mPosted     = false; // a delivery is on its way to the GUI thread
    QImage                  mNewest;
    ito::RetVal             mError;
    std::thread             mThread;             // last, it uses all the above

public:
    Capture(ito::AddInDataIO& aGrabber, bool aContinuous, ImageHandler aOnImage, ErrorHandler aOnError)
        : mGrabber(aGrabber)
        , mOnImage(std::move(aOnImage))
        , mOnError(std::move(aOnError))
        , mContinuous(aContinuous)
        , mThread([this]() { run(); }) {}

    // Waits for an image being acquired.
    ~Capture() {
        {
            const std::lock_guard lock(mMutex);
            mStop = true;
        }
        mWake.notify_one();
        mThread.join();
    }

    Capture(Capture&&) = delete;
    Capture(const Capture&) = delete;
    void operator=(Capture&&) = delete;
    void operator=(const Capture&) = delete;

    void setContinuous(bool aContinuous) {
        {
            const std::lock_guard lock(mMutex);
            mContinuous = aContinuous;
        }
        mWake.notify_one();
    }

    void requestStill() {
        {
            const std::lock_guard lock(mMutex);
            mStill = true;
        }
        mWake.notify_one();
    }

    // The significant bits of uint16 images, the plugin's bpp.
    void setBits(int aBits) { mBits = aBits; }

private:
    void run() {
        auto nextStart = std::chrono::steady_clock::now(); // of continuous capture
        for (;;) {
            {
                std::unique_lock lock(mMutex);
                mWake.wait(lock, [this]() { return mStop || mContinuous || mStill; });
                if (!mStill) {
                    mWake.wait_until(lock, nextStart, [this]() { return mStop || mStill || !mContinuous; });
                }
                if (mStop) {
                    return;
                }
                if (!mStill && !mContinuous) {
                    continue;
                }
                mStill = false;
            }
            nextStart = std::chrono::steady_clock::now() + csMinPeriod;
            ito::DataObject image; // the plugin copies into it
            ito::RetVal result = callPlugin(mGrabber, "acquire", Q_ARG(int, 0));
            if (!result.containsError()) {
                result += callPlugin(mGrabber, "copyVal", Q_ARG(void*, static_cast<void*>(&image)));
            }
            const QImage shown = result.containsError() ? QImage() : toQImage(image, mBits);

            const std::lock_guard lock(mMutex);
            if (result.containsError() || shown.isNull()) {
                mContinuous = false; // a failing camera would fail at every image
                mError = result.containsError() ? result
                                                : ito::RetVal(ito::retError, 0, "This image type can't be shown");
            }
            else {
                mNewest = shown;
            }
            if (!mPosted) {
                mPosted = true;
                QMetaObject::invokeMethod(&mContext, [this]() { deliver(); }, Qt::QueuedConnection);
            }
        }
    }

    // In the GUI thread.
    void deliver() {
        QImage      image;
        ito::RetVal error;
        {
            const std::lock_guard lock(mMutex);
            image = std::exchange(mNewest, QImage());
            error = std::exchange(mError, ito::RetVal());
            mPosted = false;
        }
        if (!image.isNull()) {
            mOnImage(image);
        }
        if (error.containsError()) {
            mOnError(error);
        }
    }
};


// Shows an image resized by a ratio up to 1, keeping its aspect ratio, with scroll bars when it is larger than the
// view. The smallest ratio fits the image into the view, and a ratio at the smallest follows the size of the view.
class ImageView final : public QScrollArea {
private:
    static constexpr int    csRatioDecimals = 3;
    static constexpr double csRatioUnit     = 0.001; // the last decimal

    QLabel*         mPicture; // the resized image, the scrolled widget
    QDoubleSpinBox* mRatio;   // laid out by the owner, under the view
    QLabel*         mSize;
    QImage          mImage;

public:
    explicit ImageView(QWidget* aParent)
        : QScrollArea(aParent)
        , mPicture(new QLabel)
        , mRatio(new QDoubleSpinBox(aParent))
        , mSize(new QLabel(aParent)) {
        setAlignment(Qt::AlignCenter);
        setWidget(mPicture); // takes it over
        mRatio->setDecimals(csRatioDecimals);
        mRatio->setRange(1.0, 1.0);
        mRatio->setSingleStep(0.05);
        mRatio->setToolTip("From fitting the image into the view up to 1");
        connect(mRatio, &QDoubleSpinBox::valueChanged, this, [this]() { render(); });
    }

    QDoubleSpinBox* getRatio() const { return mRatio; }
    QLabel*         getSize() const { return mSize; }

    void setImage(const QImage& aImage) {
        const bool resized = aImage.size() != mImage.size();
        mImage = aImage;
        if (resized) {
            mSize->setText(QString("%1 x %2").arg(mImage.width()).arg(mImage.height()));
            fit();
        }
        render();
    }

    // The next image fits into the view again.
    void clear() {
        mImage = QImage();
        mPicture->clear();
        mPicture->resize(0, 0);
        mSize->clear();
        const QSignalBlocker blocker(mRatio);
        mRatio->setRange(1.0, 1.0);
    }

protected:
    void resizeEvent(QResizeEvent* aEvent) override {
        QScrollArea::resizeEvent(aEvent);
        fit();
        render();
    }

private:
    void fit() {
        if (mImage.isNull()) {
            return;
        }
        const QSize  view    = maximumViewportSize(); // without scroll bars
        const double fitting = std::min({1.0, static_cast<double>(view.width()) / mImage.width(),
                                         static_cast<double>(view.height()) / mImage.height()});
        // Rounded down, so the image stays inside the view, without scroll bars.
        const double smallest    = std::max(csRatioUnit, std::floor(fitting / csRatioUnit) * csRatioUnit);
        const bool   followsView = mRatio->value() <= mRatio->minimum();
        const QSignalBlocker blocker(mRatio);
        mRatio->setMinimum(smallest); // raises a smaller value
        if (followsView) {
            mRatio->setValue(smallest);
        }
    }

    void render() {
        if (mImage.isNull()) {
            return;
        }
        const double ratio = mRatio->value();
        const QImage shown =
            ratio >= 1.0 ? mImage
                         : mImage.scaled(std::max(1, static_cast<int>(std::floor(mImage.width() * ratio))),
                                         std::max(1, static_cast<int>(std::floor(mImage.height() * ratio))),
                                         Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
        mPicture->setPixmap(QPixmap::fromImage(shown));
        mPicture->resize(shown.size());
    }
};


// The parameters of a plugin as a form: a check box for a flag, a drop-down list for a fixed choice of strings and a
// text field for the other numbers, strings and number lists. Other types are left out. Read-only ones are disabled,
// and a read-only string is a text field, which shows its value even if it is not among its choices.
// A changed value goes to the change handler with the result of checking it against the parameter.
class ParameterForm final : public QScrollArea {
public:
    using ChangeHandler = std::function<void(const ito::ParamBase& aValue, const ito::RetVal& aCheck)>;

private:
    enum class Editor { Text, Check, Choice };

    struct Entry {
        ito::Param mParameter; // the last one from the plugin
        Editor     mEditor;
        QWidget*   mWidget;
    };

    ChangeHandler            mOnChange;
    std::map<QString, Entry> mEntries;

public:
    ParameterForm(QWidget* aParent, ChangeHandler aOnChange) : QScrollArea(aParent), mOnChange(std::move(aOnChange)) {
        setWidgetResizable(true);
    }

    // Updates the values, or builds the form anew if the parameters or their editors differ.
    void setParameters(const QMap<QString, ito::Param>& aParameters) {
        if (!hasSameEditors(aParameters)) {
            rebuild(aParameters);
        }
        for (auto& [name, entry] : mEntries) {
            entry.mParameter = aParameters.value(name);
            showValue(entry);
        }
    }

    void clear() {
        mEntries.clear();
        if (QWidget* content = takeWidget()) {
            content->deleteLater(); // its editor may be in a signal handler
        }
    }

private:
    static std::optional<Editor> getEditor(const ito::Param& aParameter) {
        const ito::ParamMeta* const meta = aParameter.getConstMeta();
        switch (aParameter.getType()) {
        case ito::ParamBase::Int:
            if (meta != nullptr && meta->getType() == ito::ParamMeta::rttiIntMeta) {
                const auto* const intMeta = static_cast<const ito::IntMeta*>(meta);
                if (intMeta->getRepresentation() == ito::ParamMeta::Boolean ||
                    (intMeta->getMin() == 0 && intMeta->getMax() == 1)) {
                    return Editor::Check;
                }
            }
            return Editor::Text;
        case ito::ParamBase::String:
            if (meta != nullptr && meta->getType() == ito::ParamMeta::rttiStringMeta &&
                !(aParameter.getFlags() & ito::ParamBase::Readonly)) {
                const auto* const stringMeta = static_cast<const ito::StringMeta*>(meta);
                if (stringMeta->getStringType() == ito::StringMeta::String && stringMeta->getLen() > 0) {
                    return Editor::Choice;
                }
            }
            return Editor::Text;
        case ito::ParamBase::Char:
        case ito::ParamBase::Double:
        case ito::ParamBase::IntArray:
        case ito::ParamBase::DoubleArray:
            return Editor::Text;
        default:
            return std::nullopt;
        }
    }

    bool hasSameEditors(const QMap<QString, ito::Param>& aParameters) const {
        std::size_t count = 0;
        for (auto parameter = aParameters.cbegin(); parameter != aParameters.cend(); ++parameter) {
            const std::optional<Editor> editor = getEditor(parameter.value());
            if (editor) {
                const auto entry = mEntries.find(parameter.key());
                if (entry == mEntries.end() || entry->second.mEditor != *editor) {
                    return false;
                }
                ++count;
            }
        }
        return count == mEntries.size();
    }

    void rebuild(const QMap<QString, ito::Param>& aParameters) {
        clear();
        auto* content = new QWidget;
        auto* layout  = new QFormLayout(content);
        for (auto parameter = aParameters.cbegin(); parameter != aParameters.cend(); ++parameter) {
            const std::optional<Editor> editor = getEditor(parameter.value());
            if (editor) {
                QWidget* const widget = createWidget(*editor, parameter.key(), content);
                auto* const    label  = new QLabel(parameter.key(), content);
                const QString  info   = QString::fromLatin1(parameter.value().getInfo());
                label->setToolTip(info);
                widget->setToolTip(info);
                layout->addRow(label, widget);
                mEntries.emplace(parameter.key(), Entry{parameter.value(), *editor, widget});
            }
        }
        setWidget(content);
    }

    QWidget* createWidget(Editor aEditor, const QString& aName, QWidget* aParent) {
        switch (aEditor) {
        case Editor::Check: {
            auto* box = new QCheckBox(aParent);
            connect(box, &QCheckBox::clicked, box, [this, aName](bool aChecked) { changeFlag(aName, aChecked); });
            return box;
        }
        case Editor::Choice: {
            auto* list = new QComboBox(aParent);
            connect(list, &QComboBox::activated, list,
                    [this, aName, list]() { changeText(aName, list->currentText()); });
            return list;
        }
        default: {
            // Applied on Enter and when leaving the field, only if edited.
            auto* field = new QLineEdit(aParent);
            connect(field, &QLineEdit::editingFinished, field, [this, aName, field]() {
                if (field->isModified()) {
                    field->setModified(false);
                    changeText(aName, field->text());
                }
            });
            return field;
        }
        }
    }

    // A text being edited stays.
    static void showValue(const Entry& aEntry) {
        const ito::Param& parameter = aEntry.mParameter;
        aEntry.mWidget->setEnabled(!(parameter.getFlags() & ito::ParamBase::Readonly));
        const QSignalBlocker blocker(aEntry.mWidget);
        switch (aEntry.mEditor) {
        case Editor::Check:
            static_cast<QCheckBox*>(aEntry.mWidget)->setChecked(parameter.getVal<int>() != 0);
            break;
        case Editor::Choice: {
            auto* const       list  = static_cast<QComboBox*>(aEntry.mWidget);
            const auto* const meta  = static_cast<const ito::StringMeta*>(parameter.getConstMeta());
            QStringList       items;
            for (int i = 0; i < meta->getLen(); ++i) {
                items << QString::fromLatin1(meta->getString(i));
            }
            QStringList shownItems;
            for (int i = 0; i < list->count(); ++i) {
                shownItems << list->itemText(i);
            }
            if (items != shownItems) {
                list->clear();
                list->addItems(items);
            }
            list->setCurrentIndex(list->findText(getValueText(parameter)));
            break;
        }
        default: {
            auto* const field = static_cast<QLineEdit*>(aEntry.mWidget);
            if (!field->isModified()) {
                field->setText(getValueText(parameter));
            }
            break;
        }
        }
    }

    void changeFlag(const QString& aName, bool aChecked) {
        const auto entry = mEntries.find(aName);
        if (entry != mEntries.end()) {
            ito::ParamBase value(entry->second.mParameter);
            value.setVal<int>(aChecked ? 1 : 0);
            mOnChange(value, apiValidateParam(entry->second.mParameter, value, false, true));
        }
    }

    void changeText(const QString& aName, const QString& aText) {
        const auto entry = mEntries.find(aName);
        if (entry != mEntries.end()) {
            ito::ParamBase value(entry->second.mParameter);
            const ito::RetVal check = setValueFromText(entry->second.mParameter, aText, value);
            mOnChange(value, check);
        }
    }
};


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
    TryVideoDialog(QWidget* aParent, ito::AddInManager& aAddInManager)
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

    // Without a report, the dialog is going. Normally reject() has closed the instance already.
    ~TryVideoDialog() override { release(); }

    TryVideoDialog(TryVideoDialog&&) = delete;
    TryVideoDialog(const TryVideoDialog&) = delete;
    void operator=(TryVideoDialog&&) = delete;
    void operator=(const TryVideoDialog&) = delete;

    // The Close button, Esc and the window's close button.
    void reject() override {
        deactivate();
        QDialog::reject();
    }

private:
    // The selected plugin's index in itom's list and its init parameters. False for none.
    bool getSelectedPlugin(int& aIndex, QVector<ito::Param>*& aMandatory, QVector<ito::Param>*& aOptional) const {
        aIndex = -1;
        return mPluginSelector->currentIndex() > 0 &&
               !mAddInManager.getInitParams(mPluginSelector->currentText(), ito::typeDataIO, &aIndex, aMandatory,
                                            aOptional).containsError() &&
               aIndex >= 0;
    }

    // Closes the active plugin, then shows what the new one takes as camera and opens it.
    void choosePlugin() {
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

    // Opens the selected plugin with the camera from the field, the other init parameters at their defaults, and starts
    // it. A plugin that can't start is closed again.
    void activate() {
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

    // Stops the capture, then stops and closes the active plugin instance.
    void deactivate() {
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

    // deactivate() without a report.
    ito::RetVal release() {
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

    // The parameters of the active plugin, after a request and after it has changed one.
    void showParameters(const QMap<QString, ito::Param>& aParameters) {
        mParameterForm->setParameters(aParameters);
        const auto bpp = aParameters.constFind("bpp");
        if (bpp != aParameters.cend() && bpp->getType() == ito::ParamBase::Int) {
            mBits = bpp->getVal<int>();
            if (mCapture != nullptr) {
                mCapture->setBits(mBits);
            }
        }
    }

    // A value from the parameter form, checked. The form then shows the plugin's values, so a refused one is reset.
    void setParameter(const ito::ParamBase& aValue, const ito::RetVal& aCheck) {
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

    // Continuous capture has stopped already. The report comes after the capture has handed over the error.
    void captureFailed(const ito::RetVal& aError) {
        QMetaObject::invokeMethod(
            this,
            [this, aError]() {
                mContinuous->setChecked(false);
                showResult("Capture failed", aError);
            },
            Qt::QueuedConnection);
    }

    void updateCaptureControls() {
        mContinuous->setEnabled(mCapture != nullptr);
        mCaptureButton->setEnabled(mCapture != nullptr && !mContinuous->isChecked());
    }

    // Shows the state and a warning in the strip, an error also in a message box.
    void showResult(const QString& aState, const ito::RetVal& aResult) {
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
};


// The display's content as an image of its pixels: the codes of the content in [0 : 1], 8 bits as the display
// supports, in grey levels if the content is white, in the green channel if green. The display calibration's
// pre-compensation isn't applied yet.
QImage toDisplayImage(const deflectometry::Display& aDisplay) {
    const cv::Mat& content = aDisplay.getContent();
    const bool     green   = aDisplay.getContentColor() == deflectometry::ContentColor::Green;
    QImage         result(content.cols, content.rows, QImage::Format_RGB32);
    for (int y = 0; y < content.rows; ++y) {
        const double* const source = content.ptr<double>(y);
        QRgb* const         target = reinterpret_cast<QRgb*>(result.scanLine(y));
        for (int x = 0; x < content.cols; ++x) {
            const int code = std::clamp(static_cast<int>(std::lround(source[x] * 255.0)), 0, 255);
            target[x]      = green ? qRgb(0, code, 0) : qRgb(code, code, code);
        }
    }
    return result;
}


QSize getDevicePixels(const QScreen& aScreen) {
    return (QSizeF(aScreen.size()) * aScreen.devicePixelRatio()).toSize();
}


// A screen for messages: its connector, model and size, e.g. "DP-5: Philips FTV, 1920 x 1080 pixels".
QString describeScreen(const QScreen& aScreen) {
    const QSize   pixels = getDevicePixels(aScreen);
    const QString model  = aScreen.model().isEmpty() ? QString("no model reported") : aScreen.model();
    return QString("%1: %2, %3 x %4 pixels")
        .arg(aScreen.name(), model, QString::number(pixels.width()), QString::number(pixels.height()));
}


// The screen of the real display: the one monitor matching the display's monitor node, its model and, if given, its
// connector. Qt lists only the monitors that are connected and switched on, but a monitor in standby that stays
// connected can't be told from one that is on. The monitor must show the display's resolution in device pixels, and
// not the main window, on aMainScreen, which the full screen display window would cover. Otherwise returns nullptr and
// the reason in aError.
QScreen* findDisplayScreen(const deflectometry::DisplayReal& aDisplay, const QScreen* aMainScreen, QString& aError) {
    const QString model     = QString::fromStdString(aDisplay.getMonitorModel());
    const QString connector = QString::fromStdString(aDisplay.getMonitorConnector());
    const QString wanted =
        connector.isEmpty() ? QString("'%1'").arg(model) : QString("'%1' on %2").arg(model, connector);
    QList<QScreen*> matches;
    QString         connected;
    for (QScreen* const screen : QGuiApplication::screens()) {
        connected += QString("\n    %1").arg(describeScreen(*screen));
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
    }
    return result;
}


// The display taking part in the optical system, a window that is not modal and doesn't keep the application running.
// Real: frameless and full screen on the display's monitor, pixel for pixel. Esc closes it. Simulation: an ordinary
// window showing what the simulated display shows. The content is fitted into the window, keeping its aspect ratio.
class DisplayWindow final : public QWidget {
private:
    bool   mSimulation;
    QImage mImage;

public:
    explicit DisplayWindow(bool aSimulation) : mSimulation(aSimulation) {
        setAttribute(Qt::WA_QuitOnClose, false);
        setWindowTitle(aSimulation ? "Display, simulated" : "Display");
        resize(960, 540);
        if (!aSimulation) {
            setWindowFlag(Qt::FramelessWindowHint, true);
            setCursor(Qt::BlankCursor);
        }
    }

    DisplayWindow(DisplayWindow&&) = delete;
    DisplayWindow(const DisplayWindow&) = delete;
    void operator=(DisplayWindow&&) = delete;
    void operator=(const DisplayWindow&) = delete;

    bool isSimulation() const { return mSimulation; }

    // Shows the display's content, on top. Real: full screen on aScreen, from findDisplayScreen(). Simulation: aScreen
    // isn't used.
    void showContent(const deflectometry::Display& aDisplay, QScreen* aScreen) {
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

protected:
    void paintEvent(QPaintEvent* /*aEvent*/) override {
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

    void keyPressEvent(QKeyEvent* aEvent) override {
        if (aEvent->key() == Qt::Key_Escape && isFullScreen()) {
            close();
        }
        else {
            QWidget::keyPressEvent(aEvent);
        }
    }
};


// Pan and tilt of a viewing direction in world coordinates, in degrees. Pan turns right about the vertical, 0 looks
// straight at the screen. Tilt looks down from horizontal. The world's y points down, its z into the screen.
void getPanTilt(const Eigen::Vector3d& aDirection, double& aPan, double& aTilt) {
    constexpr double cDegrees = 180.0 / std::numbers::pi;
    aPan  = std::atan2(aDirection.x(), aDirection.z()) * cDegrees;
    aTilt = std::atan2(aDirection.y(), std::hypot(aDirection.x(), aDirection.z())) * cDegrees;
}


Eigen::Vector3d getDirection(double aPan, double aTilt) {
    constexpr double cRadians = std::numbers::pi / 180.0;
    const double     pan      = aPan * cRadians;
    const double     tilt     = aTilt * cRadians;
    return Eigen::Vector3d(std::cos(tilt) * std::sin(pan), std::sin(tilt), std::cos(tilt) * std::cos(pan));
}


// Tools/Aim cameras: the camera's image while the display window shows the aiming pattern, to point the camera at each
// of its two positions. The strip on top chooses the position. Real: the configuration's camera, its plugin opened
// with its id and settings and started, captures continuously. Closing the dialog closes it. Simulation: the simulated
// camera renders from the chosen position, whose pan and tilt are on the left. They change the experiment, File/Save
// keeps them. If the display can't show the pattern, the dialog shows only why, and Close.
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
    // aError: why the display can't show the pattern, empty if it can.
    AimDialog(QWidget* aParent, ito::AddInManager& aAddInManager, deflectometry::Deflectometry& aExperiment,
              const QString& aError)
        : QDialog(aParent)
        , mAddInManager(aAddInManager)
        , mExperiment(aExperiment)
        , mBody(new QWidget(this))
        , mError(new QLabel(this))
        , mPosition(new QComboBox(mBody))
        , mStatus(new QLabel(mBody))
        , mImageView(new ImageView(mBody)) {
        setWindowTitle("Aim cameras");
        resize(1200, 800);

        for (uint32_t i = 0; i < deflectometry::gsCameraPositionCount; ++i) {
            mPosition->addItem(QString::number(i + 1));
        }
        mStatus->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred); // a long message must not widen the strip
        auto* strip = new QHBoxLayout;
        strip->addWidget(new QLabel("Camera position", mBody));
        strip->addWidget(mPosition);
        strip->addSpacing(20);
        strip->addWidget(mStatus, 1);

        auto* controls = new QHBoxLayout;
        controls->addWidget(new QLabel("Ratio", mBody));
        controls->addWidget(mImageView->getRatio());
        controls->addWidget(mImageView->getSize());
        controls->addStretch(1);
        auto* imagePanel  = new QWidget(mBody);
        auto* imageLayout = new QVBoxLayout(imagePanel);
        imageLayout->setContentsMargins(0, 0, 0, 0);
        imageLayout->addWidget(mImageView, 1);
        imageLayout->addLayout(controls);

        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, this);
        buttons->button(QDialogButtonBox::Close)->setAutoDefault(false); // Enter in a field must not close
        connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);

        mError->setWordWrap(true);
        mError->setTextFormat(Qt::PlainText);
        mError->setTextInteractionFlags(Qt::TextSelectableByMouse); // the model and connector may be copied
        mError->setAlignment(Qt::AlignLeft | Qt::AlignTop);
        mError->hide();

        auto* layout = new QVBoxLayout(mBody);
        layout->setContentsMargins(0, 0, 0, 0);
        layout->addLayout(strip);
        if (mExperiment.isSimulation()) {
            mPan  = makeAngleBox(180.0, "Turns right about the vertical, 0 looks straight at the screen");
            mTilt = makeAngleBox(csTiltLimit, "Looks down from horizontal");
            mPan->setWrapping(true);
            mLocation = new QLabel(mBody);
            mLocation->setToolTip("The entrance pupil centre in world coordinates");
            auto* pose = new QWidget(mBody);
            auto* form = new QFormLayout(pose);
            form->addRow("Pan, degrees", mPan);
            form->addRow("Tilt, degrees", mTilt);
            form->addRow("Location, mm", mLocation);
            auto* region = new QSplitter(Qt::Horizontal, mBody);
            region->addWidget(pose);
            region->addWidget(imagePanel);
            region->setStretchFactor(1, 1); // the image gets the extra space
            region->setSizes({300, 900});
            layout->addWidget(region, 1);
            connect(mPan, &QDoubleSpinBox::valueChanged, this, [this]() { changeDirection(); });
            connect(mTilt, &QDoubleSpinBox::valueChanged, this, [this]() { changeDirection(); });
        }
        else {
            layout->addWidget(imagePanel, 1);
        }
        auto* outer = new QVBoxLayout(this);
        outer->addWidget(mBody, 1);
        outer->addWidget(mError, 1);
        outer->addWidget(buttons);

        connect(mPosition, &QComboBox::currentIndexChanged, this, [this]() { choosePosition(); });
        if (!aError.isEmpty()) {
            fail(aError);
            resize(800, 400);
        }
        else if (mExperiment.isSimulation()) {
            choosePosition();
        }
        else {
            activate();
        }
    }

    // Without a report, the dialog is going. Normally reject() has closed the plugin instance already.
    ~AimDialog() override { release(); }

    AimDialog(AimDialog&&) = delete;
    AimDialog(const AimDialog&) = delete;
    void operator=(AimDialog&&) = delete;
    void operator=(const AimDialog&) = delete;

    bool havePosesChanged() const { return mPosesChanged; }

    // The display can't show the pattern: closes the camera and shows only aError, and Close. Once.
    void fail(const QString& aError) {
        if (mFailed) {
            return;
        }
        deactivate();
        mFailed = true;
        mBody->hide();
        mError->setText(aError);
        mError->show();
    }

    // The Close button, Esc and the window's close button.
    void reject() override {
        deactivate();
        QDialog::reject();
    }

private:
    QDoubleSpinBox* makeAngleBox(double aLimit, const QString& aToolTip) {
        auto* box = new QDoubleSpinBox(this);
        box->setDecimals(3);
        box->setRange(-aLimit, aLimit);
        box->setSingleStep(0.1);
        box->setKeyboardTracking(false); // a number being typed is no direction yet
        box->setToolTip(aToolTip);
        return box;
    }

    uint32_t getPosition() const { return static_cast<uint32_t>(std::max(0, mPosition->currentIndex())); }

    void choosePosition() {
        if (!mExperiment.isSimulation()) {
            if (mGrabber != nullptr) {
                showResult(QString("Aim the camera at position %1").arg(getPosition() + 1), ito::retOk);
            }
            return;
        }
        const deflectometry::CoordinateTransform& position  = mExperiment.getCameraPosition(getPosition());
        const Eigen::Vector3d                     location  = position.getForwardLocation();
        double                                    pan       = 0.0;
        double                                    tilt      = 0.0;
        getPanTilt(position.getForwardOpticalAxis(), pan, tilt);
        {
            const QSignalBlocker panBlocker(mPan);
            const QSignalBlocker tiltBlocker(mTilt);
            mPan->setValue(pan);
            mTilt->setValue(tilt);
        }
        mLocation->setText(QString("%1, %2, %3")
                               .arg(location.x(), 0, 'f', 1)
                               .arg(location.y(), 0, 'f', 1)
                               .arg(location.z(), 0, 'f', 1));
        render();
    }

    // Simulation: the new pan or tilt of the chosen position, at its location.
    void changeDirection() {
        const uint32_t        index    = getPosition();
        const Eigen::Vector3d location = mExperiment.getCameraPosition(index).getForwardLocation();
        mExperiment.setCameraPosition(index, deflectometry::CoordinateTransform(
                                                 location, getDirection(mPan->value(), mTilt->value())));
        mPosesChanged = true;
        render();
    }

    // Simulation: renders the chosen position's image. In the GUI thread for now, a worker thread will do it once the
    // simulated camera renders.
    void render() {
        cv::Mat image;
        try {
            image = mExperiment.captureSimulated(getPosition());
        }
        catch (const std::exception& exception) {
            mImageView->clear();
            const QByteArray message = describeException(exception).toLatin1();
            showResult("Rendering failed", ito::RetVal(ito::retError, 0, message.constData()));
            return;
        }
        const QImage shown = toQImage(image, static_cast<int>(mExperiment.getCamera().getBitDepth()));
        if (shown.isNull()) {
            mImageView->clear();
            showResult(image.empty() ? "The simulated camera can't render images yet"
                                     : "This image type can't be shown",
                       ito::retOk);
        }
        else {
            mImageView->setImage(shown);
            showResult(QString("Position %1 rendered").arg(getPosition() + 1), ito::retOk);
        }
    }

    // Real: opens the camera's plugin with its id, sets its settings and starts it, then captures continuously. A
    // plugin that can't start is closed again.
    void activate() {
        const auto&       camera = dynamic_cast<const deflectometry::CameraReal&>(mExperiment.getCamera());
        const QString     name   = QString::fromStdString(camera.getPlugin());
        QApplication::setOverrideCursor(QCursor(Qt::WaitCursor));
        ito::AddInDataIO* grabber = nullptr;
        ito::RetVal       result  = openGrabber(mAddInManager, name, QString::fromStdString(camera.getId()), grabber);
        if (!result.containsError()) {
            result += applySettings(*grabber, camera.getSettings());
            if (!result.containsError()) {
                result += callPlugin(*grabber, "startDevice");
            }
            if (result.containsError()) {
                mAddInManager.closeAddIn(grabber, nullptr); // a failure here would hide why it didn't start
            }
            else {
                mGrabber = grabber;
                mCapture = std::make_unique<Capture>(
                    *mGrabber, true, [this](const QImage& aImage) { mImageView->setImage(aImage); },
                    [this](const ito::RetVal& aError) { captureFailed(aError); });
                mCapture->setBits(getBits(*mGrabber));
            }
        }
        QApplication::restoreOverrideCursor();
        showResult(result.containsError() ? QString("%1 not active").arg(name)
                                          : QString("%1 active, aim the camera at position %2")
                                                .arg(name)
                                                .arg(getPosition() + 1),
                   result);
    }

    // Stops the capture, then stops and closes the plugin instance.
    void deactivate() {
        if (mGrabber == nullptr) {
            return;
        }
        const QString     name   = mGrabber->getBasePlugin()->objectName();
        const ito::RetVal result = release();
        if (result.containsError()) {
            showResult(QString("Closing %1 failed").arg(name), result);
        }
    }

    // deactivate() without a report.
    ito::RetVal release() {
        if (mGrabber == nullptr) {
            return ito::retOk;
        }
        QApplication::setOverrideCursor(QCursor(Qt::WaitCursor));
        mCapture.reset(); // waits for an image being acquired
        ito::RetVal result = callPlugin(*mGrabber, "stopDevice");
        result += mAddInManager.closeAddIn(mGrabber, nullptr);
        QApplication::restoreOverrideCursor();
        mGrabber = nullptr; // after a failure itom keeps it, in an undefined state
        mImageView->clear();
        return result;
    }

    // The capture has stopped already. The report comes after the capture has handed over the error.
    void captureFailed(const ito::RetVal& aError) {
        QMetaObject::invokeMethod(this, [this, aError]() { showResult("Capture failed", aError); },
                                  Qt::QueuedConnection);
    }

    // Shows the state and a warning in the strip, an error also in a message box. Nothing once failed.
    void showResult(const QString& aState, const ito::RetVal& aResult) {
        if (mFailed) {
            return;
        }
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
};


// Tools/Aim cameras: the display gets the aiming pattern and its window shows it, then the modal dialog shows the
// camera. The display window closes with the dialog. A real display needs its monitor, see findDisplayScreen(). Without
// it, or if it goes away or changes its resolution while the dialog is open, the display window is hidden and the
// dialog shows only why.
void aimCameras(QMainWindow& aWindow, ito::AddInManager& aAddInManager, deflectometry::Deflectometry& aExperiment,
                std::unique_ptr<DisplayWindow>& aDisplayWindow) {
    deflectometry::Display& display = aExperiment.getDisplay();
    try {
        display.setContent(deflectometry::renderAimingPattern(display));
    }
    catch (const std::exception& exception) {
        QMessageBox box(QMessageBox::Critical, "Aim cameras",
                        QString("Could not render the aiming pattern\n\n%1").arg(describeException(exception)),
                        QMessageBox::Ok, &aWindow);
        box.setTextFormat(Qt::PlainText);
        box.exec();
        return;
    }
    const auto* const real   = dynamic_cast<const deflectometry::DisplayReal*>(&display);
    QScreen*          screen = nullptr;
    QString           error;
    if (real != nullptr) {
        screen = findDisplayScreen(*real, aWindow.screen(), error);
    }
    if (aDisplayWindow == nullptr || aDisplayWindow->isSimulation() != aExperiment.isSimulation()) {
        aDisplayWindow = std::make_unique<DisplayWindow>(aExperiment.isSimulation());
    }
    if (error.isEmpty()) {
        aDisplayWindow->showContent(display, screen);
    }
    else {
        aDisplayWindow->hide();
    }
    AimDialog dialog(&aWindow, aAddInManager, aExperiment, error);
    dialog.setWindowModality(Qt::WindowModal); // the display window stays usable
    if (screen != nullptr) {
        // Before Qt moves the display window to another screen.
        const QString described = describeScreen(*screen);
        QObject::connect(qApp, &QGuiApplication::screenRemoved, &dialog,
                         [&dialog, &aDisplayWindow, screen, described](QScreen* aRemoved) {
                             if (aRemoved == screen) {
                                 aDisplayWindow->hide();
                                 dialog.fail(QString("The display's monitor %1 has been disconnected or switched off.")
                                                 .arg(described));
                             }
                         });
        // Disconnected when the screen goes.
        QObject::connect(screen, &QScreen::geometryChanged, &dialog,
                         [&dialog, &aDisplayWindow, &aWindow, real]() {
                             QString changed;
                             findDisplayScreen(*real, aWindow.screen(), changed);
                             if (!changed.isEmpty()) {
                                 aDisplayWindow->hide();
                                 dialog.fail(changed);
                             }
                         });
    }
    dialog.exec();
    aDisplayWindow->close();
    if (dialog.havePosesChanged()) {
        aWindow.statusBar()->showMessage("Camera positions changed, File/Save keeps them");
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
    return result;
}
