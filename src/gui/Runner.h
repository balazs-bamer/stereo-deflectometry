#ifndef DEFLECTOMETRY_GUI_RUNNER_H
#define DEFLECTOMETRY_GUI_RUNNER_H

#include "util/Progress.h"

#include <QString>
#include <QThread>
#include <QTimer>

#include <functional>
#include <memory>

class QAction;
class QMainWindow;
class QProgressBar;
class QToolButton;

namespace deflectometry {
class Deflectometry;
}


namespace deflectometry::gui {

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
    Runner(QMainWindow& aWindow, QAction& aCancelAction, std::function<void(bool aRunning)> aOnStateChange);

    // Only waits: the widgets may be gone already. Call stop() before, while the window exists.
    ~Runner();

    Runner(Runner&&) = delete;
    Runner(const Runner&) = delete;
    void operator=(Runner&&) = delete;
    void operator=(const Runner&) = delete;

    bool isRunning() const { return mThread != nullptr; }

    void start(deflectometry::Deflectometry& aExperiment);

    // The run stops at its next check.
    void cancel();

    // Cancels the run and waits for the worker, so the experiment can be destroyed. For shutdown.
    void stop();

private:
    // Waits for the worker to end, then shows the idle state.
    void endRun();

    void poll();

    void finish();
};

} // namespace deflectometry::gui

#endif // DEFLECTOMETRY_GUI_RUNNER_H
