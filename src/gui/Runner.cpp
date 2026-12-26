#include "Runner.h"
#include "exceptionText.h"

#include "Deflectometry.h"
#include "../util/log.h"

#include <QAction>
#include <QMainWindow>
#include <QMessageBox>
#include <QProgressBar>
#include <QStatusBar>
#include <QToolButton>

#include <exception>
#include <utility>


namespace deflectometry::gui {

Runner::Runner(QMainWindow& aWindow, QAction& aCancelAction, std::function<void(bool aRunning)> aOnStateChange)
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


Runner::~Runner() {
    if (isRunning()) {
        mProgress->cancel();
        mThread->wait();
    }
}


void Runner::start(deflectometry::Deflectometry& aExperiment) {
    if (isRunning()) {
        return;
    }
    mProgress = std::make_unique<deflectometry::ProgressState>();
    mWasCancelled = false;
    mError.clear();
    mThread.reset(QThread::create([this, &aExperiment, &progress = *mProgress]() {
        Log::registerCurrentTask("measure");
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
        Log::unregisterCurrentTask();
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


void Runner::cancel() {
    if (mProgress) {
        mProgress->cancel();
        mWindow.statusBar()->showMessage("Cancelling...");
    }
}


void Runner::stop() {
    if (isRunning()) {
        mProgress->cancel();
        endRun();
        mWindow.statusBar()->showMessage("Run stopped");
    }
}


void Runner::endRun() {
    mThread->wait(); // QThread::finished comes just before the thread ends
    mThread.reset(); // a queued finish() then finds nothing to do
    mProgress.reset();
    mTimer.stop();
    mProgressBar->hide();
    mCancelButton->hide();
    mOnStateChange(false);
}


void Runner::poll() {
    if (mProgress) {
        mProgressBar->setValue(qRound(mProgress->getProgress() * csProgressSteps));
        if (!mProgress->cancelled()) {
            mWindow.statusBar()->showMessage(QString::fromStdString(mProgress->getMessage()));
        }
    }
}


void Runner::finish() {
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

} // namespace deflectometry::gui
