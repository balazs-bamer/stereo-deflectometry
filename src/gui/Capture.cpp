#include "Capture.h"
#include "imageConversion.h"
#include "itomPlugin.h"
#include "../util/log.h"

#include "DataObject/dataobj.h"

#include <QMetaObject>

#include <utility>


namespace deflectometry::gui {

Capture::Capture(ito::AddInDataIO& aGrabber, bool aContinuous, ImageHandler aOnImage, ErrorHandler aOnError)
    : mGrabber(aGrabber)
    , mOnImage(std::move(aOnImage))
    , mOnError(std::move(aOnError))
    , mContinuous(aContinuous)
    , mThread([this]() { run(); }) {}


Capture::~Capture() {
    {
        const std::lock_guard lock(mMutex);
        mStop = true;
    }
    mWake.notify_one();
    mThread.join();
}


void Capture::setContinuous(bool aContinuous) {
    {
        const std::lock_guard lock(mMutex);
        mContinuous = aContinuous;
    }
    mWake.notify_one();
}


void Capture::requestStill() {
    {
        const std::lock_guard lock(mMutex);
        mStill = true;
    }
    mWake.notify_one();
}


void Capture::run() {
    Log::registerCurrentTask("capture");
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
    Log::unregisterCurrentTask();
}


void Capture::deliver() {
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

} // namespace deflectometry::gui
