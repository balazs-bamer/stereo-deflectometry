#ifndef DEFLECTOMETRY_GUI_CAPTURE_H
#define DEFLECTOMETRY_GUI_CAPTURE_H

#include "common/retVal.h"

#include <QImage>
#include <QObject>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>

namespace ito {
class AddInDataIO;
}


namespace deflectometry::gui {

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
    Capture(ito::AddInDataIO& aGrabber, bool aContinuous, ImageHandler aOnImage, ErrorHandler aOnError);

    // Waits for an image being acquired.
    ~Capture();

    Capture(Capture&&) = delete;
    Capture(const Capture&) = delete;
    void operator=(Capture&&) = delete;
    void operator=(const Capture&) = delete;

    void setContinuous(bool aContinuous);

    void requestStill();

    // The significant bits of uint16 images, the plugin's bpp.
    void setBits(int aBits) { mBits = aBits; }

private:
    void run();

    // In the GUI thread.
    void deliver();
};

} // namespace deflectometry::gui

#endif // DEFLECTOMETRY_GUI_CAPTURE_H
