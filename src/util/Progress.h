#ifndef DEFLECTOMETRY_PROGRESS_H
#define DEFLECTOMETRY_PROGRESS_H

#include <atomic>
#include <mutex>
#include <stdexcept>
#include <string>


namespace deflectometry {

// Thrown by a long computation when its Observer asks it to stop. Cleanup is done by destructors, as after any
// other exception.
class Cancelled final : public std::runtime_error {
public:
    Cancelled() : std::runtime_error("cancelled") {}
};

// Connects a long computation to whatever started it: the GUI, the command line program or a test.
// The computation reports its progress here and asks here whether to stop. This keeps it free of Qt and of any
// particular UI.
// The computation calls it from its own thread, maybe from several threads at once, so implementations must be
// thread-safe.
class Observer {
public:
    virtual ~Observer() = default;

    virtual void progress(double const aFraction) = 0;     // 0..1 of the whole computation
    virtual void message(std::string const& aText) = 0;    // what the computation is doing now
    virtual bool cancelled() const = 0;
};

// A share of the progress range of an Observer. A step of the computation counts its own progress 0..1, and the
// scope maps it to its share [aFrom, aTo] of the parent's range. A nested scope maps into the parent scope's range,
// so the steps of a step need not know where they are in the whole.
class ProgressScope final {
private:
    Observer& mObserver;
    double    mFrom;
    double    mTo;

public:
    explicit ProgressScope(Observer& aObserver) : mObserver(aObserver), mFrom(0.), mTo(1.) {}
    ProgressScope(ProgressScope const& aParent, double const aFrom, double const aTo);

    // Reports the progress of this step, 0..1, then throws Cancelled if the Observer asks to stop.
    // Call it where stopping leaves a consistent state, for example after each displayed pattern.
    void step(double const aFraction) const;
    void message(std::string const& aText) const { mObserver.message(aText); }
    // Throws Cancelled if the Observer asks to stop.
    void checkCancelled() const;
};

// An Observer that only stores the latest state. It suits a reader that polls from another thread, such as a
// timer in the GUI. Any thread may call cancel(), so it can be connected to a Cancel button.
class ProgressState final : public Observer {
private:
    static_assert(std::atomic<bool>::is_always_lock_free);   // so cancel() may be called from a signal handler

    std::atomic<double> mFraction  = 0.;
    std::atomic<bool>   mCancelled = false;
    mutable std::mutex  mMutex;                              // guards mText
    std::string         mText;

public:
    void progress(double const aFraction) override { mFraction.store(aFraction, std::memory_order_relaxed); }
    void message(std::string const& aText) override;
    bool cancelled() const override { return mCancelled.load(); }

    void        cancel() { mCancelled.store(true); }
    double      getProgress() const { return mFraction.load(std::memory_order_relaxed); }
    std::string getMessage() const;
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_PROGRESS_H
