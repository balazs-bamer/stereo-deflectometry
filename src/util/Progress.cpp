#include "Progress.h"

#include <algorithm>


namespace deflectometry {

ProgressScope::ProgressScope(ProgressScope const& aParent, double const aFrom, double const aTo)
    : mObserver(aParent.mObserver)
    , mFrom(aParent.mFrom + aFrom * (aParent.mTo - aParent.mFrom))
    , mTo(aParent.mFrom + aTo * (aParent.mTo - aParent.mFrom)) {
}

void ProgressScope::step(double const aFraction) const {
    mObserver.progress(mFrom + std::clamp(aFraction, 0., 1.) * (mTo - mFrom));
    checkCancelled();
}

void ProgressScope::checkCancelled() const {
    if(mObserver.cancelled()) {
        throw Cancelled();
    }
    else {} // nothing to do
}

void ProgressState::message(std::string const& aText) {
    std::lock_guard const lock(mMutex);
    mText = aText;
}

std::string ProgressState::getMessage() const {
    std::lock_guard const lock(mMutex);
    return mText;
}

} // namespace deflectometry
