#include "ThreadPool.h"

#include <algorithm>
#include <cstddef>
#include <exception>
#include <latch>
#include <stdexcept>


namespace deflectometry {

struct ThreadPool::Loop {
    Body const&                mBody;
    ProgressScope const* const mProgress;
    uint32_t const             mCount;
    uint32_t const             mChunkSize;
    uint32_t const             mChunkCount;
    // 64 bits, so the few increments past the last chunk, one per thread, can't wrap around to the first one.
    std::atomic<uint64_t>      mNext = 0u;
    std::atomic<uint32_t>      mDone = 0u;                // chunks finished, for the progress
    std::atomic<bool>          mStop = false;             // an exception was thrown, hand out no more chunks
    std::mutex                 mErrorMutex;               // guards mError
    std::exception_ptr         mError;                    // the first exception thrown
    std::latch                 mFinished;                 // the participating workers count down when they are done
    uint32_t                   mReportedPermille = 0u;    // only the calling thread reports, so only it uses this

    Loop(Body const& aBody, ProgressScope const* const aProgress, uint32_t const aCount, uint32_t const aChunkSize,
         uint32_t const aChunkCount, uint32_t const aParticipants)
        : mBody(aBody), mProgress(aProgress), mCount(aCount), mChunkSize(aChunkSize), mChunkCount(aChunkCount)
        , mFinished(static_cast<std::ptrdiff_t>(aParticipants)) {
    }
};

ThreadPool::ThreadPool(uint32_t const aThreadCount) {
    uint32_t const threadCount = (aThreadCount > 0u ? aThreadCount : std::max(1u, std::thread::hardware_concurrency()));
    mWorkers.reserve(threadCount - 1u);
    for(uint32_t slot = 1u; slot < threadCount; ++slot) {
        mWorkers.emplace_back([this, slot](std::stop_token const aStop) { work(aStop, slot); });
    }
}

ThreadPool::~ThreadPool() {
    for(auto& worker : mWorkers) {  // all at once, so they don't wake up and stop one by one
        worker.request_stop();
    }
    mWorkers.clear();  // joins them
}

void ThreadPool::run(uint32_t const aCount, uint32_t const aChunkSize, Body const& aBody,
                     ProgressScope const* const aProgress) {
    if(aChunkSize == 0u) {
        throw std::invalid_argument("ThreadPool::forChunks: the chunk size must be positive");
    }
    else {} // nothing to do
    uint32_t const chunkCount = aCount / aChunkSize + (aCount % aChunkSize != 0u ? 1u : 0u);
    // Takes mBusy if it is free, and releases it on every way out then.
    struct BusyGuard {
        std::atomic<bool>& mBusy;
        bool const         mOwner;

        explicit BusyGuard(std::atomic<bool>& aBusy) : mBusy(aBusy), mOwner(!aBusy.exchange(true)) {}
        ~BusyGuard() {
            if(mOwner) {
                mBusy.store(false);
            }
            else {} // nothing to do, the other loop releases it
        }
    };
    BusyGuard const busy(mBusy);
    // A worker only for each chunk beyond the calling thread's first one, so a short loop wakes few of them.
    uint32_t const participants =
        (busy.mOwner ? std::min(static_cast<uint32_t>(mWorkers.size()), std::max(chunkCount, 1u) - 1u) : 0u);
    Loop loop(aBody, aProgress, aCount, aChunkSize, chunkCount, participants);
    if(participants > 0u) {
        {
            std::lock_guard const lock(mMutex);
            mLoop         = &loop;
            mParticipants = participants;
            ++mGeneration;
        }
        mWake.notify_all();
    }
    else {} // nothing to do, the calling thread runs every chunk
    runChunks(loop, 0u);
    loop.mFinished.wait();  // the workers use loop and aBody until then
    if(participants > 0u) {
        std::lock_guard const lock(mMutex);
        mLoop         = nullptr;
        mParticipants = 0u;
    }
    else {} // nothing to do
    if(loop.mError) {
        std::rethrow_exception(loop.mError);
    }
    else if(aProgress != nullptr) {
        aProgress->step(1.);
    }
    else {} // nothing to do
}

void ThreadPool::work(std::stop_token const& aStop, uint32_t const aSlot) {
    uint64_t seen = 0u;  // the generation this worker took part in last, or skipped
    while(true) {
        Loop* loop = nullptr;
        {
            std::unique_lock lock(mMutex);
            if(!mWake.wait(lock, aStop, [&]() { return mGeneration != seen; })) {
                break;  // stop requested
            }
            else {} // nothing to do
            seen = mGeneration;
            // A worker left out isn't counted in the loop's latch, so the loop may end and go away any time. It must
            // not touch it.
            loop = (aSlot <= mParticipants ? mLoop : nullptr);
        }
        if(loop != nullptr) {
            runChunks(*loop, aSlot);
            loop->mFinished.count_down();  // the loop may be gone right after this
        }
        else {} // nothing to do
    }
}

void ThreadPool::runChunks(Loop& aLoop, uint32_t const aSlot) noexcept {
    try {
        while(!aLoop.mStop.load(std::memory_order_relaxed)) {
            uint64_t const index = aLoop.mNext.fetch_add(1u, std::memory_order_relaxed);
            if(index >= aLoop.mChunkCount) {
                break;
            }
            else {} // nothing to do
            if(aLoop.mProgress != nullptr) {
                aLoop.mProgress->checkCancelled();
            }
            else {} // nothing to do
            uint64_t const begin = index * aLoop.mChunkSize;  // below mCount, the end may not fit 32 bits before min
            Chunk const chunk{static_cast<uint32_t>(index), static_cast<uint32_t>(begin),
                              static_cast<uint32_t>(std::min<uint64_t>(begin + aLoop.mChunkSize, aLoop.mCount)), aSlot};
            aLoop.mBody.mCall(aLoop.mBody.mContext, chunk);
            uint32_t const done = aLoop.mDone.fetch_add(1u, std::memory_order_relaxed) + 1u;
            if(aSlot == 0u && aLoop.mProgress != nullptr) {
                // Only the calling thread reports, so the fractions it reports never go back.
                auto const permille = static_cast<uint32_t>(uint64_t{done} * 1000u / aLoop.mChunkCount);
                if(permille != aLoop.mReportedPermille) {
                    aLoop.mReportedPermille = permille;
                    aLoop.mProgress->step(static_cast<double>(done) / aLoop.mChunkCount);
                }
                else {} // nothing to do
            }
            else {} // nothing to do
        }
    }
    catch(...) {
        std::lock_guard const lock(aLoop.mErrorMutex);
        if(!aLoop.mError) {
            aLoop.mError = std::current_exception();
        }
        else {} // nothing to do, only the first one is rethrown
        aLoop.mStop.store(true, std::memory_order_relaxed);
    }
}

} // namespace deflectometry
