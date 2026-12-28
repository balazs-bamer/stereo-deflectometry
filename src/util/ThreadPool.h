#ifndef DEFLECTOMETRY_THREADPOOL_H
#define DEFLECTOMETRY_THREADPOOL_H

#include "Progress.h"

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stop_token>
#include <thread>
#include <type_traits>
#include <vector>


// Notes on G+Smo's spline evaluation from the pool:
// Calls that name a level beyond maxLevel() (tensorLevel(), numKnots(), knot() and others)
// change the basis. Evaluation only uses existing levels, so it's safe.
// The rule for parallel code: ask only for levels up to maxLevel(), and never refine while
// other threads evaluate.

namespace deflectometry {

// Runs the chunks of a loop on persistent worker threads and on the calling thread. Deflectometry owns one for the
// whole experiment, see Deflectometry::getThreadPool().
//
// The results don't depend on the number of threads if the loop body keeps to three rules:
// - Chunk boundaries depend only on the chunk size given, never on the number of threads.
// - Random numbers: each chunk seeds its own generator, from the chunk index for example, never from the thread.
// - Sums: each chunk writes its partial sum to an element of its own, indexed by Chunk::mIndex, and the caller adds
//   them up in chunk order after the loop.
// Then one thread and many give bit-identical results, and tests can run on one thread.
//
// The pool runs one loop at a time. A loop started while another one runs, from a chunk of it (nested) or from another
// thread, runs serially in its calling thread. So nesting can't deadlock, and a second caller doesn't wait for the
// first one's loop to end, but it gets no parallelism either.
class ThreadPool final {
public:
    // What the loop body gets for one chunk: the items [mBegin, mEnd), the chunk's index, and the slot of the thread
    // that runs it. mSlot < getThreadCount(), and no other thread of the same loop has it, so the body may keep
    // per-thread scratch memory there, see PerThread. The calling thread has slot 0.
    struct Chunk {
        uint32_t mIndex;
        uint32_t mBegin;
        uint32_t mEnd;
        uint32_t mSlot;
    };

    // aThreadCount threads run the chunks, the calling one included, so aThreadCount - 1 workers start here. 0 means
    // one per core, as std::thread::hardware_concurrency() tells, or 1 if it can't tell.
    explicit ThreadPool(uint32_t const aThreadCount = 0u);
    // Stops and joins the workers. No loop may run then.
    ~ThreadPool();

    ThreadPool(ThreadPool const&) = delete;
    ThreadPool& operator=(ThreadPool const&) = delete;

    uint32_t getThreadCount() const { return static_cast<uint32_t>(mWorkers.size()) + 1u; }

    // Calls aBody(Chunk const&) for the chunks [k·aChunkSize, min((k + 1)·aChunkSize, aCount)) of the items
    // 0..aCount - 1, on the workers and on the calling thread, and returns when all are done. The threads take the
    // chunks one at a time in index order, whichever is free next, so cheap and expensive chunks balance out. Chunks
    // run concurrently, so the body may write only to what its chunk owns.
    // With aProgress, each thread checks it for cancellation before each chunk. The calling thread reports the
    // fraction of the chunks done after its own chunks, at most once per 0.1 %, and 1 at the end.
    // The first exception thrown by the body or by aProgress, Cancelled included, stops handing out chunks. It is
    // rethrown here once the running chunks are done. Later exceptions are dropped.
    // Throws std::invalid_argument if aChunkSize is 0.
    template<typename tBody>
    void forChunks(uint32_t const aCount, uint32_t const aChunkSize, tBody&& aBody,
                   ProgressScope const* const aProgress = nullptr) {
        using Callable = std::remove_reference_t<tBody>;
        Body const body{const_cast<void*>(static_cast<void const*>(std::addressof(aBody))),
                        [](void* const aContext, Chunk const& aChunk) { (*static_cast<Callable*>(aContext))(aChunk); }};
        run(aCount, aChunkSize, body, aProgress);
    }

private:
    // The loop body without its type, so the machinery below needn't be a template. It points to the caller's
    // callable, which outlives the loop.
    struct Body {
        void* mContext;
        void (*mCall)(void*, Chunk const&);
    };
    struct Loop;  // the state of one forChunks() call

    std::mutex                  mMutex;              // guards mLoop, mParticipants and mGeneration
    std::condition_variable_any mWake;               // the workers wait here for the next loop
    Loop*                       mLoop = nullptr;     // the loop the workers take part in
    uint32_t                    mParticipants = 0u;  // the workers with slots 1..mParticipants take part in it
    uint64_t                    mGeneration = 0u;    // loops started, so a worker takes part in each only once
    std::atomic<bool>           mBusy = false;       // a loop runs on the workers, so the next one runs serially
    std::vector<std::jthread>   mWorkers;            // last, so they stop before the members above go

    void run(uint32_t const aCount, uint32_t const aChunkSize, Body const& aBody, ProgressScope const* const aProgress);
    void work(std::stop_token const& aStop, uint32_t const aSlot);
    static void runChunks(Loop& aLoop, uint32_t const aSlot) noexcept;
};

// One T per slot of a ThreadPool, for scratch memory that a loop body reuses from chunk to chunk without locking: the
// body takes perThread[aChunk.mSlot]. Each T starts on a cache line of its own, so threads writing their own T don't
// slow each other down. Use one PerThread for one loop at a time: two loops running at once, a nested one for
// example, both have a slot 0.
template<typename T>
class PerThread final {
private:
    static constexpr std::size_t csCacheLine = 64u;  // x86-64 and most ARM cores

    struct alignas(csCacheLine) Slot {
        T mValue;
    };

    std::vector<Slot> mSlots;

public:
    PerThread(ThreadPool const& aPool, T const& aPrototype) : mSlots(aPool.getThreadCount(), Slot{aPrototype}) {}

    T&       operator[](uint32_t const aSlot)       { return mSlots[aSlot].mValue; }
    T const& operator[](uint32_t const aSlot) const { return mSlots[aSlot].mValue; }
    uint32_t size() const { return static_cast<uint32_t>(mSlots.size()); }
};

} // namespace deflectometry

#endif // DEFLECTOMETRY_THREADPOOL_H
