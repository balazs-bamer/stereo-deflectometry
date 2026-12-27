// ThreadPool and PerThread: every item once in the right chunks, slots, the one-thread case, exceptions, cancellation,
// progress, nested loops, concurrent callers, and results that don't depend on the number of threads.

#include "util/NeumaierSum.h"
#include "util/Progress.h"
#include "util/ThreadPool.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <latch>
#include <mutex>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>


using namespace std::chrono_literals;

namespace {

using deflectometry::ThreadPool;
using Chunk = ThreadPool::Chunk;
using Counters = std::vector<std::atomic<uint32_t>>;

constexpr uint32_t cThreadCount = 4u;

bool allOnce(Counters const& aCounters) {
  return std::all_of(aCounters.begin(), aCounters.end(), [](auto const& aCounter) { return aCounter.load() == 1u; });
}

// Records the progress reported and the threads that reported it. Cancelled when asked to.
class RecordingObserver final : public deflectometry::Observer {
private:
  mutable std::mutex           mMutex;
  std::vector<double>          mFractions;
  std::set<std::thread::id>    mThreads;

public:
  std::atomic<bool> mCancelled = false;

  void progress(double const aFraction) override {
    std::lock_guard const lock(mMutex);
    mFractions.push_back(aFraction);
    mThreads.insert(std::this_thread::get_id());
  }

  void message(std::string const&) override {}
  bool cancelled() const override { return mCancelled.load(); }

  std::vector<double> getFractions() const {
    std::lock_guard const lock(mMutex);
    return mFractions;
  }

  std::set<std::thread::id> getThreads() const {
    std::lock_guard const lock(mMutex);
    return mThreads;
  }
};

}


TEST(ThreadPool, ZeroThreadsMeansOnePerCore) {
  ThreadPool const all(0u);
  EXPECT_EQ(all.getThreadCount(), std::max(1u, std::thread::hardware_concurrency()));
  ThreadPool const three(3u);
  EXPECT_EQ(three.getThreadCount(), 3u);
}

// Every item exactly once, in chunks of the given size numbered in order, each chunk on a valid slot. Counts below,
// at and above a multiple of the chunk size, and none at all.
TEST(ThreadPool, RunsEveryItemOnce) {
  constexpr uint32_t cChunkSize = 7u;
  ThreadPool pool(cThreadCount);
  for(uint32_t const count : {0u, 1u, 6u, 7u, 8u, 1000u}) {
    Counters visits(count);
    std::atomic<uint32_t> chunks = 0u;
    std::atomic<uint32_t> wrong  = 0u;
    pool.forChunks(count, cChunkSize, [&](Chunk const& aChunk) {
      ++chunks;
      wrong += (aChunk.mBegin != aChunk.mIndex * cChunkSize || aChunk.mEnd != std::min(aChunk.mBegin + cChunkSize, count) ||
                aChunk.mSlot >= cThreadCount);
      for(uint32_t i = aChunk.mBegin; i < std::min(aChunk.mEnd, count); ++i) {
        ++visits[i];
      }
    });
    EXPECT_EQ(wrong, 0u) << count;
    EXPECT_EQ(chunks, (count + cChunkSize - 1u) / cChunkSize) << count;
    EXPECT_TRUE(allOnce(visits)) << count;
  }
}

// While a chunk runs, no other chunk has its slot, and a slot stays with one thread for the whole loop. Slot 0 is the
// calling thread. The chunks wait a little, so that they overlap and several threads take part.
TEST(ThreadPool, SlotsAreNotShared) {
  ThreadPool pool(cThreadCount);
  std::vector<std::atomic<bool>> inUse(cThreadCount);
  std::vector<std::thread::id>   owners(cThreadCount);
  std::mutex                     mutex;  // guards owners
  std::atomic<uint32_t>          clashes = 0u;
  pool.forChunks(200u, 1u, [&](Chunk const& aChunk) {
    clashes += inUse[aChunk.mSlot].exchange(true);
    {
      std::lock_guard const lock(mutex);
      auto& owner = owners[aChunk.mSlot];
      if(owner == std::thread::id()) {
        owner = std::this_thread::get_id();
      }
      else {
        clashes += (owner != std::this_thread::get_id());
      }
    }
    std::this_thread::sleep_for(200us);
    inUse[aChunk.mSlot] = false;
  });
  EXPECT_EQ(clashes, 0u);
  EXPECT_EQ(owners[0], std::this_thread::get_id());
  std::set<std::thread::id> const threads(owners.begin(), owners.end());
  EXPECT_GT(threads.size() - threads.count(std::thread::id()), 1u);
}

// One thread starts no workers, the calling thread runs every chunk.
TEST(ThreadPool, OneThreadRunsOnTheCaller) {
  ThreadPool pool(1u);
  ASSERT_EQ(pool.getThreadCount(), 1u);
  std::thread::id const caller    = std::this_thread::get_id();
  std::atomic<uint32_t> elsewhere = 0u;
  pool.forChunks(100u, 3u, [&](Chunk const& aChunk) {
    elsewhere += (std::this_thread::get_id() != caller || aChunk.mSlot != 0u);
  });
  EXPECT_EQ(elsewhere, 0u);
}

TEST(ThreadPool, ZeroChunkSizeThrows) {
  ThreadPool pool(cThreadCount);
  EXPECT_THROW(pool.forChunks(10u, 0u, [](Chunk const&) {}), std::invalid_argument);
}

// The first exception comes back to the caller, the chunks not yet started are skipped, and the pool works on.
TEST(ThreadPool, RethrowsTheFirstExceptionAndWorksOn) {
  ThreadPool pool(cThreadCount);
  std::atomic<uint32_t> started = 0u;
  EXPECT_THROW(pool.forChunks(10000u, 1u, [&](Chunk const& aChunk) {
    ++started;
    if(aChunk.mIndex == 10u) {
      throw std::runtime_error("chunk 10");
    }
    else {} // nothing to do
    std::this_thread::sleep_for(50us);
  }), std::runtime_error);
  EXPECT_LT(started, 100u);  // 11 and, per thread, at most the chunk it ran and one more

  Counters visits(1000u);
  pool.forChunks(1000u, 10u, [&](Chunk const& aChunk) {
    for(uint32_t i = aChunk.mBegin; i < aChunk.mEnd; ++i) {
      ++visits[i];
    }
  });
  EXPECT_TRUE(allOnce(visits));
}

// Cancelling through the observer stops the loop, and Cancelled comes back to the caller.
TEST(ThreadPool, CancelStopsTheLoop) {
  ThreadPool pool(cThreadCount);
  RecordingObserver observer;
  deflectometry::ProgressScope const scope(observer);
  std::atomic<uint32_t> started = 0u;
  EXPECT_THROW(pool.forChunks(10000u, 1u, [&](Chunk const& aChunk) {
    ++started;
    if(aChunk.mIndex == 10u) {
      observer.mCancelled = true;
    }
    else {} // nothing to do
    std::this_thread::sleep_for(50us);
  }, &scope), deflectometry::Cancelled);
  EXPECT_LT(started, 100u);  // 11 and, per thread, at most the chunk it ran and one more
}

// Only the calling thread reports, at most once per 0.1 % and at the end. The fractions never go back, stay in the
// scope's share and end at its top. An empty loop reports the end only.
TEST(ThreadPool, ReportsProgressFromTheCaller) {
  ThreadPool pool(cThreadCount);
  RecordingObserver observer;
  deflectometry::ProgressScope const whole(observer);
  deflectometry::ProgressScope const share(whole, .2, .6);
  pool.forChunks(5000u, 1u, [](Chunk const&) { std::this_thread::sleep_for(10us); }, &share);
  auto const fractions = observer.getFractions();
  ASSERT_GE(fractions.size(), 2u);
  EXPECT_LE(fractions.size(), 1001u);
  EXPECT_TRUE(std::is_sorted(fractions.begin(), fractions.end()));
  EXPECT_GE(fractions.front(), .2);
  EXPECT_DOUBLE_EQ(fractions.back(), .6);
  EXPECT_EQ(observer.getThreads(), std::set<std::thread::id>{std::this_thread::get_id()});

  RecordingObserver empty;
  deflectometry::ProgressScope const emptyScope(empty);
  pool.forChunks(0u, 1u, [](Chunk const&) {}, &emptyScope);
  EXPECT_EQ(empty.getFractions(), std::vector<double>{1.});
}

// A loop inside a chunk finds the pool busy and runs serially in the chunk's thread, on slot 0, so it can't deadlock.
TEST(ThreadPool, NestedLoopRunsInTheChunksThread) {
  constexpr uint32_t cOuter = 16u;
  constexpr uint32_t cInner = 50u;
  ThreadPool pool(cThreadCount);
  Counters visits(cOuter * cInner);
  std::atomic<uint32_t> elsewhere = 0u;
  pool.forChunks(cOuter, 1u, [&](Chunk const& aOuter) {
    std::thread::id const thread = std::this_thread::get_id();
    pool.forChunks(cInner, 7u, [&](Chunk const& aInner) {
      elsewhere += (std::this_thread::get_id() != thread || aInner.mSlot != 0u);
      for(uint32_t i = aInner.mBegin; i < aInner.mEnd; ++i) {
        ++visits[aOuter.mIndex * cInner + i];
      }
    });
  });
  EXPECT_EQ(elsewhere, 0u);
  EXPECT_TRUE(allOnce(visits));
}

// Two threads start loops at once. One gets the workers, the other runs serially, and both loops are complete.
TEST(ThreadPool, ConcurrentCallersBothFinish) {
  constexpr uint32_t cCount = 2000u;
  ThreadPool pool(cThreadCount);
  Counters first(cCount);
  Counters second(cCount);
  std::latch start(2);
  auto const loop = [&](Counters& aVisits) {
    start.arrive_and_wait();
    pool.forChunks(cCount, 10u, [&](Chunk const& aChunk) {
      for(uint32_t i = aChunk.mBegin; i < aChunk.mEnd; ++i) {
        ++aVisits[i];
      }
      std::this_thread::sleep_for(20us);
    });
  };
  {
    std::jthread const a(loop, std::ref(first));
    std::jthread const b(loop, std::ref(second));
  }
  EXPECT_TRUE(allOnce(first));
  EXPECT_TRUE(allOnce(second));
}

// With chunk-seeded random numbers and partial sums added up in chunk order, any number of threads gives the
// bit-identical result.
TEST(ThreadPool, ResultsDontDependOnTheThreadCount) {
  constexpr uint32_t cCount     = 100000u;
  constexpr uint32_t cChunkSize = 1000u;
  auto const compute = [](uint32_t const aThreadCount) {
    ThreadPool pool(aThreadCount);
    std::vector<double> partials(cCount / cChunkSize);
    pool.forChunks(cCount, cChunkSize, [&](Chunk const& aChunk) {
      std::mt19937_64 generator(12345u + aChunk.mIndex);
      std::normal_distribution<double> normal;
      NeumaierSum<double> sum;
      for(uint32_t i = aChunk.mBegin; i < aChunk.mEnd; ++i) {
        sum += std::sin(i * 1e-3) * normal(generator);
      }
      partials[aChunk.mIndex] = sum;
    });
    NeumaierSum<double> total;
    for(double const partial : partials) {
      total += partial;
    }
    return static_cast<double>(total);
  };
  double const serial = compute(1u);
  for(uint32_t const threads : {2u, 3u, 8u}) {
    EXPECT_EQ(compute(threads), serial) << threads;
  }
}

// Each slot has its own copy of the prototype, starting on a cache line of its own.
TEST(PerThread, OneCopyPerSlotOnItsOwnCacheLine) {
  ThreadPool pool(cThreadCount);
  std::vector<uint32_t> const prototype{1u, 2u, 3u};
  deflectometry::PerThread<std::vector<uint32_t>> scratch(pool, prototype);
  ASSERT_EQ(scratch.size(), cThreadCount);
  for(uint32_t slot = 0u; slot < scratch.size(); ++slot) {
    EXPECT_EQ(scratch[slot], prototype);
    EXPECT_EQ(reinterpret_cast<std::uintptr_t>(&scratch[slot]) % 64u, 0u);
  }
  pool.forChunks(1000u, 10u, [&](Chunk const& aChunk) { scratch[aChunk.mSlot].push_back(aChunk.mIndex); });
  std::size_t chunks = 0u;
  for(uint32_t slot = 0u; slot < scratch.size(); ++slot) {
    chunks += scratch[slot].size() - prototype.size();
  }
  EXPECT_EQ(chunks, 100u);
}
