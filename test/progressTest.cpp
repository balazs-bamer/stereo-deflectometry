// Progress reporting and cancellation through Observer and ProgressScope, alone and in Deflectometry::run.

#include "Deflectometry.h"
#include "util/Progress.h"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>


namespace {

// Records everything reported. Cancelled once aCancelAfter progress reports have arrived.
class RecordingObserver final : public deflectometry::Observer {
private:
  mutable std::mutex mMutex;
  std::size_t        mCancelAfter;

public:
  std::vector<double>      mFractions;
  std::vector<std::string> mMessages;

  explicit RecordingObserver(std::size_t const aCancelAfter = SIZE_MAX) : mCancelAfter(aCancelAfter) {}

  void progress(double const aFraction) override {
    std::lock_guard const lock(mMutex);
    mFractions.push_back(aFraction);
  }

  void message(std::string const& aText) override {
    std::lock_guard const lock(mMutex);
    mMessages.push_back(aText);
  }

  bool cancelled() const override {
    std::lock_guard const lock(mMutex);
    return mFractions.size() >= mCancelAfter;
  }
};

TEST(ProgressScope, NestedScopesMapIntoTheParentRange) {
  RecordingObserver observer;
  deflectometry::ProgressScope const whole(observer);
  deflectometry::ProgressScope const fit(whole, .5, 1.);
  deflectometry::ProgressScope const iteration(fit, .2, .4);
  whole.step(.25);
  fit.step(0.);
  fit.step(.5);
  iteration.step(.5);
  iteration.step(-1.);  // clamped
  iteration.step(2.);
  ASSERT_EQ(observer.mFractions.size(), 6u);
  EXPECT_DOUBLE_EQ(observer.mFractions[0], .25);
  EXPECT_DOUBLE_EQ(observer.mFractions[1], .5);
  EXPECT_DOUBLE_EQ(observer.mFractions[2], .75);
  EXPECT_DOUBLE_EQ(observer.mFractions[3], .65);
  EXPECT_DOUBLE_EQ(observer.mFractions[4], .6);
  EXPECT_DOUBLE_EQ(observer.mFractions[5], .7);
}

TEST(ProgressScope, StepReportsThenThrowsWhenCancelled) {
  RecordingObserver observer(2u);
  deflectometry::ProgressScope const whole(observer);
  EXPECT_NO_THROW(whole.step(.1));
  EXPECT_NO_THROW(whole.checkCancelled());
  EXPECT_THROW(whole.step(.2), deflectometry::Cancelled);
  EXPECT_THROW(whole.checkCancelled(), deflectometry::Cancelled);
  EXPECT_EQ(observer.mFractions.size(), 2u);
}

TEST(ProgressState, KeepsTheLatestStateAndTakesCancelFromAnotherThread) {
  deflectometry::ProgressState state;
  deflectometry::ProgressScope const whole(state);
  EXPECT_FALSE(state.cancelled());
  whole.message("first");
  whole.message("second");
  whole.step(.3);
  EXPECT_DOUBLE_EQ(state.getProgress(), .3);
  EXPECT_EQ(state.getMessage(), "second");
  std::thread([&state]() { state.cancel(); }).join();
  EXPECT_TRUE(state.cancelled());
  EXPECT_THROW(whole.step(.4), deflectometry::Cancelled);
  EXPECT_DOUBLE_EQ(state.getProgress(), .4);
}

class DeflectometryRun : public ::testing::Test {
protected:
  deflectometry::Deflectometry mExperiment{
    YAML::LoadFile(DEFLECTOMETRY_TEST_SOURCE_DIR "/idealSimulationPhase3ThbSpline.yaml")};
};

TEST_F(DeflectometryRun, ReportsFromZeroToOneWithoutGoingBack) {
  RecordingObserver observer;
  mExperiment.run(observer);
  ASSERT_FALSE(observer.mFractions.empty());
  EXPECT_FALSE(observer.mMessages.empty());
  EXPECT_DOUBLE_EQ(observer.mFractions.front(), 0.);
  EXPECT_DOUBLE_EQ(observer.mFractions.back(), 1.);
  for(std::size_t i = 1u; i < observer.mFractions.size(); ++i) {
    EXPECT_LE(observer.mFractions[i - 1u], observer.mFractions[i]) << "report " << i;
  }
}

TEST_F(DeflectometryRun, StopsAtTheFirstCheckWhenCancelled) {
  RecordingObserver observer(1u);
  EXPECT_THROW(mExperiment.run(observer), deflectometry::Cancelled);
  EXPECT_EQ(observer.mFractions.size(), 1u);
}

} // namespace
