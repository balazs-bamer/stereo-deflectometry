// Timestamp: reading ISO 8601 dates with a UTC offset, rejecting other forms, and writing them back as read.

#include "util/Timestamp.h"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <string>


namespace {

using namespace std::chrono_literals;
using deflectometry::Timestamp;

Timestamp read(std::string const& aText) {
  return Timestamp::read(YAML::Load(aText));
}

TEST(Timestamp, ReadsTheMomentAndTheOffset) {
  Timestamp const local = read("2026-12-05T18:49:57+01:00");
  EXPECT_EQ(local.mTime, std::chrono::sys_days{2026y / 12 / 5} + 17h + 49min + 57s);
  EXPECT_EQ(local.mOffset, 60min);
  Timestamp const west = read("2026-12-05T14:19:57-03:30");
  EXPECT_EQ(west.mTime, local.mTime);
  EXPECT_EQ(west.mOffset, -210min);
  Timestamp const utc = read("2026-12-05T17:49:57Z");
  EXPECT_EQ(utc.mTime, local.mTime);
  EXPECT_EQ(utc.mOffset, 0min);
  // The same moment, written differently, so not equal.
  EXPECT_NE(local, utc);
}

TEST(Timestamp, CrossesDayAndYearBoundaries) {
  EXPECT_EQ(read("2026-01-01T00:30:00+01:00").mTime, std::chrono::sys_days{2025y / 12 / 31} + 23h + 30min);
  EXPECT_EQ(read("2025-12-31T23:30:00-01:00").mTime, std::chrono::sys_days{2026y / 1 / 1} + 30min);
  EXPECT_NO_THROW(read("2028-02-29T12:00:00+01:00"));
}

TEST(Timestamp, WritesBackWhatItRead) {
  for(std::string const text : {"2026-12-05T18:49:57+01:00", "2026-12-05T14:19:57-03:30", "2026-01-01T00:30:00+01:00",
                                "0999-03-04T05:06:07+14:00", "2026-12-05T17:49:57+00:00"}) {
    EXPECT_EQ(read(text).toString(), text);
  }
  EXPECT_EQ(read("2026-12-05T17:49:57Z").toString(), "2026-12-05T17:49:57+00:00");
}

TEST(Timestamp, RejectsOtherForms) {
  for(std::string const wrong : {"''", "2026-12-05", "2026-12-05T18:49:57", "2026-12-05 18:49:57+01:00",
                                 "2026-12-05t18:49:57+01:00", "2026-12-05T18:49:57z", "2026-12-05T18:49:57.5+01:00",
                                 "2026-12-05T18:49:57+0100", "2026-12-05T18:49+01:00", "26-12-05T18:49:57+01:00",
                                 "-026-12-05T18:49:57+01:00", "2026-1x-05T18:49:57+01:00", "[2026, 12, 5]",
                                 "{date: 2026-12-05T18:49:57+01:00}"}) {
    EXPECT_THROW(read(wrong), YAML::RepresentationException) << wrong;
  }
}

TEST(Timestamp, RejectsImpossibleDatesAndTimes) {
  for(std::string const wrong : {"2026-02-29T12:00:00+01:00", "2026-13-05T18:49:57+01:00", "2026-00-05T18:49:57+01:00",
                                 "2026-12-32T18:49:57+01:00", "2026-12-00T18:49:57+01:00", "2026-12-05T24:00:00+01:00",
                                 "2026-12-05T18:60:00+01:00", "2026-12-05T18:49:60+01:00", "2026-12-05T18:49:57+24:00",
                                 "2026-12-05T18:49:57+01:60"}) {
    EXPECT_THROW(read(wrong), YAML::RepresentationException) << wrong;
  }
}

} // namespace
