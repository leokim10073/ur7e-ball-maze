// When the planner replans: the ball outside every corridor for a few frames, or a no-path retry.
#include <gtest/gtest.h>

#include <stdexcept>

#include "maze_planning/replan_monitor.hpp"

using namespace maze_planning;

namespace
{

Route two_corridors()
{
  Route r;
  r.points = {{0.01, 0.01}, {0.09, 0.15}};
  r.arc_length = {0.0, 0.16};
  r.corridors = {{0.0, 0.1, 0.0, 0.02}, {0.08, 0.1, 0.0, 0.2}};
  r.pose_corridor = {0, 1};
  return r;
}

constexpr double kOutX = 0.05, kOutY = 0.03;  // 10 mm above corridor 0, left of corridor 1

}  // namespace

TEST(ReplanMonitorTest, InsideNeverReplans)
{
  ReplanMonitor m(ReplanParams{});
  m.route_planned(two_corridors(), 0.0);
  for (int i = 0; i < 10; ++i) {
    EXPECT_FALSE(m.should_replan(0.05, 0.01, 0.1 * i));
  }
}

TEST(ReplanMonitorTest, WithinMarginNeverReplans)
{
  ReplanMonitor m(ReplanParams{});
  m.route_planned(two_corridors(), 0.0);
  for (int i = 0; i < 10; ++i) {
    EXPECT_FALSE(m.should_replan(0.05, 0.022, 0.1 * i));  // 2 mm out, margin 3 mm
  }
}

TEST(ReplanMonitorTest, ShortExcursionResets)
{
  ReplanMonitor m(ReplanParams{});
  m.route_planned(two_corridors(), 0.0);
  EXPECT_FALSE(m.should_replan(kOutX, kOutY, 0.1));
  EXPECT_FALSE(m.should_replan(kOutX, kOutY, 0.2));
  EXPECT_FALSE(m.should_replan(0.05, 0.01, 0.3));
  EXPECT_FALSE(m.should_replan(kOutX, kOutY, 0.4));
  EXPECT_FALSE(m.should_replan(kOutX, kOutY, 0.5));
}

TEST(ReplanMonitorTest, ReplansAfterFramesThenRestarts)
{
  ReplanMonitor m(ReplanParams{});
  m.route_planned(two_corridors(), 0.0);
  EXPECT_FALSE(m.should_replan(kOutX, kOutY, 0.1));
  EXPECT_FALSE(m.should_replan(kOutX, kOutY, 0.2));
  EXPECT_TRUE(m.should_replan(kOutX, kOutY, 0.3));
  m.route_planned(two_corridors(), 0.3);
  EXPECT_FALSE(m.should_replan(kOutX, kOutY, 0.4));
  EXPECT_FALSE(m.should_replan(kOutX, kOutY, 0.5));
  EXPECT_TRUE(m.should_replan(kOutX, kOutY, 0.6));
}

// The burst seen in the closed loop: after a U-turn the ball drifts just outside narrow corridors,
// every new route starts at the ball, and the ball leaves it again a few frames later.
TEST(ReplanMonitorTest, DriftingBallDoesNotReplanInBursts)
{
  ReplanParams params;
  params.min_period = 0.4;
  ReplanMonitor m(params);
  m.route_planned(two_corridors(), 0.0);
  int replans = 0;
  for (int i = 1; i <= 18; ++i) {  // from t = 1 s, 0.3 s of ball states at 60 Hz outside every route
    const double t = 1.0 + i / 60.0;
    if (m.should_replan(kOutX + 0.001 * i, kOutY, t)) {
      ++replans;
      m.route_planned(two_corridors(), t);
    }
  }
  EXPECT_EQ(replans, 1);
}

TEST(ReplanMonitorTest, MinPeriodThenFramesAgain)
{
  ReplanParams params;
  params.min_period = 0.4;
  ReplanMonitor m(params);
  m.route_planned(two_corridors(), 1.0);
  EXPECT_FALSE(m.should_replan(kOutX, kOutY, 1.1));
  EXPECT_FALSE(m.should_replan(kOutX, kOutY, 1.2));
  EXPECT_FALSE(m.should_replan(kOutX, kOutY, 1.3));  // 3 frames outside, but within min_period
  EXPECT_FALSE(m.should_replan(kOutX, kOutY, 1.45));  // min_period over: frames only start counting
  EXPECT_FALSE(m.should_replan(kOutX, kOutY, 1.5));
  EXPECT_TRUE(m.should_replan(kOutX, kOutY, 1.55));
}

TEST(ReplanMonitorTest, MinPeriodDoesNotDelayNoPathRetry)
{
  ReplanParams params;
  params.min_period = 1.0;
  ReplanMonitor m(params);
  m.route_planned(Route{}, 1.0);
  EXPECT_TRUE(m.should_replan(0.05, 0.01, 1.5));
}

TEST(ReplanMonitorTest, NoPathRetriesAfterPeriod)
{
  ReplanMonitor m(ReplanParams{});
  m.route_planned(Route{}, 1.0);
  EXPECT_FALSE(m.should_replan(0.05, 0.01, 1.4));
  EXPECT_TRUE(m.should_replan(0.05, 0.01, 1.5));
  m.route_planned(Route{}, 1.5);
  EXPECT_FALSE(m.should_replan(0.05, 0.01, 1.6));
}

TEST(ReplanMonitorTest, NothingPlannedNeverReplans)
{
  ReplanMonitor m(ReplanParams{});
  for (int i = 0; i < 5; ++i) {
    EXPECT_FALSE(m.should_replan(kOutX, kOutY, 0.1 * i));
  }
}

TEST(ReplanMonitorTest, RejectsBadParams)
{
  ReplanParams margin;
  margin.outside_margin = -0.001;
  EXPECT_THROW(ReplanMonitor{margin}, std::invalid_argument);
  ReplanParams frames;
  frames.outside_frames = 0;
  EXPECT_THROW(ReplanMonitor{frames}, std::invalid_argument);
  ReplanParams period;
  period.no_path_retry_period = 0.0;
  EXPECT_THROW(ReplanMonitor{period}, std::invalid_argument);
  ReplanParams min_period;
  min_period.min_period = -0.1;
  EXPECT_THROW(ReplanMonitor{min_period}, std::invalid_argument);
}
