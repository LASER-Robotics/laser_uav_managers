#include <gtest/gtest.h>

#include <limits>
#include <laser_uav_managers/reference_horizon_buffer.hpp>

using Buffer = laser_uav_managers::ReferenceHorizonBuffer;

namespace
{
rclcpp::Time rosTime(double seconds)
{
  return rclcpp::Time(static_cast<int64_t>(seconds * 1.e9), RCL_ROS_TIME);
}

Buffer::Clock::time_point wallTime(double seconds)
{
  return Buffer::Clock::time_point(
    std::chrono::duration_cast<Buffer::Clock::duration>(std::chrono::duration<double>(seconds)));
}

Buffer::Horizon horizon(double stamp = 100.)
{
  Buffer::Horizon result;
  result.header.stamp = rosTime(stamp);
  result.header.frame_id = "world";
  result.episode_id = 7;
  result.dt = .05;
  result.references.resize(21);
  for (std::size_t k = 0; k < result.references.size(); ++k) {
    auto & reference = result.references[k];
    reference.use_position = true;
    reference.use_linear_velocity = true;
    reference.pose.position.x = static_cast<double>(k);
    reference.pose.orientation.w = 1.;
    reference.twist.linear.x = 1.;
  }
  return result;
}
}  // namespace

TEST(ReferenceHorizonBuffer, StoresIndependentSnapshotAndAcceptsFinalHold)
{
  Buffer buffer(20, .05, .2, .02);
  std::string reason;
  auto input = horizon();
  ASSERT_TRUE(buffer.store(input, "world", rosTime(100.), wallTime(0.), reason));
  input.references[0].pose.position.x = 999.;
  auto saved = buffer.getFresh("world", rosTime(100.1), wallTime(.1), reason);
  ASSERT_NE(saved, nullptr);
  EXPECT_EQ(saved->references[0].pose.position.x, 0.);
  for (auto & reference : input.references) {
    reference = input.references[0];
    reference.twist.linear.x = 0.;
  }
  EXPECT_TRUE(buffer.store(input, "world", rosTime(100.), wallTime(.1), reason));
  EXPECT_EQ(saved->references[0].pose.position.x, 0.);
}

TEST(ReferenceHorizonBuffer, RejectsMalformedMessagesWithoutReplacingSnapshot)
{
  Buffer buffer(20, .05, .2, .02);
  std::string reason;
  ASSERT_TRUE(buffer.store(horizon(), "world", rosTime(100.), wallTime(0.), reason));
  const auto check = [&](Buffer::Horizon bad) {
      bad.episode_id = 99;
      EXPECT_FALSE(buffer.store(bad, "world", rosTime(100.), wallTime(.1), reason));
      const auto saved = buffer.getFresh("world", rosTime(100.), wallTime(.15), reason);
      ASSERT_NE(saved, nullptr);
      EXPECT_EQ(saved->episode_id, 7U);
    };
  auto bad = horizon(); bad.references.pop_back(); check(bad);
  bad = horizon(); bad.references.push_back(bad.references[0]); check(bad);
  bad = horizon(); bad.dt = .1; check(bad);
  bad = horizon(); bad.dt = std::numeric_limits<double>::quiet_NaN(); check(bad);
  bad = horizon(); bad.header.frame_id = "map"; check(bad);
  bad = horizon(); bad.header.frame_id.clear(); check(bad);
  check(horizon(99.7));
  check(horizon(100.03));
  bad = horizon(); bad.header.stamp.sec = -1; check(bad);
  bad = horizon(); bad.header.stamp.nanosec = 1000000000U; check(bad);
  for (std::size_t k : {0U, 20U}) {
    bad = horizon(); bad.references[k].pose.position.z = NAN; check(bad);
    bad = horizon(); bad.references[k].twist.linear.y = INFINITY; check(bad);
    bad = horizon(); bad.references[k].use_position = false; check(bad);
    bad = horizon(); bad.references[k].use_linear_velocity = false; check(bad);
    bad = horizon(); bad.references[k].use_individual_thrust = true; check(bad);
    bad = horizon(); bad.references[k].use_orientation = true;
    bad.references[k].pose.orientation.w = 0.; check(bad);
    bad = horizon(); bad.references[k].use_angular_velocity = true;
    bad.references[k].twist.angular.z = NAN; check(bad);
  }
  EXPECT_EQ(buffer.getFresh("world", rosTime(100.), wallTime(.21), reason), nullptr);
}

TEST(ReferenceHorizonBuffer, RequiresFreshRosTimestampAndReceptionIndependently)
{
  Buffer buffer(20, .05, .2, .02);
  std::string reason;
  ASSERT_TRUE(buffer.store(horizon(), "world", rosTime(100.), wallTime(0.), reason));
  EXPECT_EQ(buffer.getFresh("world", rosTime(100.21), wallTime(.01), reason), nullptr);
  EXPECT_EQ(buffer.getFresh("world", rosTime(100.), wallTime(.21), reason), nullptr);
  EXPECT_EQ(buffer.getFresh("map", rosTime(100.), wallTime(.01), reason), nullptr);
  EXPECT_EQ(buffer.getFresh("", rosTime(100.), wallTime(.01), reason), nullptr);
  EXPECT_EQ(buffer.getFresh("world", rosTime(99.9), wallTime(.01), reason), nullptr);
  EXPECT_EQ(buffer.getFresh("world", rosTime(100.), wallTime(-.01), reason), nullptr);
}

TEST(ReferenceHorizonBuffer, PausedRosClockAllowsEqualTimestampHeartbeats)
{
  Buffer buffer(20, .05, .2, .02);
  std::string reason;
  EXPECT_TRUE(buffer.store(horizon(), "world", rosTime(100.), wallTime(0.), reason));
  EXPECT_TRUE(buffer.store(horizon(), "world", rosTime(100.), wallTime(.15), reason));
  EXPECT_NE(buffer.getFresh("world", rosTime(100.), wallTime(.3), reason), nullptr);
  EXPECT_FALSE(buffer.store(horizon(99.99), "world", rosTime(100.), wallTime(.31), reason));
  EXPECT_EQ(buffer.getFresh("world", rosTime(100.), wallTime(.36), reason), nullptr);
}

TEST(ReferenceHorizonBuffer, AllowsClockRewindAndProducerRestart)
{
  Buffer buffer(20, .05, .2, .02);
  std::string reason;
  EXPECT_TRUE(buffer.store(horizon(), "world", rosTime(100.), wallTime(0.), reason));
  EXPECT_TRUE(buffer.store(horizon(10.), "world", rosTime(10.), wallTime(.01), reason));
  auto restarted = horizon(10.01);
  restarted.episode_id = 1;
  EXPECT_TRUE(buffer.store(restarted, "world", rosTime(10.01), wallTime(.02), reason));
  EXPECT_FALSE(buffer.store(horizon(10.), "world", rosTime(10.01), wallTime(.03), reason));
  EXPECT_TRUE(buffer.store(horizon(10.), "world", rosTime(10.01), wallTime(.23), reason));
}

TEST(ReferenceHorizonBuffer, ClearDropsSnapshotAndZeroRosTimeIsValid)
{
  Buffer buffer(20, .05, .2, .02);
  std::string reason;
  EXPECT_EQ(buffer.getFresh("world", rosTime(0.), wallTime(0.), reason), nullptr);
  EXPECT_TRUE(buffer.store(horizon(0.), "world", rosTime(0.), wallTime(0.), reason));
  buffer.clear();
  EXPECT_EQ(buffer.getFresh("world", rosTime(0.), wallTime(0.), reason), nullptr);
}

TEST(ReferenceHorizonBuffer, InvalidConfigurationFailsEarly)
{
  EXPECT_THROW(Buffer(0, .05, .2, .02), std::invalid_argument);
  EXPECT_THROW(Buffer(1001, .05, .2, .02), std::invalid_argument);
  EXPECT_THROW(Buffer(20, 0., .2, .02), std::invalid_argument);
  EXPECT_THROW(Buffer(20, NAN, .2, .02), std::invalid_argument);
  EXPECT_THROW(Buffer(20, .05, 0., .02), std::invalid_argument);
  EXPECT_THROW(Buffer(20, .05, .2, -.02), std::invalid_argument);
  EXPECT_THROW(Buffer(20, .05, .2, INFINITY), std::invalid_argument);
}
