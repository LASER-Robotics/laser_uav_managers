#include <gtest/gtest.h>

#include <limits>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>

#include <laser_uav_managers/reference_horizon_buffer.hpp>

using Buffer = laser_uav_managers::ReferenceHorizonBuffer;

namespace
{
rclcpp::Time rosTime(double seconds)
{
  return rclcpp::Time(static_cast<int64_t>(seconds * 1.e9), RCL_ROS_TIME);
}

Buffer::Horizon horizon()
{
  Buffer::Horizon message;
  message.header.frame_id = "map";
  message.header.stamp = rosTime(100.5);
  message.episode_id = 7;
  message.dt = .05;
  message.references.resize(21);
  for (auto & reference : message.references) {
    reference.use_position = reference.use_linear_velocity = true;
    reference.pose.position.x = 1.;
    reference.twist.linear.x = 2.;
    reference.pose.orientation.w = 1.;
  }
  return message;
}

geometry_msgs::msg::TransformStamped transform(double stamp = 100.)
{
  geometry_msgs::msg::TransformStamped result;
  result.header.frame_id = "uav1/odometry";
  result.child_frame_id = "map";
  result.header.stamp = rosTime(stamp);
  result.transform.rotation.w = 1.;
  return result;
}

class ReferenceHorizonFrames : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  std::shared_ptr<rclcpp::Clock> clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  tf2_ros::Buffer transforms{clock};
  Buffer buffer{20, .05, .2, .02};
  std::string reason;
};

TEST_F(ReferenceHorizonFrames, TranslatesPointsAndRotatesVelocitiesAndEnabledOrientation)
{
  auto tf = transform();
  tf.transform.translation.x = 10.;
  tf.transform.translation.y = 20.;
  tf.transform.translation.z = 3.;
  tf.transform.rotation.w = std::sqrt(.5);
  tf.transform.rotation.z = std::sqrt(.5);
  ASSERT_TRUE(transforms.setTransform(tf, "test", true));
  auto message = horizon();
  for (auto & reference : message.references) {
    reference.use_orientation = reference.use_angular_velocity = true;
    reference.twist.angular.x = .3;
  }
  ASSERT_TRUE(buffer.store(message, "uav1/odometry", rosTime(100.5), {}, reason, &transforms)) << reason;
  const auto saved = buffer.getFresh("uav1/odometry", rosTime(100.5), {}, reason);
  ASSERT_NE(saved, nullptr);
  EXPECT_EQ(saved->episode_id, message.episode_id);
  EXPECT_EQ(saved->dt, message.dt);
  EXPECT_EQ(saved->header.stamp, message.header.stamp);
  for (const auto & reference : saved->references) {
    EXPECT_NEAR(reference.pose.position.x, 10., 1.e-12);
    EXPECT_NEAR(reference.pose.position.y, 21., 1.e-12);
    EXPECT_NEAR(reference.pose.position.z, 3., 1.e-12);
    EXPECT_NEAR(reference.twist.linear.x, 0., 1.e-12);
    EXPECT_NEAR(reference.twist.linear.y, 2., 1.e-12);
    EXPECT_NEAR(reference.pose.orientation.z, std::sqrt(.5), 1.e-12);
    EXPECT_NEAR(reference.pose.orientation.w, std::sqrt(.5), 1.e-12);
    EXPECT_EQ(reference.twist.angular.x, .3);  // Body rates stay in body axes.
    EXPECT_TRUE(reference.use_orientation);
    EXPECT_TRUE(reference.use_angular_velocity);
  }
  EXPECT_EQ(message.header.frame_id, "map");
  EXPECT_EQ(message.references[0].pose.position.x, 1.);
}

TEST_F(ReferenceHorizonFrames, SameFrameNeedsNoTfAndIsNotTransformedTwice)
{
  const auto message = horizon();
  ASSERT_TRUE(buffer.store(message, "map", rosTime(100.5), {}, reason, &transforms));
  EXPECT_EQ(*buffer.getFresh("map", rosTime(100.5), {}, reason), message);
}

TEST_F(ReferenceHorizonFrames, UsesRequestedTimestampInsteadOfLatestTransform)
{
  auto tf = transform(100.);
  ASSERT_TRUE(transforms.setTransform(tf, "test", false));
  tf.header.stamp = rosTime(101.);
  tf.transform.translation.x = 10.;
  ASSERT_TRUE(transforms.setTransform(tf, "test", false));
  ASSERT_TRUE(buffer.store(horizon(), "uav1/odometry", rosTime(100.5), {}, reason, &transforms));
  EXPECT_NEAR(buffer.getFresh("uav1/odometry", rosTime(100.5), {}, reason)->references[0].pose.position.x, 6., 1.e-12);
}

TEST_F(ReferenceHorizonFrames, MissingOrFutureTfPreservesPreviousSnapshot)
{
  auto accepted = horizon();
  accepted.header.frame_id = "uav1/odometry";
  ASSERT_TRUE(buffer.store(accepted, "uav1/odometry", rosTime(100.5), {}, reason));
  EXPECT_FALSE(buffer.store(horizon(), "uav1/odometry", rosTime(100.5), {}, reason, &transforms));
  EXPECT_NE(reason.find("TF unavailable"), std::string::npos);
  ASSERT_TRUE(transforms.setTransform(transform(), "test", false));
  EXPECT_FALSE(buffer.store(horizon(), "uav1/odometry", rosTime(100.5), {}, reason, &transforms));
  EXPECT_EQ(*buffer.getFresh("uav1/odometry", rosTime(100.5), {}, reason), accepted);
}

TEST_F(ReferenceHorizonFrames, PreservesDisabledFieldsAndRejectsInvalidEnabledFields)
{
  auto tf = transform();
  tf.transform.rotation.w = 0.;
  tf.transform.rotation.z = 1.;
  ASSERT_TRUE(transforms.setTransform(tf, "test", true));
  auto message = horizon();
  ASSERT_TRUE(buffer.store(message, "uav1/odometry", rosTime(100.5), {}, reason, &transforms));
  EXPECT_EQ(buffer.getFresh("uav1/odometry", rosTime(100.5), {}, reason)->references[0].pose.orientation,
    message.references[0].pose.orientation);
  message.references[0].use_orientation = true;
  message.references[0].pose.orientation.w = 2.;
  EXPECT_FALSE(buffer.store(message, "uav1/odometry", rosTime(100.5), {}, reason, &transforms));
  EXPECT_NE(reason.find("unit quaternion"), std::string::npos);
}

TEST_F(ReferenceHorizonFrames, KeepsTimestampAndFrameValidation)
{
  ASSERT_TRUE(transforms.setTransform(transform(), "test", true));
  auto message = horizon();
  EXPECT_FALSE(buffer.store(message, "uav1/odometry", rosTime(101.), {}, reason, &transforms));
  message.header.stamp.nanosec = 1000000000U;
  EXPECT_FALSE(buffer.store(message, "uav1/odometry", rosTime(100.5), {}, reason, &transforms));
  message = horizon();
  message.header.frame_id.clear();
  EXPECT_FALSE(buffer.store(message, "uav1/odometry", rosTime(100.5), {}, reason, &transforms));
  EXPECT_FALSE(buffer.store(horizon(), "", rosTime(100.5), {}, reason, &transforms));
}

TEST_F(ReferenceHorizonFrames, RejectsOverflowAfterTransformation)
{
  auto tf = transform();
  tf.transform.translation.x = std::numeric_limits<double>::max();
  ASSERT_TRUE(transforms.setTransform(tf, "test", true));
  auto message = horizon();
  message.references[0].pose.position.x = std::numeric_limits<double>::max();
  EXPECT_FALSE(buffer.store(message, "uav1/odometry", rosTime(100.5), {}, reason, &transforms));
  EXPECT_NE(reason.find("non-finite"), std::string::npos);
}

TEST_F(ReferenceHorizonFrames, FilterWaitsForDelayedTfAndPreservesReceptionTime)
{
  auto node = rclcpp::Node::make_shared("reference_horizon_frame_test");
  transforms.setCreateTimerInterface(std::make_shared<tf2_ros::CreateTimerROS>(
    node->get_node_base_interface(), node->get_node_timers_interface()));
  tf2_ros::MessageFilter<Buffer::Horizon> filter(transforms, "uav1/odometry", 10,
    node->get_node_logging_interface(), node->get_node_clock_interface(), std::chrono::seconds(1));
  bool delivered = false;
  filter.registerCallback(std::function<void(const message_filters::MessageEvent<const Buffer::Horizon> &)>(
    [&](const message_filters::MessageEvent<const Buffer::Horizon> & event) {
      delivered = true;
      EXPECT_EQ(event.getReceiptTime().nanoseconds(), 12345);
      EXPECT_TRUE(buffer.store(*event.getMessage(), "uav1/odometry", rosTime(100.5), {}, reason, &transforms)) << reason;
    }));
  ASSERT_TRUE(transforms.setTransform(transform(), "test", false));
  filter.add(message_filters::MessageEvent<const Buffer::Horizon>(
    std::make_shared<const Buffer::Horizon>(horizon()), rclcpp::Time(int64_t{12345}, RCL_STEADY_TIME)));
  EXPECT_FALSE(delivered);
  ASSERT_TRUE(transforms.setTransform(transform(101.), "test", false));
  EXPECT_TRUE(delivered);
  EXPECT_NE(buffer.getFresh("uav1/odometry", rosTime(100.5), {}, reason), nullptr);
}
}  // namespace
