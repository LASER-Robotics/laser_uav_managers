#include <gtest/gtest.h>

#include <memory>

#include <laser_uav_managers/reference_horizon_selector.hpp>

using Selector = laser_uav_managers::ReferenceHorizonSelector;
using Horizon = laser_uav_multi_drones::msg::ReferenceHorizon;

namespace
{
const Selector::FlightState cruise{true, true, false, false, false};
laser_msgs::msg::ReferenceState hover(double x)
{
  laser_msgs::msg::ReferenceState state;
  state.use_position = state.use_linear_velocity = true;
  state.use_orientation = state.use_angular_velocity = true;
  state.pose.position.x = x;
  state.pose.orientation.w = 1.;
  return state;
}

Horizon::ConstSharedPtr horizon()
{
  Horizon message;
  message.references.resize(21);
  for (std::size_t k = 0; k < message.references.size(); ++k) {
    auto & state = message.references[k];
    state.use_position = state.use_linear_velocity = true;
    state.pose.position.x = .05 * static_cast<double>(k);
    state.twist.linear.x = .4;
    state.pose.orientation.w = 1.;
  }
  return std::make_shared<const Horizon>(message);
}
}  // namespace

TEST(ReferenceHorizonSelector, ProceduresAndDefaultSourceKeepPlannerPriority)
{
  Selector selector(20);
  const auto fresh = horizon();
  EXPECT_EQ(selector.select(false, cruise, fresh, hover(2.), "world").source,
    Selector::Source::Planner);
  for (const Selector::FlightState flight : {
      Selector::FlightState{false, true, false, false, false},
      Selector::FlightState{true, false, false, false, false},
      Selector::FlightState{true, true, true, false, false},
      Selector::FlightState{true, true, false, true, false},
      Selector::FlightState{true, true, false, false, true}})
  {
    const auto selected = selector.select(true, flight, fresh, hover(2.), "world");
    EXPECT_EQ(selected.source, Selector::Source::Planner);
    EXPECT_TRUE(selected.references.empty());
  }
}

TEST(ReferenceHorizonSelector, PreservesEveryExternalSampleAndItsFlags)
{
  Selector selector(20);
  const auto fresh = horizon();
  const auto selected = selector.select(true, cruise, fresh, hover(9.), "world");
  EXPECT_EQ(selected.source, Selector::Source::External);
  EXPECT_EQ(selected.references, fresh->references);
}

TEST(ReferenceHorizonSelector, MissingInputLatchesMeasuredPoseWithZeroVelocities)
{
  Selector selector(20);
  auto selected = selector.select(true, cruise, nullptr, hover(2.), "world");
  EXPECT_EQ(selected.source, Selector::Source::Hold);
  EXPECT_EQ(selected.references.size(), 21U);
  selected = selector.select(true, cruise, nullptr, hover(3.), "world");
  for (const auto & state : selected.references) {
    EXPECT_EQ(state, hover(2.));
  }
}

TEST(ReferenceHorizonSelector, RecoveryAndFrameChangeCaptureANewHoldPose)
{
  Selector selector(20);
  selector.select(true, cruise, nullptr, hover(2.), "world");
  selector.select(true, cruise, horizon(), hover(3.), "world");
  auto selected = selector.select(true, cruise, nullptr, hover(4.), "world");
  EXPECT_EQ(selected.references[0], hover(4.));
  selected = selector.select(true, cruise, nullptr, hover(5.), "map");
  EXPECT_EQ(selected.references[0], hover(5.));
}

TEST(ReferenceHorizonSelector, ProcedureTransitionAndLifecycleResetDropTheHold)
{
  Selector selector(20);
  selector.select(true, cruise, nullptr, hover(2.), "world");
  selector.select(true, {true, true, false, true, false}, nullptr, hover(3.), "world");
  auto selected = selector.select(true, cruise, nullptr, hover(4.), "world");
  EXPECT_EQ(selected.references[0], hover(4.));
  selector.reset();
  selected = selector.select(true, cruise, nullptr, hover(5.), "world");
  EXPECT_EQ(selected.references[0], hover(5.));
}
