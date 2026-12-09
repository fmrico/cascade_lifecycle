// Copyright 2019 Intelligent Robotics Lab
// Copyright 2021 Homalozoa, Xiaomi Inc
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and

#include <chrono>
#include <memory>
#include <string>

#include "rclcpp_cascade_lifecycle/rclcpp_cascade_lifecycle.hpp"

#include "rclcpp/rclcpp.hpp"

#include "gtest/gtest.h"

namespace
{

using rclcpp_cascade_lifecycle::CascadeLifecycleNode;

std::shared_ptr<CascadeLifecycleNode> make_node(const std::string & name)
{
  return std::make_shared<CascadeLifecycleNode>(
    name, rclcpp::NodeOptions().use_intra_process_comms(true));
}

void spin_for(rclcpp::Executor & executor, double seconds)
{
  rclcpp::Rate rate(10);
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() <
    seconds)
  {
    executor.spin_some();
    rate.sleep();
  }
}

}  // namespace

TEST(rclcpp_cascade_lifecycle_intra_process, activations_managing_basic)
{
  // The default mode (duplicate names allowed) must be accepted by intra-process
  auto node_a = make_node("node_A");
  auto node_b = make_node("node_B");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_a->get_node_base_interface());
  executor.add_node(node_b->get_node_base_interface());

  node_a->add_activation("node_B");
  spin_for(executor, 2.0);

  ASSERT_EQ(node_a->get_activations().size(), 1u);
  ASSERT_EQ(node_b->get_activators().size(), 1u);
}

TEST(rclcpp_cascade_lifecycle_intra_process, activations_managing_late_joining)
{
  auto node_a = make_node("node_A");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_a->get_node_base_interface());

  node_a->add_activation("node_B");
  spin_for(executor, 1.0);

  // Created after the activation was published: it gets it from the durable history
  auto node_b = make_node("node_B");
  executor.add_node(node_b->get_node_base_interface());
  spin_for(executor, 2.0);

  ASSERT_EQ(node_b->get_activators().size(), 1u);
}

TEST(rclcpp_cascade_lifecycle_intra_process, activations_chained)
{
  auto node_a = make_node("node_A");
  auto node_b = make_node("node_B");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_a->get_node_base_interface());
  executor.add_node(node_b->get_node_base_interface());

  node_a->add_activation("node_B");
  spin_for(executor, 2.0);

  node_a->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  spin_for(executor, 2.0);
  ASSERT_EQ(node_a->get_current_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node_b->get_current_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  node_a->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE);
  spin_for(executor, 2.0);
  ASSERT_EQ(node_a->get_current_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(node_b->get_current_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  node_a->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_DEACTIVATE);
  spin_for(executor, 2.0);
  ASSERT_EQ(node_a->get_current_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node_b->get_current_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
