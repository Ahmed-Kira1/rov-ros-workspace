// Copyright 2026
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.

#include "rov_gazebo_plugins/rov_thruster_plugin.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace rov_gazebo_plugins
{

RovThrusterPlugin::RovThrusterPlugin() = default;

RovThrusterPlugin::~RovThrusterPlugin()
{
  update_connection_.reset();
}

void RovThrusterPlugin::Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf)
{
  model_ = model;
  if (!model_) {
    gzerr << "RovThrusterPlugin: model pointer is null\n";
    return;
  }

  ros_node_ = gazebo_ros::Node::Get(sdf);
  if (!ros_node_) {
    gzerr << "RovThrusterPlugin: failed to create gazebo_ros::Node\n";
    return;
  }

  const std::string body_name =
    sdf->HasElement("body_link") ? sdf->Get<std::string>("body_link") : "base_link";
  body_link_ = model_->GetLink(body_name);
  if (!body_link_) {
    RCLCPP_ERROR(
      ros_node_->get_logger(),
      "RovThrusterPlugin: link '%s' not found on model '%s'",
      body_name.c_str(), model_->GetName().c_str());
    return;
  }

  if (sdf->HasElement("command_timeout")) {
    command_timeout_ = sdf->Get<double>("command_timeout");
  }
  if (command_timeout_ < 0.0) {
    RCLCPP_WARN(
      ros_node_->get_logger(),
      "RovThrusterPlugin: command_timeout < 0 is invalid; using 0.5 s");
    command_timeout_ = 0.5;
  }

  // Nested <thruster> blocks from xacro / simple_rov.yaml.
  for (sdf::ElementPtr t = sdf->GetElement("thruster"); t; t = t->GetNextElement("thruster")) {
    ThrusterChannel ch;
    if (!t->HasElement("name")) {
      RCLCPP_ERROR(ros_node_->get_logger(), "RovThrusterPlugin: thruster missing <name>");
      continue;
    }
    ch.name = t->Get<std::string>("name");
    ch.position = t->HasElement("position") ?
      t->Get<ignition::math::Vector3d>("position") : ignition::math::Vector3d::Zero;
    ch.axis = t->HasElement("axis") ?
      t->Get<ignition::math::Vector3d>("axis") : ignition::math::Vector3d(1, 0, 0);
    const double axis_norm = ch.axis.Length();
    if (axis_norm < 1e-9) {
      RCLCPP_ERROR(
        ros_node_->get_logger(),
        "RovThrusterPlugin: thruster '%s' has zero-length axis; skipping", ch.name.c_str());
      continue;
    }
    ch.axis /= axis_norm;
    if (t->HasElement("min_thrust")) {
      ch.min_thrust = t->Get<double>("min_thrust");
    }
    if (t->HasElement("max_thrust")) {
      ch.max_thrust = t->Get<double>("max_thrust");
    }
    if (!(ch.min_thrust < ch.max_thrust)) {
      RCLCPP_ERROR(
        ros_node_->get_logger(),
        "RovThrusterPlugin: thruster '%s' has min_thrust >= max_thrust; skipping",
        ch.name.c_str());
      continue;
    }

    const std::string topic = "thrusters/" + ch.name + "/cmd_thrust";
    const size_t index = thrusters_.size();
    ch.sub = ros_node_->create_subscription<std_msgs::msg::Float64>(
      topic, rclcpp::QoS(10),
      [this, index](const std_msgs::msg::Float64::SharedPtr msg) {
        OnThrustMsg(index, msg);
      });

    thrusters_.push_back(std::move(ch));
    RCLCPP_INFO(
      ros_node_->get_logger(),
      "RovThrusterPlugin: thruster '%s' listening on '%s' "
      "(pos=[%.3f %.3f %.3f], axis=[%.3f %.3f %.3f], limits=[%.1f %.1f] N)",
      thrusters_.back().name.c_str(),
      thrusters_.back().sub->get_topic_name(),
      thrusters_.back().position.X(), thrusters_.back().position.Y(),
      thrusters_.back().position.Z(),
      thrusters_.back().axis.X(), thrusters_.back().axis.Y(), thrusters_.back().axis.Z(),
      thrusters_.back().min_thrust, thrusters_.back().max_thrust);
  }

  if (thrusters_.empty()) {
    RCLCPP_ERROR(ros_node_->get_logger(), "RovThrusterPlugin: no valid thrusters configured");
    return;
  }

  RCLCPP_INFO(
    ros_node_->get_logger(),
    "RovThrusterPlugin: loaded %zu thruster(s) on '%s::%s', command_timeout=%.2f s",
    thrusters_.size(), model_->GetName().c_str(), body_link_->GetName().c_str(),
    command_timeout_);

  update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
    std::bind(&RovThrusterPlugin::OnUpdate, this));
}

void RovThrusterPlugin::OnThrustMsg(size_t index, const std_msgs::msg::Float64::SharedPtr msg)
{
  if (!msg || !model_ || !model_->GetWorld()) {
    return;
  }
  const double sim_time = model_->GetWorld()->SimTime().Double();
  std::lock_guard<std::mutex> lock(mutex_);
  if (index >= thrusters_.size()) {
    return;
  }
  auto & ch = thrusters_[index];
  double cmd = msg->data;
  if (!std::isfinite(cmd)) {
    RCLCPP_WARN_THROTTLE(
      ros_node_->get_logger(), *ros_node_->get_clock(), 2000,
      "RovThrusterPlugin: thruster '%s' received non-finite command; treating as 0",
      ch.name.c_str());
    cmd = 0.0;
  }
  ch.command = std::clamp(cmd, ch.min_thrust, ch.max_thrust);
  ch.last_msg_time = sim_time;
  if (ch.command != cmd) {
    RCLCPP_WARN_THROTTLE(
      ros_node_->get_logger(), *ros_node_->get_clock(), 2000,
      "RovThrusterPlugin: thruster '%s' command %.3f N clamped to %.3f N",
      ch.name.c_str(), cmd, ch.command);
  }
}

void RovThrusterPlugin::OnUpdate()
{
  if (!body_link_ || !model_ || !model_->GetWorld()) {
    return;
  }

  const double sim_time = model_->GetWorld()->SimTime().Double();
  // Apply the body wrench that thruster i produces about the vehicle CoM:
  //   F = axis * t,  M = position × F
  // (same columns as the allocator matrix B). Use relative force/torque so
  // Gazebo rotates them into the world frame. Equivalent to a point force at
  // `position`, without relying on AddForceAtRelativePosition's world-force API.
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto & ch : thrusters_) {
    if (ch.last_msg_time >= 0.0 && (sim_time - ch.last_msg_time) > command_timeout_) {
      ch.command = 0.0;
      ch.last_msg_time = -1.0;
      RCLCPP_INFO(
        ros_node_->get_logger(),
        "RovThrusterPlugin: thruster '%s' command timed out after %.2f s; thrust set to 0",
        ch.name.c_str(), command_timeout_);
    }
    if (std::abs(ch.command) < 1e-12) {
      continue;
    }
    const ignition::math::Vector3d force_body = ch.axis * ch.command;
    const ignition::math::Vector3d torque_body = ch.position.Cross(force_body);
    body_link_->AddRelativeForce(force_body);
    body_link_->AddRelativeTorque(torque_body);
  }
}

}  // namespace rov_gazebo_plugins

GZ_REGISTER_MODEL_PLUGIN(rov_gazebo_plugins::RovThrusterPlugin)
