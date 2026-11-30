// Copyright 2026
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.

#ifndef ROV_GAZEBO_PLUGINS__ROV_THRUSTER_PLUGIN_HPP_
#define ROV_GAZEBO_PLUGINS__ROV_THRUSTER_PLUGIN_HPP_

#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <ignition/math/Vector3.hh>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace rov_gazebo_plugins
{

/// One thruster channel: geometry from SDF, command from ROS.
struct ThrusterChannel
{
  std::string name;
  ignition::math::Vector3d position;  // body frame, relative to base_link origin (CoM)
  ignition::math::Vector3d axis;      // unit vector, body frame, positive thrust direction
  double min_thrust{ -30.0};
  double max_thrust{30.0};
  double command{0.0};
  double last_msg_time{ -1.0};  // sim time [s]; < 0 means never received
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub;
};

/// Gazebo Classic ModelPlugin: apply four (or N) thruster forces from Float64 topics.
/**
 * SDF (written by simple_rov_classic.sdf.xacro from simple_rov.yaml):
 * \code{.xml}
 * <plugin name="rov_thrusters" filename="librov_thruster_plugin.so">
 *   <ros><namespace>/rov</namespace></ros>
 *   <body_link>base_link</body_link>
 *   <command_timeout>0.5</command_timeout>
 *   <thruster>
 *     <name>left</name>
 *     <position>0 0.18 0</position>
 *     <axis>1 0 0</axis>
 *     <min_thrust>-30</min_thrust>
 *     <max_thrust>30</max_thrust>
 *   </thruster>
 * </plugin>
 * \endcode
 *
 * Subscribes to {namespace}/thrusters/{name}/cmd_thrust (std_msgs/Float64, newtons).
 * Each physics step applies AddRelativeForce(axis*t) and AddRelativeTorque(r×F) on
 * body_link only (no propeller forces), matching the allocator wrench columns.
 */
class RovThrusterPlugin : public gazebo::ModelPlugin
{
public:
  RovThrusterPlugin();
  ~RovThrusterPlugin() override;

  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override;

private:
  void OnUpdate();
  void OnThrustMsg(size_t index, const std_msgs::msg::Float64::SharedPtr msg);

  gazebo::physics::ModelPtr model_;
  gazebo::physics::LinkPtr body_link_;
  gazebo::event::ConnectionPtr update_connection_;
  gazebo_ros::Node::SharedPtr ros_node_;

  std::vector<ThrusterChannel> thrusters_;
  double command_timeout_{0.5};
  std::mutex mutex_;
};

}  // namespace rov_gazebo_plugins

#endif  // ROV_GAZEBO_PLUGINS__ROV_THRUSTER_PLUGIN_HPP_
