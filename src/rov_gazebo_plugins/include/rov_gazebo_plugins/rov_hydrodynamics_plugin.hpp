// Copyright 2026
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.

#ifndef ROV_GAZEBO_PLUGINS__ROV_HYDRODYNAMICS_PLUGIN_HPP_
#define ROV_GAZEBO_PLUGINS__ROV_HYDRODYNAMICS_PLUGIN_HPP_

#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <ignition/math/Vector3.hh>

#include <string>

namespace rov_gazebo_plugins
{

/// Gazebo Classic ModelPlugin: 6-DOF linear + quadratic hydrodynamic damping.
/**
 * Coefficients use the same names as gz-sim-hydrodynamics-system / simple_rov.yaml.
 * Damping only — no added mass (apply Ma later without double-counting).
 *
 * Force/torque (body frame, still water, ν_r = ν):
 *   X = xU*u + xUabsU*u*|u|   (and likewise for Y,Z,K,M,N)
 *
 * Applied each step with AddRelativeForce / AddRelativeTorque on body_link.
 */
class RovHydrodynamicsPlugin : public gazebo::ModelPlugin
{
public:
  RovHydrodynamicsPlugin();
  ~RovHydrodynamicsPlugin() override;

  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override;

private:
  void OnUpdate();

  static double Damp(double vel, double linear, double quadratic);

  gazebo::physics::ModelPtr model_;
  gazebo::physics::LinkPtr body_link_;
  gazebo::event::ConnectionPtr update_connection_;

  double xU_{0.0}, xUabsU_{0.0};
  double yV_{0.0}, yVabsV_{0.0};
  double zW_{0.0}, zWabsW_{0.0};
  double kP_{0.0}, kPabsP_{0.0};
  double mQ_{0.0}, mQabsQ_{0.0};
  double nR_{0.0}, nRabsR_{0.0};
};

}  // namespace rov_gazebo_plugins

#endif  // ROV_GAZEBO_PLUGINS__ROV_HYDRODYNAMICS_PLUGIN_HPP_
