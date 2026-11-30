// Copyright 2026
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.

#include "rov_gazebo_plugins/rov_hydrodynamics_plugin.hpp"

#include <cmath>
#include <string>

namespace rov_gazebo_plugins
{

namespace
{
double ReadCoeff(sdf::ElementPtr sdf, const std::string & name, double fallback = 0.0)
{
  if (sdf->HasElement(name)) {
    return sdf->Get<double>(name);
  }
  return fallback;
}
}  // namespace

RovHydrodynamicsPlugin::RovHydrodynamicsPlugin() = default;

RovHydrodynamicsPlugin::~RovHydrodynamicsPlugin()
{
  update_connection_.reset();
}

double RovHydrodynamicsPlugin::Damp(double vel, double linear, double quadratic)
{
  return linear * vel + quadratic * vel * std::abs(vel);
}

void RovHydrodynamicsPlugin::Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf)
{
  model_ = model;
  if (!model_) {
    gzerr << "RovHydrodynamicsPlugin: model pointer is null\n";
    return;
  }

  const std::string body_name =
    sdf->HasElement("body_link") ? sdf->Get<std::string>("body_link") : "base_link";
  body_link_ = model_->GetLink(body_name);
  if (!body_link_) {
    gzerr << "RovHydrodynamicsPlugin: link '" << body_name
          << "' not found on model '" << model_->GetName() << "'\n";
    return;
  }

  xU_ = ReadCoeff(sdf, "xU");
  xUabsU_ = ReadCoeff(sdf, "xUabsU");
  yV_ = ReadCoeff(sdf, "yV");
  yVabsV_ = ReadCoeff(sdf, "yVabsV");
  zW_ = ReadCoeff(sdf, "zW");
  zWabsW_ = ReadCoeff(sdf, "zWabsW");
  kP_ = ReadCoeff(sdf, "kP");
  kPabsP_ = ReadCoeff(sdf, "kPabsP");
  mQ_ = ReadCoeff(sdf, "mQ");
  mQabsQ_ = ReadCoeff(sdf, "mQabsQ");
  nR_ = ReadCoeff(sdf, "nR");
  nRabsR_ = ReadCoeff(sdf, "nRabsR");

  gzmsg << "RovHydrodynamicsPlugin: damping on '" << model_->GetName()
        << "::" << body_link_->GetName() << "' "
        << "xU=" << xU_ << " xUabsU=" << xUabsU_ << " "
        << "yV=" << yV_ << " yVabsV=" << yVabsV_ << " "
        << "zW=" << zW_ << " zWabsW=" << zWabsW_ << " "
        << "kP=" << kP_ << " kPabsP=" << kPabsP_ << " "
        << "mQ=" << mQ_ << " mQabsQ=" << mQabsQ_ << " "
        << "nR=" << nR_ << " nRabsR=" << nRabsR_
        << " (added mass not applied)\n";

  update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
    std::bind(&RovHydrodynamicsPlugin::OnUpdate, this));
}

void RovHydrodynamicsPlugin::OnUpdate()
{
  if (!body_link_) {
    return;
  }

  // Body-frame velocity relative to the link (still water ⇒ ν_r = ν).
  const ignition::math::Vector3d v = body_link_->RelativeLinearVel();
  const ignition::math::Vector3d w = body_link_->RelativeAngularVel();

  const double u = v.X();
  const double vv = v.Y();
  const double ww = v.Z();
  const double p = w.X();
  const double q = w.Y();
  const double r = w.Z();

  const double speed2 = u * u + vv * vv + ww * ww + p * p + q * q + r * r;
  if (speed2 < 1e-16) {
    return;
  }

  const ignition::math::Vector3d force(
    Damp(u, xU_, xUabsU_),
    Damp(vv, yV_, yVabsV_),
    Damp(ww, zW_, zWabsW_));
  const ignition::math::Vector3d torque(
    Damp(p, kP_, kPabsP_),
    Damp(q, mQ_, mQabsQ_),
    Damp(r, nR_, nRabsR_));

  body_link_->AddRelativeForce(force);
  body_link_->AddRelativeTorque(torque);
}

}  // namespace rov_gazebo_plugins

GZ_REGISTER_MODEL_PLUGIN(rov_gazebo_plugins::RovHydrodynamicsPlugin)
