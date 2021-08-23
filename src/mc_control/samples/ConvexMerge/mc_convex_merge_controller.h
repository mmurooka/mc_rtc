/*
 * Copyright 2015-2021 CNRS-UM LIRMM, CNRS-AIST JRL
 */

#pragma once

#include <mc_control/api.h>
#include <mc_control/mc_controller.h>

#include <ros/ros.h>
#include <tf2_ros/transform_listener.h>

namespace mc_control
{

struct MC_CONTROL_DLLAPI MCConvexMergeController : public MCController
{
public:
  MCConvexMergeController(std::shared_ptr<mc_rbdyn::RobotModule> robot,
                          double dt,
                          const mc_rtc::Configuration & config);

  bool run() override;

public:
  std::string rootCollisionBodyName_;
  sva::PTransformd rootCollisionTrans_ = sva::PTransformd::Identity();
  sva::PTransformd rootCollisionBodyPose_ = sva::PTransformd::Identity();

  std::set<std::string> collisionBodyNames_;

  std::vector<Eigen::Vector3d> mergedVertices_;

  tf2_ros::Buffer tfBuffer_;
  tf2_ros::TransformListener tfListener_;
  ros::Publisher verticesPub_;
};

} // namespace mc_control
