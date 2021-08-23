/*
 * Copyright 2015-2021 CNRS-UM LIRMM, CNRS-AIST JRL
 */

#include "mc_convex_merge_controller.h"

#include <fstream>

#include <mc_rtc/logging.h>
#include <mc_rtc/ros.h>

#include <SpaceVecAlg/Conversions.h>

#include <RBDyn/EulerIntegration.h>
#include <RBDyn/FK.h>
#include <RBDyn/FV.h>

#include <sch/S_Polyhedron/S_Polyhedron.h>

#include <geometry_msgs/Point.h>
#include <visualization_msgs/MarkerArray.h>
#include <eigen_conversions/eigen_msg.h>

/* Note all service calls except for controller switches are implemented in mc_global_controller_services.cpp */

namespace mc_control
{

/* Common stuff */
MCConvexMergeController::MCConvexMergeController(std::shared_ptr<mc_rbdyn::RobotModule> robot_module,
                                                 double dt,
                                                 const mc_rtc::Configuration & config)
: MCController(robot_module, dt), tfListener_(tfBuffer_)
{
  qpsolver->addConstraintSet(contactConstraint);
  qpsolver->addConstraintSet(kinematicsConstraint);
  qpsolver->addConstraintSet(selfCollisionConstraint);
  qpsolver->addConstraintSet(*compoundJointConstraint);
  qpsolver->addTask(postureTask.get());
  qpsolver->setContacts({});

  postureTask->stiffness(1.0);

  gui()->addElement(
      {"ConvexMerge"},
      mc_rtc::gui::Button(
          "Dump",
          [this]()
          {
            std::string filename = "/tmp/" + rootCollisionBodyName_ + "_mesh.qc";
            std::ofstream ofs(filename);
            ofs << "3" << std::endl << mergedVertices_.size() << std::endl;
            for(int i = 0; i < static_cast<int>(mergedVertices_.size()); i++)
            {
              ofs << mergedVertices_[i].transpose() << std::endl;
            }
            mc_rtc::log::success("[ConvexMerge] Dump the merged vertices to {}", filename);
            mc_rtc::log::success("[ConvexMerge] Generate convex file by the following command:\nqconvex TI {} TO /tmp/{}_mesh-ch.txt Qt o f", filename, rootCollisionBodyName_);
          }));

  config("root", rootCollisionBodyName_);
  config("bodies", collisionBodyNames_);

  mc_rtc::log::info("[ConvexMerge] Root body of collision bodies: {}", rootCollisionBodyName_);
  mc_rtc::log::info("[ConvexMerge] Collision bodies:");
  for(const auto & bodyName : collisionBodyNames_)
  {
    mc_rtc::log::info("  - {}", bodyName);
  }

  verticesPub_ = mc_rtc::ROSBridge::get_node_handle()->advertise<visualization_msgs::MarkerArray>("convex_merge/vertices", 1, true);

  mc_rtc::log::success("MCConvexMergeController init done");
}

bool MCConvexMergeController::run()
{
  // Set root collision body
  bool setRootCollision = false;
  for(const auto & col : robot().convexes())
  {
    const auto & bodyName = col.second.first;
    if(bodyName != rootCollisionBodyName_)
    {
      continue;
    }

    rootCollisionTrans_ = robot().collisionTransform(col.first);
    rootCollisionBodyPose_ = robot().bodyPosW(rootCollisionBodyName_);
    setRootCollision = true;

    break;
  }
  if(!setRootCollision)
  {
    mc_rtc::log::error("Collision for {} not found.", rootCollisionBodyName_);
  }

  // Append vertices of each collision body
  visualization_msgs::MarkerArray markerArrMsg;
  mergedVertices_.clear();

  for(const auto & col : robot().convexes())
  {
    const auto & bodyName = col.second.first;
    if(!collisionBodyNames_.count(bodyName))
    {
      continue;
    }

    // Get body pose from TF instead of robotModule because gripper link poses are not correctly updated in robotModule
    // See https://github.com/jrl-umi3218/mc_rtc/issues/192
    sva::PTransformd bodyPose;
    try
    {
      geometry_msgs::TransformStamped transformStamped = tfBuffer_.lookupTransform("robot_map", "control/" + bodyName, ros::Time(0));
      Eigen::Affine3d affine3d;
      tf::transformMsgToEigen(transformStamped.transform, affine3d);
      bodyPose = sva::conversions::fromHomogeneous(affine3d.matrix());
    }
    catch (tf2::TransformException &ex) {
      mc_rtc::log::error(ex.what());
      continue;
    }

    const auto & colTrans = robot().collisionTransform(col.first);

    sch::S_Object * object = col.second.second.get();
    sch::S_Polyhedron * poly = dynamic_cast<sch::S_Polyhedron *>(object);

    // Initialize marker
    visualization_msgs::Marker markerMsg;
    {
      markerMsg.header.frame_id = "robot_map";
      markerMsg.header.stamp = ros::Time();
      markerMsg.ns = bodyName;
      markerMsg.id = static_cast<int>(markerArrMsg.markers.size());
      markerMsg.type = visualization_msgs::Marker::POINTS;
      markerMsg.action = visualization_msgs::Marker::ADD;
      markerMsg.pose.orientation.w = 1.0;
      markerMsg.scale.x = 5e-3;
      markerMsg.scale.y = 5e-3;
      markerMsg.scale.z = 5e-3;
      markerMsg.color.a = 1.0;
      markerMsg.color.r = 1.0;
      markerMsg.color.g = 0.0;
      markerMsg.color.b = 0.0;
    }

    // Append vertices
    for(const auto & v : poly->getPolyhedronAlgorithm()->vertexes_)
    {
      const auto & localCoord = v->getCoordinates();
      sva::PTransformd localPose(Eigen::Vector3d(localCoord[0], localCoord[1], localCoord[2]));
      sva::PTransformd worldPose = localPose * colTrans * bodyPose;
      Eigen::Vector3d worldPos = worldPose.translation();

      mergedVertices_.push_back((worldPose * (rootCollisionTrans_ * rootCollisionBodyPose_).inv()).translation());

      geometry_msgs::Point pointMsg;
      pointMsg.x = worldPos.x();
      pointMsg.y = worldPos.y();
      pointMsg.z = worldPos.z();
      markerMsg.points.push_back(pointMsg);
    }

    markerArrMsg.markers.push_back(markerMsg);
  }

  verticesPub_.publish(markerArrMsg);

  return mc_control::MCController::run();
}

} // namespace mc_control

CONTROLLER_CONSTRUCTOR("ConvexMerge", mc_control::MCConvexMergeController);
