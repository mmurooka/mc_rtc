/*
 * Copyright 2015-2019 CNRS-UM LIRMM, CNRS-AIST JRL
 */

#include "mc_posture_controller.h"

#include <mc_rtc/logging.h>

#include <RBDyn/EulerIntegration.h>
#include <RBDyn/FK.h>
#include <RBDyn/FV.h>

/* Note all service calls except for controller switches are implemented in mc_global_controller_services.cpp */

namespace mc_control
{

/* Common stuff */
MCPostureController::MCPostureController(std::shared_ptr<mc_rbdyn::RobotModule> robot_module, double dt)
: MCController(robot_module, dt)
{
  qpsolver->addConstraintSet(contactConstraint);
  qpsolver->addConstraintSet(kinematicsConstraint);
  qpsolver->addConstraintSet(selfCollisionConstraint);
  qpsolver->addConstraintSet(*compoundJointConstraint);
  qpsolver->addTask(postureTask.get());
  qpsolver->setContacts({});

  postureTask->stiffness(1.0);
  mc_rtc::log::success("MCPostureController init done");

  logger().addLogEntry("Label1", [this]() -> std::string {
      switch((idx_ / 100) % 3)
      {
        case 0:
          return "Label1_0";
        case 1:
          return "Label1_1";
        case 2:
          return "Label1_2";
      }
    });
  logger().addLogEntry("Label2", [this]() -> std::string {
      switch((idx_ / 100) % 3)
      {
        case 0:
          return "";
        case 1:
          return "Label2_1";
        case 2:
          return "Label2_2";
      }
    });
}

bool MCPostureController::run()
{
  idx_++;
  return mc_control::MCController::run();
}

} // namespace mc_control

SIMPLE_CONTROLLER_CONSTRUCTOR("Posture", mc_control::MCPostureController);
