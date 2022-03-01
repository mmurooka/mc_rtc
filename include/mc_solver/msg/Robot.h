/*
 * Copyright 2015-2019 CNRS-UM LIRMM, CNRS-AIST JRL
 */

#pragma once

#include <Eigen/Core>
#include <map>
#include <vector>

namespace mc_solver
{

struct RobotMsg
{
  std::map<std::string, std::vector<double>> q;
  std::map<std::string, std::vector<double>> alphaVec;
  Eigen::VectorXd alphaDVec;
  std::map<std::string, double> pgain;
  std::map<std::string, double> dgain;
};

} // namespace mc_solver
