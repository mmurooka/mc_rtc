/*
 * Copyright 2021 CNRS-UM LIRMM, CNRS-AIST JRL
 */

#include "DebugName.h"
#include <mc_control/fsm/Controller.h>
#include <mc_rtc/ConfigurationHelpers.h>
#include "../mc_external_forces_controller.h"

void DebugName::configure(const mc_rtc::Configuration & config)
{
  mc_rtc::log::success("name from configure: {}", name());
}

void DebugName::start(mc_control::fsm::Controller & _ctl)
{
  mc_rtc::log::success("name from start: {}", name());

  output("OK");
}

bool DebugName::run(mc_control::fsm::Controller & _ctl)
{
  return true;
}

void DebugName::teardown(mc_control::fsm::Controller &) {}

EXPORT_SINGLE_STATE("ExternalForces::DebugName", DebugName)
