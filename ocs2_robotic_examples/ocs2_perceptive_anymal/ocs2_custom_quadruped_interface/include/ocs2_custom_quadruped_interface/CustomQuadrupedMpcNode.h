//
// Created by rgrandia on 17.02.20.
//

#pragma once

#include <ros/node_handle.h>

#include <ocs2_mpc/MPC_BASE.h>

#include "CustomQuadrupedInterface.h"

namespace switched_model {

void customQuadrupedMpcNode(ros::NodeHandle& nodeHandle, const CustomQuadrupedInterface& quadrupedInterface, std::unique_ptr<ocs2::MPC_BASE> mpcPtr);

}
