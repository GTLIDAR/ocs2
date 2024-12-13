/*
 * Go2MPCNode.cpp
 *
 *  Created on: Apr 15, 2018
 *      Author: farbod
 */

#include <ocs2_custom_quadruped_interface/CustomQuadrupedMpcNode.h>
#include <ros/init.h>

#include <ocs2_ddp/DDP_Settings.h>
#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_custom_quadruped_interface/CustomQuadrupedMpc.h>

#include "ocs2_go2_mpc/Go2Interface.h"

int main(int argc, char* argv[]) 
{
  std::vector<std::string> programArgs{};
  ros::removeROSArgs(argc, argv, programArgs);
  
  if (programArgs.size() < 3) 
  {
    throw std::runtime_error("No robot name and config folder specified. Aborting.");
  }
  const std::string descriptionName(programArgs[1]);
  const std::string configName(programArgs[2]);

  // Initialize ros node
  ros::init(argc, argv, "go2_mpc");
  ros::NodeHandle nodeHandle;

  std::string taskFile, frameFile, urdfFile, envFile, sqpFile;
  nodeHandle.getParam("/taskFile", taskFile);
  nodeHandle.getParam("/urdfFile", urdfFile);
  nodeHandle.getParam("/frameFile", frameFile);
  nodeHandle.getParam("/envFile", envFile);
  nodeHandle.getParam("/sqpFile", sqpFile);
  
  std::string urdfString = anymal::getUrdfString(urdfFile);

  auto go2Interface = go2::getGo2Interface(urdfString, taskFile, frameFile, envFile);
  ocs2::mpc::Settings mpcSettings = ocs2::mpc::loadSettings(taskFile); // new

  switch (go2Interface->modelSettings().algorithm_) 
  {
    case switched_model::Algorithm::DDP: 
    {
      const auto ddpSettings = ocs2::ddp::loadSettings(taskFile); // new
      auto mpcPtr = getDdpMpc(*go2Interface, mpcSettings, ddpSettings);
      customQuadrupedMpcNode(nodeHandle, *go2Interface, std::move(mpcPtr));
      break;
    }
    case switched_model::Algorithm::SQP: 
    {
      ocs2::sqp::Settings sqpSettings = ocs2::sqp::loadSettings(sqpFile); // new
      auto mpcPtr = getSqpMpc(*go2Interface, mpcSettings, sqpSettings);
      customQuadrupedMpcNode(nodeHandle, *go2Interface, std::move(mpcPtr));
      break;
    }
  }

  return 0;
}
