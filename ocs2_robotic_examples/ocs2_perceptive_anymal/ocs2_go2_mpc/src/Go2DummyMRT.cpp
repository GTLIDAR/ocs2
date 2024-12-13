/*
 * DummyMRT.cpp
 *
 *  Created on: Apr 10, 2018
 *      Author: farbod
 */

#include <ocs2_custom_quadruped_interface/CustomQuadrupedDummyNode.h>
#include <ros/init.h>

#include <ocs2_mpc/MPC_Settings.h>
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
  ros::init(argc, argv, "go2_mrt");
  ros::NodeHandle nodeHandle;

  std::string taskFile, frameFile, urdfFile, envFile, sqpFile;
  nodeHandle.getParam("/taskFile", taskFile);
  nodeHandle.getParam("/urdfFile", urdfFile);
  nodeHandle.getParam("/frameFile", frameFile);
  nodeHandle.getParam("/envFile", envFile);
  nodeHandle.getParam("/sqpFile", sqpFile);
  
  std::string urdfString = anymal::getUrdfString(urdfFile);

  // auto anymalInterface = anymal::getAnymalInterface(urdfString, anymal::getConfigFolder(configName));
  auto go2Interface = go2::getGo2Interface(urdfString, taskFile, frameFile, envFile);
  ocs2::mpc::Settings mpcSettings = ocs2::mpc::loadSettings(taskFile); // new

  customQuadrupedDummyNode(nodeHandle, 
                            *go2Interface, 
                            &go2Interface->getRollout(), 
                            mpcSettings.mrtDesiredFrequency_,
                            mpcSettings.mpcDesiredFrequency_);

  return 0;
}
