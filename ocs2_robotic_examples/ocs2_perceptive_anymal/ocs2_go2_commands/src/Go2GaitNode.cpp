/*
 * AnymalModeSequenceCommand.cpp
 *
 *  Created on: Oct 11, 2018
 *      Author: farbod
 */

#include <ros/package.h>

#include "ocs2_anymal_commands/ModeSequenceKeyboard.h"

int main(int argc, char* argv[]) 
{
  const std::string robotName = "legged_robot";
  ros::init(argc, argv, robotName + "_mpc_mode_sequence");
  ros::NodeHandle nodeHandle;

  // Get node parameters
  std::string gaitCommandFile;
  nodeHandle.getParam("/gaitCommandFile", gaitCommandFile);
  std::cerr << "Loading gait file: " << gaitCommandFile << std::endl;

  switched_model::ModeSequenceKeyboard modeSequenceCommand(nodeHandle, gaitCommandFile, robotName, true);

  while (ros::ok() && ros::master::check()) {
    modeSequenceCommand.getKeyboardCommand();
  }

  // Successful exit
  return 0;
}
