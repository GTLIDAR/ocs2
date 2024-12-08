//
// Created by rgrandia on 31.03.22.
//

#include <ros/init.h>
#include <ros/node_handle.h>

// ocs2_dev
#include <ocs2_mpc/MPC_MRT_Interface.h>

#include <ocs2_switched_model_interface/core/MotionPhaseDefinition.h>
// #include <ocs2_switched_model_interface/core/Rotations.h>

/////////
// OLD //
/////////
#include <ocs2_anymal_mpc/AnymalInterface.h>
#include <ocs2_quadruped_interface/QuadrupedMpc.h>

/////////
// NEW //
/////////
// #include <ocs2_go2_mpc/Go2Interface.h>
// #include <ocs2_custom_quadruped_interface/QuadrupedMpc.h>

using namespace switched_model;
using MN = switched_model::ModeNumber;

int main(int argc, char* argv[]) 
{
  ros::init(argc, argv, "mpc_debugging_demo");

  ROS_INFO_STREAM("Starting the MPC debugging demo");

  ros::NodeHandle nh;

  std::string taskFile, urdfFile, frameFile, envFile, sqpFile, controllerConfigFile;
  // nh.getParam("/taskFile", taskFile);
  // nh.getParam("/urdfFile", urdfFile);
  // nh.getParam("/frameFile", frameFile);
  nh.getParam("/envFile", envFile);
  // nh.getParam("/sqpFile", sqpFile);
  // nh.getParam("/controllerConfigFile", controllerConfigFile);
  
  // std::string urdfString = anymal::getUrdfString(urdfFile);

  const std::string path(__FILE__);
  const std::string ocs2_anymal = path.substr(0, path.find_last_of("/")) + "/../../";
  const std::string taskFolder = ocs2_anymal + "ocs2_anymal_loopshaping_mpc/config/";

  std::string urdfString = getUrdfString(anymal::AnymalModel::Go2);

  std::string configName = "go2";

  ros::param::get("ocs2_anymal_description", urdfString);
  nh.getParam("/config_name", configName);

  // std::cout << "urdfString: " << urdfString << std::endl;

  // OLD
  auto legged_interface_ = anymal::getAnymalInterface(urdfString, taskFolder + configName);
  
  // NEW
  // auto legged_interface_ = go2::getGo2Interface(urdfString, taskFolder + configName, envFile);
  // auto legged_interface_ = go2::getGo2Interface(urdfString, taskFile, frameFile, envFile);

  // ====== Create MPC solver ========

  // ocs2::mpc::Settings mpcSettings = ocs2::mpc::loadSettings(taskFile);
  const auto mpcSettings = ocs2::mpc::loadSettings(taskFolder + configName + "/task.info");

  std::unique_ptr<ocs2::MPC_BASE> mpcPtr;

  switch (legged_interface_->modelSettings().algorithm_) 
  {
    case switched_model::Algorithm::DDP: 
    {
      // const auto ddpSettings = ocs2::ddp::loadSettings(taskFile);
      const auto ddpSettings = ocs2::ddp::loadSettings(taskFolder + configName + "/task.info");
      mpcPtr = getDdpMpc(*legged_interface_, mpcSettings, ddpSettings);
      break;
    }
    case switched_model::Algorithm::SQP: 
    {
      // ocs2::sqp::Settings sqpSettings = ocs2::sqp::loadSettings(sqpFile); // const ocs2::log::Settings 
      const auto sqpSettings = ocs2::sqp::loadSettings(taskFolder + configName + "/multiple_shooting.info");  
      mpcPtr = getSqpMpc(*legged_interface_, mpcSettings, sqpSettings);
      break;
    }
  }

  // ======= Placeholder for synchronized modules, not using yet ======== //

  ROS_INFO_STREAM("Creating gait");

  // Gait
  ocs2::scalar_t initTime = 0.0;
  ocs2::scalar_t stanceTime = 1.0;
  // switched_model::Gait stance;
  // stance.duration = stanceTime;
  // stance.eventPhases = {};
  // stance.modeSequence = {MN::STANCE};
  // GaitSchedule::GaitSequence gaitSequence{stance};

  ROS_INFO_STREAM("Creating MPC_MRT_Interface");

  ocs2::MPC_MRT_Interface mpcInterface(*mpcPtr);

  // ====== Set the scenario to the correct interfaces ========
  auto referenceManager = legged_interface_->getSwitchedModelModeScheduleManagerPtr();

  // Register the gait
  // referenceManager->getGaitSchedule()->setGaitSequenceAtTime(gaitSequence, initTime);

  // Create observation
  ocs2::SystemObservation observation;
  observation.time = initTime;
  observation.mode = MN::STANCE;
  observation.state = legged_interface_->getInitialState();
  observation.input.setZero(24);

  ocs2::TargetTrajectories targetTrajectories({ observation.time }, { observation.state },
                                                { observation.input });

  // Register the target trajectory
  referenceManager->setTargetTrajectories(targetTrajectories);

  // Wait for the first policy
  mpcInterface.setCurrentObservation(observation);
  while (!mpcInterface.initialPolicyReceived()) 
  {
    mpcInterface.advanceMpc();
  }

  // ====== Execute the scenario ========
  ocs2::scalar_t finalTime = 5.0; // sec
  while (observation.time < finalTime) 
  {
    try 
    {
      ROS_INFO_STREAM("observation (pre-mpc): \n");
      ROS_INFO_STREAM("   time:                " << observation.time);
      ROS_INFO_STREAM("   mode:                " << observation.mode);
      ROS_INFO_STREAM("   state: ");
      ROS_INFO_STREAM("     torso orientation: " << observation.state.segment(0,3).transpose());
      ROS_INFO_STREAM("     torso position:    " << observation.state.segment(3,3).transpose());
      ROS_INFO_STREAM("     torso angular vel: " << observation.state.segment(6,3).transpose());
      ROS_INFO_STREAM("     torso linear vel:  " << observation.state.segment(9,3).transpose());
      ROS_INFO_STREAM("     LF joint pos:      " << observation.state.segment(12,3).transpose());
      ROS_INFO_STREAM("     RF joint pos:      " << observation.state.segment(15,3).transpose());
      ROS_INFO_STREAM("     LH joint pos:      " << observation.state.segment(18,3).transpose());
      ROS_INFO_STREAM("     RH joint pos:      " << observation.state.segment(21,3).transpose());
      ROS_INFO_STREAM("   input: ");
      ROS_INFO_STREAM("     LF contact force:  " << observation.input.segment(0,3).transpose());
      ROS_INFO_STREAM("     RF contact force:  " << observation.input.segment(3,3).transpose());
      ROS_INFO_STREAM("     LH contact force:  " << observation.input.segment(6,3).transpose());
      ROS_INFO_STREAM("     RH contact force:  " << observation.input.segment(9,3).transpose());
      ROS_INFO_STREAM("     LF joint vel:      " << observation.input.segment(12,3).transpose());
      ROS_INFO_STREAM("     RF joint vel:      " << observation.input.segment(15,3).transpose());
      ROS_INFO_STREAM("     LH joint vel:      " << observation.input.segment(18,3).transpose());
      ROS_INFO_STREAM("     RH joint vel:      " << observation.input.segment(21,3).transpose());

      // run MPC at current observation
      mpcInterface.setCurrentObservation(observation);
      mpcInterface.advanceMpc();
      mpcInterface.updatePolicy();

      // Evaluate the optimized solution - change to optimal controller
      ocs2::vector_t tmp;
      mpcInterface.evaluatePolicy(observation.time, observation.state, tmp, observation.input, observation.mode);

      ROS_INFO_STREAM("observation (post-mpc): \n");
      ROS_INFO_STREAM("   time:                " << observation.time);
      ROS_INFO_STREAM("   mode:                " << observation.mode);
      ROS_INFO_STREAM("   state: ");
      ROS_INFO_STREAM("     torso orientation: " << observation.state.segment(0,3).transpose());
      ROS_INFO_STREAM("     torso position:    " << observation.state.segment(3,3).transpose());
      ROS_INFO_STREAM("     torso angular vel: " << observation.state.segment(6,3).transpose());
      ROS_INFO_STREAM("     torso linear vel:  " << observation.state.segment(9,3).transpose());
      ROS_INFO_STREAM("     LF joint pos:      " << observation.state.segment(12,3).transpose());
      ROS_INFO_STREAM("     RF joint pos:      " << observation.state.segment(15,3).transpose());
      ROS_INFO_STREAM("     LH joint pos:      " << observation.state.segment(18,3).transpose());
      ROS_INFO_STREAM("     RH joint pos:      " << observation.state.segment(21,3).transpose());
      ROS_INFO_STREAM("   input: ");
      ROS_INFO_STREAM("     LF contact force:  " << observation.input.segment(0,3).transpose());
      ROS_INFO_STREAM("     RF contact force:  " << observation.input.segment(3,3).transpose());
      ROS_INFO_STREAM("     LH contact force:  " << observation.input.segment(6,3).transpose());
      ROS_INFO_STREAM("     RH contact force:  " << observation.input.segment(9,3).transpose());
      ROS_INFO_STREAM("     LF joint vel:      " << observation.input.segment(12,3).transpose());
      ROS_INFO_STREAM("     RF joint vel:      " << observation.input.segment(15,3).transpose());
      ROS_INFO_STREAM("     LH joint vel:      " << observation.input.segment(18,3).transpose());
      ROS_INFO_STREAM("     RH joint vel:      " << observation.input.segment(21,3).transpose());

      break;

    } catch (std::exception& e) 
    {
      std::cout << "MPC failed\n";
      std::cout << e.what() << "\n";
      break;
    }
  }

  return 0;
}
