//
// Created by rgrandia on 31.03.22.
//

#include <ros/init.h>
#include <ros/node_handle.h>

#include <grid_map_ros/GridMapRosConverter.hpp>

// Plane segmentation
#include <convex_plane_decomposition/LoadGridmapFromImage.h>
#include <convex_plane_decomposition/PlaneDecompositionPipeline.h>
#include <convex_plane_decomposition_ros/ParameterLoading.h>
#include <convex_plane_decomposition_ros/RosVisualizations.h>

// ocs2_dev
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_oc/oc_data/LoopshapingPrimalSolution.h>
#include <ocs2_ros_interfaces/visualization/VisualizationHelpers.h>

// ocs2_anymal
#include <ocs2_anymal_commands/ReferenceExtrapolation.h>
// #include <ocs2_anymal_loopshaping_mpc/AnymalLoopshapingInterface.h>
// #include <ocs2_anymal_mpc/AnymalInterface.h>
// #include <ocs2_anymal_models/AnymalModels.h>
#include <ocs2_quadruped_interface/QuadrupedVisualizer.h>
// #include <ocs2_quadruped_loopshaping_interface/QuadrupedLoopshapingMpc.h>
// #include <ocs2_quadruped_interface/QuadrupedMpc.h>

#include <ocs2_switched_model_interface/core/MotionPhaseDefinition.h>
#include <ocs2_switched_model_interface/core/Rotations.h>
// #include <segmented_planes_terrain_model/SegmentedPlanesTerrainModel.h>

// go2
#include <ocs2_go2_mpc/Go2Interface.h>
#include <ocs2_custom_quadruped_interface/QuadrupedMpc.h>

using namespace switched_model;
// using namespace go2;

int main(int argc, char* argv[]) 
{
  ros::init(argc, argv, "mpc_debugging_demo");

  ROS_INFO_STREAM("Starting the MPC debugging demo");

  ros::NodeHandle nh;

  std::string taskFile, urdfFile, frameFile, envFile, sqpFile, controllerConfigFile;
  nh.getParam("/taskFile", taskFile);
  nh.getParam("/urdfFile", urdfFile);
  nh.getParam("/frameFile", frameFile);
  nh.getParam("/envFile", envFile);
  nh.getParam("/sqpFile", sqpFile);
  nh.getParam("/controllerConfigFile", controllerConfigFile);
  
  std::string urdfString = anymal::getUrdfString(urdfFile);

  // const std::string path(__FILE__);
  // const std::string ocs2_anymal = path.substr(0, path.find_last_of("/")) + "/../../";
  // const std::string taskFolder = ocs2_anymal + "ocs2_anymal_loopshaping_mpc/config/";

  // std::string urdfString = getUrdfString(anymal::AnymalModel::Go2);

  // std::string configName = "go2";

  // ros::param::get("ocs2_anymal_description", urdfString);
  // nh.getParam("/config_name", configName);

  // std::cout << "urdfString: " << urdfString << std::endl;

  // auto legged_interface_ = anymal::getAnymalLoopshapingInterface(urdfString, taskFolder + configName);
  // auto legged_interface_ = anymal::getAnymalInterface(urdfString, taskFolder + configName);
  // auto legged_interface_ = go2::getGo2Interface(urdfString, taskFolder + configName, envFile);
  auto legged_interface_ = go2::getGo2Interface(urdfString, taskFile, frameFile, envFile);

  // ====== Create MPC solver ========

  ocs2::mpc::Settings mpcSettings = ocs2::mpc::loadSettings(taskFile);
  // const auto mpcSettings = ocs2::mpc::loadSettings(taskFolder + configName + "/task.info");

  std::unique_ptr<ocs2::MPC_BASE> mpcPtr;
  ocs2::sqp::Settings sqpSettings = ocs2::sqp::loadSettings(sqpFile); // const ocs2::log::Settings 
  // const auto sqpSettings = ocs2::sqp::loadSettings(taskFolder + configName + "/multiple_shooting.info");
  
  switch (legged_interface_->modelSettings().algorithm_) 
  {
    case switched_model::Algorithm::DDP: 
    {
      const auto ddpSettings = ocs2::ddp::loadSettings(taskFile);
      // const auto ddpSettings = ocs2::ddp::loadSettings(taskFolder + configName + "/task.info");
      mpcPtr = getDdpMpc(*legged_interface_, mpcSettings, ddpSettings);
      break;
    }
    case switched_model::Algorithm::SQP: 
    {
      mpcPtr = getSqpMpc(*legged_interface_, mpcSettings, sqpSettings);
      break;
    }
  }

  // ======= Placeholder for synchronized modules, not using yet ======== //

  ROS_INFO_STREAM("Creating gait");

  // Gait
  ocs2::scalar_t initTime = 0.0;
  ocs2::scalar_t stanceTime = 1.0;
  using MN = switched_model::ModeNumber;
  // switched_model::Gait stance;
  // stance.duration = stanceTime;
  // stance.eventPhases = {};
  // stance.modeSequence = {MN::STANCE};
  // GaitSchedule::GaitSequence gaitSequence{stance};

  ROS_INFO_STREAM("Creating MPC_MRT_Interface");

  ocs2::MPC_MRT_Interface mpcInterface(*mpcPtr);

  // ====== Set the scenario to the correct interfaces ========
  auto referenceManager = legged_interface_->getSwitchedModelModeScheduleManagerPtr(); // getQuadrupedInterface().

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

      // performances.push_back(mpcInterface.getPerformanceIndices());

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

    } catch (std::exception& e) 
    {
      std::cout << "MPC failed\n";
      std::cout << e.what() << "\n";
      break;
    }
  }

  return 0;

  /*

  const ocs2::vector_t initSystemState = anymalInterface->getInitialState().head(switched_model::STATE_DIM);

  // ====== Scenario settings ========


  std::unique_ptr<ocs2::RolloutBase> rollout(anymalInterface->getRollout().clone());

  ocs2::SystemObservation observation;
  observation.time = initTime;
  observation.state = anymalInterface->getInitialState();
  observation.input.setZero(switched_model_loopshaping::INPUT_DIM);

  // Wait for the first policy
  mpcInterface.setCurrentObservation(observation);
  while (!mpcInterface.initialPolicyReceived()) {
    mpcInterface.advanceMpc();
  }

  // run MPC till final time
  ocs2::PrimalSolution closedLoopSolution;
  std::vector<ocs2::PerformanceIndex> performances;
  while (observation.time < finalTime) {
    std::cout << "t: " << observation.time << "\n";
    try {
      // run MPC at current observation
      mpcInterface.setCurrentObservation(observation);
      mpcInterface.advanceMpc();
      mpcInterface.updatePolicy();

      performances.push_back(mpcInterface.getPerformanceIndices());

      // Evaluate the optimized solution - change to optimal controller
      ocs2::vector_t tmp;
      mpcInterface.evaluatePolicy(observation.time, observation.state, tmp, observation.input, observation.mode);
      observation.input = ocs2::LinearInterpolation::interpolate(observation.time, mpcInterface.getPolicy().timeTrajectory_,
                                                                 mpcInterface.getPolicy().inputTrajectory_);

      closedLoopSolution.timeTrajectory_.push_back(observation.time);
      closedLoopSolution.stateTrajectory_.push_back(observation.state);
      closedLoopSolution.inputTrajectory_.push_back(observation.input);
      if (closedLoopSolution.modeSchedule_.modeSequence.empty()) {
        closedLoopSolution.modeSchedule_.modeSequence.push_back(observation.mode);
      } else if (closedLoopSolution.modeSchedule_.modeSequence.back() != observation.mode) {
        closedLoopSolution.modeSchedule_.modeSequence.push_back(observation.mode);
        closedLoopSolution.modeSchedule_.eventTimes.push_back(observation.time - 0.5 / f_mpc);
      }

      // perform a rollout
      scalar_array_t timeTrajectory;
      size_array_t postEventIndicesStock;
      vector_array_t stateTrajectory, inputTrajectory;
      const scalar_t finalTime = observation.time + 1.0 / f_mpc;
      auto modeschedule = mpcInterface.getPolicy().modeSchedule_;
      rollout->run(observation.time, observation.state, finalTime, mpcInterface.getPolicy().controllerPtr_.get(), modeschedule,
                   timeTrajectory, postEventIndicesStock, stateTrajectory, inputTrajectory);

      observation.time = finalTime;
      observation.state = stateTrajectory.back();
      observation.input.setZero(switched_model_loopshaping::INPUT_DIM);  // reset
    } catch (std::exception& e) {
      std::cout << "MPC failed\n";
      std::cout << e.what() << "\n";
      break;
    }
  }
  const auto closedLoopSystemSolution =
      ocs2::loopshapingToSystemPrimalSolution(closedLoopSolution, *anymalInterface->getLoopshapingDefinition());

  // ====== Print result ==========
  const auto totalCost = std::accumulate(performances.cbegin(), performances.cend(), 0.0,
                                         [](double v, const ocs2::PerformanceIndex& p) { return v + p.cost; });
  const auto totalDynamics =
      std::accumulate(performances.cbegin(), performances.cend(), 0.0,
                      [](double v, const ocs2::PerformanceIndex& p) { return v + std::sqrt(p.dynamicsViolationSSE); });
  const auto maxDynamics = std::sqrt(std::max_element(performances.cbegin(), performances.cend(),
                                                      [](const ocs2::PerformanceIndex& lhs, const ocs2::PerformanceIndex& rhs) {
                                                        return lhs.dynamicsViolationSSE < rhs.dynamicsViolationSSE;
                                                      })
                                         ->dynamicsViolationSSE);
  const auto totalEquality =
      std::accumulate(performances.cbegin(), performances.cend(), 0.0,
                      [](double v, const ocs2::PerformanceIndex& p) { return v + std::sqrt(p.equalityConstraintsSSE); });
  const auto maxEquality = std::sqrt(std::max_element(performances.cbegin(), performances.cend(),
                                                      [](const ocs2::PerformanceIndex& lhs, const ocs2::PerformanceIndex& rhs) {
                                                        return lhs.equalityConstraintsSSE < rhs.equalityConstraintsSSE;
                                                      })
                                         ->equalityConstraintsSSE);

  double achievedWalkTime = observation.time - stanceTime;
  std::cout << "Speed: " << forwardVelocity << "\n";
  std::cout << "Scale: " << heightScale << "\n";
  std::cout << "Completed: " << std::min(1.0, (achievedWalkTime / walkTime)) * 100.0 << "\n";
  std::cout << "average Cost: " << totalCost / performances.size() << "\n";
  std::cout << "average Dynamics constr: " << totalDynamics / performances.size() << "\n";
  std::cout << "max Dynamics constr: " << maxDynamics << "\n";
  std::cout << "average Equality constr: " << totalEquality / performances.size() << "\n";
  std::cout << "max Equality constr: " << maxEquality << "\n";

  // ====== Visualize ==========
  QuadrupedVisualizer visualizer(anymalInterface->getKinematicModel(), 
                                  anymalInterface->getJointNames(), 
                                  anymalInterface->getBaseName(),
                                 nh);
  ros::Publisher elevationmapPublisher = nh.advertise<grid_map_msgs::GridMap>("elevation_map", 1);
  ros::Publisher filteredmapPublisher = nh.advertise<grid_map_msgs::GridMap>("filtered_map", 1);
  ros::Publisher boundaryPublisher = nh.advertise<visualization_msgs::MarkerArray>("boundaries", 1);
  ros::Publisher insetPublisher = nh.advertise<visualization_msgs::MarkerArray>("insets", 1);
  ros::Publisher distanceFieldPublisher = nh.advertise<sensor_msgs::PointCloud2>("signed_distance_field", 1, true);

  // Create pointcloud for visualization (terrain model ownership is now with the swing planner
  const auto* sdfPtr =
      dynamic_cast<const SegmentedPlanesSignedDistanceField*>(referenceManager->getSwingTrajectoryPlanner().getSignedDistanceField());
  sensor_msgs::PointCloud2 pointCloud2Msg;
  if (sdfPtr != nullptr) {
    const auto& sdf = sdfPtr->asGridmapSdf();
    grid_map::GridMapRosConverter::toPointCloud(sdf, pointCloud2Msg, 1, [](float val) { return val <= 0.0F; });
  }

  // Grid map
  grid_map_msgs::GridMap filteredMapMessage;
  grid_map::GridMapRosConverter::toMessage(planarTerrain.gridMap, filteredMapMessage);
  grid_map_msgs::GridMap elevationMapMessage;
  grid_map::GridMapRosConverter::toMessage(gridMap, elevationMapMessage);

  // Segmentation
  const double lineWidth = 0.005;  // [m] RViz marker size
  auto boundaries = convertBoundariesToRosMarkers(planarTerrain.planarRegions, planarTerrain.gridMap.getFrameId(),
                                                  planarTerrain.gridMap.getTimestamp(), lineWidth);
  auto boundaryInsets = convertInsetsToRosMarkers(planarTerrain.planarRegions, planarTerrain.gridMap.getFrameId(),
                                                  planarTerrain.gridMap.getTimestamp(), lineWidth);

  while (ros::ok()) {
    visualizer.publishOptimizedStateTrajectory(ros::Time::now(), closedLoopSystemSolution.timeTrajectory_,
                                               closedLoopSystemSolution.stateTrajectory_, closedLoopSystemSolution.modeSchedule_);
    visualizer.publishDesiredTrajectory(ros::Time::now(), targetTrajectories);

    filteredmapPublisher.publish(filteredMapMessage);
    elevationmapPublisher.publish(elevationMapMessage);
    boundaryPublisher.publish(boundaries);
    insetPublisher.publish(boundaryInsets);

    if (sdfPtr != nullptr) {
      distanceFieldPublisher.publish(pointCloud2Msg);
    }

    // Visualize the individual execution
    double speed = 1.0;
    for (size_t k = 0; k < closedLoopSystemSolution.timeTrajectory_.size() - 1; k++) {
      double frameDuration = speed * (closedLoopSystemSolution.timeTrajectory_[k + 1] - closedLoopSystemSolution.timeTrajectory_[k]);
      double publishDuration = ocs2::timedExecutionInSeconds([&]() {
        ocs2::SystemObservation observation;
        observation.time = closedLoopSystemSolution.timeTrajectory_[k];
        observation.state = closedLoopSystemSolution.stateTrajectory_[k];
        observation.input = closedLoopSystemSolution.inputTrajectory_[k];
        observation.mode = closedLoopSystemSolution.modeSchedule_.modeAtTime(observation.time);
        visualizer.publishObservation(ros::Time::now(), observation);
      });
      if (frameDuration > publishDuration) {
        ros::WallDuration(frameDuration - publishDuration).sleep();
      }
    }

    ros::WallDuration(1.0).sleep();
  }
  */
}
