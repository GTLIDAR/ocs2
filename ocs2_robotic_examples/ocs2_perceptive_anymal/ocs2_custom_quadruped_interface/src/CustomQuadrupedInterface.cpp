//
// Created by rgrandia on 17.02.20.
//

#include "ocs2_custom_quadruped_interface/CustomQuadrupedInterface.h"

#include <ocs2_core/misc/Display.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/soft_constraint/StateInputSoftBoxConstraint.h>
#include <ocs2_switched_model_interface/constraint/EndEffectorVelocityConstraint.h>
#include <ocs2_switched_model_interface/constraint/FootNormalConstraint.h>
#include <ocs2_switched_model_interface/constraint/FrictionConeConstraint.h>
#include <ocs2_switched_model_interface/constraint/ZeroForceConstraint.h>
#include <ocs2_switched_model_interface/core/SwitchedModelPrecomputation.h>
#include <ocs2_switched_model_interface/cost/CollisionAvoidanceCost.h>
#include <ocs2_switched_model_interface/cost/FootPlacementCost.h>
#include <ocs2_switched_model_interface/cost/FrictionConeCost.h>
#include <ocs2_switched_model_interface/cost/MotionTrackingCost.h>
#include <ocs2_switched_model_interface/cost/MotionTrackingTerminalCost.h>
#include <ocs2_switched_model_interface/cost/TorqueLimitsSoftConstraint.h>
#include <ocs2_switched_model_interface/dynamics/ComKinoSystemDynamicsAd.h>
#include <ocs2_switched_model_interface/foot_planner/SwingTrajectoryPlanner.h>
#include <ocs2_switched_model_interface/initialization/ComKinoInitializer.h>
#include <ocs2_switched_model_interface/logic/ModeSequenceTemplate.h>
#include <ocs2_switched_model_interface/terrain/PlanarTerrainModel.h>
#include <segmented_planes_terrain_model/SegmentedPlanesTerrainModel.h>

namespace switched_model {

CustomQuadrupedInterface::CustomQuadrupedInterface(const kinematic_model_t& kinematicModel, const ad_kinematic_model_t& adKinematicModel,
                                                    const com_model_t& comModel, const ad_com_model_t& adComModel,
                                                    const InverseKinematicsModelBase* inverseKinematics, Settings settings,
                                                    std::vector<std::string> jointNames, std::string baseName,
                                                    const std::string& envFile)
    : settings_(std::move(settings)),
      jointNames_(std::move(jointNames)),
      baseName_(std::move(baseName)),
      inverseKinematicModelPtr_(nullptr),
      kinematicModelPtr_(kinematicModel.clone()),
      adKinematicModelPtr_(adKinematicModel.clone()),
      comModelPtr_(comModel.clone()),
      adComModelPtr_(adComModel.clone()),
      problemPtr_(new ocs2::OptimalControlProblem) 
{
  if (inverseKinematics != nullptr) 
  {
    inverseKinematicModelPtr_.reset(inverseKinematics->clone());
  }

  std::unique_ptr<GaitSchedule> gaitSchedule(new GaitSchedule(0.0, settings_.defaultGait_));

  std::unique_ptr<SwingTrajectoryPlanner> swingTrajectoryPlanner(
      new SwingTrajectoryPlanner(settings_.swingTrajectoryPlannerSettings_, getKinematicModel(), getInverseKinematicModelPtr()));

  populateTerrain(envFile);

  std::unique_ptr<TerrainModel> terrainModel(new SegmentedPlanesTerrainModel(std::move(planarTerrain_)));

  // std::unique_ptr<TerrainModel> terrainModel(new PlanarTerrainModel(std::move(settings_.terrainPlane_)));

  // std::cout << "      terrainModel convex terrains size (1)" << terrainModel->getAllConvexTerrains().size() << std::endl;

  // Mode schedule manager
  modeScheduleManagerPtr_ = std::make_shared<SwitchedModelModeScheduleManager>(std::move(gaitSchedule), std::move(swingTrajectoryPlanner),
                                                                               std::move(terrainModel));

  // std::cout << "      terrainModel convex terrains size (2)" << modeScheduleManagerPtr_->getTerrainModel()->getAllConvexTerrains().size() << std::endl;

  // std::cout << "      terrainModel convex terrains size (3)" << getSwitchedModelModeScheduleManagerPtr()->getTerrainModel()->getAllConvexTerrains().size() << std::endl;


  // Dynamics parameter module
  dynamicsParametersSynchronizedModulePtr_ = std::make_shared<DynamicsParametersSynchronizedModule>();
  appendToSynchronizedModules(dynamicsParametersSynchronizedModulePtr_);
}

void CustomQuadrupedInterface::populateTerrain(const std::string & envFile)
{
  // gridMap
  grid_map::GridMap grid_map;
  grid_map::Length grid_map_dimensions(1.0, 1.0); // lengths in x,y directions [m]
  double grid_map_resolution = 0.1; // resolution [m]
  grid_map::Position grid_map_origin(0.0, 0.0); // origin [m]
  grid_map.setGeometry(grid_map_dimensions, 
                        grid_map_resolution, 
                        grid_map_origin);
  grid_map.add("elevation", 0.0); // add layer with value to initialize to everywhere'
  grid_map.setFrameId("odom");

  planarTerrain_.gridMap = grid_map;

  // planar regions

  //////////////////////////
  /// BELOW THIS IS FINE ///
  //////////////////////////

  planarTerrain_.planarRegions.clear();

  // int N = 10;
  // planarTerrain.planarRegions.reserve(N+1);
  // for (int i = 0; i < N; i++)
  // {
  //   convex_plane_decomposition::PlanarRegion region;

  //   planarTerrain.planarRegions.push_back(region);
  // }
  //////////////////////////
  /// ABOVE THIS IS FINE ///
  //////////////////////////

  // std::string envFileString_ = "/home/masselmeier3/catkin_ws/src/mmp_quadruped/config/environment/flat.json";

  // parse the environment file and store all PlanarRegions
  std::ifstream env_fstream(envFile);

  Json::Value envJson;
  env_fstream >> envJson;

  auto env_regions = envJson["stone_setup"];

  float FOOT_RADIUS = 0.02;

  // std::cout << "   publishing regions... " << std::endl;
  int counter = 0;
  planarTerrain_.planarRegions.reserve(env_regions["spacing"].size());
  // Here, we are exploiting the assumption that these regions are all quadrilaterals
  for (auto s : env_regions["spacing"]) 
  {
    // std::cout << "     region: " << counter << std::endl;

    Eigen::Vector3d bot_left_pt, bot_right_pt, top_left_pt, top_right_pt;
    bot_left_pt << s[0][0].asDouble(), s[0][1].asDouble(), s[0][2].asDouble();
    bot_right_pt << s[1][0].asDouble(), s[1][1].asDouble(), s[1][2].asDouble();
    top_right_pt << s[2][0].asDouble(), s[2][1].asDouble(), s[2][2].asDouble();
    top_left_pt = bot_left_pt + (top_right_pt - bot_right_pt);

    Eigen::Vector3d widthVector = bot_right_pt - bot_left_pt;
    Eigen::Vector3d lengthVector = top_right_pt - bot_right_pt;

    Eigen::Vector3d cross =  (widthVector).cross(lengthVector);

    Eigen::Vector3d normal = cross / cross.norm();

    // std::cout << "   widthVector: " << widthVector.transpose() << std::endl;
    // std::cout << "   lengthVector: " << lengthVector.transpose() << std::endl;
    // std::cout << "   normal: " << normal.transpose() << std::endl;

    // Eigen::Vector3d s_ray = bot_right_pt - stone_top_left_pt;


    // std::cout << "   cross: " << cross.transpose() << std::endl;

    Eigen::Vector3d e0 = widthVector.normalized();
    Eigen::Vector3d e1 = lengthVector.normalized();

    double width = widthVector.norm();
    double length = lengthVector.norm();

    //// create a PlanarRegion
    convex_plane_decomposition::PlanarRegion region;
    
    // transform
    Eigen::Vector3d stone_center_pt = (bot_left_pt + top_right_pt) / 2.;
    region.transformPlaneToWorld.translation() = stone_center_pt;
    region.transformPlaneToWorld.linear().col(0) = e0;
    region.transformPlaneToWorld.linear().col(1) = e1;
    region.transformPlaneToWorld.linear().col(2) = normal;

    // std::cout << "     region.transformPlaneToWorld.translation(): " << region.transformPlaneToWorld.translation().transpose() << std::endl;
    // std::cout << "     region.transformPlaneToWorld.linear(): " << region.transformPlaneToWorld.linear() << std::endl;

    // boundaryWithInset (in terrain frame)
    convex_plane_decomposition::BoundaryWithInset boundaryWithInset;

    convex_plane_decomposition::CgalPolygonWithHoles2d polygonWithHoles;
    convex_plane_decomposition::CgalPolygon2d polygon;
    polygon.container().emplace_back(-width / 2.0, -length / 2.0); // bottom left
    polygon.container().emplace_back(width / 2.0, -length / 2.0); // bottom right
    polygon.container().emplace_back(width / 2.0, length / 2.0); // top right
    polygon.container().emplace_back(-width / 2.0, length / 2.0); // top left

    polygonWithHoles.outer_boundary() = polygon;

    boundaryWithInset.boundary = polygonWithHoles;

    // try to inflate
    std::vector<convex_plane_decomposition::CgalPolygonWithHoles2d> insets;

    if (std::min(width, length) >= FOOT_RADIUS)
    {
      // inflate
      convex_plane_decomposition::CgalPolygon2d inflated_polygon;
      inflated_polygon.container().emplace_back(-width / 2.0 + FOOT_RADIUS, -length / 2.0 + FOOT_RADIUS); // bottom left
      inflated_polygon.container().emplace_back(width / 2.0 - FOOT_RADIUS, -length / 2.0 + FOOT_RADIUS); // bottom right
      inflated_polygon.container().emplace_back(width / 2.0 - FOOT_RADIUS, length / 2.0 - FOOT_RADIUS); // top right
      inflated_polygon.container().emplace_back(-width / 2.0 + FOOT_RADIUS, length / 2.0 - FOOT_RADIUS); // top left

      convex_plane_decomposition::CgalPolygonWithHoles2d inflated_polygon_with_holes;
      inflated_polygon_with_holes.outer_boundary() = inflated_polygon;

      insets.push_back(inflated_polygon_with_holes);

    } else
    {
      // do not inflate
    }
    boundaryWithInset.insets = insets;

    if (!boundaryWithInset.insets.empty())
    {
      region.boundaryWithInset = boundaryWithInset;
      region.bbox2d = boundaryWithInset.boundary.outer_boundary().bbox();
      // allPlanarRegions_.push_back(region);
      planarTerrain_.planarRegions.push_back(region);
    }
  
    counter++;
  }

}

std::unique_ptr<ocs2::PreComputation> CustomQuadrupedInterface::createPrecomputation() const {
  return std::unique_ptr<ocs2::PreComputation>(
      new SwitchedModelPreComputation(getSwitchedModelModeScheduleManagerPtr()->getSwingTrajectoryPlanner(), getKinematicModel(),
                                      getKinematicModelAd(), getComModel(), getComModelAd(), modelSettings()));
}

std::unique_ptr<ocs2::StateInputCost> CustomQuadrupedInterface::createMotionTrackingCost() const {
  return std::unique_ptr<ocs2::StateInputCost>(new MotionTrackingCost(costSettings(), getKinematicModelAd(), modelSettings()));
}

std::unique_ptr<ocs2::StateCost> CustomQuadrupedInterface::createMotionTrackingTerminalCost() const {
  return std::unique_ptr<ocs2::StateCost>(new MotionTrackingTerminalCost(std::move(terminalCostSettings())));
}


// std::unique_ptr<ocs2::StateCost> CustomQuadrupedInterface::createMotionTrackingTerminalCost(matrix_t Q) const {
//   return std::unique_ptr<ocs2::StateCost>(new MotionTrackingTerminalCost(std::move(Q)));
// }

std::unique_ptr<ocs2::StateCost> CustomQuadrupedInterface::createFootPlacementCost() const {
  return std::unique_ptr<ocs2::StateCost>(
      new FootPlacementCost(ocs2::RelaxedBarrierPenalty::Config(modelSettings().muFootPlacement_, modelSettings().deltaFootPlacement_)));
}

std::unique_ptr<ocs2::StateCost> CustomQuadrupedInterface::createCollisionAvoidanceCost() const {
  return std::unique_ptr<ocs2::StateCost>(
      new CollisionAvoidanceCost(ocs2::RelaxedBarrierPenalty::Config(modelSettings().muSdf_, modelSettings().deltaSdf_)));
}

std::unique_ptr<ocs2::StateInputCost> CustomQuadrupedInterface::createJointLimitsSoftConstraint() const {
  // Joint position constraints
  std::vector<ocs2::StateInputSoftBoxConstraint::BoxConstraint> stateConstraints;
  stateConstraints.reserve(JOINT_COORDINATE_SIZE);
  for (int j = 0; j < JOINT_COORDINATE_SIZE; ++j) {
    ocs2::StateInputSoftBoxConstraint::BoxConstraint jointPositionConstraint;
    jointPositionConstraint.index = 2 * BASE_COORDINATE_SIZE + j;
    jointPositionConstraint.penaltyPtr.reset(
        new ocs2::RelaxedBarrierPenalty({modelSettings().muJointsPosition_, modelSettings().deltaJointsPosition_}));
    jointPositionConstraint.lowerBound = modelSettings().lowerJointLimits_[j];
    jointPositionConstraint.upperBound = modelSettings().upperJointLimits_[j];
    stateConstraints.push_back(std::move(jointPositionConstraint));
  }

  // Joint velocity constraints
  std::vector<ocs2::StateInputSoftBoxConstraint::BoxConstraint> inputConstraints;
  inputConstraints.reserve(JOINT_COORDINATE_SIZE);
  for (int j = 0; j < JOINT_COORDINATE_SIZE; ++j) 
  {
    ocs2::StateInputSoftBoxConstraint::BoxConstraint jointVelocityConstraint;
    jointVelocityConstraint.index = 3 * NUM_CONTACT_POINTS + j;
    jointVelocityConstraint.penaltyPtr.reset(
        new ocs2::RelaxedBarrierPenalty({modelSettings().muJointsVelocity_, modelSettings().deltaJointsVelocity_}));
    jointVelocityConstraint.lowerBound = -modelSettings().jointVelocityLimits[j];
    jointVelocityConstraint.upperBound = modelSettings().jointVelocityLimits[j];
    inputConstraints.push_back(std::move(jointVelocityConstraint));
  }

  std::unique_ptr<ocs2::StateInputSoftBoxConstraint> jointLimitSoftConstraintPtr(
      new ocs2::StateInputSoftBoxConstraint(std::move(stateConstraints), std::move(inputConstraints)));
  jointLimitSoftConstraintPtr->initializeOffset(0.0, getInitialState(), input_vector_t::Zero());
  return jointLimitSoftConstraintPtr;
}

std::unique_ptr<ocs2::StateInputCost> CustomQuadrupedInterface::createTorqueLimitsSoftConstraint(const joint_coordinate_t& nominalTorques) const {
  return std::unique_ptr<ocs2::StateInputCost>(new TorqueLimitsSoftConstraint(
      modelSettings().jointTorqueLimits, {modelSettings().muJointsTorque_, modelSettings().deltaJointsTorque_}, nominalTorques));
}

std::unique_ptr<ocs2::SystemDynamicsBase> CustomQuadrupedInterface::createDynamics() const {
  return std::unique_ptr<ocs2::SystemDynamicsBase>(
      new ComKinoSystemDynamicsAd(getKinematicModelAd(), getComModelAd(), *getDynamicsParametersSynchronizedModulePtr(), modelSettings()));
}

std::unique_ptr<ocs2::StateInputConstraint> CustomQuadrupedInterface::createZeroForceConstraint(size_t leg) const {
  return std::unique_ptr<ocs2::StateInputConstraint>(new ZeroForceConstraint(leg, *getSwitchedModelModeScheduleManagerPtr()));
}

std::unique_ptr<ocs2::StateInputConstraint> CustomQuadrupedInterface::createFootNormalConstraint(size_t leg) const {
  return std::unique_ptr<ocs2::StateInputConstraint>(new FootNormalConstraint(leg, settings_.swingTrajectoryPlannerSettings_.errorGain));
}

std::unique_ptr<ocs2::StateInputConstraint> CustomQuadrupedInterface::createEndEffectorVelocityConstraint(size_t leg) const {
  return std::unique_ptr<ocs2::StateInputConstraint>(new EndEffectorVelocityConstraint(leg, *getSwitchedModelModeScheduleManagerPtr()));
}

std::unique_ptr<ocs2::StateInputCost> CustomQuadrupedInterface::createFrictionConeCost() const {
  friction_cone::Config frictionConfig(modelSettings().frictionCoefficient_, modelSettings().coneRegularization_,
                                       modelSettings().gripperForce_);
  std::unique_ptr<ocs2::PenaltyBase> penalty(
      new ocs2::RelaxedBarrierPenalty({modelSettings().muFrictionCone_, modelSettings().deltaFrictionCone_}));
  return std::unique_ptr<ocs2::StateInputCost>(
      new FrictionConeCost(std::move(frictionConfig), *getSwitchedModelModeScheduleManagerPtr(), std::move(penalty)));
}

CustomQuadrupedInterface::Settings loadCustomQuadrupedSettings(const std::string& pathToConfigFile) 
{
  CustomQuadrupedInterface::Settings settings;
  settings.rolloutSettings_ = ocs2::rollout::loadSettings(pathToConfigFile, "rollout");
  settings.modelSettings_ = loadModelSettings(pathToConfigFile);
  settings.trackingWeights_ = loadWeightsFromFile(pathToConfigFile, "tracking_cost_weights");

  std::cout << "    pathToConfigFile: " << pathToConfigFile << std::endl;

  // initial state of the switched system
  ocs2::loadData::loadEigenMatrix(pathToConfigFile, "initialRobotState", settings.initialState_);

  // Gait Schedule
  const auto defaultModeSequenceTemplate = loadModeSequenceTemplate(pathToConfigFile, "defaultModeSequenceTemplate", false);
  settings.defaultGait_ = toGait(defaultModeSequenceTemplate);

  // Swing trajectory planner
  settings.swingTrajectoryPlannerSettings_ = loadSwingTrajectorySettings(pathToConfigFile);

  // Terrain
  settings.terrainPlane_ = loadTerrainPlane(pathToConfigFile, true);

  // Qf
  ocs2::loadData::loadEigenMatrix(pathToConfigFile, "Qfinal", settings.Qf_);

  return settings;
}

}  // namespace ocs2_custom_quadruped_interface
