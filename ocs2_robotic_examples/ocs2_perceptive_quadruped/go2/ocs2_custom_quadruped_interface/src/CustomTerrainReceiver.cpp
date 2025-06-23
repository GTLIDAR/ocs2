//
// Created by rgrandia on 28.09.20.
//

#include "ocs2_custom_quadruped_interface/CustomTerrainReceiver.h"

namespace switched_model {

CustomTerrainReceiverSynchronizedModule::CustomTerrainReceiverSynchronizedModule(ocs2::Synchronized<TerrainModel>& terrainModel,
                                                                     ros::NodeHandle& nodeHandle)
    : terrainModelPtr_(&terrainModel), 
      segmentedPlanesRos_(new switched_model::SegmentedPlanesTerrainModelRos(nodeHandle)) 
{

}

void CustomTerrainReceiverSynchronizedModule::preSolverRun(scalar_t initTime, scalar_t finalTime, const vector_t& currentState,
                                                     const ocs2::ReferenceManagerInterface& referenceManager)
{
  // std::cout << "      [CustomTerrainReceiverSynchronizedModule::preSolverRun]" << std::endl;
  auto newTerrain = segmentedPlanesRos_->getTerrainModel();
  if (newTerrain) 
  {
    // std::cout << "        preSolverRun got new terrain" << std::endl;
    terrainModelPtr_->reset(std::move(newTerrain));
    segmentedPlanesRos_->publish();
  }
}

}  // namespace switched_model