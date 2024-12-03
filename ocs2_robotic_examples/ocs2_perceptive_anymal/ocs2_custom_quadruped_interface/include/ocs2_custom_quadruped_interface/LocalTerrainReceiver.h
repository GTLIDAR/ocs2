#pragma once

#include <ocs2_core/thread_support/Synchronized.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>

#include <convex_plane_decomposition_ros/MessageConversion.h>

// #include <ocs2_switched_model_interface/terrain/PlanarTerrainModel.h>
#include <segmented_planes_terrain_model/SegmentedPlanesTerrainModel.h>
// #include <ocs2_switched_model_interface/terrain/TerrainModel.h>
// #include <ocs2_switched_model_msgs/local_terrain.h>
#include <ros/publisher.h>
#include <ros/ros.h>

namespace switched_model {

class LocalTerrainReceiverSynchronizedModule : public ocs2::SolverSynchronizedModule {
   public:
    LocalTerrainReceiverSynchronizedModule(ocs2::Synchronized<TerrainModel> &terrainModel, ros::NodeHandle &nodeHandle);
    ~LocalTerrainReceiverSynchronizedModule() override = default;

    void preSolverRun(scalar_t initTime, scalar_t finalTime, const vector_t &currentState,
                      const ocs2::ReferenceManagerInterface &referenceManager) override;

    void postSolverRun(const ocs2::PrimalSolution &primalSolution) override{};

   private:

    void localTerrainCallback(const convex_plane_decomposition_msgs::PlanarTerrain::ConstPtr& msg) 
    {
        // Read terrain
        auto terrainPtr = std::make_unique<SegmentedPlanesTerrainModel>(convex_plane_decomposition::fromMessage(*msg));

        {  // Move to storage under the lock
            std::lock_guard<std::mutex> lock(updateMutex_);
            terrainPtr_.swap(terrainPtr);
        }
        // {
        //     std::lock_guard<std::mutex> lock(updateMutex_);
        //     terrainPtr_ = std::make_unique<PlanarTerrainModel>(terrainPlane);
        // }
    }

    std::mutex updateMutex_;
    // std::atomic_bool terrainUpdated_;
    std::unique_ptr<SegmentedPlanesTerrainModel> terrainPtr_;

    ocs2::Synchronized<TerrainModel> *terrainModelPtr_;
    ros::Subscriber localTerrainSubscriber_;
};

}  // namespace switched_model