#pragma once

#include <ocs2_core/thread_support/Synchronized.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>

#include <convex_plane_decomposition_ros/MessageConversion.h>

// #include <ocs2_switched_model_interface/terrain/PlanarTerrainModel.h>
#include <segmented_planes_terrain_model/SegmentedPlanesTerrainModel.h>
#include <segmented_planes_terrain_model/SegmentedPlanesTerrainVisualization.h>

#include <visualization_msgs/MarkerArray.h>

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

        // Visualize regions
        const auto& planarRegions = terrainPtr->planarTerrain().planarRegions;
        visualization_msgs::MarkerArray markerArray;

        int counter = 0;
        for (const auto & region : planarRegions)
        {
            const auto& normalLength = 0.1;
            const auto& color = ocs2::Color::black;
            const auto& linewidth = 0.02;

            // std::cout << "region " << counter << std::endl;
            
            // std::cout << "    region.transformPlaneToWorld.translation() = " << region.transformPlaneToWorld.translation().transpose() << std::endl;

            const auto& convexTerrain = terrainPtr->getConvexTerrainAtPositionInWorld(region.transformPlaneToWorld.translation(), 
                                                                                    [](const vector3_t&){return 0.0;});

            // std::cout << "    convexTerrain.plane.positionInWorld = " << convexTerrain.plane.positionInWorld.transpose() << std::endl;

            addConvexTerrainMarkerToMarkerArray(markerArray, 
                                                convexTerrain, 
                                                color, 
                                                linewidth,
                                                normalLength);
            counter++;
        }
        planarRegionsPublisher_.publish(markerArray);   

        // DO THIS LAST IN THE FUNCTION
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
    ros::Publisher planarRegionsPublisher_;

};

}  // namespace switched_model