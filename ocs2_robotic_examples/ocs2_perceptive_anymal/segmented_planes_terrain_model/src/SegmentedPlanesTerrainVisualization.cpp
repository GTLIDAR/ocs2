//
// Created by rgrandia on 24.06.20.
//

#include "segmented_planes_terrain_model/SegmentedPlanesTerrainVisualization.h"

#include <ocs2_ros_interfaces/visualization/VisualizationHelpers.h>

namespace switched_model {

visualization_msgs::MarkerArray getConvexTerrainMarkers(const ConvexTerrain& convexTerrain, ocs2::Color color, double linewidth,
                                                        double normalLength) {
  visualization_msgs::MarkerArray markerArray;
  markerArray.markers.reserve(2);

  addConvexTerrainMarkerToMarkerArray(markerArray, convexTerrain, color, linewidth, normalLength);

  return markerArray;
}

void addConvexTerrainMarkerToMarkerArray(visualization_msgs::MarkerArray & markerArray, 
                                          const ConvexTerrain& convexTerrain, 
                                          ocs2::Color color, 
                                          double linewidth,
                                          double normalLength)
{
  std::string frameId = "odom";
  ros::Time timeStamp = ros::Time::now();

  // Mark the surface normal
  const vector3_t surfaceNormal = normalLength * surfaceNormalInWorld(convexTerrain.plane);

  std::cout << "    surfaceNormal = " << surfaceNormal.transpose() << std::endl;

  auto normalMsg = ocs2::getArrowAtPointMsg(surfaceNormal, convexTerrain.plane.positionInWorld, color);
  normalMsg.header = ocs2::getHeaderMsg(frameId, timeStamp);
  normalMsg.id = markerArray.markers.size();

  markerArray.markers.emplace_back(normalMsg);

  // Polygon message
  if (!convexTerrain.boundary.empty()) 
  {
    std::vector<geometry_msgs::Point> boundary;
    boundary.reserve(convexTerrain.boundary.size() + 1);
  
    for (const auto& point : convexTerrain.boundary) 
    {
      const auto& pointInWorldFrame = positionInWorldFrameFromPositionInTerrain({point.x(), point.y(), 0.0}, convexTerrain.plane);
      boundary.emplace_back(ocs2::getPointMsg(pointInWorldFrame));
    }
  
    // Close the polygon
    const auto& pointInWorldFrame = positionInWorldFrameFromPositionInTerrain(
        {convexTerrain.boundary.front().x(), convexTerrain.boundary.front().y(), 0.0}, convexTerrain.plane);
    boundary.emplace_back(ocs2::getPointMsg(pointInWorldFrame));

    // Headers

    auto lineMsg = ocs2::getLineMsg(std::move(boundary), color, linewidth);
    lineMsg.header = ocs2::getHeaderMsg(frameId, timeStamp);
    lineMsg.id = markerArray.markers.size();

    markerArray.markers.emplace_back(lineMsg);
  }
}

}  // namespace switched_model
