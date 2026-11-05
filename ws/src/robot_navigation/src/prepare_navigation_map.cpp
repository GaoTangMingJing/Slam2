// Rebuild vehicle-height occupancy from RGB-D, preserving the saved pose graph.
#include <rtabmap/core/DBDriver.h>
#include <rtabmap/core/LocalGrid.h>
#include <rtabmap/core/LocalGridMaker.h>
#include <rtabmap/core/SensorData.h>
#include <rtabmap/core/Signature.h>
#include <rtabmap/core/global_map/OccupancyGrid.h>
#include <opencv2/imgcodecs.hpp>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>

int main(int argc, char ** argv)
{
  try {
    if (argc != 4) {
      throw std::runtime_error("Usage: prepare_navigation_map map.db output_prefix max_height_m");
    }
    const double max_height = std::stod(argv[3]);
    if (!(max_height > 0.15 && max_height < 10.0)) {
      throw std::runtime_error("Invalid vehicle clearance height");
    }
    std::unique_ptr<rtabmap::DBDriver> db(rtabmap::DBDriver::create());
    if (!db->openConnection(argv[1], false, true)) {
      throw std::runtime_error("Cannot open localization database read-only");
    }
    const auto poses = db->loadOptimizedPoses();
    if (poses.size() < 2) {
      throw std::runtime_error("No saved optimized map; stop mapping cleanly first");
    }
    const rtabmap::ParametersMap parameters = {
      {"Grid/Sensor", "1"}, {"Grid/CellSize", "0.10"}, {"Grid/DepthDecimation", "4"},
      {"Grid/RangeMax", "30.0"}, {"Grid/NormalsSegmentation", "false"},
      {"Grid/MaxGroundHeight", "0.15"}, {"Grid/MaxObstacleHeight", std::to_string(max_height)},
      {"Grid/3D", "false"}, {"Grid/RayTracing", "true"}
    };
    rtabmap::LocalGridMaker maker(parameters);
    rtabmap::LocalGridCache cache;
    std::map<int, rtabmap::Transform> usable;
    for (const auto & entry : poses) {
      if (entry.first <= 0) {continue;}
      rtabmap::SensorData data;
      db->getNodeData(entry.first, data, true, false, false, false);
      cv::Mat rgb, depth;
      data.uncompressData(&rgb, &depth);
      if (depth.empty()) {continue;}
      rtabmap::Signature node(entry.first, 0, 0, 0.0, "", entry.second,
                             rtabmap::Transform(), data);
      cv::Mat ground, obstacles, empty;
      cv::Point3f view;
      maker.createLocalMap(node, ground, obstacles, empty, view);
      cache.add(entry.first, ground, obstacles, empty, maker.getCellSize(), view);
      usable.insert(entry);
    }
    if (usable.size() < 2) {throw std::runtime_error("Not enough RGB-D keyframes");}
    rtabmap::OccupancyGrid grid(&cache, parameters);
    grid.update(usable);
    float x = 0, y = 0;
    const cv::Mat map = grid.getMap(x, y);
    if (map.empty()) {throw std::runtime_error("Occupancy grid is empty");}
    cv::Mat image(map.rows, map.cols, CV_8UC1);
    for (int row = 0; row < map.rows; ++row) {
      for (int col = 0; col < map.cols; ++col) {
        const int value = map.at<signed char>(row, col);
        image.at<unsigned char>(map.rows-1-row, col) = value < 0 ? 205 : value >= 50 ? 0 : 254;
      }
    }
    const std::string prefix(argv[2]);
    if (!cv::imwrite(prefix + ".pgm", image)) {throw std::runtime_error("Cannot save map image");}
    const auto slash = prefix.find_last_of('/');
    const std::string filename = prefix.substr(slash == std::string::npos ? 0 : slash+1);
    std::ofstream yaml(prefix + ".yaml");
    yaml << "image: " << filename << ".pgm\nresolution: " << grid.getCellSize()
         << "\norigin: [" << x << ", " << y
         // Unknown PGM pixels are 205: occupancy 1-205/255 = 0.196078.
         // Keep free_thresh strictly below that so unknown stays unknown in Nav2.
         << ", 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
    if (!yaml) {throw std::runtime_error("Cannot save map metadata");}
    std::cout << "Rebuilt navigation grid: " << usable.size() << " RGB-D keyframes, "
              << map.cols << " x " << map.rows << ", max obstacle height " << max_height
              << " m; saved optimized poses unchanged" << std::endl;
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << std::endl;
    return 1;
  }
}
