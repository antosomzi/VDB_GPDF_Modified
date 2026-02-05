/*
 *    VDB-GPDF: Online Gaussian Process Distance Field with VDB Structure
 *    Copyright (C) 2024 Lan Wu <Lan.Wu-2@uts.edu.au>
 *
 *    This program is free software: you can redistribute it and/or modify
 *    it under the terms of the GNU General Public License v3 as published by
 *    the Free Software Foundation.
 *
 *    This program is distributed in the hope that it will be useful,
 *    but WITHOUT ANY WARRANTY; without even the implied warranty of
 *    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *    GNU General Public License v3 for more details.
 *
 *    You should have received a copy of the GNU General Public License v3
 *    along with this program.  If not, see https://www.gnu.org/licenses/gpl-3.0.html.
 *
 *    Author: Lan Wu <Lan.Wu-2@uts.edu.au>
 */

#include <rclcpp/rclcpp.hpp>
#include <glog/logging.h>
#include <thread>
#include "vdb_gpdf_mapper.h"

int main(int argc, char **argv) {
  
  // Init ROS2
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("vdb_gpdf_mapping_node");

  
  std::string bag_file("{none}");
  node->declare_parameter<std::string>("bag_file", bag_file);
  node->get_parameter("bag_file", bag_file);
  std::string save_path("vdbgpdf");
  node->declare_parameter<std::string>("save_path", save_path);
  node->get_parameter("save_path", save_path);
  double save_res(0.1);
  node->declare_parameter<double>("save_res", save_res);
  node->get_parameter("save_res", save_res);

  RCLCPP_INFO(node->get_logger(), "Starting vdb_gpdf_mapping_bag on %s",bag_file.c_str());

  // Mapper
  auto mapper = std::make_shared<vdb_gpdf_mapping::VDBGPDFMapper>(node);
  std::thread integrate_thread{
      [&mapper, &node]() {
        RCLCPP_INFO(node->get_logger(), "Starting map integration thread...");
        mapper->mapIntegrateProcess();
        RCLCPP_INFO(node->get_logger(), "Map integration thread finished.");
      }
  };


  mapper->processBagFile(bag_file);
  mapper->waitMappingCompletion();
  mapper->saveMap(save_path,save_res);
  
  rclcpp::shutdown();
  RCLCPP_INFO(node->get_logger(), "Shutting down ROS2...");
  integrate_thread.join();
  // Print processing summary
  mapper->printStats();
  RCLCPP_INFO(node->get_logger(), "Integration thread joined. Exiting.");


  return 0;
}
