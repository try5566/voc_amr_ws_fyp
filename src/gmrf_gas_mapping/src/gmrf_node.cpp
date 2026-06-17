/*********************************************************************
*
* Software License Agreement (BSD License)
*
* Copyright (c)  2015, Örebro University, Sweden
* All rights reserved.
*
* Redistribution and use in source and binary forms, with or without
* modification, are permitted provided that the following conditions
* are met:
*
* * Redistributions of source code must retain the above copyright
* notice, this list of conditions and the following disclaimer.
* * Redistributions in binary form must reproduce the above
* copyright notice, this list of conditions and the following
* disclaimer in the documentation and/or other materials provided
* with the distribution.
*
* THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
* "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
* LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
* FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
* COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
* INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
* BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
* LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
* CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
* LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
* ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
* POSSIBILITY OF SUCH DAMAGE.
*
* Author: Javier G. Monroy
* KernelDM+V Implementation:  Victor Hernandez
*********************************************************************/

//-----------------------------------------------------
// ROS2 wrapper for the GMRF gas-distribution mapping
//-----------------------------------------------------
#include <rclcpp/rclcpp.hpp>
#include "std_msgs/msg/float32.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "olfaction_msgs/msg/gas_sensor.hpp"
#include "olfaction_msgs/msg/observation.hpp"
#include "gmrf_gas_mapping/gmrf_node.h"

#include <boost/thread/mutex.hpp>
#include <boost/math/constants/constants.hpp>
#include <tf2_ros/transform_listener.h>
#include "tf2_ros/buffer.h"
#include <fstream>
#include <sstream>
#include <thread>

using std::placeholders::_1;

// -------------
// Cgmrf
//--------------
Cgmrf::Cgmrf(): Node("GMRF_node")
{    
    RCLCPP_INFO(this->get_logger(), "[GMRF] Loading parameters");

    //-----------------------------
    // Declare and Load Parameters
    //-----------------------------    
    frame_id = this->declare_parameter<std::string>("frame_id", "map");
    occupancy_map_topic = this->declare_parameter<std::string>("occupancy_map_topic", "/map");
    sensor_topic = this->declare_parameter<std::string>("sensor_topic", "/sensor_reading");
    observation_topic = this->declare_parameter<std::string>("observation_topic", "/obs");
    output_csv_folder = this->declare_parameter<std::string>("output_csv_folder", "");
    exec_freq = this->declare_parameter<double>("exec_freq", 2.0);
    cell_size = this->declare_parameter<double>("cell_size", 0.5);
    min_sensor_val = this->declare_parameter<double>("min_sensor_val", 0.0);
    max_sensor_val = this->declare_parameter<double>("max_sensor_val", 5.0);

    GMRF_lambdaPrior = this->declare_parameter<double>("GMRF_lambdaPrior", 0.5); 
    GMRF_lambdaObs = this->declare_parameter<double>("GMRF_lambdaObs", 10.0);   
    GMRF_lambdaObsLoss = this->declare_parameter<double>("GMRF_lambdaObsLoss", 0.0);    
    
    gdm_map_topic = this->declare_parameter<std::string>("gdm_map_topic", "/gdm_map");

    // Display main parameters
    RCLCPP_INFO(this->get_logger(), "[GMRF] frame_id: %s", frame_id.c_str());
    RCLCPP_INFO(this->get_logger(), "[GMRF] occupancy_map_topic: %s",  occupancy_map_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "[GMRF] sensor_topic: %s",  sensor_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "[GMRF] output_csv_folder: %s",  output_csv_folder.c_str());
    RCLCPP_INFO(this->get_logger(), "[GMRF] gdm_map_topic: %s", gdm_map_topic.c_str());

    //----------------------------------
    // Subscriptions
    //----------------------------------
    sub_gas_sensor = this->create_subscription<olfaction_msgs::msg::GasSensor>(sensor_topic, 1, std::bind(&Cgmrf::sensorCallback, this, _1));
    sub_observation = this->create_subscription<olfaction_msgs::msg::Observation>(observation_topic, 100, std::bind(&Cgmrf::obsCallback, this, _1));
    
    // Explicitly define a Transient Local & Reliable QoS profile to guarantee a match with map_server
    auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    sub_occupancy_map = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        occupancy_map_topic, 
        map_qos, 
        std::bind(&Cgmrf::mapCallback, this, _1)
    );
    
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    //----------------------------------
    // Publishers
    //----------------------------------
    gdm_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
        gdm_map_topic, 
        rclcpp::QoS(rclcpp::KeepLast(1)).transient_local()
    );

    module_init = false;
}

Cgmrf::~Cgmrf(){}

//-------------
// CALLBACKS
//-------------
void Cgmrf::sensorCallback(const olfaction_msgs::msg::GasSensor::SharedPtr msg)
{
    mutex_nose.lock();
    try
    {
        if(msg->raw_units == msg->UNITS_PPM || msg->raw_units == msg->UNITS_VOLT || msg->raw_units == msg->UNITS_AMP)
        {
            curr_reading = ((double)msg->raw - min_sensor_val) / (max_sensor_val - min_sensor_val);
        }
        else if(msg->raw_units == msg->UNITS_OHM)
        {
            curr_reading = (msg->raw_air - msg->raw) / msg->raw_air;  
        }
        else
        {
            curr_reading = msg->raw;
        }

        if (curr_reading < 0.0) curr_reading = 0.0;
        if (curr_reading > 1.0) curr_reading = 1.0;

    } catch(std::exception &e) {
        RCLCPP_ERROR(this->get_logger(), "[GMRF] Exception at new Obs: %s ", e.what());
    }
    mutex_nose.unlock();

    if (!module_init) return;

    geometry_msgs::msg::TransformStamped t;
    std::string target_frame = frame_id; 
    std::string source_frame = msg->header.frame_id; 

    try {
        t = tf_buffer_->lookupTransform(target_frame, source_frame, rclcpp::Time(0), rclcpp::Duration::from_seconds(0.1));
    } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN(this->get_logger(), "[GMRF] Real Hardware TF sync drop: Could not transform %s to %s: %s", target_frame.c_str(), source_frame.c_str(), ex.what());
        return;
    }

    float x_pos = t.transform.translation.x;
    float y_pos = t.transform.translation.y;

    mutex_nose.lock();
    RCLCPP_INFO(this->get_logger(), "[GMRF] Adding obs %.2f at cell position [x: %.2f, y: %.2f]", curr_reading, x_pos, y_pos);
    my_map->insertObservation_GMRF(curr_reading, x_pos, y_pos, GMRF_lambdaObs);
    mutex_nose.unlock();
}

void Cgmrf::obsCallback(const olfaction_msgs::msg::Observation::SharedPtr msg)
{
    if (module_init)
    {
        curr_reading = msg->gas;
        float x_pos = msg->position.x;
        float y_pos = msg->position.y;

        if (curr_reading < 0.0 || curr_reading > 1.0)
        {
            RCLCPP_WARN(this->get_logger(), "[GMRF] Obs is out of bounds! %.2f [0,1]. Normalizing!", curr_reading);
            curr_reading = 1.0;
        }
        mutex_nose.lock();
        RCLCPP_INFO(this->get_logger(), "[GMRF] Got new Obs [x,y,ppm]=[%.2f, %.2f, %.2f]", x_pos, y_pos, curr_reading);
        my_map->insertObservation_GMRF(curr_reading, x_pos, y_pos, GMRF_lambdaObs);
        mutex_nose.unlock();
    }
}

void Cgmrf::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    RCLCPP_INFO(this->get_logger(), "%s - Got the map of the environment!", __FUNCTION__);
    occupancyMap = *msg;

    my_map = new CGMRF_map(occupancyMap, cell_size, GMRF_lambdaPrior);
    RCLCPP_INFO(this->get_logger(), "[GMRF] GasGridMap initialized");

    module_init = true;
}

void Cgmrf::publishMaps()
{
    if (!module_init || my_map == nullptr) return;

    std::string run_folder = (output_csv_folder != "") ? output_csv_folder : "/tmp";
    my_map->save_as_CSV(run_folder);

    nav_msgs::msg::OccupancyGrid gdm_msg = occupancyMap;
    gdm_msg.header.stamp = this->get_clock()->now();
    gdm_msg.header.frame_id = frame_id;

    std::string filepath = run_folder + "/GMRF_mean.csv";
    std::ifstream csv_file(filepath);
    
    if (csv_file.is_open()) 
    {
        std::string line;
        size_t index = 0;
        size_t total_cells = gdm_msg.data.size();

        while (std::getline(csv_file, line) && index < total_cells) 
        {
            std::stringstream ss(line);
            std::string val_str;
            
            while (std::getline(ss, val_str, ',') && index < total_cells) 
            {
                try {
                    double cell_val = std::stod(val_str);
                    int visual_intensity = static_cast<int>(cell_val * 100.0);
                    
                    if (visual_intensity < 0) visual_intensity = 0;
                    if (visual_intensity > 100) visual_intensity = 100;
                    
                    gdm_msg.data[index] = visual_intensity;
                } catch (...) {
                    gdm_msg.data[index] = 0;
                }
                index++;
            }
        }
        csv_file.close();

        gdm_pub_->publish(gdm_msg);
    }
    else 
    {
        RCLCPP_WARN(this->get_logger(), "[GMRF] Visualization loop failed to parse %s", filepath.c_str());
    }
}

//----------------------------
//      MAIN
//----------------------------
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto my_gmrf_map = std::make_shared<Cgmrf>();
    
    // Use a MultiThreadedExecutor so network tasks don't block our custom mapping loops
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(my_gmrf_map);

    // Spin the executor in a dedicated background thread to automatically catch incoming maps
    std::thread executor_thread([&executor]() {
        executor.spin();
    });

    rclcpp::Rate loop_rate(my_gmrf_map->exec_freq);
    
    while (rclcpp::ok())
    {
        if (my_gmrf_map->module_init)
        {
            my_gmrf_map->my_map->updateMapEstimation_GMRF(my_gmrf_map->GMRF_lambdaObsLoss);
            my_gmrf_map->publishMaps();
        }
        else
        {
            RCLCPP_INFO(my_gmrf_map->get_logger(), "[gmrf_node] Real Robot: Waiting for map initialization over network...");
        }
        loop_rate.sleep();
    }
    
    // Clean exit handling
    executor.cancel();
    if (executor_thread.joinable()) {
        executor_thread.join();
    }
    
    rclcpp::shutdown();
    return 0;
}