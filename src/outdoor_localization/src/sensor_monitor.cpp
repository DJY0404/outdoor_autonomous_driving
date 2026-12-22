#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <memory>
#include <cmath>
#include <chrono>
#include "rclcpp/time.hpp"

class SensorMonitor : public rclcpp::Node
{
public: 
    SensorMonitor(): Node("sensor_monitor"){
        sub_nav_sat_fix_ = create_subscription<sensor_msgs::msg::NavSatFix>(
            "/gps/fix",
            10,
            std::bind(&SensorMonitor::gpsCallback,this,std::placeholders::_1));
        
        
        sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
            "/imu/data",
            10,
            std::bind(&SensorMonitor::imuCallback, this, std::placeholders::_1));
        

        sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
            "/odom",
            10,
            std::bind(&SensorMonitor::odomCallback, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(std::chrono::seconds(1), std::bind(&SensorMonitor::timer_callback, this));

        
    }


private:
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr sub_nav_sat_fix_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;

    sensor_msgs::msg::NavSatFix last_nav_sat_fix_;
    sensor_msgs::msg::Imu last_imu_;
    nav_msgs::msg::Odometry last_odom_;
    
    rclcpp::TimerBase::SharedPtr timer_;

    bool is_nsf_msg_ = false;
    bool is_imu_msg_ = false;
    bool is_odom_msg_ = false;

    rclcpp::Time last_nsf_time_;
    rclcpp::Time last_imu_time_;
    rclcpp::Time last_odom_time_;

    void gpsCallback(const sensor_msgs::msg::NavSatFix & nsf_msg){
        last_nav_sat_fix_ = nsf_msg;
        is_nsf_msg_ = true;
        last_nsf_time_ = now();

    }
            
    void imuCallback(const sensor_msgs::msg::Imu & imu_msg){
        last_imu_ = imu_msg;
        is_imu_msg_ = true;
        last_imu_time_ = now();
    }

    void odomCallback(const nav_msgs::msg::Odometry & odom_msg){
        last_odom_ = odom_msg;
        is_odom_msg_ = true;
        last_odom_time_ = now();

    }
        
    double getYawDeg(const geometry_msgs::msg::Quaternion & q){
        tf2::Quaternion q_tf(q.x, q.y, q.z, q.w);
        tf2::Matrix3x3 m(q_tf);
        double roll,pitch,yaw;
        m.getRPY(roll,pitch,yaw);
        double yaw_deg = yaw * 180.0 / M_PI;
        return yaw_deg;
    }

    void timer_callback(){

        if(!is_nsf_msg_){
            RCLCPP_WARN(get_logger(),"아직 GPS 정보를 받지 못했습니다.");

        }
        else if((now()-last_nsf_time_).seconds() > 3.0){
            RCLCPP_WARN(get_logger(),"GPS 끊김. 마지막 수신 %0.1f초 전", (now()-last_nsf_time_).seconds());
        }
        else{
            RCLCPP_INFO(get_logger(),"[GPS  ] lat: %.6f lon: %.6f status: %d", last_nav_sat_fix_.latitude, last_nav_sat_fix_.longitude, last_nav_sat_fix_.status.status);

        }

        if(!is_imu_msg_){
            RCLCPP_WARN(get_logger(),"아직 IMU 정보를 받지 못했습니다.");

        }
        else if((now()-last_imu_time_).seconds() > 0.5){
            RCLCPP_WARN(get_logger(),"IMU 끊김. 마지막 수신 %0.1f초 전", (now()-last_imu_time_).seconds());
        }
        else{
            RCLCPP_INFO(get_logger(), "[IMU  ] yaw: %.1f deg", getYawDeg(last_imu_.orientation));

        }

        if(!is_odom_msg_){
            RCLCPP_WARN(get_logger(),"아직 ODOM 정보를 받지 못했습니다.");

        }
        else if((now()-last_odom_time_).seconds() > 0.5){
            RCLCPP_WARN(get_logger(),"ODOM 끊김. 마지막 수신 %0.1f초 전", (now()-last_odom_time_).seconds());
        }
        else{
            RCLCPP_INFO(get_logger(), "[ODOM] x: %.2f y: %.2f yaw: %.1f deg v: %.2f m/s", last_odom_.pose.pose.position.x, last_odom_.pose.pose.position.y, getYawDeg(last_odom_.pose.pose.orientation), last_odom_.twist.twist.linear.x);

        }
    }


};

int main(int argc, char** argv){
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SensorMonitor>());
    rclcpp::shutdown();
    return 0;
}