#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include <memory>
#include <cmath>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>

class EkfNode : public rclcpp::Node{
public:
    EkfNode() : Node("ekf_node") {
        sub_imu_ = create_subscription<sensor_msgs::msg::Imu>("/imu/data",
            10,
            [this](const sensor_msgs::msg::Imu & imu_msg){imuCallback(imu_msg);}
        );

        sub_odom_ = create_subscription<nav_msgs::msg::Odometry>("/odom",
            10,
            [this](const nav_msgs::msg::Odometry & odom_msg){odomCallback(odom_msg);}
        );

        pub_my_ekf_odom_ = create_publisher<nav_msgs::msg::Odometry>("/my_ekf/odom",10);
    }
 

private:

 rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
 rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
 rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_my_ekf_odom_;

 double x_ = 0.0, y_ = 0.0, yaw_ = 0.0, imu_yaw_=0.0;
 bool has_imu_ = false, has_odom_ = false;
 rclcpp::Time last_odom_stamp_;

 void imuCallback(const sensor_msgs::msg::Imu & imu_msg){
    imu_yaw_ = getYaw(imu_msg.orientation);
    if (!has_imu_){
        yaw_ = imu_yaw_;
        has_imu_ = true;
    }


 }

 void odomCallback(const nav_msgs::msg::Odometry & odom_msg){
    if (!has_odom_){
        last_odom_stamp_ = odom_msg.header.stamp;
        has_odom_ = true;
        return;
    }
    rclcpp::Time stamp(odom_msg.header.stamp);
    double dt = (stamp - last_odom_stamp_).seconds();
    last_odom_stamp_ = odom_msg.header.stamp;

    if(dt<= 0 || dt > 0.5) return;
    if(!has_imu_) return;

    const double v = odom_msg.twist.twist.linear.x;
    const double w = odom_msg.twist.twist.angular.z;
    const double yaw_mid = yaw_ + 0.5 * w * dt;
    x_ += v* std::cos(yaw_mid) * dt;
    y_ += v * std::sin(yaw_mid) * dt;

    yaw_ = std::remainder(yaw_ + w * dt, 2.0 * M_PI);
    publishOdom(odom_msg);

 }

double getYaw(const geometry_msgs::msg::Quaternion & q){
    tf2::Quaternion q_tf(q.x, q.y, q.z, q.w);
    tf2::Matrix3x3 m(q_tf);
    double roll,pitch,yaw;
    m.getRPY(roll,pitch,yaw);
    return yaw;
 }

void publishOdom(const nav_msgs::msg::Odometry & odom_msg){
    nav_msgs::msg::Odometry out;
    out.header.stamp = odom_msg.header.stamp;
    out.header.frame_id = "odom";
    out.child_frame_id = odom_msg.child_frame_id;

    out.pose.pose.position.x = x_;
    out.pose.pose.position.y = y_;

    tf2::Quaternion q;
    q.setRPY(0.0,0.0,yaw_);
    out.pose.pose.orientation.x = q.x();
    out.pose.pose.orientation.y = q.y();
    out.pose.pose.orientation.z = q.z();
    out.pose.pose.orientation.w = q.w();

    out.twist = odom_msg.twist;
    pub_my_ekf_odom_->publish(out);
    const double odom_yaw = getYaw(odom_msg.pose.pose.orientation);
    const double yaw_diff = std::remainder(odom_yaw - yaw_, 2.0 * M_PI);

    const double imu_diff = std::remainder(yaw_ - imu_yaw_, 2.0*M_PI);
    const auto & p = odom_msg.pose.pose.position;

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
    "odom(%.3f, %.3f) ekf(%.3f, %.3f) 위치차 %.3fm odom-ekf %.2f도 ekf-imu %.2f도",
    p.x, p.y, x_, y_,
    std::hypot(p.x - x_, p.y - y_),
    yaw_diff * 180.0 / M_PI, imu_diff * 180.0 / M_PI); 
 }

};


int main(int argc, char** argv){
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<EkfNode>());
    rclcpp::shutdown();
    return 0;
}