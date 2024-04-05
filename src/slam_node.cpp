#include <slam.hpp>
#include <ros/ros.h>


int main(int argc, char **argv){

    ros::init(argc, argv, "slam_system");
    ros::NodeHandle n;
    ros::Rate rate(60);

    slam::SLAM slam(n);

    while (ros::ok()){
        slam.update();
        rate.sleep();
        ros::spinOnce();
    }
    return 0;
}