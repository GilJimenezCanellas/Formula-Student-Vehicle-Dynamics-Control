#include "ros/ros.h"
#include "../include/PowerControl.h"

// Master object
PowerControl power_control;

int main(int argc, char **argv)
{
    // Initialization of the node
    ros::init(argc, argv, "power_control");
    
    //Initialiation of the node handler
    ros::NodeHandle nh("~");

    // Initialization of the class
    power_control.setup(&nh);
    
    // Start the node
    ros::spin();
    ros::waitForShutdown;

    return 0;
}