#include "../include/RegenerativeControl.h"
#include "ros/ros.h"

// Master object
RegenerativeControl regenerative_control;

int main(int argc, char **argv)
{
    // Initialization of the node
    ros::init(argc, argv, "regenerative_control");

    // Initialiation of the node handler
    ros::NodeHandle nh("~");

    // Initialization of the class
    regenerative_control.setup(&nh);

    // Start the node
    ros::spin();
    ros::waitForShutdown;

    return 0;
}