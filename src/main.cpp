#include "ros/ros.h"
#include "../include/TractionControl.h"

// Master object
TractionControl traction_control;

int main(int argc, char **argv)
{
    // Initialization of the node
    ros::init(argc, argv, "traction_control");
    
    //Initialiation of the node handler
    ros::NodeHandle nh("~");

    // Initialization of the class
    traction_control.setup(&nh);
    
    // Start the node
    ros::spin();
    ros::waitForShutdown;

    return 0;
}
