#include "../include/CtrlMaster.h"
#include "ros/ros.h"

// Master object
CtrlMaster ctrl_master;

int main(int argc, char **argv)
{
    // Initialization of the node
    ros::init(argc, argv, "ctrl_master");

    // Initialiation of the node handler
    ros::NodeHandle nh("~");

    // Initialization of the class
    ctrl_master.setup(&nh);

    // Start the node
    ros::spin();
    ros::waitForShutdown;

    return 0;
}