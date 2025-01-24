#include "ros/ros.h"
#include "../include/TorqueVectoring.h"

// Master object
TorqueVectoring torque_vectoring;

int main(int argc, char **argv)
{
    // Initialization of the node
    ros::init(argc, argv, "torque_vectoring");
    
    //Initialiation of the node handler
    ros::NodeHandle nh("~");

    // Initialization of the class
    torque_vectoring.setup(&nh);
    
    // Start the node
    ros::spin();
    ros::waitForShutdown;

    return 0;
}
