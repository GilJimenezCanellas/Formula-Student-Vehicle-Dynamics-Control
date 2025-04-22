#ifndef SUBSCRIBERS_H
#define SUBSCRIBERS_H
#include <algorithm>
#include <cmath>
#include <vector>

#include "../CtrlMaster.h"
#include "ros/ros.h"

#include "as_msgs/CarCommands.h"
#include "ctrl_msgs/Estimation.h"
#include "ctrl_msgs/Master.h"
#include "ctrl_msgs/ModeParameters.h"
#include "ctrl_msgs/PowerControl.h"
#include "ctrl_msgs/RegenerativeBrake.h"
#include "ctrl_msgs/TorqueVectoring.h"
#include "ctrl_msgs/TractionControl.h"
#include "el_msgs/BatteryStatus.h"
#include "el_msgs/GeneralSensor.h"
#include "shrd_msgs/MotorInput.h"
#include "shrd_msgs/MotorOutput.h"
#include "shrd_msgs/StateOfCharge.h"
#include "shrd_msgs/StatusLimitation.h"
#include "std_msgs/Float64MultiArray.h"

using std::fabs;
using std::max;
using std::min;
using namespace ros;

class Subscribers
{
public:
    Subscribers(CtrlMaster* ctrl_ptr, ros::NodeHandle& nh);

    void throttleCallback(const el_msgs::GeneralSensor::ConstPtr &msg);
    void asCommCallback(const as_msgs::CarCommands::ConstPtr &msg);
    void brakeCallback(const el_msgs::GeneralSensor::ConstPtr &msg);
    void tcCallback(const ctrl_msgs::TractionControl::ConstPtr &msg);
    void rbCallback(const ctrl_msgs::RegenerativeBrake::ConstPtr &msg);
    void pcCallback(const ctrl_msgs::PowerControl::ConstPtr &msg);
    void tvCallback(const ctrl_msgs::TorqueVectoring::ConstPtr &msg);
    void flmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void frmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void rlmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void rrmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg);
    void socCallback(const shrd_msgs::StateOfCharge::ConstPtr &msg);
    void ixtFrontCallback(const std_msgs::Float64MultiArray::ConstPtr &msg);
    void ixtRearCallback(const std_msgs::Float64MultiArray::ConstPtr &msg);

private:
    CtrlMaster* ctrl; // Pointer to access and modify TorqueVectoring members

    ros::Subscriber throttle_Sub;
    ros::Subscriber as_comm_Sub;
    ros::Subscriber brake_Sub;
    ros::Subscriber tc_Sub;
    ros::Subscriber rb_Sub;
    ros::Subscriber pc_Sub;
    ros::Subscriber tv_Sub;
    ros::Subscriber flmotor_Sub;
    ros::Subscriber frmotor_Sub;
    ros::Subscriber rlmotor_Sub;
    ros::Subscriber rrmotor_Sub;
    ros::Subscriber battery_Sub;
    ros::Subscriber soc_Sub;
    ros::Subscriber ixt_front_Sub;
    ros::Subscriber ixt_rear_Sub;

    double brake_min, brake_max, throttle_min, throttle_max;
};

#endif