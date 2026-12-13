#ifndef SUBSCRIBERS_H
#define SUBSCRIBERS_H

#include "ros/ros.h"

#include "as_msgs/CarCommands.h"
#include "as_msgs/Float32Stamped.h"
#include "ctrl_msgs/Estimation.h"
#include "ctrl_msgs/ModeParameters.h"
#include "ctrl_msgs/PowerControl.h"
#include "ctrl_msgs/RegenerativeBrake.h"
#include "ctrl_msgs/TorqueVectoring.h"
#include "el_msgs/BatteryStatus.h"
#include "el_msgs/GeneralSensor.h"
#include "sensor_msgs/Imu.h"
#include "shrd_msgs/CarMode.h"
#include "shrd_msgs/MotorOutput.h"
#include "shrd_msgs/Pressures.h"
#include "el_msgs/Enable.h"

class TorqueVectoring;

class Subscribers
{
public:
    Subscribers(TorqueVectoring* tv_ptr, ros::NodeHandle& nh);

    void steeringCallback(const el_msgs::GeneralSensor::ConstPtr& msg);
    void throttleCallback(const el_msgs::GeneralSensor::ConstPtr& msg);
    void asCommandsCallback(const as_msgs::CarCommands::ConstPtr& msg);
    void brakeCallback(const el_msgs::GeneralSensor::ConstPtr& msg);
    void imuCallback(const sensor_msgs::Imu::ConstPtr& msg);
    void kinematicCallback(const ctrl_msgs::Estimation::ConstPtr& msg);
    void dynamicCallback(const ctrl_msgs::Estimation::ConstPtr& msg);
    void flmotorCallback(const shrd_msgs::MotorOutput::ConstPtr& msg);
    void frmotorCallback(const shrd_msgs::MotorOutput::ConstPtr& msg);
    void rlmotorCallback(const shrd_msgs::MotorOutput::ConstPtr& msg);
    void rrmotorCallback(const shrd_msgs::MotorOutput::ConstPtr& msg);
    void motorsCallback(const shrd_msgs::MotorOutput::ConstPtr& msg, int n_motor);
    void pressuresCallback(const shrd_msgs::Pressures::ConstPtr& msg);
    void batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr& msg);
    void rbCallback(const ctrl_msgs::RegenerativeBrake::ConstPtr& msg);
    void carModeCallback(const shrd_msgs::CarMode::ConstPtr& msg);
    void R2DCallback(const el_msgs::Enable::ConstPtr& msg);
    void asYawrateCallback(const as_msgs::Float32Stamped::ConstPtr& msg);

private:
    TorqueVectoring* tv; // Pointer to access and modify TorqueVectoring members

    ros::Subscriber steering_Sub;
    ros::Subscriber throttle_Sub;
    ros::Subscriber as_commands_Sub;
    ros::Subscriber brake_Sub;
    ros::Subscriber imu_Sub;
    ros::Subscriber kinematic_Sub;
    ros::Subscriber dynamic_Sub;
    ros::Subscriber flmotor_Sub;
    ros::Subscriber frmotor_Sub;
    ros::Subscriber rlmotor_Sub;
    ros::Subscriber rrmotor_Sub;
    ros::Subscriber pressures_Sub;
    ros::Subscriber battery_Sub;
    ros::Subscriber rb_Sub;
    ros::Subscriber carmode_Sub;
    ros::Subscriber R2D_subscriber;
    ros::Subscriber AS_yawrate_Sub;

    double brake_min, brake_max, throttle_min, throttle_max;

    static inline void markArrival(bool &flag)
    {
        if (!flag)
            flag = true;
    }
};

#endif