#ifndef POWER_CONTROL_H
#define POWER_CONTROL_H
#include "ros/ros.h"

// Messages
#include "ctrl_msgs/Estimation.h"
#include "ctrl_msgs/ModeParameters.h"
#include "ctrl_msgs/PowerControl.h"
#include "ctrl_msgs/TorqueVectoring.h"
#include "ctrl_msgs/TractionControl.h"
#include "ctrl_msgs/Master.h"
#include "el_msgs/BatteryStatus.h"
#include "shrd_msgs/CarMode.h"
#include "shrd_msgs/MotorOutput.h"

// General includes
#include <algorithm>
#include <cmath>
#include <array>

class PowerControl
{
public:
    PowerControl();
    void setup(ros::NodeHandle *nh);

    // Ros objects
    ros::Publisher PowerControl_Pub;
    ros::Subscriber mode_Sub;
    ros::Subscriber dynamic_Sub;
    ros::Subscriber battery_Sub;
    ros::Subscriber tv_Sub;
    ros::Subscriber master_Sub;
    ros::Subscriber carmode_Sub;

    // Timers
    ros::Timer calculationTimer;

    // Flags
    bool enable_mode, enable_control, awd, first_time = true, distribute_power;
    bool callbacks_arrived = false, dyn_arrived = false, battery_arrived = false, tv_arrived = false;

    // Parameters
    double freq, ts, vp, tn, kp, ki, kw, factor_low, factor_high, ramp_time, start_ramp;
    int n_motors;

    // Variables
    double P_bat, Fz_total, Fz_r, Fz_f, error = 0.0, integral = 0.0, anti_windup = 0.0, Trq_total, 
           Trq_m_total_sat, power_target, timer_power_target, Trq_total_tv, Trq_total_master = 0.0, 
           command;

    // Limitations
    double Trq_m_max, max_power;

    // Arrays
    std::array<double, 4> Fz_w_actual, Trq_m_ref, Trq_tv, Trq_master;

    // Callbacks
    void modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg);
    void dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg);
    void batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg);
    void tvCallback(const ctrl_msgs::TorqueVectoring::ConstPtr &msg);
    void carModeCallback(const shrd_msgs::CarMode::ConstPtr& msg);
    // void tcCallback(const ctrl_msgs::TractionControl::ConstPtr &msg);
    void masterCallback(const ctrl_msgs::Master::ConstPtr &msg);
    void calculationTimerCallback(const ros::TimerEvent &event);

    // Publish function
    void publish();

    // Functions
    void enableControl();
    void calculatePowerTarget();
    void powerControl();
    void distributeTorque();
    void noPower();
};
#endif