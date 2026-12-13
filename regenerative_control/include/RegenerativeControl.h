#ifndef REGENERATIVE_CONTROL_H
#define REGENERATIVE_CONTROL_H
#include "ros/ros.h"

// Messages
#include "as_msgs/CarCommands.h"
#include "ctrl_msgs/Estimation.h"
#include "ctrl_msgs/ModeParameters.h"
#include "ctrl_msgs/RegenerativeBrake.h"
#include "ctrl_msgs/TorqueVectoring.h"
#include "ctrl_msgs/Master.h"
#include "el_msgs/BatteryStatus.h"
#include "el_msgs/GeneralSensor.h"
#include "shrd_msgs/MotorOutput.h"
#include "shrd_msgs/Pressures.h"
#include "shrd_msgs/StateOfCharge.h"

// General includes
#include <algorithm>
#include <cmath>
#include <array>

class RegenerativeControl
{
public:
    RegenerativeControl();
    void setup(ros::NodeHandle *nh);

    // Ros objects
    ros::Publisher RegenerativeControl_Pub;
    ros::Subscriber mode_Sub;
    ros::Subscriber dynamic_Sub;
    ros::Subscriber battery_Sub;
    ros::Subscriber tv_Sub;
    ros::Subscriber master_Sub;

    // Timers
    ros::Timer calculationTimer;

    // Flags
    bool regen_enable, intensity_control, awd, first_time = true, enable_control = false, distribute_power;
    bool callbacks_arrived = false, dyn_arrived = false, battery_arrived = false, tv_arrived = false;

    // Parameters
    double freq, ts, i_max, i_nominal, factor_low, factor_high, vp, tn, kp, ki, kw, i, first_ramp_time, second_ramp_time;
    int n_motors;

    // Variables
    double Fz_f, Fz_r, Fz_total, V_bat, I_bat, P_bat, intensity_target, power_target, timer_regen_target,
        error, integral, anti_windup, Trq_total, Trq_m_total_sat, Trq_total_tv, Trq_total_master, command;

    // Limitations
    double Trq_v_max_regen, Trq_w_max_regen, Trq_m_max_regen, Fx_v_max_regen;

    // Arrays
    std::array<double, 4> Fz_w_actual, Trq_m_ref_regen, Trq_tv, Trq_master;

    // Callbacks
    void modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg);
    void dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg);
    void batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg);
    void tvCallback(const ctrl_msgs::TorqueVectoring::ConstPtr &msg);
    void masterCallback(const ctrl_msgs::Master::ConstPtr &msg);
    void calculationTimerCallback(const ros::TimerEvent &event);

    // Publish function
    void publish();

    // Functions
    void enableControl();
    void calculateIntensityTarget();
    void intensityControl();
    void distributeTorque();
    void noRegen();
};
#endif