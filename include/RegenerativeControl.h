#ifndef REGENERATIVE_CONTROL_H
#define REGENERATIVE_CONTROL_H
#include "ros/ros.h"

// Messages
#include "as_msgs/CarCommands.h"
#include "ctrl_msgs/Estimation.h"
#include "ctrl_msgs/ModeParameters.h"
#include "ctrl_msgs/RegenerativeBrake.h"
#include "ctrl_msgs/TorqueVectoring.h"
#include "el_msgs/BatteryStatus.h"
#include "el_msgs/GeneralSensor.h"
#include "shrd_msgs/MotorOutput.h"
#include "shrd_msgs/Pressures.h"
#include "shrd_msgs/StateOfCharge.h"

// General includes
#include <algorithm>
#include <cmath>
#include <vector>

using namespace std;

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

    // Timers
    ros::Timer calculationTimer;

    // Flags
    bool regen_enable, awd, first_time, enable_control;
    bool callbacks_arrived, dyn_arrived, battery_arrived, tv_arrived;

    // Parameters
    double freq, ts, i_max, i_nominal, factor_low, factor_high, kp, ki, kw, i, start_ramp, ramp_time;
    int n_motors;

    // Variables
    double Fz_f, Fz_r, Fz_total, V_bat, I_bat, P_bat, intensity_target, power_target, timer_regen_target,
        error, integral, anti_windup, Trq_total, Trq_total_sat, Trq_total_tv;

    // Limitations
    double Trq_v_max_regen, Trq_w_max_regen, Trq_m_max_regen, Fx_v_max_regen;

    // Arrays
    vector<double> Fz_w_actual, Trq_m_ref_regen, Trq_tv;

    // Callbacks
    void modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg);
    void dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg);
    void batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg);
    void tvCallback(const ctrl_msgs::TorqueVectoring::ConstPtr &msg);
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