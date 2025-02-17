#ifndef POWER_CONTROL_H
#define POWER_CONTROL_H
#include "ros/ros.h"

// Messages
#include "ctrl_msgs/Estimation.h"
#include "ctrl_msgs/ModeParameters.h"
#include "ctrl_msgs/PowerControl.h"
#include "el_msgs/BatteryStatus.h"
#include "shrd_msgs/MotorOutput.h"

// General includes
#include <algorithm>
#include <cmath>
#include <vector>

using namespace std;

class PowerControl
{
public:
    PowerControl();
    void setup(ros::NodeHandle *nh);

    // Ros objects
    ros::Publisher PowerControl_Pub;
    ros::Subscriber mode_Sub;
    ros::Subscriber dynamic_Sub;
    ros::Subscriber flmotor_Sub;
    ros::Subscriber frmotor_Sub;
    ros::Subscriber rlmotor_Sub;
    ros::Subscriber rrmotor_Sub;
    ros::Subscriber battery_Sub;

    // Timers
    ros::Timer calculationTimer;

    // Flags
    bool enable, awd, first_time, feedbck_on, is_simulation;

    // Parameters
    double freq, alpha, ts, kp, ki;
    int n_motors;

    // Variables
    double P_bat, P_motors, efficiency, Fz_total, Fz_r, Fz_f, error, integral, Trq_total;

    // Limitations
    double Tm_max;
    int power_target;

    // Arrays
    vector<double> Fz, Vel_motor, Trq_motor, Pow_motor, Pow_max, Trq;

    // Callbacks
    void modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg);
    void dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg);
    void calculationTimerCallback(const ros::TimerEvent &event);
    void flmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void frmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void rlmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void rrmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void motorsCallback(const shrd_msgs::MotorOutput::ConstPtr &msg, const int n_motor);
    void batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg);

    // Publish function
    void publish();

    // Functions
    bool enablePC();
    void powerControl();
    void distributeTorque();
};
#endif