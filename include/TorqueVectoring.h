#ifndef TORQUE_VECTORING_H
#define TORQUE_VECTORING_H
#include "ros/ros.h"

// Messages
#include "as_msgs/CarCommands.h"
#include "ctrl_msgs/Estimation.h"
#include "ctrl_msgs/ModeParameters.h"
#include "ctrl_msgs/TorqueVectoring.h"
#include "ctrl_msgs/PowerControl.h"
#include "ctrl_msgs/RegenerativeBrake.h"
#include "ctrl_msgs/TractionControl.h"
#include "el_msgs/GeneralSensor.h"
#include "sensor_msgs/Imu.h"

// General includes
#include <algorithm>
#include <cmath>
#include <vector>

using namespace std;

class TorqueVectoring
{
public:
    TorqueVectoring();
    void setup(ros::NodeHandle *nh);

    // Ros objects
    ros::Publisher torqueVectoring_Pub;
    ros::Subscriber mode_Sub;
    ros::Subscriber steering_Sub;
    ros::Subscriber throttle_Sub;
    ros::Subscriber as_commands_Sub;
    ros::Subscriber brake_Sub;
    ros::Subscriber imu_Sub;
    ros::Subscriber kinematic_Sub;
    ros::Subscriber dynamic_Sub;
    ros::Subscriber pc_Sub;
    ros::Subscriber rb_Sub;
    ros::Subscriber tc_Sub;

    // Timers
    ros::Timer calculationTimer;

    // Flags
    bool enable, awd, dv, ev, first_time, reset, rb_enable;

    // Parameters
    double freq, lr, lf, i, tr, tf, t, r, kp, ki, ts, fc_r, alpha_r;
    int n_motors;

    // Variables
    double vx, yawrate, yawrate_ref, steering, throttle, brake, Fx_ref, Trq_r, Trq_l, Fz_r, Fz_l, Fz_total, Mz_ref,
        Mz_ff, Mz_fb, error, integral, Trq_r_max, Trq_l_max, Mz_limit, Mz_ref_sat, anti_windup_mz;

    // Limitations
    double Tm_max, Tw_max, Tv_max, Fxw_max, Fx_max, Mz_max;

    // Arrays
    vector<double> Fz, Tw, Tm, pc_trq, rb_trq, tc_trq;

    // Callbacks
    void modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg);
    void steeringCallback(const el_msgs::GeneralSensor::ConstPtr &msg);
    void throttleCallback(const el_msgs::GeneralSensor::ConstPtr &msg);
    void asCommandsCallback(const as_msgs::CarCommands::ConstPtr &msg);
    void brakeCallback(const el_msgs::GeneralSensor::ConstPtr &msg);
    void imuCallback(const sensor_msgs::Imu::ConstPtr &msg);
    void kinematicCallback(const ctrl_msgs::Estimation::ConstPtr &msg);
    void dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg);
    void pcCallback(const ctrl_msgs::PowerControl::ConstPtr &msg);
    void rbCallback(const ctrl_msgs::RegenerativeBrake::ConstPtr &msg);
    void tcCallback(const ctrl_msgs::TractionControl::ConstPtr &msg);
    void calculationTimerCallback(const ros::TimerEvent &event);

    // Publish function
    void publish();

    // Functions
    void calculateYawRateRef();
    void yawRateControl();
    void allocateTorque();
    void rawTorque();
    void resetIntegral();
};
#endif