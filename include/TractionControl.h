#ifndef TRACTION_CONTROL_H
#define TRACTION_CONTROL_H
#include "ros/ros.h"

// Messages
#include "ctrl_msgs/Estimation.h"
#include "ctrl_msgs/ModeParameters.h"
#include "ctrl_msgs/TractionControl.h"
#include "ctrl_msgs/PowerControl.h"
#include "ctrl_msgs/Master.h"
#include "ctrl_msgs/TorqueVectoring.h"
#include "shrd_msgs/MotorOutput.h"

// General includes
#include <algorithm>
#include <cmath>
#include <array>

class TractionControl
{
public:
    TractionControl();
    void setup(ros::NodeHandle *nh);

    // Ros objects
    ros::Publisher TractionControl_Pub;
    ros::Subscriber mode_Sub;
    ros::Subscriber kinematic_Sub;
    ros::Subscriber dynamic_Sub;
    ros::Subscriber flmotor_Sub;
    ros::Subscriber frmotor_Sub;
    ros::Subscriber rlmotor_Sub;
    ros::Subscriber rrmotor_Sub;
    ros::Subscriber pc_Sub;
    ros::Subscriber tv_Sub;
    ros::Subscriber master_Sub;

    // Timers
    ros::Timer calculationTimer;

    // Flags
    bool tc_enable_mode, trq_enable, vel_enable, awd, first_time = true, enable_control = false;
    bool callbacks_arrived = false, kin_arrived = false, dyn_arrived = false, fl_arrived = false, 
         fr_arrived = false, rl_arrived = false, rr_arrived = false, pc_arrived = false;

    // Parameters
    double freq, i, r, Vp, Tn, kp, ki, kw, ts, SR_Des, SR_factor, lowest_margin, Ffwd_scale, B, C, D;
    int n_motors, wheel;

    // Variables
    double Vx_v_actual, Trq_fb = 0.0, Trq_fb_sat, Trq_ff = 0.0; // vx (m/s), Motor Trq feedback (Nm), Motor Trq feedforward (Nm)

    // Limitations
    double Vel_m_max, Trq_v_max, Trq_m_max, Trq_v_max_regen, Trq_w_max_regen, Trq_m_max_regen, command;

    // Arrays
    std::array<double, 4> Fz_w_actual, Vel_m_ref, Trq_m_ref, SR_w_ref, SA_w_actual, SR_w_actual, Vx_w_actual, error,
        integral, anti_windup, Vel_m_actual, Trq_pc, Trq_master;

    // Callbacks
    void modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg);
    void kinematicCallback(const ctrl_msgs::Estimation::ConstPtr &msg);
    void dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg);
    void flmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void frmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void rlmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void rrmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void motorsCallback(const shrd_msgs::MotorOutput::ConstPtr &msg, const int n_motor);
    void pcCallback(const ctrl_msgs::PowerControl::ConstPtr &msg);
    void tvCallback(const ctrl_msgs::TorqueVectoring::ConstPtr &msg);
    void masterCallback(const ctrl_msgs::Master::ConstPtr &msg);
    void calculationTimerCallback(const ros::TimerEvent &event);

    // Publish function
    void publish();

    // Functions
    void enableControl();
    void calculateSRRef();
    void calculateVelLimit();
    void calculateTrqLimit();
    void torqueControl();
    void torqueFeedForward();
};
#endif