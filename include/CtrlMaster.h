#ifndef CTRL_MASTER_H
#define CTRL_MASTER_H
#include "ros/ros.h"

// Messages
#include "as_msgs/CarCommands.h"
#include "ctrl_msgs/Estimation.h"
#include "ctrl_msgs/Master.h"
#include "ctrl_msgs/ModeParameters.h"
#include "ctrl_msgs/PowerControl.h"
#include "ctrl_msgs/RegenerativeBrake.h"
#include "ctrl_msgs/SoC.h"
#include "ctrl_msgs/TorqueVectoring.h"
#include "ctrl_msgs/TractionControl.h"
#include "el_msgs/GeneralSensor.h"
#include "shrd_msgs/MotorInput.h"
#include "shrd_msgs/MotorOutput.h"
#include "shrd_msgs/StateOfCharge.h"

// General includes
#include <algorithm>
#include <cmath>
#include <vector>

using namespace std;

class CtrlMaster
{
public:
    CtrlMaster();
    void setup(ros::NodeHandle *nh);

    // Ros objects
    ros::Publisher CtrlMaster_Pub;
    ros::Publisher flmotor_Pub;
    ros::Publisher frmotor_Pub;
    ros::Publisher rlmotor_Pub;
    ros::Publisher rrmotor_Pub;
    ros::Publisher plausability_Pub;
    ros::Subscriber mode_Sub;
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
    ros::Subscriber soc_Sub;
    ros::Subscriber soc_factor_Sub;

    // Timers
    ros::Timer calculationTimer;

    // Flags
    bool enable_cat, enable_tv, enable_rb, enable_pc, enable_tc, awd, dv, ev, first_time, first_time_enable_motors,
        first_time_throttle, rb_enable, enable_motor, p_state;

    // Parameters
    double freq, i, r, ts, safety_gas, safety_brake, soc_neg_limit;
    int n_motors, plausability;

    // Variables
    double throttle, brake, soc, soc_factor;

    // Limitations
    double Tm_max, Tw_max, Fxw_max, Fx_max, max_motor_vel;

    // Arrays
    vector<double> actual_trq, actual_vel, enable_trq, motor_temp, tc_trq, tc_vel, rb_trq, rb_gen_pow, pc_trq, pc_pow,
        tv_trq, trq, vel, pow, gen_pow, torque_enable;

    // Callbacks
    void modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg);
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
    void socCallback(const shrd_msgs::StateOfCharge::ConstPtr &msg);
    void socFactorCallback(const ctrl_msgs::SoC::ConstPtr &msg);
    void calculationTimerCallback(const ros::TimerEvent &event);

    // Functions
    void checkPlausability();
    void enableSafety();
    void whatIsLimiting();
    void selectTargets();
    void safetyLimitations();
    void publish();
};
#endif