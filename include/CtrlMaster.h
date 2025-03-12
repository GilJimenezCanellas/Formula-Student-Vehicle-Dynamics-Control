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
#include "el_msgs/BatteryStatus.h"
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

    // Timers
    ros::Timer calculationTimer;

    // Flags
    bool enable_tv, enable_rb, enable_pc, enable_tc, awd, dv, ev, first_time, first_time_enable_motors,
        first_time_throttle, rb_enable, pc_enable, enable_motor;
    bool callbacks_arrived, rb_arrived, pc_arrived, tc_arrived, tv_arrived, fl_arrived, fr_arrived, rl_arrived,
        rr_arrived, throttle_arrived, brake_arrived, as_commands_arrived;

    // Parameters
    double freq, i, r, ts, safety_gas, safety_brake, soc_neg_limit, brake_min, brake_max, enable_cat;
    double vel_safety_1 = 100.0 * M_PI / 30, vel_safety_2 = 500.0 * M_PI / 30, vel_safety_3 = 1000.0 * M_PI / 30;
    int n_motors;

    // Variables
    double throttle, brake, command;

    // Limitations
    double Trq_m_max, Trq_w_max, Fx_w_max, Fx_v_max, Vel_m_max;

    // Arrays
    vector<double> Trq_m_actual, Vel_m_actual, Trq_m_enable, Temp_m_actual, Temp_inv_actual, tc_trq, tc_vel, rb_trq,
        rb_gen_pow, pc_trq, pc_pow, tv_trq, Trq_m_ref, Vel_m_ref, Pow_m_ref, Pow_m_ref_regen, Trq_final_enable,
        temp_factor_mot, temp_factor_inverter, ixt_factor, vel_factor;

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
    void calculationTimerCallback(const ros::TimerEvent &event);

    // Functions
    void enableStart();
    void whatIsLimiting();
    void selectTargets();
    void safetyLimitations();
    void checkTemperaturesMotors();
    void checkTemperaturesInverters();
    void checkIxt();
    void checkAngularVelocity();
    void publish();
};
#endif