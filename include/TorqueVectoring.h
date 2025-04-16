#ifndef TORQUE_VECTORING_H
#define TORQUE_VECTORING_H
#include "ros/ros.h"

// Messages
#include "ctrl_msgs/ModeParameters.h"
#include "ctrl_msgs/TorqueVectoring.h"
#include "utils/lut.hh"

// General includes
#include <algorithm>
#include <cmath>
#include <vector>

using namespace std;

class Subscribers;
class IdealBraking;

class TorqueVectoring
{
public:
    TorqueVectoring();
    void setup(ros::NodeHandle *nh);

    Subscribers* subs;
    IdealBraking* ideal_braking;

    // Ros objects
    ros::Publisher torqueVectoring_Pub;
    ros::Subscriber mode_Sub;

    // Timers
    ros::Timer calculationTimer;

    // Flags
    bool enable_tv, enable_rb, awd, dv, ev, first_time, reset, rb_enable, brake_vectoring, ideal_curve;
    bool callbacks_arrived, kin_arrived, dyn_arrived, imu_arrived, steering_arrived, throttle_arrived,
        as_commands_arrived, brake_arrived, pressures_arrived, battery_arrived, fl_arrived, fr_arrived,
        rl_arrived, rr_arrived, active_control;
    int tuning = 0; // 0: Basic reference, 1: Eco, 2: Sport, 3: Hardcore

    // Parameters
    double freq, lr, lf, i, tr, tf, t, r, m, vp, tn, kp, ki, kw, ts, fc_yaw, alpha_r, fc_command, alpha_c, tunning,
           brake_factor, w_ff, max_slope_command, Ku, max_slope_braking, alpha;
    int n_motors, carmode;

    // Variables
    double vx, yawrate_actual, yawrate_ref, steering, throttle, brake, Fx_ref, Trq_r, Trq_l, Fz_right, Fz_left,
           Fz_front, Fz_rear, Fz_total, Mz_ref, Mz_ff, Mz_fb, error, integral, Trq_r_max, Trq_l_max, Mz_limit, Mz_ref_sat,
           anti_windup_mz, command, previous_command, V_bat, intensity_target, pressure_f, pressure_r, timer_reset;

    // Limitations
    double Trq_m_max, Trq_w_max, Trq_v_max, Fx_w_max, Fx_v_max, Trq_v_max_regen, Trq_l_max_regen, Trq_r_max_regen,
           Trq_w_max_regen, Trq_m_max_regen, Fx_v_max_regen, Fx_w_max_regen, Mz_max;

    // Arrays
    vector<double> Fz_w_actual, Vel_m_actual, Trq_w_ref, Trq_m_ref, Trq_m_limit, Trq_m_limit_regen;

    // Yaw rate & Mz feed forward LUT
    LUT *yaw_rate_lut; 
    LUT *yaw_rate_lut_1;
    LUT *yaw_rate_lut_2;
    LUT *yaw_rate_lut_3;
    LUT *Mz_ff_lut_1;
    LUT *Mz_ff_lut_2;
    LUT *Mz_ff_lut_3;

    // Callbacks
    void modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg);
    void calculationTimerCallback(const ros::TimerEvent &event);

    // Publish function
    void publish();

    // Functions
    void safetyCommand();
    void calculateMaxTorques();
    void forceRef();
    void calculateYawRateRef();
    void yawRateControl();
    void prioritizeCommands();
    void allocateTorque();
    void idealCurveBrakeVectoring();
    void rawTorque();
    void rawRegen();
};
#endif