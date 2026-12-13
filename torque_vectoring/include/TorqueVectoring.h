#ifndef TORQUE_VECTORING_H
#define TORQUE_VECTORING_H

#include <ros/package.h>
#include "ros/ros.h"

// Messages
#include "ctrl_msgs/ModeParameters.h"
#include "ctrl_msgs/TorqueVectoring.h"

// Modules and utils
#include "modules/IdealBraking.h"
#include "utils/Subscribers.h"
#include "utils/lut.hh"

// General includes
#include <Eigen/Dense>
#include <array>

class TorqueVectoring
{
public:
    TorqueVectoring();
    void setup(ros::NodeHandle *nh);

    std::unique_ptr<Subscribers> subs;
    std::unique_ptr<IdealBraking> ideal_braking;

    // Ros objects
    ros::Publisher torqueVectoring_Pub;
    ros::Subscriber mode_Sub;

    // Timers
    ros::Timer calculationTimer;

    // Flags
    bool enable_tv = false, enable_rb, awd, dv, ev, first_time = true, reset = true, rb_enable, brake_vectoring,
         ideal_curve = false, balance_front_rear, feedback_on, feedforward_on, simu_on, ideal_curve_param = false;
    bool callbacks_arrived = false, kin_arrived = false, dyn_arrived = false, imu_arrived = false,
         steering_arrived = false, throttle_arrived = false, as_commands_arrived = false, brake_arrived = false,
         pressures_arrived = false, battery_arrived = false, fl_arrived = false, fr_arrived = false, rl_arrived = false,
         rr_arrived = false, active_control = false, r2d_enable = false;
    int tuning = 0; // 0: Basic reference, 1: Eco, 2: Sport, 3: Hardcore

    // Parameters
    double freq, lr, lf, i, tr, tf, t, r, m, vp, tn, kp, ki, kw, ts, fc_yaw, alpha_r, fc_command, alpha_c, tunning,
        brake_factor, w_ff, max_slope_command, Ku, max_slope_braking, alpha_fx, alpha_mz, q_fx, q_mz, r_fz, factor_grip;
    int n_motors, carmode = 0;

    // Variables
    double vx, yawrate_actual, yawrate_ref = 0.0, steering, throttle, brake, Fx_ref, Trq_r, Trq_l, Fz_right, Fz_left,
                               Fz_front, Fz_rear, Fz_total, Mz_ref, Mz_ff, Mz_fb, error, integral, Trq_r_max, Trq_l_max,
                               Mz_min, Mz_max, anti_windup_mz, command = 0.0, V_bat = 550.0, intensity_target = 0.0, pressure_f,
                               pressure_r, Fx_actual, Mz_actual, activation_timer = 0.0, as_yawrate_ref = 0.0;
    int exit_flag;

    // Limitations
    double Trq_m_max, Trq_m_max_regen, Fx_v_max, Fx_v_min;

    // Arrays
    std::array<double, 4> Fz_w_actual, Vel_m_actual, Trq_w_ref, Trq_m_ref, Trq_w_limit, Trq_w_limit_regen;

    // Yaw rate & Mz feed forward LUT
    std::array<LUT *, 3> yaw_rate_luts;
    std::array<LUT *, 3> Mz_ff_luts;
    LUT *Trq_m_curve;

    // Torque allocator matrices
    Eigen::Matrix<double, 4, 4> a1;
    Eigen::Matrix<double, 4, 4> a4;
    Eigen::Matrix<double, 4, 1> a2;
    Eigen::Matrix<double, 4, 1> a5;
    Eigen::Matrix<double, 1, 4> Bx;
    Eigen::Matrix<double, 1, 4> Bz;
    Eigen::Matrix<double, 12, 4> Aineq;
    Eigen::Matrix<double, 12, 1> Bineq;
    Eigen::Matrix<double, 4, 4> H;
    Eigen::Matrix<double, 4, 1> f;
    Eigen::Matrix<double, 4, 1> TFL;
    Eigen::Matrix<double, 4, 1> TFR;
    Eigen::Matrix<double, 4, 1> TRL;
    Eigen::Matrix<double, 4, 1> TRR;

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
    void allocateTorque();
    void rawTorque();
    void rawRegen();
    bool updateEnable();

    enum class EnableState
    {
        OFF,
        ON
    };
    
    EnableState enable_state = EnableState::OFF;

    inline void printMissingCallbacks() const
    {
        std::stringstream ss;
        ss << "TORQUE VECTORING waiting for the following callbacks: ";
        bool any_missing = false;

        if (!kin_arrived)        { ss << "Kinematics, "; any_missing = true; }
        if (!dyn_arrived)        { ss << "Dynamics, "; any_missing = true; }
        if (!steering_arrived)   { ss << "Steering, "; any_missing = true; }
        if (!battery_arrived)    { ss << "Battery, "; any_missing = true; }
        if (!imu_arrived)     { ss << "IMU, "; any_missing = true; }

        if (ev) {
            if (!throttle_arrived)   { ss << "Throttle, "; any_missing = true; }
            if (!brake_arrived)      { ss << "Brake, "; any_missing = true; }
            if (ideal_curve && !pressures_arrived) {
                ss << "Pressures, "; any_missing = true;
            }
        } else {
            if (!as_commands_arrived) {
                ss << "AS_Commands, "; any_missing = true;
            }
        }

        if (any_missing)
            ROS_WARN_STREAM(ss.str());
    }
};
#endif