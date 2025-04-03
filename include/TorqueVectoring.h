#ifndef TORQUE_VECTORING_H
#define TORQUE_VECTORING_H
#include "ros/ros.h"

// Messages
#include "as_msgs/CarCommands.h"
#include "ctrl_msgs/Estimation.h"
#include "ctrl_msgs/ModeParameters.h"
#include "ctrl_msgs/PowerControl.h"
#include "ctrl_msgs/RegenerativeBrake.h"
#include "ctrl_msgs/TorqueVectoring.h"
#include "el_msgs/BatteryStatus.h"
#include "el_msgs/GeneralSensor.h"
#include "sensor_msgs/Imu.h"
#include "shrd_msgs/MotorOutput.h"
#include "shrd_msgs/Pressures.h"
#include "shrd_msgs/StateOfCharge.h"
#include "shrd_msgs/CarMode.h"
#include "utils/lut.hh"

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
    ros::Publisher plausability_Pub;
    ros::Subscriber mode_Sub;
    ros::Subscriber steering_Sub;
    ros::Subscriber throttle_Sub;
    ros::Subscriber as_commands_Sub;
    ros::Subscriber brake_Sub;
    ros::Subscriber imu_Sub;
    ros::Subscriber kinematic_Sub;
    ros::Subscriber dynamic_Sub;
    ros::Subscriber flmotor_Sub;
    ros::Subscriber frmotor_Sub;
    ros::Subscriber rlmotor_Sub;
    ros::Subscriber rrmotor_Sub;
    ros::Subscriber pressures_Sub;
    ros::Subscriber battery_Sub;
    ros::Subscriber soc_Sub;
    ros::Subscriber rb_Sub;
    ros::Subscriber carmode_Sub;

    // Timers
    ros::Timer calculationTimer;

    // Flags
    bool enable_tv, enable_rb, awd, dv, ev, first_time, reset, rb_enable, brake_vectoring, ideal_curve;
    bool callbacks_arrived, kin_arrived, dyn_arrived, imu_arrived, steering_arrived, throttle_arrived,
        as_commands_arrived, brake_arrived, pressures_arrived, battery_arrived, soc_arrived, fl_arrived, fr_arrived,
        rl_arrived, rr_arrived, active_control;
    int tuning = 0; // 0: Basic reference, 1: Eco, 2: Sport, 3: Hardcore

    // Parameters
    double freq, lr, lf, i, tr, tf, t, r, m, vp, tn, kp, ki, kw, ts, fc_yaw, alpha_r, fc_command, alpha_c, tunning,
        brake_factor, brake_min, brake_max, w_ff, max_slope_command, safety_gas, safety_brake, ac, nf, nr, mud, rm, g,
        h_cog, Ku, max_slope_braking, alpha, soc_neg_limit;
    int n_motors, carmode;

    // Variables
    double vx, yawrate_actual, yawrate_ref, steering, throttle, brake, Fx_ref, Trq_r, Trq_l, Fz_right, Fz_left,
        Fz_front, Fz_rear, Fz_total, Mz_ref, Mz_ff, Mz_fb, error, integral, Trq_r_max, Trq_l_max, Mz_limit, Mz_ref_sat,
        anti_windup_mz, command, previous_command, temp_factor_bat, soc_factor, soc, V_bat, T_bat, intensity_target,
        pressure_f, pressure_r, ax_el_target, Fx_total_f, Fx_el_f, ax_total_target, Fx_hy_actual_f, Fx_hy_actual_r,
        Fx_el_r, plausability, timer_reset;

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
    void steeringCallback(const el_msgs::GeneralSensor::ConstPtr &msg);
    void throttleCallback(const el_msgs::GeneralSensor::ConstPtr &msg);
    void asCommandsCallback(const as_msgs::CarCommands::ConstPtr &msg);
    void brakeCallback(const el_msgs::GeneralSensor::ConstPtr &msg);
    void imuCallback(const sensor_msgs::Imu::ConstPtr &msg);
    void kinematicCallback(const ctrl_msgs::Estimation::ConstPtr &msg);
    void dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg);
    void flmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void frmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void rlmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void rrmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void motorsCallback(const shrd_msgs::MotorOutput::ConstPtr &msg, const int i);
    void pressuresCallback(const shrd_msgs::Pressures::ConstPtr &msg);
    void batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg);
    void socCallback(const shrd_msgs::StateOfCharge::ConstPtr &msg);
    void rbCallback(const ctrl_msgs::RegenerativeBrake::ConstPtr &msg);
    void carModeCallback(const shrd_msgs::CarMode::ConstPtr &msg);
    void calculationTimerCallback(const ros::TimerEvent &event);

    // Publish function
    void publish();

    // Functions
    void safetyCommand();
    void checkPlausability();
    void checkTemperaturesBat();
    void checkSoc();
    void calculateMaxTorques();
    void forceRef();
    void calculateYawRateRef();
    void yawRateControl();
    void prioritizeCommands();
    void allocateTorque();
    void idealCurveBrakeVectoring();
    void rawTorque();
    void rawRegen();
    void idealCurveRegen();
    double computeHydDecc();
    double computeIdealForceFront();
    double computeIdealDecc(double Fx_front);
};
#endif