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
#include "ctrl_msgs/TorqueVectoring.h"
#include "ctrl_msgs/TractionControl.h"
#include "el_msgs/BatteryStatus.h"
#include "el_msgs/GeneralSensor.h"
#include "shrd_msgs/MotorInput.h"
#include "shrd_msgs/MotorOutput.h"
#include "shrd_msgs/StateOfCharge.h"
#include "shrd_msgs/StatusLimitation.h"

// General includes
#include <algorithm>
#include <cmath>
#include <vector>

using namespace std;

class Subscribers;

/* Status Limitations:
bit0: Traction Control FL active
bit1: Traction Control FR active
bit2: Traction Control RL active
bit3: Traction Control RR active
bit4: Power Control or Intensity Control while braking
bit5: Field Weakening FL active
bit6: Field Weakening FR active
bit7: Field Weakening RL active
bit8: Field Weakening RR active
bit9: Plausability
bit10: Front angular velocities in regenerative braking
bit11: Rear angular velocities in regenerative braking
bit12: Soc in regenerative braking
bit13: Temperature Battery
bit14: Temperature Motor FL
bit15: Temperature Motor FR
bit16: Temperature Motor RL
bit17: Temperature Motor RR
bit18: Temperature Power Module FL
bit19: Temperature Power Module FR
bit20: Temperature Power Module RL
bit21: Temperature Power Module RR
bit22: Ixt Power Module FL
bit23: Ixt Power Module FR
bit24: Ixt Power Module RL
bit25: Ixt Power Module RR
*/
enum StatusLimitations
{
    TC_FL_ACTIVE = 1 << 0,
    TC_FR_ACTIVE = 1 << 1,
    TC_RL_ACTIVE = 1 << 2,
    TC_RR_ACTIVE = 1 << 3,
    POWER_INTENSITY_LIMITER = 1 << 4,
    FW_FL_ACTIVE = 1 << 5,
    FW_FR_ACTIVE = 1 << 6,
    FW_RL_ACTIVE = 1 << 7,
    FW_RR_ACTIVE = 1 << 8,
    PLAUSABILITY = 1 << 9,
    ANGULAR_VEL_FRONT_REGEN = 1 << 10,
    ANGULAR_VEL_REAR_REGEN = 1 << 11,
    SOC_REGEN = 1 << 12,
    TEMP_BATTERY = 1 << 13,
    TEMP_MOTOR_FL = 1 << 14,
    TEMP_MOTOR_FR = 1 << 15,
    TEMP_MOTOR_RL = 1 << 16,
    TEMP_MOTOR_RR = 1 << 17,
    TEMP_PM_FL = 1 << 18,
    TEMP_PM_FR = 1 << 19,
    TEMP_PM_RL = 1 << 20,
    TEMP_PM_RR = 1 << 21,
    IXT_PM_FL = 1 << 22,
    IXT_PM_FR = 1 << 23,
    IXT_PM_RL = 1 << 24,
    IXT_PM_RR = 1 << 25
};

class CtrlMaster
{
public:
    CtrlMaster();
    void setup(ros::NodeHandle *nh);

    Subscribers* subs;

    // Ros objects
    ros::Publisher CtrlMaster_Pub;
    ros::Publisher plausability_Pub;
    ros::Publisher status_lim_Pub;
    ros::Publisher flmotor_Pub;
    ros::Publisher frmotor_Pub;
    ros::Publisher rlmotor_Pub;
    ros::Publisher rrmotor_Pub;
    ros::Subscriber mode_Sub;

    // Timers
    ros::Timer calculationTimer;

    // Flags
    bool enable_tv, enable_rb, enable_pc, enable_tc, awd, dv, ev, first_time, first_time_enable_motors,
        first_time_throttle, rb_enable, pc_enable, enable_motor;
    bool callbacks_arrived, rb_arrived, pc_arrived, tc_arrived, tv_arrived, fl_arrived, fr_arrived, rl_arrived,
        rr_arrived, throttle_arrived, as_commands_arrived, brake_arrived, battery_arrived;

    // Parameters
    double freq, i, r, ts, enable_cat, safety_gas, safety_brake, soc_neg_limit;
    double vel_safety_1 = 100.0 * M_PI / 30, vel_safety_2 = 500.0 * M_PI / 30, vel_safety_3 = 1000.0 * M_PI / 30;
    int n_motors;

    // Variables
    double throttle, command, plausability, temp_factor_bat, T_bat, V_max, brake, soc_factor, soc;
    int status_lim;

    // Limitations
    double Trq_m_max, Trq_m_max_regen, Trq_w_max, Fx_w_max, Fx_v_max, Vel_m_max;

    // Arrays
    vector<double> Trq_m_actual, Vel_m_actual, Trq_m_enable, Temp_m_actual, Temp_inv_actual, tc_trq, tc_vel, rb_trq,
        pc_trq, tv_trq, Trq_m_ref, Vel_m_ref, prev_Vel_ref, Trq_final_enable, temp_factor_mot, temp_factor_inverter,
        ixt_factor, vel_factor, Ixt;
    vector<bool> FW_active;

    // Callbacks
    void modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg);
    void calculationTimerCallback(const ros::TimerEvent &event);

    // Functions
    void enableStart();
    void selectTargets();
    void safetyLimitations();
    void statusLimitation();
    void checkPlausability();
    void checkTemperaturesBat();
    void checkTemperaturesMotors();
    void checkTemperaturesInverters();
    void checkIxt();
    void checkSoc();
    void checkAngularVelocity();
    void publish();
};
#endif