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
#include "shrd_msgs/StatusLimitation.h"
#include "utils/Subscribers.h"

// General includes
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>

/* Status Limitations:
bit0: Traction Control FL active
bit1: Traction Control FR active
bit2: Traction Control RL active
bit3: Traction Control RR active
bit4: Power Control while motoring or Intensity Control while braking
bit5: Field Weakening FL active
bit6: Field Weakening FR active
bit7: Field Weakening RL active
bit8: Field Weakening RR active
bit9: Plausability
bit10: Front angular velocities in regenerative braking
bit11: Rear angular velocities in regenerative braking
bit12: Vmax in regenerative braking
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
    VMAX_REGEN = 1 << 12,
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

    std::unique_ptr<Subscribers> subs;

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
    bool enable_tv, enable_rb, enable_pc, enable_tc, awd, dv, ev, first_time = true, rb_enable, pc_enable,
         enable_start = false, simu_on = false;
    bool callbacks_arrived = false, rb_arrived = false, pc_arrived = false, tc_arrived = false, tv_arrived = false,
         fl_arrived = false, fr_arrived = false, rl_arrived = false, rr_arrived = false, throttle_arrived = false,
         as_commands_arrived = false, brake_arrived = false, battery_arrived = false;

    // Parameters
    double freq, i, r, ts, enable_cat, safety_gas, safety_brake;
    double vel_safety_1 = 100.0 * M_PI / 30, vel_safety_2 = 500.0 * M_PI / 30, vel_safety_3 = 1000.0 * M_PI / 30,
           temp_inv_warning, temp_inv_limit, temp_m_warning, temp_m_limit, ixt_warning, ixt_limit, temp_bat_warning,
           temp_bat_limit, Vmax_warning, Vmax_limit;
    int n_motors;

    // Variables
    double throttle, command, plausability = 1, temp_factor_bat, T_bat, Vmax, brake, Vmax_factor;
    uint32_t status_lim, last_status_lim = 0, prev_status_lim_tc = 0;

    // Limitations
    double Trq_m_max, Trq_m_max_regen, Trq_w_max, Fx_w_max, Fx_v_max, Vel_m_max;

    // Arrays
    std::array<double, 4> Trq_m_actual, Vel_m_actual, Trq_m_enable, Temp_m_actual, Temp_inv_actual, tc_trq, tc_vel,
        rb_trq, pc_trq, tv_trq, Trq_m_ref, Vel_m_ref, prev_Vel_ref, Trq_final_enable, temp_factor_mot,
        temp_factor_inverter, ixt_factor, Ixt;
    std::array<double, 2> vel_factor;
    std::array<bool, 4> FW_active;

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
    void checkVmax();
    void checkAngularVelocity();
    void publish();

    // Utility function to compute linear safety factors between [warning, limit]
    static inline double computeSafetyFactor(double value, double warning, double limit)
    {
        if (warning >= limit)
            return 0.0; // wrong parameters

        double factor = (limit - value) / (limit - warning);
        return std::clamp(factor, 0.0, 1.0);
    }
};
#endif