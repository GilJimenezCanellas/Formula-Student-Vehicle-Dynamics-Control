#ifndef REGENERATIVE_CONTROL_H
#define REGENERATIVE_CONTROL_H
#include "ros/ros.h"

// Messages
#include "as_msgs/CarCommands.h"
#include "ctrl_msgs/Estimation.h"
#include "ctrl_msgs/ModeParameters.h"
#include "ctrl_msgs/RegenerativeBrake.h"
#include "el_msgs/BatteryStatus.h"
#include "el_msgs/GeneralSensor.h"
#include "shrd_msgs/MotorOutput.h"
#include "shrd_msgs/Pressures.h"
#include "shrd_msgs/StateOfCharge.h"

// General includes
#include <algorithm>
#include <cmath>
#include <vector>

using namespace std;

class RegenerativeControl
{
public:
    RegenerativeControl();
    void setup(ros::NodeHandle *nh);

    // Ros objects
    ros::Publisher RegenerativeControl_Pub;
    ros::Subscriber mode_Sub;
    ros::Subscriber throttle_Sub;
    ros::Subscriber as_commands_Sub;
    ros::Subscriber brake_Sub;
    ros::Subscriber pressures_Sub;
    ros::Subscriber kinematic_Sub;
    ros::Subscriber dynamic_Sub;
    ros::Subscriber battery_Sub;
    ros::Subscriber soc_Sub;
    ros::Subscriber rrmotor_Sub;
    ros::Subscriber rlmotor_Sub;
    ros::Subscriber frmotor_Sub;
    ros::Subscriber flmotor_Sub;

    // Timers
    ros::Timer calculationTimer;

    // Flags
    bool regen_enable, awd, dv, ev, firstTime, ideal_curve, simu;

    // Parameters
    double freq, lr, lf, i, tr, tf, t, r, ts, m_dv, m_ev, g, brake_min, brake_max, throttle_disable, i_max, i_nominal,
        alpha, m, ac, nf, nr, mud, rm, h_cog;
    int n_motors;

    // Variables
    double efficiency, peak_regen_timer, brake, throttle, pressure_front, pressure_rear, vxCOG, hyd_force_f,
        hyd_force_r, hyd_dec, target_dec, hyd_force, total_force_f, el_force_f, el_force_r, Fz_f, Fz_r, Fz_total, V_bat,
        I_bat, P_bat, T_bat, soc, max_intensity, max_power;

    // Limitations
    double Tc_max_regen, Tw_max_regen, Tm_max_regen, Fx_max_regen;
    double setpoint1 = 100.0 * M_PI / 30, setpoint2 = 500.0 * M_PI / 30, setpoint3 = 1000.0 * M_PI / 30;

    // Arrays
    vector<double> Fz, Vel_motor, Trq_motor, Pow_motor, vx, SA, SR, el_force, Pow_limit, trq, hyd_trq, safety;

    // Callbacks
    void modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg);
    void throttleCallback(const el_msgs::GeneralSensor::ConstPtr &msg);
    void asCommandsCallback(const as_msgs::CarCommands::ConstPtr &msg);
    void brakeCallback(const el_msgs::GeneralSensor::ConstPtr &msg);
    void pressuresCallback(const shrd_msgs::Pressures::ConstPtr &msg);
    void kinematicCallback(const ctrl_msgs::Estimation::ConstPtr &msg);
    void dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg);
    void batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg);
    void socCallback(const shrd_msgs::StateOfCharge::ConstPtr &msg);
    void rrmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void rlmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void frmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void flmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg);
    void motorsCallback(const shrd_msgs::MotorOutput::ConstPtr &msg, const int motor);
    void calculationTimerCallback(const ros::TimerEvent &event);

    // Publish function
    void publish();

    // Functions
    bool regenEnable();
    void calculateSafetyLimitations();
    void calculateMaxIntensity();
    void calculateElectricDeceleration();
    void calculateIdealTorque();
    void calculateHydDeceleration();
    double computeIdealForceFront(const double &decceleration);
    double computeIdealDec(const double &force_front);
    void calculateElectricTorque();
    void noRegen();
};
#endif