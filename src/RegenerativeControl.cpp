#include "../include/RegenerativeControl.h"

RegenerativeControl::RegenerativeControl() {}

void RegenerativeControl::setup(ros::NodeHandle *nh)
{
    // Load parameters
    nh->param<bool>("/CTRL/AWD", awd, false);
    nh->param<double>("/CTRL/freq/Braking", freq, 200.0);
    nh->param<double>("/CTRL/RB/Imax", i_max, 30.0);
    nh->param<double>("/CTRL/RB/Inominal", i_nominal, 15.0);
    nh->param<double>("/CTRL/RB/kp", kp, 5e-5);
    nh->param<double>("/CTRL/RB/ki", ki, 1e-2);
    nh->param<double>("/CTRL/RB/FactorLow", factor_low, 0.93);
    nh->param<double>("/CTRL/RB/FactorHigh", factor_high, 0.97);
    nh->param<double>("/CTRL/RB/RampTime", ramp_time, 1.5);
    nh->param<double>("/CTRL/RB/StartRamp", start_ramp, 0.0);
    nh->param<double>("/CTRL/vhcl/i", i, 9.05);

    // Publishers, subscribers and timers
    mode_Sub =
        nh->subscribe<ctrl_msgs::ModeParameters>("/CTRL/ModeParameters", 10, &RegenerativeControl::modeCallback, this);
    dynamic_Sub = nh->subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Dynamics", 10,
                                                       &RegenerativeControl::dynamicCallback, this);
    battery_Sub = nh->subscribe<el_msgs::BatteryStatus>("/EL/Accumulator/AccumulatorStatus", 10,
                                                        &RegenerativeControl::batteryStatusCallback, this);
    tv_Sub = nh->subscribe<ctrl_msgs::TorqueVectoring>("/CTRL/TorqueVectoring", 10, &RegenerativeControl::tvCallback, this);
    RegenerativeControl_Pub = nh->advertise<ctrl_msgs::RegenerativeBrake>("/CTRL/RegenerativeBrake", 10, true);

    ts = 1 / freq; // sample time
    first_time = true;
    callbacks_arrived = false;
    dyn_arrived = false;
    battery_arrived = false;
    tv_arrived = false;
    kw = 1 / kp;

    timer_regen_target = 0.0;
    intensity_target = i_max * factor_low;

    calculationTimer = nh->createTimer(ros::Duration(ts), &RegenerativeControl::calculationTimerCallback, this);
    calculationTimer.stop();

    Fz_w_actual.resize(4);
    Trq_m_ref_regen.resize(4);
    Trq_tv.resize(4);
}

void RegenerativeControl::calculationTimerCallback(const ros::TimerEvent &event)
{
    enableControl();
    if (regen_enable && enable_control)
    {
        calculateIntensityTarget();
        intensityControl();
        distributeTorque();
    }
    else
        noRegen();
    publish();
}

void RegenerativeControl::modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg)
{
    regen_enable = msg->RBEnableMode;
    n_motors = msg->motorOn;                          // Number of motors on
    Trq_v_max_regen = msg->desiredMaximumRegenTorque; // Maximum vehicle regen torque (Nm)
    Trq_w_max_regen = Trq_v_max_regen / n_motors;     // Maximum wheel regen torque (Nm)
    Trq_m_max_regen = Trq_w_max_regen / i;            // Maximum motor regen torque (Nm)
    if (!callbacks_arrived)
        callbacks_arrived = dyn_arrived && battery_arrived && tv_arrived;
    if (first_time && callbacks_arrived)
    {
        calculationTimer.start();
        first_time = false;
    }
}

void RegenerativeControl::dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg)
{
    Fz_w_actual[0] = msg->rearRightFZ;
    Fz_w_actual[1] = msg->rearLeftFZ;
    Fz_w_actual[2] = msg->frontRightFZ;
    Fz_w_actual[3] = msg->frontLeftFZ;

    Fz_f = Fz_w_actual[0] + Fz_w_actual[1];
    Fz_r = Fz_w_actual[2] + Fz_w_actual[3];
    Fz_total = Fz_f + Fz_r;

    if (!dyn_arrived)
        dyn_arrived = true;
}

void RegenerativeControl::batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg)
{
    V_bat = msg->Vbat;
    I_bat = msg->Current;
    P_bat = V_bat * I_bat;
    if (!battery_arrived)
        battery_arrived = true;
}

void RegenerativeControl::tvCallback(const ctrl_msgs::TorqueVectoring::ConstPtr &msg)
{
    Trq_tv[0] = msg->frontLeftTorque;
    Trq_tv[1] = msg->frontRightTorque;
    Trq_tv[2] = msg->rearLeftTorque;
    Trq_tv[3] = msg->rearRightTorque;
    Trq_total_tv = Trq_tv[0] + Trq_tv[1] + Trq_tv[2] + Trq_tv[3];
    if (!tv_arrived)
        tv_arrived = true;
}

void RegenerativeControl::enableControl()
{
    if (P_bat < 0.0 && !enable_control)
        enable_control = true;
    else if (P_bat >= 0.0 && enable_control)
        enable_control = false;
}

void RegenerativeControl::calculateIntensityTarget()
{
    if (I_bat < intensity_target || timer_regen_target > 0.0)
        timer_regen_target += ts;

    if (timer_regen_target == 0)
        intensity_target = factor_low * i_max;
    else if (timer_regen_target > 0.0 && timer_regen_target < 1.0)
        intensity_target = i_max * (factor_high - factor_low) * (timer_regen_target - 0.0) / 1.0 + factor_low * i_max;
    else if (timer_regen_target >= 1.0 && timer_regen_target < 2.5)
        intensity_target = i_max * factor_high;
    else if (timer_regen_target >= 2.5 && timer_regen_target < 3.0)
        intensity_target = (i_nominal - i_max * factor_high) * (timer_regen_target - 2.5) / 0.5 + i_max * factor_high;
    else if (timer_regen_target >= 3.0)
        intensity_target = i_nominal;
}

void RegenerativeControl::intensityControl()
{
    power_target = -V_bat * intensity_target;
    error = power_target - P_bat;
    integral += (error + kw * anti_windup) * ki * ts;
    Trq_total = kp * error + integral;
    Trq_total_sat = max(0.0, min(Trq_m_max_regen * n_motors, Trq_total));
    anti_windup = Trq_total_sat - Trq_total;
    // falta corregir antiwindup
}

void RegenerativeControl::distributeTorque()
{
    double Trq_given = Trq_m_max_regen * n_motors + Trq_total_sat;
    double front_torque, rear_torque;
    if (awd)
    {
        double rear_fz_ratio = Fz_r / Fz_total;
        rear_torque = Trq_given * rear_fz_ratio;
        front_torque = Trq_given - rear_torque;
        if (rear_torque > Trq_m_max_regen * n_motors / 2)
        {
            double excess_trq = rear_torque - Trq_m_max_regen * n_motors / 2;
            front_torque += excess_trq;
            rear_torque -= excess_trq;
        }
        else if (front_torque > Trq_m_max_regen * n_motors / 2)
        {
            double excess_trq = front_torque - Trq_m_max_regen * n_motors / 2;
            rear_torque += excess_trq;
            front_torque -= excess_trq;
        }
    }
    else
    {
        rear_torque = Trq_given;
        front_torque = 0.0;
    }
    Trq_m_ref_regen[0] = front_torque / 2;
    Trq_m_ref_regen[1] = front_torque / 2;
    Trq_m_ref_regen[2] = rear_torque / 2;
    Trq_m_ref_regen[3] = rear_torque / 2;
}

void RegenerativeControl::noRegen()
{
    integral = 0.0;
    anti_windup = 0.0;
    timer_regen_target = 0.0;
    intensity_target = i_max * factor_low;
    for (size_t wheel = 0; wheel < 4; ++wheel)
        Trq_m_ref_regen[wheel] = Trq_m_max_regen;
}

void RegenerativeControl::publish()
{
    ctrl_msgs::RegenerativeBrake msg;
    msg.header.stamp = ros::Time::now();
    msg.frontLeftTorque = Trq_m_ref_regen[0];
    msg.frontRightTorque = Trq_m_ref_regen[1];
    msg.rearLeftTorque = Trq_m_ref_regen[2];
    msg.rearRightTorque = Trq_m_ref_regen[3];
    
    msg.RBEnable = regen_enable && enable_control;
    msg.predictedIdc = -intensity_target;

    // msg.frontLeftMaxGenPower = Pow_regen_limit[0];
    // msg.frontRightMaxGenPower = Pow_regen_limit[1];
    // msg.rearLeftMaxGenPower = Pow_regen_limit[2];
    // msg.rearRightMaxGenPower = Pow_regen_limit[3];

    RegenerativeControl_Pub.publish(msg);
}