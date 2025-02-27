#include "../include/PowerControl.h"

PowerControl::PowerControl() {}

void PowerControl::setup(ros::NodeHandle *nh)
{
    // Load parameters
    nh->param<bool>("CTRL/AWD", awd, true);
    nh->param<double>("/CTRL/PC/MaxPower", max_power, 80000);
    nh->param<double>("/CTRL/freq/PowerControl", freq, 200.0);
    nh->param<double>("/CTRL/PC/kp", kp, 5e-5);
    nh->param<double>("/CTRL/PC/ki", ki, 1e-2);
    nh->param<double>("/CTRL/PC/FactorLow", factor_low, 0.93);
    nh->param<double>("/CTRL/PC/FactorHigh", factor_high, 0.97);
    nh->param<double>("/CTRL/PC/RampTime", ramp_time, 1.5);
    nh->param<double>("/CTRL/PC/StartRamp", start_ramp, 0.0);

    // Publishers, subscribers and timers
    mode_Sub = nh->subscribe<ctrl_msgs::ModeParameters>("/CTRL/ModeParameters", 10, &PowerControl::modeCallback, this);
    dynamic_Sub =
        nh->subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Dynamics", 10, &PowerControl::dynamicCallback, this);
    battery_Sub = nh->subscribe<el_msgs::BatteryStatus>("/EL/Accumulator/AccumulatorStatus", 10,
                                                        &PowerControl::batteryStatusCallback, this);
    tv_Sub = nh->subscribe<ctrl_msgs::TorqueVectoring>("/CTRL/TorqueVectoring", 10, &PowerControl::tvCallback, this);
    PowerControl_Pub = nh->advertise<ctrl_msgs::PowerControl>("/CTRL/PowerControl", 10, true);

    ts = 1 / freq;            // sample time
    first_time = true;
    callbacks_arrived = false;
    dyn_arrived = false;
    battery_arrived = false;
    tv_arrived = false;

    error = 0.0;
    integral = 0.0;
    anti_windup = 0.0;
    kw = 1 / kp;

    power_target = max_power * factor_low;
    timer_power_target = 0.0;

    calculationTimer = nh->createTimer(ros::Duration(ts), &PowerControl::calculationTimerCallback, this);
    calculationTimer.stop();

    Fz_w_actual.resize(4);
    Trq_m_ref.resize(4);
    Trq_tv.resize(4);
}

void PowerControl::calculationTimerCallback(const ros::TimerEvent &event)
{
    enableControl();
    if (enable_mode && enable_control)
    {
        calculatePowerTarget();
        powerControl();
        distributeTorque();
    }
    else
        noPower();
    publish();
}

void PowerControl::modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg)
{
    enable_mode = msg->PCEnableMode;
    n_motors = msg->motorOn;           // Number of motors on
    Trq_m_max = msg->setpointTorque;   // Motor Torque max
    if (!callbacks_arrived)
        callbacks_arrived = dyn_arrived && battery_arrived && tv_arrived;
    if (first_time && callbacks_arrived)
    {
        calculationTimer.start();
        first_time = false;
    }
}

void PowerControl::dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg)
{
    Fz_w_actual[0] = msg->frontLeftFZ;
    Fz_w_actual[1] = msg->frontRightFZ;
    Fz_w_actual[2] = msg->rearLeftFZ;
    Fz_w_actual[3] = msg->rearRightFZ;

    Fz_f = Fz_w_actual[0] + Fz_w_actual[1];
    Fz_r = Fz_w_actual[2] + Fz_w_actual[3];
    Fz_total = Fz_f + Fz_r;

    if (!dyn_arrived)
        dyn_arrived = true;
}

void PowerControl::batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg)
{
    P_bat = msg->Vbat * msg->Current;
    if (!battery_arrived)
        battery_arrived = true;
}

void PowerControl::tvCallback(const ctrl_msgs::TorqueVectoring::ConstPtr &msg)
{
    Trq_tv[0] = msg->frontLeftTorque;
    Trq_tv[1] = msg->frontRightTorque;
    Trq_tv[2] = msg->rearLeftTorque;
    Trq_tv[3] = msg->rearRightTorque;
    Trq_total_tv = Trq_tv[0] + Trq_tv[1] + Trq_tv[2] + Trq_tv[3];
    if (!tv_arrived)
        tv_arrived = true;
}

void PowerControl::enableControl()
{
    if (P_bat / power_target > 0.8 && !enable_control)
        enable_control = true;
    else if (P_bat / power_target <= 0.6 && enable_control)
        enable_control = false;
}

void PowerControl::calculatePowerTarget()
{
    if (P_bat > power_target || timer_power_target > 0.0)
        timer_power_target += ts;

    if (timer_power_target > start_ramp && timer_power_target < start_ramp + ramp_time)
        power_target = max_power * (factor_high - factor_low) * (timer_power_target - start_ramp) / ramp_time +
                       factor_low * max_power;
    else if (timer_power_target >= start_ramp + ramp_time)
        power_target = max_power * factor_high;
    else
        power_target = max_power * factor_low;
}

void PowerControl::powerControl()
{
    error = power_target - P_bat;
    integral += (error + kw * anti_windup) * ki * ts;
    Trq_total = kp * error + integral;
    Trq_m_total_sat = min(0.0, max(-Trq_m_max * n_motors, Trq_total));
    anti_windup = Trq_m_total_sat - Trq_total;
    // falta corregir antiwindup
}

void PowerControl::distributeTorque()
{
    // double Trq_given = Trq_total_tv + Trq_m_total_sat;
    // double front_torque, rear_torque;
    // if (awd)
    // {
    //     double rear_fz_ratio = Fz_r / Fz_total;
    //     rear_torque = Trq_given * rear_fz_ratio;
    //     front_torque = Trq_given - rear_torque;
    //     if (rear_torque > Trq_m_max * n_motors / 2)
    //     {
    //         double excess_trq = rear_torque - Trq_m_max * n_motors / 2;
    //         front_torque += excess_trq;
    //         rear_torque -= excess_trq;
    //     }
    //     else if (front_torque > Trq_m_max * n_motors / 2)
    //     {
    //         double excess_trq = front_torque - Trq_m_max * n_motors / 2;
    //         rear_torque += excess_trq;
    //         front_torque -= excess_trq;
    //     }
    // }
    // else
    // {
    //     rear_torque = Trq_given;
    //     front_torque = 0.0;
    // }
    // Trq_m_ref[0] = front_torque / 2;
    // Trq_m_ref[1] = front_torque / 2;
    // Trq_m_ref[2] = rear_torque / 2;
    // Trq_m_ref[3] = rear_torque / 2;

    double front_torque, rear_torque;
    if (awd)
    {
        double rear_fz_ratio = Fz_r / Fz_total;
        rear_torque = Trq_m_total_sat * rear_fz_ratio;
        front_torque = Trq_m_total_sat * (1 - rear_fz_ratio);
    }
    else
    {
        rear_torque = Trq_m_total_sat;
        front_torque = 0.0;
    }
    Trq_m_ref[0] = Trq_tv[0] + front_torque / 2;
    Trq_m_ref[1] = Trq_tv[1] + front_torque / 2;
    Trq_m_ref[2] = Trq_tv[2] + rear_torque / 2;
    Trq_m_ref[3] = Trq_tv[3] + rear_torque / 2;
}

void PowerControl::noPower()
{
    integral = 0.0;
    anti_windup = 0.0;
    timer_power_target = 0.0;
    power_target = max_power * factor_low;
    for (size_t wheel = 0; wheel < 4; ++wheel)
        Trq_m_ref[wheel] = Trq_tv[wheel];
}

void PowerControl::publish()
{
    ctrl_msgs::PowerControl msg;
    msg.header.stamp = ros::Time::now();
    msg.frontLeftTorque = Trq_m_ref[0];
    msg.frontRightTorque = Trq_m_ref[1];
    msg.rearLeftTorque = Trq_m_ref[2];
    msg.rearRightTorque = Trq_m_ref[3];
    msg.enablePC = enable_mode && enable_control;

    // msg.frontLeftEfficency = 1.0;
    // msg.frontRightEfficency = 1.0;
    // msg.rearLeftEfficency = 1.0;
    // msg.rearRightEfficency = 1.0;

    // msg.frontLeftMaxPower = 30000;
    // msg.frontRightMaxPower = 30000;
    // msg.rearLeftMaxPower = 30000;
    // msg.rearRightMaxPower = 30000;

    PowerControl_Pub.publish(msg);
}