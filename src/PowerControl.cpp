#include "../include/PowerControl.h"

PowerControl::PowerControl() {}

void PowerControl::setup(ros::NodeHandle *nh)
{
    // Load parameters
    nh->param<bool>("CTRL/AWD", awd, true);
    nh->param<bool>("/CTRL/PC/DistributePower", distribute_power, true);
    nh->param<double>("/CTRL/PC/MaxPower", max_power, 80000);
    nh->param<double>("/CTRL/freq/PowerControl", freq, 100.0);
    nh->param<double>("/CTRL/PC/Vp", vp, 0.0002);
    nh->param<double>("/CTRL/PC/Tn", tn, 0.005);
    nh->param<double>("/CTRL/PC/FactorLow", factor_low, 0.93);
    nh->param<double>("/CTRL/PC/FactorHigh", factor_high, 0.97);
    nh->param<double>("/CTRL/PC/RampTime", ramp_time, 1.0);
    nh->param<double>("/CTRL/PC/StartRamp", start_ramp, 0.0);

    // Publishers, subscribers and timers
    mode_Sub = nh->subscribe<ctrl_msgs::ModeParameters>("/CTRL/ModeParameters", 10, &PowerControl::modeCallback, this);
    dynamic_Sub =
        nh->subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Dynamics", 10, &PowerControl::dynamicCallback, this);
    battery_Sub = nh->subscribe<el_msgs::BatteryStatus>("/EL/Accumulator/AccumulatorStatus", 10,
                                                        &PowerControl::batteryStatusCallback, this);
    tv_Sub = nh->subscribe<ctrl_msgs::TorqueVectoring>("/CTRL/TorqueVectoring", 10, &PowerControl::tvCallback, this);
    master_Sub = nh->subscribe<ctrl_msgs::Master>("/CTRL/Master", 10, &PowerControl::masterCallback, this);
    carmode_Sub = nh->subscribe<shrd_msgs::CarMode>("/EL/Dashboard/CarMode", 10, &PowerControl::carModeCallback, this);
    PowerControl_Pub = nh->advertise<ctrl_msgs::PowerControl>("/CTRL/PowerControl", 10, true);

    ts = 1 / freq; // sample time
    kp = vp;
    ki = vp / tn;
    kw = 1 / kp;

    power_target = max_power * factor_low;
    timer_power_target = 0.0;

    calculationTimer = nh->createTimer(ros::Duration(ts), &PowerControl::calculationTimerCallback, this);
    calculationTimer.stop();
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
    n_motors = msg->motorOn;         // Number of motors on
    Trq_m_max = msg->setpointTorque; // Motor Torque max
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
    command = msg->command;
    Trq_total_tv = Trq_tv[0] + Trq_tv[1] + Trq_tv[2] + Trq_tv[3];
    if (!tv_arrived)
        tv_arrived = true;
}

void PowerControl::masterCallback(const ctrl_msgs::Master::ConstPtr &msg)
{
    Trq_master[0] = msg->frontLeftTorque;
    Trq_master[1] = msg->frontRightTorque;
    Trq_master[2] = msg->rearLeftTorque;
    Trq_master[3] = msg->rearRightTorque;
    Trq_total_master = Trq_master[0] + Trq_master[1] + Trq_master[2] + Trq_master[3];
}

void PowerControl::carModeCallback(const shrd_msgs::CarMode::ConstPtr &msg)
{
    // int mode = msg->carMode_;
    // if (mode == 2 || mode == 3)
    // {
    //     max_power = 10000;
    //     std::cout << "Max power: " << max_power << std::endl;
    // }
    // else if (mode == 4 || mode == 5)
    // {
    //     max_power = 20000;
    //     std::cout << "Max power: " << max_power << std::endl;
    // }
    // else if (mode == 6 || mode == 7)
    // {
    //     max_power = 30000;
    //     std::cout << "Max power: " << max_power << std::endl;
    // }
    // else if (mode == 8 || mode == 9)
    // {
    //     max_power = 40000;
    //     std::cout << "Max power: " << max_power << std::endl;
    // }
}

void PowerControl::enableControl()
{
    if (P_bat / power_target > 0.8 && command > 0.0 && !enable_control)
        enable_control = true;
    else if (/*P_bat / power_target <= 0.5*/ command < 0.0 && enable_control)
        enable_control = false;
}

void PowerControl::calculatePowerTarget()
{
    if (P_bat > power_target || timer_power_target > 0.0)
        timer_power_target += ts;

    if (timer_power_target < start_ramp)
        power_target = max_power * factor_low;
    else if (timer_power_target >= start_ramp && timer_power_target < start_ramp + ramp_time)
        power_target = max_power * (factor_high - factor_low) * (timer_power_target - start_ramp) / ramp_time +
                       factor_low * max_power;
    else if (timer_power_target >= start_ramp + ramp_time)
        power_target = max_power * factor_high;
}

void PowerControl::powerControl()
{
    error = power_target - P_bat;
    integral += (error + kw * anti_windup) * ki * ts;
    Trq_total = kp * error + integral;
    Trq_m_total_sat = std::min(0.0, std::max(-Trq_m_max * n_motors, Trq_total));
    anti_windup = Trq_total_master - Trq_total_tv - Trq_total;
}

void PowerControl::distributeTorque()
{
    double front_torque, rear_torque;
    if (awd)
    {
        double rear_fz_ratio = Fz_r / Fz_total;
        front_torque = Trq_m_total_sat * rear_fz_ratio;
        rear_torque = Trq_m_total_sat * (1 - rear_fz_ratio);
    }
    else
    {
        rear_torque = Trq_m_total_sat;
        front_torque = 0.0;
    }
    if (distribute_power || !awd)
    {
        // Trq_m_ref[0] = front_torque / 2.0;
        // Trq_m_ref[1] = front_torque / 2.0;
        // Trq_m_ref[2] = rear_torque / 2.0;
        // Trq_m_ref[3] = rear_torque / 2.0;
        double front_sum = Trq_tv[0] + Trq_tv[1];
        if (Trq_m_total_sat < front_sum)
        {
            Trq_m_ref[0] = Trq_m_total_sat / 2.0;
            Trq_m_ref[1] = Trq_m_total_sat / 2.0;
            Trq_m_ref[2] = 0.0;
            Trq_m_ref[3] = 0.0;
        }
        else
        {
            double leftover = Trq_m_total_sat - front_sum;
            Trq_m_ref[0] = Trq_tv[0];
            Trq_m_ref[1] = Trq_tv[1];
            Trq_m_ref[2] = std::min(Trq_tv[2], leftover / 2.0);
            Trq_m_ref[3] = std::min(Trq_tv[3], leftover / 2.0);
        }
    }
    else // if (!distribute_power && awd)
    {
        Trq_m_ref[0] = Trq_m_total_sat / 4.0;
        Trq_m_ref[1] = Trq_m_total_sat / 4.0;
        Trq_m_ref[2] = Trq_m_total_sat / 4.0;
        Trq_m_ref[3] = Trq_m_total_sat / 4.0;
    }
}

void PowerControl::noPower()
{
    integral = 0.0;
    anti_windup = 0.0;
    timer_power_target = 0.0;
    power_target = max_power * factor_low;
    for (size_t wheel = 0; wheel < 4; ++wheel)
        Trq_m_ref[wheel] = 0.0;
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

    PowerControl_Pub.publish(msg);
}