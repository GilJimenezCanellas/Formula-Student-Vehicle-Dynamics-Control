#include "../include/PowerControl.h"

PowerControl::PowerControl() {}

void PowerControl::setup(ros::NodeHandle *nh)
{
    // Load parameters
    nh->param<bool>("CTRL/AWD", awd, true);
    nh->param<bool>("/CTRL/PC/doFeedBack", feedbck_on, false);
    nh->param<bool>("/CTRL/param/Simulation", is_simulation, false);
    nh->param<int>("/CTRL/PC/PowerTarget", power_target, 75000);
    nh->param<double>("/CTRL/freq/PowerControl", freq, 200.0);
    nh->param<double>("/CTRL/PC/alpha", alpha, 0.01);

    // Publishers, subscribers and timers
    mode_Sub = nh->subscribe<ctrl_msgs::ModeParameters>("/CTRL/ModeParameters", 10, &PowerControl::modeCallback, this);
    dynamic_Sub =
        nh->subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Dynamics", 10, &PowerControl::dynamicCallback, this);
    flmotor_Sub =
        nh->subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/FrontLeftMotor", 1, &PowerControl::flmotorCallback, this);
    frmotor_Sub =
        nh->subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/FrontRightMotor", 1, &PowerControl::frmotorCallback, this);
    rlmotor_Sub =
        nh->subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/RearLeftMotor", 1, &PowerControl::rlmotorCallback, this);
    rrmotor_Sub =
        nh->subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/RearRightMotor", 1, &PowerControl::rrmotorCallback, this);
    accu_Sub = nh->subscribe<el_msgs::Isabella>("/EL/Accumulator/Isabella", 10, &PowerControl::accuCallback, this);
    PowerControl_Pub = nh->advertise<ctrl_msgs::PowerControl>("/CTRL/PowerControl", 10, true);

    calculationTimer = nh->createTimer(ros::Duration(freq), &PowerControl::calculationTimerCallback, this);
    calculationTimer.stop();

    ts = 1 / freq;            // sample time
    n_motors = (awd) ? 4 : 2; // number of motors
    firstTime = true;
    efficiency = 1.0;
    dynamic_power_target = power_target;

    Fz.resize(4);
    Vel_motor.resize(4);
    Trq_motor.resize(4);
    Pow_motor.resize(4);
}

void PowerControl::calculationTimerCallback(const ros::TimerEvent &event)
{
    if (enable)
    {
        estimateEfficiency();
        calculatePowerMax();
    }
    publish();
}

void PowerControl::modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg)
{
    enable = msg->PCEnableMode;
    Tm_max = msg->setpointTorque; // Motor Torque max
    if (firstTime)
    {
        calculationTimer.start();
        firstTime = false;
    }
}

void PowerControl::dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg)
{
    Fz[0] = msg->rearRightFZ;
    Fz[1] = msg->rearLeftFZ;
    Fz[2] = msg->frontRightFZ;
    Fz[3] = msg->frontLeftFZ;

    Fz_f = Fz[0] + Fz[1];
    Fz_r = Fz[2] + Fz[3];
    Fz_total = Fz_f + Fz_r;
}

void PowerControl::flmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg) { motorsCallback(msg, 0); }

void PowerControl::frmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg) { motorsCallback(msg, 1); }

void PowerControl::rlmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg) { motorsCallback(msg, 2); }

void PowerControl::rrmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg) { motorsCallback(msg, 3); }

void PowerControl::motorsCallback(const shrd_msgs::MotorOutput::ConstPtr &msg, const int n_motor)
{
    Vel_motor[n_motor] = msg->actualVelocity;
    Trq_motor[n_motor] = msg->actualTorque;
    Pow_motor[n_motor] = msg->actualPower;
}

void PowerControl::accuCallback(const el_msgs::Isabella::ConstPtr &msg) { P_bat = msg->Voltage1 * msg->Current; }

void PowerControl::estimateEfficiency()
{
    for (int i = 0; i < n_motors; i++)
    {
        P_motors += Vel_motor[i] * Trq_motor[i];
    }
    efficiency += alpha * (P_motors / P_bat - efficiency);
    // efficiency = min(max_eff, max(min_eff, efficiency));
    dynamic_power_target = (feedbck_on) ? power_target * efficiency : power_target;
}

void PowerControl::calculatePowerMax()
{
    double rear_fz_ratio = Fz_r / Fz_total;
    double rear_power = (awd) ? dynamic_power_target * rear_fz_ratio : dynamic_power_target;
    double front_power = dynamic_power_target - rear_power;

    Pow_max[0] = front_power / 2;
    Pow_max[1] = front_power / 2;
    Pow_max[2] = rear_power / 2;
    Pow_max[3] = rear_power / 2;
}

void PowerControl::publish()
{
    ctrl_msgs::PowerControl msg;
    msg.header.stamp = ros::Time::now();
    msg.frontLeftTorque = Tm_max;
    msg.frontRightTorque = Tm_max;
    msg.rearLeftTorque = Tm_max;
    msg.rearRightTorque = Tm_max;
    msg.enablePC = enable;

    msg.frontLeftEfficency = efficiency;
    msg.frontRightEfficency = efficiency;
    msg.rearLeftEfficency = efficiency;
    msg.rearRightEfficency = efficiency;

    msg.frontLeftMaxPower = Pow_max[0];
    msg.frontRightMaxPower = Pow_max[1];
    msg.rearLeftMaxPower = Pow_max[2];
    msg.rearRightMaxPower = Pow_max[3];

    PowerControl_Pub.publish(msg);
}