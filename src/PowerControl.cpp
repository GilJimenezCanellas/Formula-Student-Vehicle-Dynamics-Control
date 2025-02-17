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
    nh->param<double>("/CTRL/PC/kp", kp, 1.0);
    nh->param<double>("/CTRL/PC/ki", ki, 0);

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
    battery_Sub = nh->subscribe<el_msgs::BatteryStatus>("/EL/Accumulator/AccumulatorStatus", 10,
                                                        &PowerControl::batteryStatusCallback, this);
    PowerControl_Pub = nh->advertise<ctrl_msgs::PowerControl>("/CTRL/PowerControl", 10, true);

    ts = 1 / freq;            // sample time
    n_motors = (awd) ? 4 : 2; // number of motors
    first_time = true;
    efficiency = 1.0;

    calculationTimer = nh->createTimer(ros::Duration(ts), &PowerControl::calculationTimerCallback, this);
    calculationTimer.stop();

    Fz.resize(4);
    Vel_motor.resize(4);
    Trq_motor.resize(4);
    Pow_motor.resize(4);
    Trq.resize(4);
}

void PowerControl::calculationTimerCallback(const ros::TimerEvent &event)
{
    if (enablePC())
    {
        powerControl();
        distributeTorque();
    }
    publish();
}

void PowerControl::modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg)
{
    enable = msg->PCEnableMode;
    Tm_max = msg->setpointTorque; // Motor Torque max
    if (first_time)
    {
        calculationTimer.start();
        first_time = false;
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

void PowerControl::batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg) { P_bat = msg->Vbat * msg->Current; }

bool PowerControl::enablePC()
{
    if (!enable)
    {
        integral = 0.0;
        for (size_t i = 0; i < 4; i++)
            Trq[i] = Tm_max;
        return false;
    }

    if (P_bat / power_target > 0.95)
        return true;
    else
    {
        integral = 0.0;
        for (size_t i = 0; i < 4; i++)
            Trq[i] = Tm_max;
        return false;
    }
}

void PowerControl::powerControl()
{
    error = power_target - P_bat;
    integral += error * ts;
    Trq_total = kp * error + ki * integral;
}

void PowerControl::distributeTorque()
{
    double rear_fz_ratio = Fz_r / Fz_total;
    double rear_torque = (awd) ? Trq_total * rear_fz_ratio : Trq_total;
    double front_torque = Trq_total - rear_torque;

    Trq[0] = min(front_torque / 2, Tm_max);
    Trq[1] = min(front_torque / 2, Tm_max);
    Trq[2] = min(rear_torque / 2, Tm_max);
    Trq[3] = min(rear_torque / 2, Tm_max);
}

void PowerControl::publish()
{
    ctrl_msgs::PowerControl msg;
    msg.header.stamp = ros::Time::now();
    msg.frontLeftTorque = Trq[0];
    msg.frontRightTorque = Trq[1];
    msg.rearLeftTorque = Trq[2];
    msg.rearRightTorque = Trq[3];
    msg.enablePC = enable;

    msg.frontLeftEfficency = 1.0;
    msg.frontRightEfficency = 1.0;
    msg.rearLeftEfficency = 1.0;
    msg.rearRightEfficency = 1.0;

    msg.frontLeftMaxPower = 30000;
    msg.frontRightMaxPower = 30000;
    msg.rearLeftMaxPower = 30000;
    msg.rearRightMaxPower = 30000;

    PowerControl_Pub.publish(msg);
}