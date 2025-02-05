#include "../include/TorqueVectoring.h"

TorqueVectoring::TorqueVectoring() {}

void TorqueVectoring::setup(ros::NodeHandle *nh)
{
    // Load parameters
    nh->param<bool>("CTRL/AWD", awd, true);
    nh->param<bool>("/CTRL/dv_mode", dv, false);
    nh->param<double>("/CTRL/freq/TorqueVectoring", freq, 200.0);
    nh->param<double>("/CTRL/vhcl/lr", lr, 0.7944);
    nh->param<double>("/CTRL/vhcl/lf", lf, 0.7356);
    nh->param<double>("/CTRL/vhcl/i", i, 9.05);
    nh->param<double>("/CTRL/vhcl/tr", tr, 1.15);
    nh->param<double>("/CTRL/vhcl/tf", tf, 1.2);
    nh->param<double>("/CTRL/vhcl/WheelRadius", r, 0.2032);
    nh->param<double>("/CTRL/TV/kp", kp, 1500.0);
    nh->param<double>("/CTRL/TV/ki", ki, 0.0);

    // Publishers, subscribers and timers
    mode_Sub =
        nh->subscribe<ctrl_msgs::ModeParameters>("/CTRL/ModeParameters", 10, &TorqueVectoring::modeCallback, this);
    steering_Sub =
        nh->subscribe<el_msgs::GeneralSensor>("/EL/Sensors/Steering", 10, &TorqueVectoring::steeringCallback, this);
    throttle_Sub = nh->subscribe<el_msgs::GeneralSensor>("/EL/Sensors/ThrottleEncoder", 10,
                                                         &TorqueVectoring::throttleCallback, this);
    as_commands_Sub =
        nh->subscribe<as_msgs::CarCommands>("/AS/C/commands", 10, &TorqueVectoring::asCommandsCallback, this);
    imu_Sub = nh->subscribe<sensor_msgs::Imu>("/EL/Sensors/vectornav/IMU", 10, &TorqueVectoring::imuCallback, this);
    kinematic_Sub = nh->subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Kinematics", 10,
                                                         &TorqueVectoring::kinematicCallback, this);
    dynamic_Sub =
        nh->subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Dynamics", 10, &TorqueVectoring::dynamicCallback, this);
    torqueVectoring_Pub = nh->advertise<ctrl_msgs::TorqueVectoring>("/CTRL/TorqueVectoring", 10, true);

    calculationTimer = nh->createTimer(ros::Duration(freq), &TorqueVectoring::calculationTimerCallback, this);
    calculationTimer.stop();

    ts = 1 / freq;            // sample time
    n_motors = (awd) ? 4 : 2; // number of motors
    ev = (dv) ? false : true; // EV or DV mode
    t = (tr + tf) / 2;        // track width
    firstTime = true;

    Fz.resize(4);
    Tw.resize(4);
    Tm.resize(4);
}

void TorqueVectoring::calculationTimerCallback(const ros::TimerEvent &event)
{
    calculateYawRateRef();
    yawRateControl();
    if (enable)
        allocateTorque();
    else
        rawTorque();
    publish();
}

void TorqueVectoring::modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg)
{
    enable = msg->TVEnableMode;
    Tm_max = msg->setpointTorque; // Motor Torque max
    Tw_max = Tm_max * i;          // Wheel Torque max
    Fxw_max = Tw_max / r;         // Wheel Force max
    Fx_max = Fxw_max * n_motors;  // Vehicle Force max
    if (firstTime)
    {
        calculationTimer.start();
        firstTime = false;
    }
}

void TorqueVectoring::steeringCallback(const el_msgs::GeneralSensor::ConstPtr &msg) { steering = msg->SensorValue; }

void TorqueVectoring::throttleCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    if (ev)
        throttle = max(min((double)msg->SensorValue / 100.0, 1.0), 0.0);
}

void TorqueVectoring::asCommandsCallback(const as_msgs::CarCommands::ConstPtr &msg)
{
    if (dv)
        throttle = max(min((double)msg->motor, 1.0), 0.0);
}

void TorqueVectoring::imuCallback(const sensor_msgs::Imu::ConstPtr &msg) { yawrate = msg->angular_velocity.z; }

void TorqueVectoring::kinematicCallback(const ctrl_msgs::Estimation::ConstPtr &msg) { vx = msg->vxCOG; }

void TorqueVectoring::dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg)
{
    Fz[0] = msg->rearRightFZ;
    Fz[1] = msg->rearLeftFZ;
    Fz[2] = msg->frontRightFZ;
    Fz[3] = msg->frontLeftFZ;

    Fz_f = Fz[0] + Fz[1];
    Fz_r = Fz[2] + Fz[3];
    Fz_total = Fz_f + Fz_r;
}

void TorqueVectoring::calculateYawRateRef()
{
    yawrate_ref = (vx * tan(steering) * cos(atan((lr * tan(steering)) / (lf + lr)))) / (lf + lr);
    Mz_ff = 0.0; // possible feedforward through lut
}

void TorqueVectoring::yawRateControl()
{
    error = yawrate_ref - yawrate;
    integral += error * ts;
    Mz_fb = kp * error + ki * integral;

    Mz_ref = Mz_fb + Mz_ff;
}

void TorqueVectoring::allocateTorque()
{
    Fx_ref = Fx_max * throttle;
    Trq_r = r * (Fx_ref + Mz_ref * (2 / t)) / 2;
    Trq_l = r * (Fx_ref - Mz_ref * (2 / t)) / 2;

    Tw[0] = Trq_l * (Fz_f / Fz_total); // FL
    Tw[1] = Trq_r * (Fz_f / Fz_total); // FR
    Tw[2] = Trq_l * (Fz_r / Fz_total); // RL
    Tw[3] = Trq_r * (Fz_r / Fz_total); // RR

    Tm[0] = Tw[0] / i; // FL
    Tm[1] = Tw[1] / i; // FR
    Tm[2] = Tw[2] / i; // RL
    Tm[3] = Tw[3] / i; // RR
}

void TorqueVectoring::rawTorque()
{
    Tm[0] = Tm_max * throttle; // FL
    Tm[1] = Tm_max * throttle; // FR
    Tm[2] = Tm_max * throttle; // RL
    Tm[3] = Tm_max * throttle; // RR
}

void TorqueVectoring::publish()
{
    ctrl_msgs::TorqueVectoring msg;
    msg.header.stamp = ros::Time::now();
    msg.desiredYawRate = yawrate_ref;
    msg.errorYawRate = error;
    msg.feedForwardMz = Mz_ff;
    msg.feedBackMz = Mz_fb;
    msg.actualMz = 0.0;
    msg.limitMz = 0.0;
    msg.desiredFx = Fx_ref;
    msg.actualFx = 0.0;
    msg.errorFx = 0.0;
    msg.limitFx = 0.0;
    msg.frontLeftTorque = Tm[0];
    msg.frontRightTorque = Tm[1];
    msg.rearLeftTorque = Tm[2];
    msg.rearRightTorque = Tm[3];
    msg.alpha1 = 0.0;
    msg.alpha2 = 0.0;
    msg.enableTV = enable;
    msg.resetTV = false;
    msg.exitflag = 0.0;

    torqueVectoring_Pub.publish(msg);
}