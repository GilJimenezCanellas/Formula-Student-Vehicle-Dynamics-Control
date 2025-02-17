#include "../include/TorqueVectoring.h"

TorqueVectoring::TorqueVectoring() {}

void TorqueVectoring::setup(ros::NodeHandle *nh)
{
    // Load parameters
    nh->param<bool>("/CTRL/AWD", awd, true);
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
    nh->param<double>("/CTRL/TV/fc_r", fc_r, 10.0);

    // Publishers, subscribers and timers
    mode_Sub =
        nh->subscribe<ctrl_msgs::ModeParameters>("/CTRL/ModeParameters", 10, &TorqueVectoring::modeCallback, this);
    steering_Sub =
        nh->subscribe<el_msgs::GeneralSensor>("/EL/Sensors/Steering", 10, &TorqueVectoring::steeringCallback, this);
    throttle_Sub = nh->subscribe<el_msgs::GeneralSensor>("/EL/Sensors/ThrottleEncoder", 10,
                                                         &TorqueVectoring::throttleCallback, this);
    as_commands_Sub =
        nh->subscribe<as_msgs::CarCommands>("/AS/C/commands", 10, &TorqueVectoring::asCommandsCallback, this);
    brake_Sub =
        nh->subscribe<el_msgs::GeneralSensor>("/EL/Sensors/BrakeEncoder", 10, &TorqueVectoring::brakeCallback, this);
    imu_Sub = nh->subscribe<sensor_msgs::Imu>("/EL/Sensors/vectornav/IMU", 10, &TorqueVectoring::imuCallback, this);
    kinematic_Sub = nh->subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Kinematics", 10,
                                                         &TorqueVectoring::kinematicCallback, this);
    dynamic_Sub =
        nh->subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Dynamics", 10, &TorqueVectoring::dynamicCallback, this);
    pc_Sub = nh->subscribe<ctrl_msgs::PowerControl>("/CTRL/PowerControl", 10, &TorqueVectoring::pcCallback, this);
    rb_Sub =
        nh->subscribe<ctrl_msgs::RegenerativeBrake>("/CTRL/RegenerativeBrake", 10, &TorqueVectoring::rbCallback, this);
    tc_Sub = nh->subscribe<ctrl_msgs::TractionControl>("/CTRL/TractionControl", 10, &TorqueVectoring::tcCallback, this);
    torqueVectoring_Pub = nh->advertise<ctrl_msgs::TorqueVectoring>("/CTRL/TorqueVectoring", 10, true);

    ts = 1 / freq;            // sample time
    n_motors = (awd) ? 4 : 2; // number of motors
    ev = (dv) ? false : true; // EV or DV mode
    t = (tr + tf) / 2;        // track width
    first_time = true;
    reset = true;
    alpha_r = 1 - exp(-2 * M_PI * ts * fc_r);
    yawrate_ref = 0.0;

    calculationTimer = nh->createTimer(ros::Duration(ts), &TorqueVectoring::calculationTimerCallback, this);
    calculationTimer.stop();

    Fz.resize(4);
    Tw.resize(4);
    Tm.resize(4);
    pc_trq.resize(4);
    rb_trq.resize(4);
    tc_trq.resize(4);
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
    Tm_max = msg->setpointTorque;       // Motor Torque max
    Tw_max = Tm_max * i;                // Wheel Torque max
    Tv_max = Tw_max * n_motors;         // Vehicle Torque max
    Trq_l_max = Trq_r_max = Tv_max / 2; // Torque left and right
    Fxw_max = Tw_max / r;               // Wheel Force max
    Fx_max = Fxw_max * n_motors;        // Vehicle Force max
    if (first_time)
    {
        calculationTimer.start();
        first_time = false;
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
    {
        throttle = max(min((double)msg->motor, 1.0), 0.0);
        brake = fabs(min(max((double)msg->motor, -1.0), 0.0));
    }
}

void TorqueVectoring::brakeCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    if (ev)
        brake = min(max((double)msg->SensorValue / 100.0, 0.0), 1.0);
}

void TorqueVectoring::imuCallback(const sensor_msgs::Imu::ConstPtr &msg) { yawrate = msg->angular_velocity.z; }

void TorqueVectoring::kinematicCallback(const ctrl_msgs::Estimation::ConstPtr &msg) { vx = msg->vxCOG; }

void TorqueVectoring::dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg)
{
    Fz[0] = msg->frontLeftFZ;
    Fz[1] = msg->frontRightFZ;
    Fz[2] = msg->rearLeftFZ;
    Fz[3] = msg->rearRightFZ;

    Fz_l = Fz[0] + Fz[2];
    Fz_r = Fz[1] + Fz[3];
    Fz_total = Fz_l + Fz_r;
}

void TorqueVectoring::pcCallback(const ctrl_msgs::PowerControl::ConstPtr &msg)
{
    pc_trq[0] = msg->frontLeftTorque;
    pc_trq[1] = msg->frontRightTorque;
    pc_trq[2] = msg->rearLeftTorque;
    pc_trq[3] = msg->rearRightTorque;
}

void TorqueVectoring::rbCallback(const ctrl_msgs::RegenerativeBrake::ConstPtr &msg)
{
    rb_trq[0] = msg->frontLeftTorque;
    rb_trq[1] = msg->frontRightTorque;
    rb_trq[2] = msg->rearLeftTorque;
    rb_trq[3] = msg->rearRightTorque;

    rb_enable = msg->RBEnable;
}

void TorqueVectoring::tcCallback(const ctrl_msgs::TractionControl::ConstPtr &msg)
{
    tc_trq[0] = msg->frontLeftMaxTorque;
    tc_trq[1] = msg->frontRightMaxTorque;
    tc_trq[2] = msg->rearLeftMaxTorque;
    tc_trq[3] = msg->rearRightMaxTorque;
}

void TorqueVectoring::calculateYawRateRef()
{
    double w_ff = 1.0;
    double new_yawrate_ref = (vx * tan(steering) * cos(atan((lr * tan(steering)) / (lf + lr)))) / (lf + lr);
    yawrate_ref = yawrate_ref + alpha_r * (new_yawrate_ref - yawrate_ref);
    Mz_ff = w_ff * 0.0; // possible feedforward through lut
}

void TorqueVectoring::yawRateControl()
{
    error = yawrate_ref - yawrate;
    integral += error * ts;

    resetIntegral();
    Mz_fb = kp * error + ki * integral - (1 / kp) * anti_windup_mz;

    Mz_ref = Mz_fb + Mz_ff;
}

void TorqueVectoring::allocateTorque()
{
    Fx_ref = Fx_max * throttle;
    Mz_max = t / (2 * r) * (Trq_r_max + Trq_l_max);
    Mz_limit = Mz_max / Fx_max * (Fx_max - Fx_ref);
    Mz_ref_sat = (Mz_ref > 0) ? min(Mz_ref, Mz_limit) : max(Mz_ref, -Mz_limit);
    anti_windup_mz += (Mz_ref_sat > 0) ? (Mz_ref_sat - Mz_limit) * ts : (Mz_ref_sat + Mz_limit) * ts;

    Trq_r = r * (Fx_ref + Mz_ref_sat * (2 / t)) / 2;
    Trq_l = r * (Fx_ref - Mz_ref_sat * (2 / t)) / 2;

    if (Trq_r > Trq_r_max)
        Trq_r = Trq_r_max;
    else if (Trq_l > Trq_l_max)
        Trq_l = Trq_l_max;

    if (awd)
    {
        Tw[0] = Trq_l * (Fz[0] / Fz_l); // FL
        Tw[1] = Trq_r * (Fz[1] / Fz_r); // FR
        Tw[2] = Trq_l * (Fz[2] / Fz_l); // RL
        Tw[3] = Trq_r * (Fz[3] / Fz_r); // RR

        Tm[0] = Tw[0] / i; // FL
        Tm[1] = Tw[1] / i; // FR
        Tm[2] = Tw[2] / i; // RL
        Tm[3] = Tw[3] / i; // RR

        if (Tm[0] > Tm_max)
        {
            double leftover_left = Tm[0] - Tm[2];
            Tm[0] = Tm_max;
            Tm[2] = Tm[2] + leftover_left;
        }
        else if (Tm[2] > Tm_max)
        {
            double leftover_left = Tm[2] - Tm[0];
            Tm[2] = Tm_max;
            Tm[0] = Tm[0] + leftover_left;
        }
        else if (Tm[1] > Tm_max)
        {
            double leftover_right = Tm[1] - Tm[3];
            Tm[1] = Tm_max;
            Tm[3] = Tm[3] + leftover_right;
        }
        else if (Tm[3] > Tm_max)
        {
            double leftover_right = Tm[3] - Tm[1];
            Tm[3] = Tm_max;
            Tm[1] = Tm[1] + leftover_right;
        }
    }
    else
    {
        Tw[2] = Trq_l; // FL
        Tw[3] = Trq_r; // FR

        Tm[2] = Tw[2] / i; // FL
        Tm[3] = Tw[3] / i; // FR

        if (Tm[2] > Tm_max)
            Tm[2] = Tm_max;
        else if (Tm[3] > Tm_max)
            Tm[3] = Tm_max;
    }
}

void TorqueVectoring::rawTorque()
{
    Tm[0] = Tm_max * throttle; // FL
    Tm[1] = Tm_max * throttle; // FR
    Tm[2] = Tm_max * throttle; // RL
    Tm[3] = Tm_max * throttle; // RR
}

void TorqueVectoring::resetIntegral()
{
    if (steering > -0.09 && steering < 0.09)
    {
        integral = 0.0;
        reset = true;
    }
    else
        reset = false;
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
    msg.resetTV = reset;
    msg.exitflag = 0.0;

    torqueVectoring_Pub.publish(msg);
}