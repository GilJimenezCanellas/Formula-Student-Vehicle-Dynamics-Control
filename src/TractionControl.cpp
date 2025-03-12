#include "../include/TractionControl.h"

TractionControl::TractionControl() {}

void TractionControl::setup(ros::NodeHandle *nh)
{
    // Load parameters
    nh->param<bool>("CTRL/AWD", awd, true);
    nh->param<bool>("/CTRL/TC/TrqEnable", trq_enable, true);
    nh->param<bool>("/CTRL/TC/VelEnable", vel_enable, true);
    nh->param<double>("/CTRL/freq/TractionControl", freq, 200.0);
    nh->param<double>("/CTRL/TC/SR_Des", SR_Des, 0.13);
    nh->param<double>("/CTRL/TC/SR_factor", SR_factor, 0.0);
    nh->param<double>("/CTRL/TC/LowestMargin", lowest_margin, 4.3);
    nh->param<double>("/CTRL/TC/Vp", Vp, 0.01);
    nh->param<double>("/CTRL/TC/Tn", Tn, 0.1);
    nh->param<double>("/CTRL/TC/Ffwd_scale", Ffwd_scale, 0.7);
    nh->param<double>("/CTRL/vhcl/i", i, 9.05);
    nh->param<double>("/CTRL/vhcl/WheelRadius", r, 0.2032);
    nh->param<double>("/CTRL/TC/B", B, 0.1);
    nh->param<double>("/CTRL/TC/C", C, 1.0);
    nh->param<double>("/CTRL/TC/D", D, 1.0);

    // Publishers, subscribers and timers
    mode_Sub =
        nh->subscribe<ctrl_msgs::ModeParameters>("/CTRL/ModeParameters", 10, &TractionControl::modeCallback, this);
    kinematic_Sub = nh->subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Kinematics", 10,
                                                         &TractionControl::kinematicCallback, this);
    dynamic_Sub =
        nh->subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Dynamics", 10, &TractionControl::dynamicCallback, this);
    flmotor_Sub = nh->subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/FrontLeftMotor", 1,
                                                        &TractionControl::flmotorCallback, this);
    frmotor_Sub = nh->subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/FrontRightMotor", 1,
                                                        &TractionControl::frmotorCallback, this);
    rlmotor_Sub = nh->subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/RearLeftMotor", 1,
                                                        &TractionControl::rlmotorCallback, this);
    rrmotor_Sub = nh->subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/RearRightMotor", 1,
                                                        &TractionControl::rrmotorCallback, this);
    battery_Sub = nh->subscribe<el_msgs::BatteryStatus>("/EL/Accumulator/AccumulatorStatus", 10,
                                                        &TractionControl::batteryStatusCallback, this);
    pc_Sub = nh->subscribe<ctrl_msgs::PowerControl>("/CTRL/PowerControl", 10, &TractionControl::pcCallback, this);
    tv_Sub = nh->subscribe<ctrl_msgs::TorqueVectoring>("/CTRL/TorqueVectoring", 10, &TractionControl::tvCallback, this);
    TractionControl_Pub = nh->advertise<ctrl_msgs::TractionControl>("/CTRL/TractionControl", 10, true);

    ts = 1 / freq; // sample time
    first_time = true;
    callbacks_arrived = false;
    kin_arrived = false;
    dyn_arrived = false;
    fl_arrived = false;
    fr_arrived = false;
    rl_arrived = false;
    rr_arrived = false;
    battery_arrived = false;
    pc_arrived = false;
    enable_control = false;

    calculationTimer = nh->createTimer(ros::Duration(ts), &TractionControl::calculationTimerCallback, this);
    calculationTimer.stop();

    // From Vp, Tn to kp, ki and kw
    kp = Vp;
    ki = Vp / Tn;
    kw = 1 / kp;

    Fz_w_actual.resize(4);
    Vel_m_ref.resize(4);
    Trq_m_ref.resize(4);
    SR_w_ref.resize(4);
    Vx_w_actual.resize(4);
    SA_w_actual.resize(4);
    SR_w_actual.resize(4);
    Vel_m_actual.resize(4);
    offset.resize(4);
    error.resize(4);
    integral.resize(4);
    anti_windup.resize(4);
    Trq_pc.resize(4);
    Trq_master.resize(4);
}

void TractionControl::calculationTimerCallback(const ros::TimerEvent &event)
{
    enableControl();
    for (wheel = 0; wheel < 4; wheel++)
    {
        calculateSRRef();
        calculateVelLimit();
        calculateTrqLimit();
    }
    publish();
}

void TractionControl::modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg)
{
    tc_enable_mode = msg->TCEnableMode;
    Vel_m_max = msg->desiredMaximumVelocity;          // Max motor velocity (rad/s)
    Trq_v_max = msg->desiredMaximumTorque;            // Max car torque (Nm)
    n_motors = msg->motorOn;                          // Number of motors on
    Trq_m_max = Trq_v_max / (i * n_motors);           // Max motor torque (Nm)
    Trq_v_max_regen = msg->desiredMaximumRegenTorque; // Maximum vehicle regen torque (Nm)
    Trq_w_max_regen = Trq_v_max_regen / n_motors;     // Maximum wheel regen torque (Nm)
    Trq_m_max_regen = Trq_w_max_regen / i;            // Maximum motor regen torque (Nm)
    if (!callbacks_arrived)
    {
        bool essential_callbacks = kin_arrived && dyn_arrived && battery_arrived && pc_arrived;
        if (awd)
            callbacks_arrived = essential_callbacks && fl_arrived && fr_arrived && rl_arrived && rr_arrived;
        else
            callbacks_arrived = essential_callbacks && rl_arrived && rr_arrived;
    }
    if (first_time && callbacks_arrived)
    {
        calculationTimer.start();
        first_time = false;
    }
}

void TractionControl::kinematicCallback(const ctrl_msgs::Estimation::ConstPtr &msg)
{
    Vx_v_actual = msg->vxCOG;

    Vx_w_actual[0] = msg->frontLeftVX;
    Vx_w_actual[1] = msg->frontRightVX;
    Vx_w_actual[2] = msg->rearLeftVX;
    Vx_w_actual[3] = msg->rearRightVX;

    SA_w_actual[0] = msg->frontLeftSA;
    SA_w_actual[1] = msg->frontRightSA;
    SA_w_actual[2] = msg->rearLeftSA;
    SA_w_actual[3] = msg->rearRightSA;

    if (!kin_arrived)
        kin_arrived = true;
}

void TractionControl::dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg)
{
    Fz_w_actual[0] = msg->frontLeftFZ;
    Fz_w_actual[1] = msg->frontRightFZ;
    Fz_w_actual[2] = msg->rearLeftFZ;
    Fz_w_actual[3] = msg->rearRightFZ;
    if (!dyn_arrived)
        dyn_arrived = true;
}

void TractionControl::flmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    motorsCallback(msg, 0);
    if (!fl_arrived)
        fl_arrived = true;
}

void TractionControl::frmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    motorsCallback(msg, 1);
    if (!fr_arrived)
        fr_arrived = true;
}

void TractionControl::rlmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    motorsCallback(msg, 2);
    if (!rl_arrived)
        rl_arrived = true;
}

void TractionControl::rrmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    motorsCallback(msg, 3);
    if (!rr_arrived)
        rr_arrived = true;
}

void TractionControl::motorsCallback(const shrd_msgs::MotorOutput::ConstPtr &msg, const int n_motor)
{
    Vel_m_actual[n_motor] = msg->actualVelocity;
}

void TractionControl::batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg)
{
    V_bat = msg->Vbat;
    I_bat = msg->Current;
    P_bat = V_bat * I_bat;
    if (!battery_arrived)
        battery_arrived = true;
}

void TractionControl::pcCallback(const ctrl_msgs::PowerControl::ConstPtr &msg)
{
    Trq_pc[0] = msg->frontLeftTorque;
    Trq_pc[1] = msg->frontRightTorque;
    Trq_pc[2] = msg->rearLeftTorque;
    Trq_pc[3] = msg->rearRightTorque;
    if (!pc_arrived)
        pc_arrived = true;
}

void TractionControl::tvCallback(const ctrl_msgs::TorqueVectoring::ConstPtr &msg)
{
    command = msg->exitflag;
}

void TractionControl::masterCallback(const ctrl_msgs::Master::ConstPtr &msg)
{
    Trq_master[0] = msg->frontLeftTorque;
    Trq_master[1] = msg->frontRightTorque;
    Trq_master[2] = msg->rearLeftTorque;
    Trq_master[3] = msg->rearRightTorque;
}

void TractionControl::enableControl()
{
    if (command > 0 && !enable_control)
        enable_control = true;
    else if (command <= 0 && enable_control)
    {
        enable_control = false;
        for (wheel = 0; wheel < 4; ++wheel)
        {
            integral[wheel] = 0.0;
            anti_windup[wheel] = 0.0;
        }
    }
}

void TractionControl::calculateSRRef()
{
    SR_w_ref[wheel] = SR_Des + 2.5 * SR_factor * SA_w_actual[wheel] * SA_w_actual[wheel];
}

void TractionControl::calculateVelLimit()
{
    if (tc_enable_mode && vel_enable)
    {
        offset[wheel] = (lowest_margin > Vx_w_actual[wheel]) ? -Vx_w_actual[wheel] + lowest_margin : 0.0;
        double Vel_linear_to_motor_offset = (Vx_w_actual[wheel] + offset[wheel]) * i / r;
        Vel_m_ref[wheel] = min(Vel_linear_to_motor_offset / (1 - SR_w_ref[wheel]), Vel_m_max);
    }
    else
        Vel_m_ref[wheel] = Vel_m_max;
}

void TractionControl::calculateTrqLimit()
{
    if (tc_enable_mode && trq_enable)
    {
        if (enable_control)
            torqueControl();
        else
            Trq_fb_sat = 0.0;
        // torqueFeedForward();
        // double Trq_combined = Trq_fb_sat + Trq_ff;
        Trq_m_ref[wheel] = Trq_pc[wheel] + Trq_fb_sat;
    }
    else
        Trq_m_ref[wheel] = Trq_pc[wheel];
}

void TractionControl::torqueControl()
{
    error[wheel] = Vel_m_ref[wheel] - Vel_m_actual[wheel];
    integral[wheel] += (error[wheel] + kw * anti_windup[wheel]) * ki * ts;
    Trq_fb = kp * error[wheel] + integral[wheel];
    Trq_fb_sat = min(0.0, max(-(Trq_m_max + Trq_m_max_regen), Trq_fb));
    anti_windup[wheel] = Trq_master[wheel] - Trq_pc[wheel] - Trq_fb;
}

void TractionControl::torqueFeedForward()
{
    double Fx = D * Fz_w_actual[wheel] * sin(C * atan(B * SR_w_ref[wheel])); // o lut(Fz, desSR, SA)
    Trq_ff = max(0.0, min(Ffwd_scale * Fx * r / i, Trq_m_max));
}

void TractionControl::publish()
{
    ctrl_msgs::TractionControl msg;
    msg.header.stamp = ros::Time::now();
    msg.frontLeftMaxAngularVelocity = Vel_m_ref[0];
    msg.frontRightMaxAngularVelocity = Vel_m_ref[1];
    msg.rearLeftMaxAngularVelocity = Vel_m_ref[2];
    msg.rearRightMaxAngularVelocity = Vel_m_ref[3];

    msg.frontLeftMaxTorque = Trq_m_ref[0];
    msg.frontRightMaxTorque = Trq_m_ref[1];
    msg.rearLeftMaxTorque = Trq_m_ref[2];
    msg.rearRightMaxTorque = Trq_m_ref[3];

    msg.optSRFL = SR_w_ref[0];
    msg.optSRFR = SR_w_ref[1];
    msg.optSRRL = SR_w_ref[2];
    msg.optSRRR = SR_w_ref[3];

    msg.enableTorque = tc_enable_mode && trq_enable;
    msg.enableVelocity = tc_enable_mode && vel_enable;

    TractionControl_Pub.publish(msg);
}