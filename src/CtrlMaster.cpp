#include "../include/CtrlMaster.h"

CtrlMaster::CtrlMaster() {}

void CtrlMaster::setup(ros::NodeHandle *nh)
{
    // Load parameters
    nh->param<bool>("/CTRL/AWD", awd, true);
    nh->param<bool>("/CTRL/dv_mode", dv, false);
    nh->param<double>("/CTRL/freq/CtrlMaster", freq, 200.0);
    nh->param<double>("/CTRL/vhcl/i", i, 9.05);
    nh->param<double>("/CTRL/vhcl/WheelRadius", r, 0.2032);
    nh->param<double>("/SoC/NegLimit", soc_neg_limit, 95.0);
    nh->param<double>("/CTRL/TV/BrakeThMax", brake_max, 0.5);
    nh->param<double>("/CTRL/TV/BrakeThMin", brake_min, 0.15);

    // Subscribers
    mode_Sub = nh->subscribe<ctrl_msgs::ModeParameters>("/CTRL/ModeParameters", 10, &CtrlMaster::modeCallback, this);
    throttle_Sub =
        nh->subscribe<el_msgs::GeneralSensor>("/EL/Sensors/ThrottleEncoder", 10, &CtrlMaster::throttleCallback, this);
    as_comm_Sub = nh->subscribe<as_msgs::CarCommands>("/AS/C/commands", 10, &CtrlMaster::asCommCallback, this);
    brake_Sub = nh->subscribe<el_msgs::GeneralSensor>("/EL/Sensors/BrakeEncoder", 10, &CtrlMaster::brakeCallback, this);
    tc_Sub = nh->subscribe<ctrl_msgs::TractionControl>("/CTRL/TractionControl", 10, &CtrlMaster::tcCallback, this);
    rb_Sub = nh->subscribe<ctrl_msgs::RegenerativeBrake>("/CTRL/RegenerativeBrake", 10, &CtrlMaster::rbCallback, this);
    pc_Sub = nh->subscribe<ctrl_msgs::PowerControl>("/CTRL/PowerControl", 10, &CtrlMaster::pcCallback, this);
    tv_Sub = nh->subscribe<ctrl_msgs::TorqueVectoring>("/CTRL/TorqueVectoring", 10, &CtrlMaster::tvCallback, this);
    flmotor_Sub =
        nh->subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/FrontLeftMotor", 10, &CtrlMaster::flmotorCallback, this);
    frmotor_Sub =
        nh->subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/FrontRightMotor", 10, &CtrlMaster::frmotorCallback, this);
    rlmotor_Sub =
        nh->subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/RearLeftMotor", 10, &CtrlMaster::rlmotorCallback, this);
    rrmotor_Sub =
        nh->subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/RearRightMotor", 10, &CtrlMaster::rrmotorCallback, this);

    // Publishers
    CtrlMaster_Pub = nh->advertise<ctrl_msgs::Master>("/CTRL/Master", 10, true);
    flmotor_Pub = nh->advertise<shrd_msgs::MotorInput>("/CTRL/FrontLeftMotor", 10, true);
    frmotor_Pub = nh->advertise<shrd_msgs::MotorInput>("/CTRL/FrontRightMotor", 10, true);
    rlmotor_Pub = nh->advertise<shrd_msgs::MotorInput>("/CTRL/RearLeftMotor", 10, true);
    rrmotor_Pub = nh->advertise<shrd_msgs::MotorInput>("/CTRL/RearRightMotor", 10, true);

    ts = 1 / freq;            // sample time
    n_motors = (awd) ? 4 : 2; // number of motors
    ev = !dv;                 // EV or DV mode
    first_time = true;
    first_time_enable_motors = false;
    first_time_throttle = false;

    // Callbacks confirmation
    callbacks_arrived = false;
    throttle_arrived = false;
    as_commands_arrived = false;
    brake_arrived = false;
    tc_arrived = false;
    rb_arrived = false;
    pc_arrived = false;
    tv_arrived = false;
    fl_arrived = false;
    fr_arrived = false;
    rl_arrived = false;
    rr_arrived = false;

    // Timers
    calculationTimer = nh->createTimer(ros::Duration(ts), &CtrlMaster::calculationTimerCallback, this);
    calculationTimer.stop();

    Trq_m_actual.resize(4);
    Vel_m_actual.resize(4);
    Trq_m_enable.resize(4);
    Temp_m_actual.resize(4);
    Temp_inv_actual.resize(4);
    tc_trq.resize(4);
    tc_vel.resize(4);
    rb_trq.resize(4);
    rb_gen_pow.resize(4);
    pc_trq.resize(4);
    pc_pow.resize(4);
    tv_trq.resize(4);
    Trq_m_ref.resize(4);
    Vel_m_ref.resize(4);
    Pow_m_ref.resize(4);
    Pow_m_ref_regen.resize(4);
    Trq_final_enable.resize(4);
    temp_factor_mot.resize(4);
    temp_factor_inverter.resize(4);
    ixt_factor.resize(2);
    vel_factor.resize(2);
}

void CtrlMaster::calculationTimerCallback(const ros::TimerEvent &event)
{
    enableStart();       // fill Trq_final_enable vector
    whatIsLimiting();    // determine what is limiting the torque
    selectTargets();     // select the targets for the motors (trq, vel, pow, genPow)
    safetyLimitations(); // apply individual limitations to the motors
    publish();           // publish the results
}

void CtrlMaster::modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg)
{
    enable_cat = msg->EnableCAT;
    enable_tv = msg->TVEnableMode;
    enable_rb = msg->RBEnableMode;
    enable_pc = msg->PCEnableMode;
    enable_tc = msg->TCEnableMode;
    Trq_m_max = msg->setpointTorque; // Motor Torque max
    Trq_w_max = Trq_m_max * i;       // Wheel Torque max
    Fx_w_max = Trq_w_max / r;        // Wheel Force max
    Fx_v_max = Fx_w_max * n_motors;  // Vehicle Force max
    Vel_m_max = msg->desiredMaximumVelocity;
    if (!callbacks_arrived)
    {
        bool essential_callbacks =
            tc_arrived && rb_arrived && pc_arrived && tv_arrived;
        bool motor_callbacks = (!awd || fl_arrived && fr_arrived) && rl_arrived && rr_arrived;
        if (ev)
            callbacks_arrived = essential_callbacks && throttle_arrived && brake_arrived && motor_callbacks;
        else
            callbacks_arrived = essential_callbacks && as_commands_arrived && motor_callbacks;
    }
    if (first_time && callbacks_arrived)
    {
        calculationTimer.start();
        first_time = false;
    }
}

void CtrlMaster::throttleCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    if (ev)
    {
        throttle = max(min((double)msg->SensorValue / 100.0, 1.0), 0.0);
        if (!throttle_arrived)
            throttle_arrived = true;
    }
}

void CtrlMaster::asCommCallback(const as_msgs::CarCommands::ConstPtr &msg)
{
    if (dv)
    {
        throttle = max(min((double)msg->motor, 1.0), 0.0);
        brake = fabs(min(max((double)msg->motor, -1.0), 0.0));
        if (!as_commands_arrived)
            as_commands_arrived = true;
    }
}

void CtrlMaster::brakeCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    if (ev)
    {
        double brake_encoder = (double)msg->SensorValue / 100.0;
        if (brake_encoder > brake_min)
            brake = min((brake_encoder - brake_min) / (brake_max - brake_min), 1.0);
        else
            brake = 0.0;
        if (!brake_arrived)
            brake_arrived = true;
    }
}

void CtrlMaster::tcCallback(const ctrl_msgs::TractionControl::ConstPtr &msg)
{
    tc_trq[0] = msg->frontLeftMaxTorque;
    tc_trq[1] = msg->frontRightMaxTorque;
    tc_trq[2] = msg->rearLeftMaxTorque;
    tc_trq[3] = msg->rearRightMaxTorque;

    tc_vel[0] = msg->frontLeftMaxAngularVelocity;
    tc_vel[1] = msg->frontRightMaxAngularVelocity;
    tc_vel[2] = msg->rearLeftMaxAngularVelocity;
    tc_vel[3] = msg->rearRightMaxAngularVelocity;

    if (!tc_arrived)
        tc_arrived = true;
}

void CtrlMaster::rbCallback(const ctrl_msgs::RegenerativeBrake::ConstPtr &msg)
{
    rb_trq[0] = msg->frontLeftTorque;
    rb_trq[1] = msg->frontRightTorque;
    rb_trq[2] = msg->rearLeftTorque;
    rb_trq[3] = msg->rearRightTorque;

    rb_gen_pow[0] = msg->frontLeftMaxGenPower;
    rb_gen_pow[1] = msg->frontRightMaxGenPower;
    rb_gen_pow[2] = msg->rearLeftMaxGenPower;
    rb_gen_pow[3] = msg->rearRightMaxGenPower;

    rb_enable = msg->RBEnable;
    if (!rb_arrived)
        rb_arrived = true;
}

void CtrlMaster::pcCallback(const ctrl_msgs::PowerControl::ConstPtr &msg)
{
    pc_trq[0] = msg->frontLeftTorque;
    pc_trq[1] = msg->frontRightTorque;
    pc_trq[2] = msg->rearLeftTorque;
    pc_trq[3] = msg->rearRightTorque;

    pc_pow[0] = msg->frontLeftMaxPower;
    pc_pow[1] = msg->frontRightMaxPower;
    pc_pow[2] = msg->rearLeftMaxPower;
    pc_pow[3] = msg->rearRightMaxPower;

    pc_enable = msg->enablePC;
    if (!pc_arrived)
        pc_arrived = true;
}

void CtrlMaster::tvCallback(const ctrl_msgs::TorqueVectoring::ConstPtr &msg)
{
    tv_trq[0] = msg->frontLeftTorque;
    tv_trq[1] = msg->frontRightTorque;
    tv_trq[2] = msg->rearLeftTorque;
    tv_trq[3] = msg->rearRightTorque;
    if (!tv_arrived)
        tv_arrived = true;
}

void CtrlMaster::flmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    Trq_m_actual[0] = msg->actualTorque;
    Vel_m_actual[0] = msg->actualVelocity;
    Trq_m_enable[0] = msg->torqueEnable;
    Temp_m_actual[0] = msg->motorTemperature;
    Temp_inv_actual[0] = msg->inverterTemperature;
    if (!fl_arrived)
        fl_arrived = true;
}

void CtrlMaster::frmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    Trq_m_actual[1] = msg->actualTorque;
    Vel_m_actual[1] = msg->actualVelocity;
    Trq_m_enable[1] = msg->torqueEnable;
    Temp_m_actual[1] = msg->motorTemperature;
    Temp_inv_actual[1] = msg->inverterTemperature;
    if (!fr_arrived)
        fr_arrived = true;
}

void CtrlMaster::rlmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    Trq_m_actual[2] = msg->actualTorque;
    Vel_m_actual[2] = msg->actualVelocity;
    Trq_m_enable[2] = msg->torqueEnable;
    Temp_m_actual[2] = msg->motorTemperature;
    Temp_inv_actual[2] = msg->inverterTemperature;
    if (!rl_arrived)
        rl_arrived = true;
}

void CtrlMaster::rrmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    Trq_m_actual[3] = msg->actualTorque;
    Vel_m_actual[3] = msg->actualVelocity;
    Trq_m_enable[3] = msg->torqueEnable;
    Temp_m_actual[3] = msg->motorTemperature;
    Temp_inv_actual[3] = msg->inverterTemperature;
    if (!rr_arrived)
        rr_arrived = true;
}

void CtrlMaster::enableStart()
{
    bool enables_motors = ((Trq_m_enable[0] && Trq_m_enable[1]) || !awd) && Trq_m_enable[2] && Trq_m_enable[3];
    if (dv)
        enable_motor = enables_motors;
    else
    {
        if (enables_motors && !first_time_enable_motors)
            first_time_enable_motors = true;
        if (throttle <= 0.05 && first_time_enable_motors && !first_time_throttle)
            first_time_throttle = true;
        if (first_time_enable_motors && first_time_throttle)
            enable_motor = true;
    }
    for (size_t wheel = 0; wheel < 4; ++wheel)
        Trq_final_enable[wheel] = enable_motor * Trq_m_enable[wheel];
}

void CtrlMaster::whatIsLimiting() {}

void CtrlMaster::selectTargets()
{
    // Torque targets
    if (brake > 0.0)
    {
        Trq_m_ref[0] = enable_cat * Trq_final_enable[0] * tv_trq[0];
        Trq_m_ref[1] = enable_cat * Trq_final_enable[1] * tv_trq[1];
        Trq_m_ref[2] = enable_cat * Trq_final_enable[2] * tv_trq[2];
        Trq_m_ref[3] = enable_cat * Trq_final_enable[3] * tv_trq[3];
    }
    else if (throttle > 0.0)
    {
        Trq_m_ref[0] = enable_cat * Trq_final_enable[0] * tv_trq[0]; //tc_trq[0];
        Trq_m_ref[1] = enable_cat * Trq_final_enable[1] * tv_trq[1]; //tc_trq[1];
        Trq_m_ref[2] = enable_cat * Trq_final_enable[2] * tv_trq[2]; //tc_trq[2];
        Trq_m_ref[3] = enable_cat * Trq_final_enable[3] * tv_trq[3]; //tc_trq[3];
        // Trq_m_ref[0] = enable_cat * Trq_final_enable[0] * min(tc_trq[0], tv_trq[0]);
        // Trq_m_ref[1] = enable_cat * Trq_final_enable[1] * min(tc_trq[1], tv_trq[1]);
        // Trq_m_ref[2] = enable_cat * Trq_final_enable[2] * min(tc_trq[2], tv_trq[2]);
        // Trq_m_ref[3] = enable_cat * Trq_final_enable[3] * min(tc_trq[3], tv_trq[3]);
    }

    // Velocity targets
    if (enable_tc)
    {
        Vel_m_ref[0] = min(tc_vel[0], Vel_m_max);
        Vel_m_ref[1] = min(tc_vel[1], Vel_m_max);
        Vel_m_ref[2] = min(tc_vel[2], Vel_m_max);
        Vel_m_ref[3] = min(tc_vel[3], Vel_m_max);
    }
    else
    {
        Vel_m_ref[0] = Vel_m_max;
        Vel_m_ref[1] = Vel_m_max;
        Vel_m_ref[2] = Vel_m_max;
        Vel_m_ref[3] = Vel_m_max;
    }

    // Power targets
    if (pc_enable)
    {
        Pow_m_ref[0] = pc_pow[0];
        Pow_m_ref[1] = pc_pow[1];
        Pow_m_ref[2] = pc_pow[2];
        Pow_m_ref[3] = pc_pow[3];
    }
    else
    {
        Pow_m_ref[0] = 0.0;
        Pow_m_ref[1] = 0.0;
        Pow_m_ref[2] = 0.0;
        Pow_m_ref[3] = 0.0;
    }

    // Regen power targets
    if (rb_enable)
    {
        Pow_m_ref_regen[0] = rb_gen_pow[0];
        Pow_m_ref_regen[1] = rb_gen_pow[1];
        Pow_m_ref_regen[2] = rb_gen_pow[2];
        Pow_m_ref_regen[3] = rb_gen_pow[3];
    }
    else
    {
        Pow_m_ref_regen[0] = 0.0;
        Pow_m_ref_regen[1] = 0.0;
        Pow_m_ref_regen[2] = 0.0;
        Pow_m_ref_regen[3] = 0.0;
    }
}

// Limitations that apply to independent axis or motors
void CtrlMaster::safetyLimitations()
{
    checkTemperaturesMotors();
    checkTemperaturesInverters();
    checkIxt();
    if (brake > 0.0)
        checkAngularVelocity();
    else 
    {
        vel_factor[0] = 1.0;
        vel_factor[1] = 1.0;
    }

    Trq_m_ref[0] = Trq_m_ref[0] * temp_factor_mot[0] * temp_factor_inverter[0] * ixt_factor[0] * vel_factor[0];
    Trq_m_ref[1] = Trq_m_ref[1] * temp_factor_mot[1] * temp_factor_inverter[1] * ixt_factor[0] * vel_factor[0];
    Trq_m_ref[2] = Trq_m_ref[2] * temp_factor_mot[2] * temp_factor_inverter[2] * ixt_factor[1] * vel_factor[1];
    Trq_m_ref[3] = Trq_m_ref[3] * temp_factor_mot[3] * temp_factor_inverter[3] * ixt_factor[1] * vel_factor[1];
}

void CtrlMaster::checkTemperaturesMotors()
{
    for (size_t wheel = 0; wheel < 4; ++wheel)
        temp_factor_mot[wheel] = (Temp_m_actual[wheel] >= 130) ? 0.0 :
                                 (Temp_m_actual[wheel] >= 110) ? (110 - Temp_m_actual[wheel]) / 20 :
                                                                 1.0;
}

void CtrlMaster::checkTemperaturesInverters()
{
    for (size_t wheel = 0; wheel < 4; ++wheel)
        temp_factor_inverter[wheel] = (Temp_inv_actual[wheel] >= 70) ? 0.0 :
                                     (Temp_inv_actual[wheel] >= 65) ? (65 - Temp_inv_actual[wheel]) / 5 :
                                                                     1.0;
}

void CtrlMaster::checkIxt()
{
    for (size_t axle = 0; axle < 2; ++axle)
        // ixt_factor[axle] = (Ixt[axle] >= 0.0) ? 1.0 : 0.0;
        ixt_factor[axle] = 1.0;
}

void CtrlMaster::checkAngularVelocity()
{
    int velocity_enable;
    if ((Vel_m_actual[0] > 350 * M_PI / 30 && Vel_m_actual[1] > 350 * M_PI / 30) ||
        (Vel_m_actual[2] > 350 * M_PI / 30 && Vel_m_actual[3] > 350 * M_PI / 30))
        velocity_enable = 1;
    else
        velocity_enable = 0;

    double min_vel_r = min(Vel_m_actual[0], Vel_m_actual[1]);
    double min_vel_f = min(Vel_m_actual[2], Vel_m_actual[3]);
    double vel_factor_r, vel_factor_f;

    if (min_vel_r < vel_safety_1)
        vel_factor_r = 0.0;
    else if (min_vel_r < vel_safety_2)
        vel_factor_r = 0.1 * (min_vel_r - vel_safety_1) / (vel_safety_2 - vel_safety_1);
    else if (min_vel_r < vel_safety_3)
        vel_factor_r = 0.9 * (min_vel_r - vel_safety_2) / (vel_safety_3 - vel_safety_2) + 0.1;
    else
        vel_factor_r = 1.0;

    if (min_vel_f < vel_safety_1)
        vel_factor_f = 0.0;
    else if (min_vel_f < vel_safety_2)
        vel_factor_f = 0.1 * (min_vel_f - vel_safety_1) / (vel_safety_2 - vel_safety_1);
    else if (min_vel_f < vel_safety_3)
        vel_factor_f = 0.9 * (min_vel_f - vel_safety_2) / (vel_safety_3 - vel_safety_2) + 0.1;
    else
        vel_factor_f = 1.0;

    vel_factor[0] = vel_factor_f * velocity_enable;
    vel_factor[1] = vel_factor_r * velocity_enable;
}

void CtrlMaster::publish()
{
    // Publish
    shrd_msgs::MotorInput msg;
    msg.header.stamp = ros::Time::now();

    msg.targetTorque = Trq_m_ref[0];
    msg.setpointVelocity = Vel_m_ref[0];
    msg.motoringMaxPower = Pow_m_ref[0];
    msg.generatingMaxPower = Pow_m_ref_regen[0];
    flmotor_Pub.publish(msg);

    msg.targetTorque = Trq_m_ref[1];
    msg.setpointVelocity = Vel_m_ref[1];
    msg.motoringMaxPower = Pow_m_ref[1];
    msg.generatingMaxPower = Pow_m_ref_regen[1];
    frmotor_Pub.publish(msg);

    msg.targetTorque = Trq_m_ref[2];
    msg.setpointVelocity = Vel_m_ref[2];
    msg.motoringMaxPower = Pow_m_ref[2];
    msg.generatingMaxPower = Pow_m_ref_regen[2];
    rlmotor_Pub.publish(msg);

    msg.targetTorque = Trq_m_ref[3];
    msg.setpointVelocity = Vel_m_ref[3];
    msg.motoringMaxPower = Pow_m_ref[3];
    msg.generatingMaxPower = Pow_m_ref_regen[3];
    rrmotor_Pub.publish(msg);

    // Publish Master
    ctrl_msgs::Master msg_master;
    msg_master.header.stamp = ros::Time::now();
}