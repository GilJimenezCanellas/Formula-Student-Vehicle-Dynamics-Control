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
    nh->param<double>("/CTRL/safety/Gas", safety_gas, 0.0);
    nh->param<double>("/CTRL/safety/Brake", safety_brake, 0.0);
    nh->param<double>("/SoC/NegLimit", soc_neg_limit, 0.0);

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
    soc_Sub = nh->subscribe<shrd_msgs::StateOfCharge>("/EL/Accumulator/SoC", 10, &CtrlMaster::socCallback, this);
    soc_factor_Sub = nh->subscribe<ctrl_msgs::SoC>("/CTRL/SoC", 10, &CtrlMaster::socFactorCallback, this);

    // Publishers
    CtrlMaster_Pub = nh->advertise<ctrl_msgs::Master>("/CTRL/Master", 10, true);
    flmotor_Pub = nh->advertise<shrd_msgs::MotorInput>("/CTRL/FrontLeftMotor", 10, true);
    frmotor_Pub = nh->advertise<shrd_msgs::MotorInput>("/CTRL/FrontRightMotor", 10, true);
    rlmotor_Pub = nh->advertise<shrd_msgs::MotorInput>("/CTRL/RearLeftMotor", 10, true);
    rrmotor_Pub = nh->advertise<shrd_msgs::MotorInput>("/CTRL/RearRightMotor", 10, true);
    plausability_Pub = nh->advertise<ctrl_msgs::PowerControl>("/CTRL/Plausability", 10, true);

    ts = 1 / freq;            // sample time
    n_motors = (awd) ? 4 : 2; // number of motors
    ev = (dv) ? false : true; // EV or DV mode
    first_time = true;
    plausability = 1;
    first_time_enable_motors = false;
    first_time_throttle = false;
    p_state = true;

    // Timers
    calculationTimer = nh->createTimer(ros::Duration(ts), &CtrlMaster::calculationTimerCallback, this);
    calculationTimer.stop();

    actual_trq.resize(4);
    actual_vel.resize(4);
    enable_trq.resize(4);
    motor_temp.resize(4);
    tc_trq.resize(4);
    tc_vel.resize(4);
    rb_trq.resize(4);
    rb_gen_pow.resize(4);
    pc_trq.resize(4);
    pc_pow.resize(4);
    tv_trq.resize(4);
    trq.resize(4);
    vel.resize(4);
    pow.resize(4);
    gen_pow.resize(4);
    torque_enable.resize(4);
}

void CtrlMaster::calculationTimerCallback(const ros::TimerEvent &event)
{
    checkPlausability(); // determine if we are in a plausability state
    enableSafety();      // fill torque_enable vector
    whatIsLimiting();    // determine what is limiting the torque
    selectTargets();     // select the targets for the motors (trq, vel, pow, genPow)
    safetyLimitations(); // apply safety limitations
    publish();           // publish the results
}

void CtrlMaster::modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg)
{
    enable_cat = msg->EnableCAT;
    enable_tv = msg->TVEnableMode;
    enable_rb = msg->RBEnableMode;
    enable_pc = msg->PCEnableMode;
    enable_tc = msg->TCEnableMode;
    Tm_max = msg->setpointTorque; // Motor Torque max
    Tw_max = Tm_max * i;          // Wheel Torque max
    Fxw_max = Tw_max / r;         // Wheel Force max
    Fx_max = Fxw_max * n_motors;  // Vehicle Force max
    max_motor_vel = msg->desiredMaximumVelocity;
    if (first_time)
    {
        calculationTimer.start();
        first_time = false;
    }
}

void CtrlMaster::throttleCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    if (ev)
        throttle = max(min((double)msg->SensorValue / 100.0, 1.0), 0.0);
}

void CtrlMaster::asCommCallback(const as_msgs::CarCommands::ConstPtr &msg)
{
    if (dv)
    {
        throttle = max(min((double)msg->motor, 1.0), 0.0);
        brake = fabs(min(max((double)msg->motor, -1.0), 0.0));
    }
}

void CtrlMaster::brakeCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    if (ev)
        brake = min(max((double)msg->SensorValue / 100.0, 0.0), 1.0);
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
}

void CtrlMaster::rbCallback(const ctrl_msgs::RegenerativeBrake::ConstPtr &msg)
{
    rb_trq[0] = msg->frontLeftTorque;
    rb_trq[1] = msg->frontRightTorque;
    rb_trq[2] = msg->rearLeftTorque;
    rb_trq[3] = msg->rearRightTorque;

    rb_gen_pow[0] = msg->rearRightMaxGenPower;
    rb_gen_pow[1] = msg->rearLeftMaxGenPower;
    rb_gen_pow[2] = msg->frontRightMaxGenPower;
    rb_gen_pow[3] = msg->frontLeftMaxGenPower;

    rb_enable = msg->RBEnable;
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
}

void CtrlMaster::tvCallback(const ctrl_msgs::TorqueVectoring::ConstPtr &msg)
{
    tv_trq[0] = msg->frontLeftTorque;
    tv_trq[1] = msg->frontRightTorque;
    tv_trq[2] = msg->rearLeftTorque;
    tv_trq[3] = msg->rearRightTorque;
}

void CtrlMaster::flmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    actual_trq[0] = msg->actualTorque;
    actual_vel[0] = msg->actualVelocity;
    enable_trq[0] = msg->torqueEnable;
    motor_temp[0] = msg->motorTemperature;
}

void CtrlMaster::frmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    actual_trq[1] = msg->actualTorque;
    actual_vel[1] = msg->actualVelocity;
    enable_trq[1] = msg->torqueEnable;
    motor_temp[1] = msg->motorTemperature;
}

void CtrlMaster::rlmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    actual_trq[2] = msg->actualTorque;
    actual_vel[2] = msg->actualVelocity;
    enable_trq[2] = msg->torqueEnable;
    motor_temp[2] = msg->motorTemperature;
}

void CtrlMaster::rrmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    actual_trq[3] = msg->actualTorque;
    actual_vel[3] = msg->actualVelocity;
    enable_trq[3] = msg->torqueEnable;
    motor_temp[3] = msg->motorTemperature;
}

void CtrlMaster::socCallback(const shrd_msgs::StateOfCharge::ConstPtr &msg) { soc = msg->soc; }

void CtrlMaster::socFactorCallback(const ctrl_msgs::SoC::ConstPtr &msg) { soc_factor = msg->factorSoC; }

void CtrlMaster::checkPlausability()
{
    // state 0 -> plausability on
    // state 1 -> plausability off

    if (!p_state && throttle < safety_gas && brake < safety_brake)
        plausability = 0;
    else if (p_state && throttle > safety_gas && brake > safety_brake)
        plausability = 1;
    else
        plausability = p_state;

    throttle = throttle * plausability;

    ctrl_msgs::PowerControl msg;
    msg.header.stamp = ros::Time::now();
    msg.frontLeftTorque = plausability;
    msg.frontRightTorque = plausability;
    msg.rearLeftTorque = plausability;
    msg.rearRightTorque = plausability;
    plausability_Pub.publish(msg);
}

void CtrlMaster::enableSafety()
{
    bool enables_motors = ((enable_trq[0] && enable_trq[1]) || !awd) && enable_trq[2] && enable_trq[3];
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
    for (size_t i = 0; i < 4; ++i)
        torque_enable[i] = enable_motor * enable_trq[i];
}

void CtrlMaster::whatIsLimiting() {}

void CtrlMaster::selectTargets()
{
    // Torque targets
    if (rb_enable)
    {
        trq[0] = rb_trq[0] * enable_cat * torque_enable[0];
        trq[1] = rb_trq[1] * enable_cat * torque_enable[1];
        trq[2] = rb_trq[2] * enable_cat * torque_enable[2];
        trq[3] = rb_trq[3] * enable_cat * torque_enable[3];
    }
    else
    {
        trq[0] = tv_trq[0] * enable_cat * torque_enable[0];
        trq[1] = tv_trq[1] * enable_cat * torque_enable[1];
        trq[2] = tv_trq[2] * enable_cat * torque_enable[2];
        trq[3] = tv_trq[3] * enable_cat * torque_enable[3];
    }

    // Velocity targets
    if (enable_tc)
    {
        vel[0] = tc_vel[0];
        vel[1] = tc_vel[1];
        vel[2] = tc_vel[2];
        vel[3] = tc_vel[3];
    }
    else
    {
        vel[0] = max_motor_vel;
        vel[1] = max_motor_vel;
        vel[2] = max_motor_vel;
        vel[3] = max_motor_vel;
    }

    // Power targets
    if (enable_pc)
    {
        pow[0] = pc_pow[0];
        pow[1] = pc_pow[1];
        pow[2] = pc_pow[2];
        pow[3] = pc_pow[3];
    }
    else
    {
        pow[0] = 0.0;
        pow[1] = 0.0;
        pow[2] = 0.0;
        pow[3] = 0.0;
    }

    // Regen power targets
    if (rb_enable)
    {
        gen_pow[0] = rb_gen_pow[0];
        gen_pow[1] = rb_gen_pow[1];
        gen_pow[2] = rb_gen_pow[2];
        gen_pow[3] = rb_gen_pow[3];
    }
    else
    {
        gen_pow[0] = 0.0;
        gen_pow[1] = 0.0;
        gen_pow[2] = 0.0;
        gen_pow[3] = 0.0;
    }
}

void CtrlMaster::safetyLimitations()
{
    // Apply limitations: positive and negative slope, ixt, soc, battery inverter and motor temperatures
}

void CtrlMaster::publish()
{
    // Publish
    shrd_msgs::MotorInput msg;
    msg.header.stamp = ros::Time::now();

    msg.targetTorque = trq[0];
    msg.setpointVelocity = vel[0];
    msg.motoringMaxPower = pow[0];
    msg.generatingMaxPower = gen_pow[0];
    flmotor_Pub.publish(msg);

    msg.targetTorque = trq[1];
    msg.setpointVelocity = vel[1];
    msg.motoringMaxPower = pow[1];
    msg.generatingMaxPower = gen_pow[1];
    frmotor_Pub.publish(msg);

    msg.targetTorque = trq[2];
    msg.setpointVelocity = vel[2];
    msg.motoringMaxPower = pow[2];
    msg.generatingMaxPower = gen_pow[2];
    rlmotor_Pub.publish(msg);

    msg.targetTorque = trq[3];
    msg.setpointVelocity = vel[3];
    msg.motoringMaxPower = pow[3];
    msg.generatingMaxPower = gen_pow[3];
    rrmotor_Pub.publish(msg);

    // Publish Master
    ctrl_msgs::Master msg_master;
    msg_master.header.stamp = ros::Time::now();
}