// subscribers.cpp
#include "../../include/utils/Subscribers.h"

Subscribers::Subscribers(CtrlMaster *ctrl_ref, ros::NodeHandle &nh) : ctrl(ctrl_ref)
{
    throttle_Sub =
        nh.subscribe<el_msgs::GeneralSensor>("/EL/Sensors/ThrottleEncoder", 10, &Subscribers::throttleCallback, this);
    brake_Sub = nh.subscribe<el_msgs::GeneralSensor>("/EL/Sensors/BrakeEncoder", 10, &Subscribers::brakeCallback, this);
    as_comm_Sub = nh.subscribe<as_msgs::CarCommands>("/AS/C/commands", 10, &Subscribers::asCommCallback, this);
    tc_Sub = nh.subscribe<ctrl_msgs::TractionControl>("/CTRL/TractionControl", 10, &Subscribers::tcCallback, this);
    rb_Sub = nh.subscribe<ctrl_msgs::RegenerativeBrake>("/CTRL/RegenerativeBrake", 10, &Subscribers::rbCallback, this);
    pc_Sub = nh.subscribe<ctrl_msgs::PowerControl>("/CTRL/PowerControl", 10, &Subscribers::pcCallback, this);
    tv_Sub = nh.subscribe<ctrl_msgs::TorqueVectoring>("/CTRL/TorqueVectoring", 10, &Subscribers::tvCallback, this);
    flmotor_Sub =
        nh.subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/FrontLeftMotor", 10, &Subscribers::flmotorCallback, this);
    frmotor_Sub =
        nh.subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/FrontRightMotor", 10, &Subscribers::frmotorCallback, this);
    rlmotor_Sub =
        nh.subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/RearLeftMotor", 10, &Subscribers::rlmotorCallback, this);
    rrmotor_Sub =
        nh.subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/RearRightMotor", 10, &Subscribers::rrmotorCallback, this);
    battery_Sub = nh.subscribe<el_msgs::BatteryStatus>("/EL/Accumulator/AccumulatorStatus", 10,
                                                        &Subscribers::batteryStatusCallback, this);
    soc_Sub = nh.subscribe<shrd_msgs::StateOfCharge>("/EL/Accumulator/SoC", 10, &Subscribers::socCallback, this);
    ixt_front_Sub = nh.subscribe<std_msgs::Float64MultiArray>("/EL/InverterFront/IxTLoad", 10, &Subscribers::ixtFrontCallback, this);
    ixt_rear_Sub = nh.subscribe<std_msgs::Float64MultiArray>("/EL/InverterRear/IxTLoad", 10, &Subscribers::ixtRearCallback, this);

    nh.param<double>("/CTRL/safety/BrakeThMin", brake_min, 0.2);
    nh.param<double>("/CTRL/safety/BrakeThMax", brake_max, 0.7);
    nh.param<double>("/CTRL/safety/ThrottleThMin", throttle_min, 0.1);
    nh.param<double>("/CTRL/safety/ThrottleThMax", throttle_max, 0.9);
}

void Subscribers::throttleCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    if (ctrl->ev)
    {
        // Remap from the sensor values (throttle_min, throttle_max), to be (0.0, 1.0)
        double throttle_encoder = (double)msg->SensorValue / 100.0;
        if (throttle_encoder > throttle_min)
            ctrl->throttle = min((throttle_encoder - throttle_min) / (throttle_max - throttle_min), 1.0);
        else
            ctrl->throttle = 0.0;

        if (!ctrl->throttle_arrived)
            ctrl->throttle_arrived = true;
    }
}

void Subscribers::asCommCallback(const as_msgs::CarCommands::ConstPtr &msg)
{
    if (ctrl->dv)
    {
        ctrl->throttle = max(min((double)msg->motor, 1.0), 0.0);
        if (!ctrl->as_commands_arrived)
            ctrl->as_commands_arrived = true;
    }
}

void Subscribers::brakeCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    if (ctrl->ev)
    {
        // Remap from the sensor values (brake_min, brake_max), to be (0.0, 1.0)
        double brake_encoder = (double)msg->SensorValue / 100.0;
        if (brake_encoder > brake_min)
            ctrl->brake = min((brake_encoder - brake_min) / (brake_max - brake_min), 1.0);
        else
            ctrl->brake = 0.0;

        if (!ctrl->brake_arrived)
            ctrl->brake_arrived = true;
    }
}

void Subscribers::tcCallback(const ctrl_msgs::TractionControl::ConstPtr &msg)
{
    ctrl->tc_trq[0] = msg->frontLeftMaxTorque;
    ctrl->tc_trq[1] = msg->frontRightMaxTorque;
    ctrl->tc_trq[2] = msg->rearLeftMaxTorque;
    ctrl->tc_trq[3] = msg->rearRightMaxTorque;

    ctrl->tc_vel[0] = msg->frontLeftMaxAngularVelocity;
    ctrl->tc_vel[1] = msg->frontRightMaxAngularVelocity;
    ctrl->tc_vel[2] = msg->rearLeftMaxAngularVelocity;
    ctrl->tc_vel[3] = msg->rearRightMaxAngularVelocity;

    if (!ctrl->tc_arrived)
        ctrl->tc_arrived = true;
}

void Subscribers::rbCallback(const ctrl_msgs::RegenerativeBrake::ConstPtr &msg)
{
    ctrl->rb_trq[0] = msg->frontLeftTorque;
    ctrl->rb_trq[1] = msg->frontRightTorque;
    ctrl->rb_trq[2] = msg->rearLeftTorque;
    ctrl->rb_trq[3] = msg->rearRightTorque;

    ctrl->rb_enable = msg->RBEnable;
    if (!ctrl->rb_arrived)
        ctrl->rb_arrived = true;
}

void Subscribers::pcCallback(const ctrl_msgs::PowerControl::ConstPtr &msg)
{
    ctrl->pc_trq[0] = msg->frontLeftTorque;
    ctrl->pc_trq[1] = msg->frontRightTorque;
    ctrl->pc_trq[2] = msg->rearLeftTorque;
    ctrl->pc_trq[3] = msg->rearRightTorque;

    ctrl->pc_enable = msg->enablePC;
    if (!ctrl->pc_arrived)
        ctrl->pc_arrived = true;
}

void Subscribers::tvCallback(const ctrl_msgs::TorqueVectoring::ConstPtr &msg)
{
    ctrl->tv_trq[0] = msg->frontLeftTorque;
    ctrl->tv_trq[1] = msg->frontRightTorque;
    ctrl->tv_trq[2] = msg->rearLeftTorque;
    ctrl->tv_trq[3] = msg->rearRightTorque;
    ctrl->command = msg->command;
    if (!ctrl->tv_arrived)
        ctrl->tv_arrived = true;
}

void Subscribers::flmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    ctrl->Trq_m_actual[0] = msg->actualTorque;
    ctrl->Vel_m_actual[0] = msg->actualVelocity;
    ctrl->Trq_m_enable[0] = msg->torqueEnable;
    ctrl->Temp_m_actual[0] = msg->motorTemperature;
    ctrl->Temp_inv_actual[0] = msg->inverterTemperature;
    ctrl->FW_active[0] = msg->FWActive;
    if (!ctrl->fl_arrived)
        ctrl->fl_arrived = true;
}

void Subscribers::frmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    ctrl->Trq_m_actual[1] = msg->actualTorque;
    ctrl->Vel_m_actual[1] = msg->actualVelocity;
    ctrl->Trq_m_enable[1] = msg->torqueEnable;
    ctrl->Temp_m_actual[1] = msg->motorTemperature;
    ctrl->Temp_inv_actual[1] = msg->inverterTemperature;
    ctrl->FW_active[1] = msg->FWActive;
    if (!ctrl->fr_arrived)
        ctrl->fr_arrived = true;
}

void Subscribers::rlmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    ctrl->Trq_m_actual[2] = msg->actualTorque;
    ctrl->Vel_m_actual[2] = msg->actualVelocity;
    ctrl->Trq_m_enable[2] = msg->torqueEnable;
    ctrl->Temp_m_actual[2] = msg->motorTemperature;
    ctrl->Temp_inv_actual[2] = msg->inverterTemperature;
    ctrl->FW_active[2] = msg->FWActive;
    if (!ctrl->rl_arrived)
        ctrl->rl_arrived = true;
}

void Subscribers::rrmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    ctrl->Trq_m_actual[3] = msg->actualTorque;
    ctrl->Vel_m_actual[3] = msg->actualVelocity;
    ctrl->Trq_m_enable[3] = msg->torqueEnable;
    ctrl->Temp_m_actual[3] = msg->motorTemperature;
    ctrl->Temp_inv_actual[3] = msg->inverterTemperature;
    ctrl->FW_active[3] = msg->FWActive;
    if (!ctrl->rr_arrived)
        ctrl->rr_arrived = true;
}

void Subscribers::batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg)
{
    ctrl->T_bat = msg->Tmax;
    ctrl->V_max = msg->Vmax;
    if (!ctrl->battery_arrived)
        ctrl->battery_arrived = true;
}

void Subscribers::socCallback(const shrd_msgs::StateOfCharge::ConstPtr &msg)
{
    ctrl->soc = msg->soc;
}

void Subscribers::ixtFrontCallback(const std_msgs::Float64MultiArray::ConstPtr &msg)
{
    for (size_t i = 0; i < 2; ++i)
        ctrl->Ixt[i] = msg->data[i];
}

void Subscribers::ixtRearCallback(const std_msgs::Float64MultiArray::ConstPtr &msg)
{
    for (size_t i = 0; i < 2; ++i)
        ctrl->Ixt[i + 2] = msg->data[i];
}