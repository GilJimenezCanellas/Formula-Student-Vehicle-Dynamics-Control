// subscribers.cpp
#include "../../include/utils/Subscribers.h"

#include "../../include/CtrlMaster.h"

Subscribers::Subscribers(CtrlMaster *ctrl_ref, ros::NodeHandle &nh) : ctrl(ctrl_ref)
{
    throttle_Sub =
        nh.subscribe<el_msgs::GeneralSensor>("/EL/Sensors/ThrottleEncoder", 10, &Subscribers::throttleCallback, this);
    brake_Sub = nh.subscribe<shrd_msgs::Pressures>("/EL/Sensors/BrakeEncoder", 10, &Subscribers::brakeCallback, this);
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
    ixt_front_Sub = nh.subscribe<shrd_msgs::IxT>("/EL/InverterFront/IxTLoad", 10, &Subscribers::ixtFrontCallback, this);
    ixt_rear_Sub = nh.subscribe<shrd_msgs::IxT>("/EL/InverterRear/IxTLoad", 10, &Subscribers::ixtRearCallback, this);
    R2D_subscriber = nh.subscribe<el_msgs::Enable>("/EL/R2DControl/R2DComplete", 10, &Subscribers::R2DCallback, this);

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
            ctrl->throttle = std::min((throttle_encoder - throttle_min) / (throttle_max - throttle_min), 1.0);
        else
            ctrl->throttle = 0.0;
        markArrival(ctrl->throttle_arrived);
    }
}

void Subscribers::asCommCallback(const as_msgs::CarCommands::ConstPtr &msg)
{
    if (ctrl->dv)
    {
        ctrl->throttle = std::clamp((double)msg->motor, 0.0, 1.0);
        markArrival(ctrl->as_commands_arrived);
    }
}

// void Subscribers::brakeCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
// {
//     if (ctrl->ev)
//     {
//         // Remap from the sensor values (brake_min, brake_max), to be (0.0, 1.0)
//         double brake_encoder = (double)msg->SensorValue / 100.0;
//         if (brake_encoder > brake_min)
//             ctrl->brake = std::min((brake_encoder - brake_min) / (brake_max - brake_min), 1.0);
//         else
//             ctrl->brake = 0.0;
//         markArrival(ctrl->brake_arrived);
//     }
// }

void Subscribers::brakeCallback(const shrd_msgs::Pressures::ConstPtr &msg)
{
    if (ctrl->ev)
    {
        ctrl->brake = msg->BSEFront.SensorValue * 1e5;
        markArrival(ctrl->brake_arrived);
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

    markArrival(ctrl->tc_arrived);
}

void Subscribers::rbCallback(const ctrl_msgs::RegenerativeBrake::ConstPtr &msg)
{
    ctrl->rb_trq[0] = msg->frontLeftTorque;
    ctrl->rb_trq[1] = msg->frontRightTorque;
    ctrl->rb_trq[2] = msg->rearLeftTorque;
    ctrl->rb_trq[3] = msg->rearRightTorque;

    ctrl->rb_enable = msg->RBEnable;
    markArrival(ctrl->rb_arrived);
}

void Subscribers::pcCallback(const ctrl_msgs::PowerControl::ConstPtr &msg)
{
    ctrl->pc_trq[0] = msg->frontLeftTorque;
    ctrl->pc_trq[1] = msg->frontRightTorque;
    ctrl->pc_trq[2] = msg->rearLeftTorque;
    ctrl->pc_trq[3] = msg->rearRightTorque;

    ctrl->pc_enable = msg->enablePC;
    markArrival(ctrl->pc_arrived);
}

void Subscribers::tvCallback(const ctrl_msgs::TorqueVectoring::ConstPtr &msg)
{
    ctrl->tv_trq[0] = msg->frontLeftTorque;
    ctrl->tv_trq[1] = msg->frontRightTorque;
    ctrl->tv_trq[2] = msg->rearLeftTorque;
    ctrl->tv_trq[3] = msg->rearRightTorque;
    ctrl->command = msg->command;
    markArrival(ctrl->tv_arrived);
}

void Subscribers::flmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    motorsCallback(msg, 0);
    markArrival(ctrl->fl_arrived);
}

void Subscribers::frmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    motorsCallback(msg, 1);
    markArrival(ctrl->fr_arrived);
}

void Subscribers::rlmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    motorsCallback(msg, 2);
    markArrival(ctrl->rl_arrived);
}

void Subscribers::rrmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    motorsCallback(msg, 3);
    markArrival(ctrl->rr_arrived);
}

void Subscribers::motorsCallback(const shrd_msgs::MotorOutput::ConstPtr &msg, const int n_motor)
{
    ctrl->Trq_m_actual[n_motor] = msg->actualTorque;
    ctrl->Vel_m_actual[n_motor] = msg->actualVelocity;
    ctrl->Trq_m_enable[n_motor] = msg->torqueEnable;
    ctrl->Temp_m_actual[n_motor] = msg->motorTemperature;
    ctrl->Temp_inv_actual[n_motor] = msg->inverterTemperature;
    ctrl->FW_active[n_motor] = msg->FWActive;
}

void Subscribers::batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg)
{
    ctrl->T_bat = msg->Tmax;
    markArrival(ctrl->battery_arrived);
}

void Subscribers::socCallback(const shrd_msgs::StateOfCharge::ConstPtr &msg)
{
    ctrl->SoC = msg->soc;
    markArrival(ctrl->soc_arrived);
}

void Subscribers::ixtFrontCallback(const shrd_msgs::IxT::ConstPtr &msg)
{
    ctrl->Ixt[0] = msg->IxTLeft;
    ctrl->Ixt[1] = msg->IxTRight;
}

void Subscribers::ixtRearCallback(const shrd_msgs::IxT::ConstPtr &msg)
{
    ctrl->Ixt[2] = msg->IxTLeft;
    ctrl->Ixt[3] = msg->IxTRight;
}

void Subscribers::R2DCallback(const el_msgs::Enable::ConstPtr &msg)
{
    ctrl->enable_start = ctrl->simu_on || msg->Enable;
}