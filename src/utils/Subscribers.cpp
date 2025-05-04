// subscribers.cpp
#include "../../include/utils/Subscribers.h"

Subscribers::Subscribers(TorqueVectoring *tv_ref, ros::NodeHandle &nh) : tv(tv_ref)
{
    steering_Sub =
        nh.subscribe<el_msgs::GeneralSensor>("/EL/Sensors/Steering", 10, &Subscribers::steeringCallback, this);
    throttle_Sub =
        nh.subscribe<el_msgs::GeneralSensor>("/EL/Sensors/ThrottleEncoder", 10, &Subscribers::throttleCallback, this);
    as_commands_Sub = nh.subscribe<as_msgs::CarCommands>("/AS/C/commands", 10, &Subscribers::asCommandsCallback, this);
    brake_Sub = nh.subscribe<el_msgs::GeneralSensor>("/EL/Sensors/BrakeEncoder", 10, &Subscribers::brakeCallback, this);
    imu_Sub = nh.subscribe<sensor_msgs::Imu>("/EL/Sensors/vectornav/IMU", 10, &Subscribers::imuCallback, this);
    kinematic_Sub =
        nh.subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Kinematics", 10, &Subscribers::kinematicCallback, this);
    dynamic_Sub =
        nh.subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Dynamics", 10, &Subscribers::dynamicCallback, this);
    flmotor_Sub =
        nh.subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/FrontLeftMotor", 1, &Subscribers::flmotorCallback, this);
    frmotor_Sub =
        nh.subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/FrontRightMotor", 1, &Subscribers::frmotorCallback, this);
    rlmotor_Sub =
        nh.subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/RearLeftMotor", 1, &Subscribers::rlmotorCallback, this);
    rrmotor_Sub =
        nh.subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/RearRightMotor", 1, &Subscribers::rrmotorCallback, this);
    battery_Sub = nh.subscribe<el_msgs::BatteryStatus>("/EL/Accumulator/AccumulatorStatus", 10,
                                                       &Subscribers::batteryStatusCallback, this);
    pressures_Sub =
        nh.subscribe<shrd_msgs::Pressures>("/EL/Sensors/Pressures", 10, &Subscribers::pressuresCallback, this);
    rb_Sub = nh.subscribe<ctrl_msgs::RegenerativeBrake>("/CTRL/RegenerativeBrake", 10, &Subscribers::rbCallback, this);
    carmode_Sub = nh.subscribe<shrd_msgs::CarMode>("/EL/Dashboard/CarMode", 10, &Subscribers::carModeCallback, this);
    R2D_subscriber = nh.subscribe<el_msgs::Enable>("/EL/R2DControl/R2DComplete", 10, &Subscribers::R2DCallback, this);

    nh.param<double>("/CTRL/safety/BrakeThMin", brake_min, 0.2);
    nh.param<double>("/CTRL/safety/BrakeThMax", brake_max, 0.7);
    nh.param<double>("/CTRL/safety/ThrottleThMin", throttle_min, 0.1);
    nh.param<double>("/CTRL/safety/ThrottleThMax", throttle_max, 0.9);
}

void Subscribers::steeringCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    tv->steering = msg->SensorValue;
    if (!tv->steering_arrived)
        tv->steering_arrived = true;
}

void Subscribers::throttleCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    if (tv->ev)
    {
        // Remap from the sensor values (throttle_min, throttle_max), to be (0.0, 1.0)
        double throttle_encoder = (double)msg->SensorValue / 100.0;
        if (throttle_encoder > throttle_min)
            tv->throttle = min((throttle_encoder - throttle_min) / (throttle_max - throttle_min), 1.0);
        else
            tv->throttle = 0.0;

        if (!tv->throttle_arrived)
            tv->throttle_arrived = true;
    }
}

void Subscribers::asCommandsCallback(const as_msgs::CarCommands::ConstPtr &msg)
{
    if (tv->dv)
    {
        tv->throttle = max(min((double)msg->motor, 1.0), 0.0);
        tv->brake = fabs(min(max((double)msg->motor, -1.0), 0.0));
        if (!tv->as_commands_arrived)
            tv->as_commands_arrived = true;
    }
}

void Subscribers::brakeCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    if (tv->ev)
    {
        // Remap from the sensor values (brake_min, brake_max), to be (0.0, 1.0)
        double brake_encoder = (double)msg->SensorValue / 100.0;
        if (brake_encoder > brake_min)
            tv->brake = min((brake_encoder - brake_min) / (brake_max - brake_min), 1.0);
        else
            tv->brake = 0.0;

        if (!tv->brake_arrived)
            tv->brake_arrived = true;
    }
}

void Subscribers::imuCallback(const sensor_msgs::Imu::ConstPtr &msg)
{
    tv->yawrate_actual = msg->angular_velocity.z;
    if (!tv->imu_arrived)
        tv->imu_arrived = true;
}

void Subscribers::kinematicCallback(const ctrl_msgs::Estimation::ConstPtr &msg)
{
    tv->vx = msg->vxCOG;
    if (!tv->kin_arrived)
        tv->kin_arrived = true;
}

void Subscribers::dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg)
{
    double Fz_fl = msg->frontLeftFZ;
    double Fz_fr = msg->frontRightFZ;
    double Fz_rl = msg->rearLeftFZ;
    double Fz_rr = msg->rearRightFZ;
    
    tv->Fz_w_actual[0] = Fz_fl;
    tv->Fz_w_actual[1] = Fz_fr;
    tv->Fz_w_actual[2] = Fz_rl;
    tv->Fz_w_actual[3] = Fz_rr;

    tv->Fz_left = Fz_fl + Fz_rl;
    tv->Fz_right = Fz_fr + Fz_rr;
    tv->Fz_front = Fz_fl + Fz_fr;
    tv->Fz_rear = Fz_rl + Fz_rr;
    tv->Fz_total = Fz_fl + Fz_fr + Fz_rl + Fz_rr;

    if (!tv->dyn_arrived)
        tv->dyn_arrived = true;
}

void Subscribers::flmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    motorsCallback(msg, 0);
    if (!tv->fl_arrived)
        tv->fl_arrived = true;
}

void Subscribers::frmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    motorsCallback(msg, 1);
    if (!tv->fr_arrived)
        tv->fr_arrived = true;
}

void Subscribers::rlmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    motorsCallback(msg, 2);
    if (!tv->rl_arrived)
        tv->rl_arrived = true;
}

void Subscribers::rrmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    motorsCallback(msg, 3);
    if (!tv->rr_arrived)
        tv->rr_arrived = true;
}

void Subscribers::motorsCallback(const shrd_msgs::MotorOutput::ConstPtr &msg, const int n_motor)
{
    tv->Vel_m_actual[n_motor] = msg->actualVelocity;
}

void Subscribers::pressuresCallback(const shrd_msgs::Pressures::ConstPtr &msg)
{
    tv->pressure_f = msg->BSEFront.SensorValue * 1e5;
    tv->pressure_r = msg->BSERear.SensorValue * 1e5;
    if (!tv->pressures_arrived)
        tv->pressures_arrived = true;
}

void Subscribers::batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg)
{
    tv->V_bat = msg->Vbat;
    if (!tv->battery_arrived)
        tv->battery_arrived = true;
}

void Subscribers::rbCallback(const ctrl_msgs::RegenerativeBrake::ConstPtr &msg)
{
    tv->intensity_target = msg->predictedIdc;
}

void Subscribers::carModeCallback(const shrd_msgs::CarMode::ConstPtr &msg)
{
    int mode = msg->carMode_;
    tv->carmode = min(10, mode);
}

void Subscribers::R2DCallback(const el_msgs::Enable::ConstPtr &msg)
{
    tv->r2d_enable = msg->Enable;
}