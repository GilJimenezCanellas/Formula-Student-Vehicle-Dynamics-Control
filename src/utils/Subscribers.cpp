// subscribers.cpp
#include "../../include/utils/Subscribers.h"
#include "../../include/TorqueVectoring.h"
#include <algorithm>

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
    AS_yawrate_Sub = nh.subscribe<as_msgs::Float32Stamped>("/AS/C/yawRateRef", 10, &Subscribers::asYawrateCallback, this);

    nh.param<double>("/CTRL/safety/BrakeThMin", brake_min, 0.2);
    nh.param<double>("/CTRL/safety/BrakeThMax", brake_max, 0.7);
    nh.param<double>("/CTRL/safety/ThrottleThMin", throttle_min, 0.1);
    nh.param<double>("/CTRL/safety/ThrottleThMax", throttle_max, 0.9);
}

void Subscribers::steeringCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    tv->steering = msg->SensorValue;
    markArrival(tv->steering_arrived);
}

void Subscribers::throttleCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    if (tv->ev)
    {
        // Remap from the sensor values (throttle_min, throttle_max), to be (0.0, 1.0)
        double throttle_encoder = (double)msg->SensorValue / 100.0;
        if (throttle_encoder > throttle_min)
            tv->throttle = std::min((throttle_encoder - throttle_min) / (throttle_max - throttle_min), 1.0);
        else
            tv->throttle = 0.0;
        markArrival(tv->throttle_arrived);
    }
}

void Subscribers::asCommandsCallback(const as_msgs::CarCommands::ConstPtr &msg)
{
    if (tv->dv)
    {
        tv->throttle = std::clamp((double)msg->motor, 0.0, 1.0);
        tv->brake = std::fabs(std::clamp((double)msg->motor, -1.0, 0.0));
        markArrival(tv->as_commands_arrived);
    }
}

void Subscribers::brakeCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    if (tv->ev)
    {
        // Remap from the sensor values (brake_min, brake_max), to be (0.0, 1.0)
        double brake_encoder = (double)msg->SensorValue / 100.0;
        if (brake_encoder > brake_min)
            tv->brake = std::min((brake_encoder - brake_min) / (brake_max - brake_min), 1.0);
        else
            tv->brake = 0.0;
        markArrival(tv->brake_arrived);
    }
}

void Subscribers::imuCallback(const sensor_msgs::Imu::ConstPtr &msg)
{
    tv->yawrate_actual = msg->angular_velocity.z;
    markArrival(tv->imu_arrived);
}

void Subscribers::kinematicCallback(const ctrl_msgs::Estimation::ConstPtr &msg)
{
    tv->vx = msg->vxCOG;
    markArrival(tv->kin_arrived);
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

    markArrival(tv->dyn_arrived);
}

void Subscribers::flmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    motorsCallback(msg, 0);
    markArrival(tv->fl_arrived);
}

void Subscribers::frmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    motorsCallback(msg, 1);
    markArrival(tv->fr_arrived);
}

void Subscribers::rlmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    motorsCallback(msg, 2);
    markArrival(tv->rl_arrived);
}

void Subscribers::rrmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg)
{
    motorsCallback(msg, 3);
    markArrival(tv->rr_arrived);
}

void Subscribers::motorsCallback(const shrd_msgs::MotorOutput::ConstPtr &msg, const int n_motor)
{
    tv->Vel_m_actual[n_motor] = msg->actualVelocity;
}

void Subscribers::pressuresCallback(const shrd_msgs::Pressures::ConstPtr &msg)
{
    tv->pressure_f = msg->BSEFront.SensorValue * 1e5;
    tv->pressure_r = msg->BSERear.SensorValue * 1e5;
    markArrival(tv->pressures_arrived);
}

void Subscribers::batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg)
{
    tv->V_bat = msg->Vbat;
    markArrival(tv->battery_arrived);
}

void Subscribers::rbCallback(const ctrl_msgs::RegenerativeBrake::ConstPtr &msg)
{
    tv->intensity_target = msg->predictedIdc;
}

void Subscribers::carModeCallback(const shrd_msgs::CarMode::ConstPtr &msg)
{
    int mode = msg->carMode_;
    tv->carmode = std::min(10, mode);
}

void Subscribers::R2DCallback(const el_msgs::Enable::ConstPtr &msg)
{
    tv->r2d_enable = msg->Enable;
}

void Subscribers::asYawrateCallback(const as_msgs::Float32Stamped::ConstPtr &msg)
{
    tv->as_yawrate_ref = msg->data;
}
