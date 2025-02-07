#include "../include/RegenerativeControl.h"

RegenerativeControl::RegenerativeControl() {}

void RegenerativeControl::setup(ros::NodeHandle *nh)
{
    // Load parameters
    nh->param<bool>("/CTRL/AWD", awd, true);
    nh->param<bool>("/CTRL/dv_mode", dv, false);
    nh->param<bool>("/CTRL/RB/doIdealCurve", ideal_curve, false);
    nh->param<bool>("/CTRL/param/Simulation", simu, false);
    nh->param<double>("/CTRL/freq/Braking", freq, 200.0);
    nh->param<double>("/CTRL/vhcl/m_dv", m_dv, 220.0);
    nh->param<double>("/CTRL/vhcl/m_ev", m_ev, 300.0);
    nh->param<double>("/CTRL/vhcl/lr", lr, 0.7944);
    nh->param<double>("/CTRL/vhcl/lf", lf, 0.7356);
    nh->param<double>("/CTRL/vhcl/i", i, 9.05);
    nh->param<double>("/CTRL/vhcl/tr", tr, 1.15);
    nh->param<double>("/CTRL/vhcl/tf", tf, 1.2);
    nh->param<double>("/CTRL/vhcl/WheelRadius", r, 0.2032);
    nh->param<double>("/CTRL/vhcl/g", g, 9.81);
    nh->param<double>("/CTRL/RB/BrakeEnable", brake_min, 0.2);
    nh->param<double>("/CTRL/RB/BrakeMax", brake_max, 0.7);
    nh->param<double>("/CTRL/RB/GasDisable", throttle_disable, 0.15);
    nh->param<double>("/CTRL/RB/IntensityControl/Imax", i_max, 30.0);
    nh->param<double>("/CTRL/RB/IntentityControl/Inominal", i_nominal, 15.0);
    nh->param<double>("/CTRL/RB/IntensityControl/Efficiency", efficiency, 1.0);
    nh->param<double>("/CTRL/RB/IntensityControl/Alpha", alpha, 0.1);

    // Publishers, subscribers and timers
    mode_Sub =
        nh->subscribe<ctrl_msgs::ModeParameters>("/CTRL/ModeParameters", 10, &RegenerativeControl::modeCallback, this);
    throttle_Sub = nh->subscribe<el_msgs::GeneralSensor>("/EL/Sensors/ThrottleEncoder", 10,
                                                         &RegenerativeControl::throttleCallback, this);
    as_commands_Sub =
        nh->subscribe<as_msgs::CarCommands>("/AS/C/commands", 10, &RegenerativeControl::asCommandsCallback, this);
    brake_Sub = nh->subscribe<el_msgs::GeneralSensor>("/EL/Sensors/BrakeEncoder", 10,
                                                      &RegenerativeControl::brakeCallback, this);
    pressures_Sub =
        nh->subscribe<shrd_msgs::Pressures>("/EL/Sensors/Pressures", 10, &RegenerativeControl::pressuresCallback, this);
    kinematic_Sub = nh->subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Kinematics", 10,
                                                         &RegenerativeControl::kinematicCallback, this);
    dynamic_Sub = nh->subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Dynamics", 10,
                                                       &RegenerativeControl::dynamicCallback, this);
    battery_Sub = nh->subscribe<el_msgs::BatteryStatus>("/EL/Accumulator/AccumulatorStatus", 10,
                                                        &RegenerativeControl::batteryStatusCallback, this);
    soc_Sub =
        nh->subscribe<shrd_msgs::StateOfCharge>("/EL/Accumulator/SoC", 10, &RegenerativeControl::socCallback, this);
    rrmotor_Sub = nh->subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/RearRightMotor", 10,
                                                        &RegenerativeControl::rrmotorCallback, this);
    rlmotor_Sub = nh->subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/RearLeftMotor", 10,
                                                        &RegenerativeControl::rlmotorCallback, this);
    frmotor_Sub = nh->subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/FrontRightMotor", 10,
                                                        &RegenerativeControl::frmotorCallback, this);
    flmotor_Sub = nh->subscribe<shrd_msgs::MotorOutput>("/EL/Inverter/FrontLeftMotor", 10,
                                                        &RegenerativeControl::flmotorCallback, this);
    RegenerativeControl_Pub = nh->advertise<ctrl_msgs::RegenerativeBrake>("/CTRL/RegenerativeBrake", 10, true);

    calculationTimer = nh->createTimer(ros::Duration(1 / freq), &RegenerativeControl::calculationTimerCallback, this);
    calculationTimer.stop();

    ts = 1 / freq;            // sample time
    n_motors = (awd) ? 4 : 2; // number of motors
    ev = (dv) ? false : true; // EV or DV mode
    m = (dv) ? m_dv : m_ev;   // vehicle mass
    t = (tr + tf) / 2;        // track width
    firstTime = true;
    efficiency = 1.0;
    peak_regen_timer = 0.0;

    Fz.resize(4);
    Vel_motor.resize(4);
    Trq_motor.resize(4);
    Pow_motor.resize(4);
    vx.resize(4);
    SA.resize(4);
    SR.resize(4);
    el_force.resize(4);
    Pow_limit.resize(4);
    trq.resize(4);
    hyd_trq.resize(4);
    safety.resize(4);
}

void RegenerativeControl::calculationTimerCallback(const ros::TimerEvent &event)
{
    if (regenEnable())
    {
        calculateSafetyLimitations();
        calculateMaxIntensity();
        calculateElectricDeceleration();
        calculateIdealTorque();
        calculateElectricTorque();
    }
    else
        noRegen();
    publish();
}

void RegenerativeControl::modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg)
{
    regen_enable = msg->RBEnableMode;
    Tc_max_regen = msg->desiredMaximumRegenTorque; // Maximum car regen torque (Nm)
    Tw_max_regen = Tc_max_regen / n_motors;        // Maximum wheel regen torque (Nm)
    Tm_max_regen = Tw_max_regen / i;               // Maximum motor regen torque (Nm)
    Fx_max_regen = Tc_max_regen / r;               // Maximum car regen force (N)
    if (firstTime)
    {
        calculationTimer.start();
        firstTime = false;
    }
}

void RegenerativeControl::throttleCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    if (ev)
        throttle = max(min((double)msg->SensorValue / 100.0, 1.0), 0.0);
}

void RegenerativeControl::asCommandsCallback(const as_msgs::CarCommands::ConstPtr &msg)
{
    if (dv)
    {
        throttle = max(min((double)msg->motor, 1.0), 0.0);
        brake = fabs(min(max((double)msg->motor, -1.0), 0.0));
    }
}

void RegenerativeControl::brakeCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    if (ev)
    {
        double brake_encoder = (double)msg->SensorValue / 100.0;
        if (brake_encoder > brake_min)
            brake = min((brake_encoder - brake_min) / (brake_max - brake_min), 1.0);
        else
            brake = 0.0;
    }
}

void RegenerativeControl::pressuresCallback(const shrd_msgs::Pressures::ConstPtr &msg)
{
    pressure_front = msg->BSEFront.SensorValue * (1e5);
    pressure_rear = msg->BSERear.SensorValue * (1e5);
}

void RegenerativeControl::kinematicCallback(const ctrl_msgs::Estimation::ConstPtr &msg)
{
    vxCOG = msg->vxCOG;

    vx[0] = msg->frontLeftVX;
    vx[1] = msg->frontRightVX;
    vx[2] = msg->rearLeftVX;
    vx[3] = msg->rearRightVX;

    SA[0] = msg->frontLeftSA;
    SA[1] = msg->frontRightSA;
    SA[2] = msg->rearLeftSA;
    SA[3] = msg->rearRightSA;

    SR[0] = msg->frontLeftSR;
    SR[1] = msg->frontRightSR;
    SR[2] = msg->rearLeftSR;
    SR[3] = msg->rearRightSR;
}

void RegenerativeControl::dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg)
{
    Fz[0] = msg->rearRightFZ;
    Fz[1] = msg->rearLeftFZ;
    Fz[2] = msg->frontRightFZ;
    Fz[3] = msg->frontLeftFZ;

    Fz_f = Fz[0] + Fz[1];
    Fz_r = Fz[2] + Fz[3];
    Fz_total = Fz_f + Fz_r;
}

void RegenerativeControl::batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg)
{
    V_bat = msg->Vbat;
    I_bat = msg->Current;
    P_bat = V_bat * I_bat;
    T_bat = msg->Tavg;
}

void RegenerativeControl::socCallback(const shrd_msgs::StateOfCharge::ConstPtr &msg) { soc = msg->soc; }

void RegenerativeControl::flmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg) { motorsCallback(msg, 0); }

void RegenerativeControl::frmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg) { motorsCallback(msg, 1); }

void RegenerativeControl::rlmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg) { motorsCallback(msg, 2); }

void RegenerativeControl::rrmotorCallback(const shrd_msgs::MotorOutput::ConstPtr &msg) { motorsCallback(msg, 3); }

void RegenerativeControl::motorsCallback(const shrd_msgs::MotorOutput::ConstPtr &msg, const int motor)
{
    Vel_motor[motor] = msg->actualVelocity;
    Trq_motor[motor] = msg->actualTorque;
    Pow_motor[motor] = msg->actualPower;
}

bool RegenerativeControl::regenEnable()
{
    bool velocity_enable = (Vel_motor[0] > 350 * M_PI / 30 && Vel_motor[1] > 350 * M_PI / 30) ||
                           (Vel_motor[2] > 350 * M_PI / 30 && Vel_motor[3] > 350 * M_PI / 30);

    return (throttle <= throttle_disable) && (brake > 0.0) && regen_enable && velocity_enable;
}

void RegenerativeControl::calculateSafetyLimitations()
{
    double soc_factor = (soc >= 95) ? 0.0 : (soc >= 90) ? (95 - soc) / 5 : 1.0;
    double temp_factor = (T_bat >= 60) ? 0.0 : (T_bat >= 55) ? (55 - T_bat) / 5 : 1.0;

    double min_vel_r = min(Vel_motor[0], Vel_motor[1]);
    double min_vel_f = min(Vel_motor[2], Vel_motor[3]);
    double vel_factor_r, vel_factor_f;

    if (min_vel_r < setpoint1)
        vel_factor_r = 0.0;
    else if (min_vel_r < setpoint2)
        vel_factor_r = 0.1 * (min_vel_r - setpoint1) / (setpoint2 - setpoint1);
    else if (min_vel_r < setpoint3)
        vel_factor_r = 0.9 * (min_vel_r - setpoint2) / (setpoint3 - setpoint2) + 0.1;
    else
        vel_factor_r = 1.0;

    if (min_vel_f < setpoint1)
        vel_factor_f = 0.0;
    else if (min_vel_f < setpoint2)
        vel_factor_f = 0.1 * (min_vel_f - setpoint1) / (setpoint2 - setpoint1);
    else if (min_vel_f < setpoint3)
        vel_factor_f = 0.9 * (min_vel_f - setpoint2) / (setpoint3 - setpoint2) + 0.1;
    else
        vel_factor_f = 1.0;

    safety[0] = safety[1] = soc_factor * temp_factor * vel_factor_f;
    safety[2] = safety[3] = soc_factor * temp_factor * vel_factor_r;
}

void RegenerativeControl::calculateMaxIntensity()
{
    // Select I max or I nominal
    if (I_bat >= i_max || peak_regen_timer >= 3.0 && I_bat >= i_nominal)
        peak_regen_timer += ts;
    else
        peak_regen_timer = 0.0;

    if (peak_regen_timer >= 2.5 && peak_regen_timer < 3.0)
        max_intensity = (peak_regen_timer - 2.5) * (i_nominal - i_max) / 0.5 + i_max;
    else if (peak_regen_timer >= 3.0)
        max_intensity = i_nominal;
    else
        max_intensity = i_max;

    // Estimate efficiency
    double P_motors = 0.0;
    for (size_t i = 0; i < 4; ++i)
        P_motors += Vel_motor[i] * Trq_motor[i];
    efficiency += alpha * (fabs(P_motors / P_bat) - efficiency);
    efficiency = max(min(efficiency, 1.3), 0.7);

    max_intensity = max_intensity * efficiency;
    max_power = max_intensity * V_bat;
}

void RegenerativeControl::calculateElectricDeceleration()
{
    double driver_target_dec = Fx_max_regen * brake / m;
    double max_dec = V_bat * max_intensity / (m * vxCOG); // max dec due to the intensity limit
    target_dec = min(driver_target_dec, max_dec);
}

void RegenerativeControl::calculateIdealTorque()
{
    calculateHydDeceleration();
    if (awd)
    {
        if (ideal_curve)
        {
            total_force_f = computeIdealForceFront(target_dec);
            el_force_f = min(total_force_f - hyd_force_f, Fx_max_regen / 2);
            if (el_force_f == Fx_max_regen / 2)
                target_dec = computeIdealDec(el_force_f + hyd_force_f);
            el_force_r = min(target_dec * m - hyd_force_f - hyd_force_r - el_force_f, target_dec * m / 2);
            el_force[0] = el_force[1] = el_force_f / 2;
            el_force[2] = el_force[3] = el_force_r / 2;
        }
        else
        {
            el_force[0] = min(target_dec * m * Fz_f / (2 * Fz_total) - hyd_force_f / 2, Tm_max_regen / r);
            el_force[1] = el_force[0];
            el_force[2] = min(target_dec * m * Fz_r / (2 * Fz_total) - hyd_force_r / 2, Tm_max_regen / r);
            el_force[3] = el_force[2];
        }
    }
    else
    {
        if (dv)
            el_force[2] = el_force[3] = target_dec * m / 2;
        else
        {
            if (brake < brake_max)
                el_force[2] = el_force[3] = target_dec * m / 2;
            else
            {
                target_dec = computeIdealDec(hyd_force_f);
                double el_force_hyd_start = (Tc_max_regen / r) * brake_max / 2;
                double ideal_electric_force = (target_dec * m - hyd_force_f - hyd_force_r) / 2;
                ideal_electric_force =
                    max(min(min(ideal_electric_force, el_force_hyd_start), target_dec * m / 2), target_dec * m / 2);
                el_force[2] = el_force[3] = ideal_electric_force;
            }
        }
        el_force[0] = el_force[1] = 0.0;
    }
}

void RegenerativeControl::calculateHydDeceleration()
{
    hyd_force_f = pressure_front * ac * nf * mud * rm / r;
    hyd_force_r = pressure_rear * ac * nr * mud * rm / r;
    hyd_dec = (hyd_force_f + hyd_force_r) / m;
}

double RegenerativeControl::computeIdealForceFront(const double &target_dec)
{
    return target_dec * m * (lr + h_cog * target_dec / g) / (lf + lr);
}

double RegenerativeControl::computeIdealDec(const double &force_front)
{
    return (-lr * g / 2 * h_cog) + sqrt(pow(lr * g / (2 * h_cog), 2) + ((lf + lr) * g / (m * h_cog)) * (force_front));
}

void RegenerativeControl::calculateElectricTorque()
{
    double total_trq = 0.0;
    for (size_t i = 0; i < 4; ++i)
    {
        trq[i] = el_force[i] * r * safety[i];
        total_trq += trq[i];
    }
    for (size_t i = 0; i < 4; ++i)
        Pow_limit[i] = max_power * trq[i] / total_trq;
}

void RegenerativeControl::noRegen()
{
    for (size_t i = 0; i < 4; ++i)
    {
        trq[i] = 0.0;
        Pow_limit[i] = 0.0;
    }
}

void RegenerativeControl::publish()
{
    ctrl_msgs::RegenerativeBrake msg;
    msg.header.stamp = ros::Time::now();
    msg.rearRightTorque = trq[0];
    msg.rearLeftTorque = trq[1];
    msg.frontRightTorque = trq[2];
    msg.frontLeftTorque = trq[3];
    msg.rearRightMaxGenPower = Pow_limit[0];
    msg.rearLeftMaxGenPower = Pow_limit[1];
    msg.frontRightMaxGenPower = Pow_limit[2];
    msg.frontLeftMaxGenPower = Pow_limit[3];

    RegenerativeControl_Pub.publish(msg);
}