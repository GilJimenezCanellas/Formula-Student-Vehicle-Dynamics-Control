#include "../include/CtrlMaster.h"

#include "../include/utils/Subscribers.h"

namespace
{
    static const uint32_t TC_MASKS[4] = {TC_FL_ACTIVE, TC_FR_ACTIVE, TC_RL_ACTIVE, TC_RR_ACTIVE};
    static const uint32_t temp_motor_flags[4] = {TEMP_MOTOR_FL, TEMP_MOTOR_FR, TEMP_MOTOR_RL, TEMP_MOTOR_RR};
    static const uint32_t temp_pm_flags[4] = {TEMP_PM_FL, TEMP_PM_FR, TEMP_PM_RL, TEMP_PM_RR};
    static const uint32_t ixt_pm_flags[4] = {IXT_PM_FL, IXT_PM_FR, IXT_PM_RL, IXT_PM_RR};
    static const uint32_t fw_flags[4] = {FW_FL_ACTIVE, FW_FR_ACTIVE, FW_RL_ACTIVE, FW_RR_ACTIVE};
    constexpr float TC_HYST_ON = 0.0f;
    constexpr float TC_HYST_OFF = -50.0f;  // 50 rad/s ~= 500 rpm
}

CtrlMaster::CtrlMaster() {}

void CtrlMaster::setup(ros::NodeHandle *nh)
{
    // Load parameters
    nh->param<bool>("/CTRL/AWD", awd, true);
    nh->param<bool>("/CTRL/dv_mode", dv, false);
    nh->param<bool>("/CTRL/param/Simulation", simu_on, false);
    nh->param<double>("/CTRL/freq/CtrlMaster", freq, 100.0);
    nh->param<double>("/CTRL/vhcl/i", i, 9.05);
    nh->param<double>("/CTRL/vhcl/WheelRadius", r, 0.2032);
    nh->param<double>("/CTRL/safety/Gas", safety_gas, 0.1);
    nh->param<double>("/CTRL/safety/Brake", safety_brake, 0.35);
    nh->param<double>("/CTRL/safety/TempBatWarning", temp_bat_warning, 55.0);
    nh->param<double>("/CTRL/safety/TempBatLimit", temp_bat_limit, 60.0);
    nh->param<double>("/CTRL/safety/TempInverterWarning", temp_inv_warning, 105.0);
    nh->param<double>("/CTRL/safety/TempInverterLimit", temp_inv_limit, 110.0);
    nh->param<double>("/CTRL/safety/TempMotorWarning", temp_m_warning, 120.0);
    nh->param<double>("/CTRL/safety/TempMotorLimit", temp_m_limit, 130.0);
    nh->param<double>("/CTRL/safety/IxtWarning", ixt_warning, 1.8);
    nh->param<double>("/CTRL/safety/IxtLimit", ixt_limit, 1.9);
    nh->param<double>("/CTRL/safety/VmaxWarning", Vmax_warning, 3.95);
    nh->param<double>("/CTRL/safety/VmaxLimit", Vmax_limit, 4.05);

    subs = std::make_unique<Subscribers>(this, *nh);

    // Subscribers
    mode_Sub = nh->subscribe<ctrl_msgs::ModeParameters>("/CTRL/ModeParameters", 10, &CtrlMaster::modeCallback, this);

    // Publishers
    CtrlMaster_Pub = nh->advertise<ctrl_msgs::Master>("/CTRL/Master", 10, true);
    plausability_Pub = nh->advertise<ctrl_msgs::PowerControl>("/CTRL/Plausability", 10, true);
    status_lim_Pub = nh->advertise<shrd_msgs::StatusLimitation>("/CTRL/StatusLimitation", 10, true);
    flmotor_Pub = nh->advertise<shrd_msgs::MotorInput>("/CTRL/FrontLeftMotor", 10, true);
    frmotor_Pub = nh->advertise<shrd_msgs::MotorInput>("/CTRL/FrontRightMotor", 10, true);
    rlmotor_Pub = nh->advertise<shrd_msgs::MotorInput>("/CTRL/RearLeftMotor", 10, true);
    rrmotor_Pub = nh->advertise<shrd_msgs::MotorInput>("/CTRL/RearRightMotor", 10, true);

    ts = 1 / freq;            // sample time
    n_motors = (awd) ? 4 : 2; // number of motors
    ev = !dv;                 // EV or DV mode

    // Timers
    calculationTimer = nh->createTimer(ros::Duration(ts), &CtrlMaster::calculationTimerCallback, this);
    calculationTimer.stop();
}

void CtrlMaster::calculationTimerCallback(const ros::TimerEvent &event)
{
    enableStart();       // fill Trq_final_enable vector
    selectTargets();     // select the targets for the motors (trq, vel)
    safetyLimitations(); // apply individual and general limitations to the motors outputs
    statusLimitation();  // determine what is limiting the torque
    publish();           // publish the results
}

void CtrlMaster::modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg)
{
    enable_cat = (msg->EnableCAT) ? 1.0 : 0.0;
    enable_tv = msg->TVEnableMode;
    enable_rb = msg->RBEnableMode;
    enable_pc = msg->PCEnableMode;
    enable_tc = msg->TCEnableMode;
    Trq_m_max = msg->setpointTorque;                                   // Motor Torque max
    Trq_w_max = Trq_m_max * i;                                         // Wheel Torque max
    Fx_w_max = Trq_w_max / r;                                          // Wheel Force max
    Fx_v_max = Fx_w_max * n_motors;                                    // Vehicle Force max
    Vel_m_max = msg->desiredMaximumVelocity;                           // Maximum motor velocity in rad/s
    Trq_m_max_regen = msg->desiredMaximumRegenTorque / (n_motors * i); // Motor Regen Torque max (Nm)
    if (!callbacks_arrived)
    {
        bool essential_callbacks = tc_arrived && rb_arrived && pc_arrived && tv_arrived && battery_arrived;
        bool motor_callbacks = (!awd || (fl_arrived && fr_arrived)) && rl_arrived && rr_arrived;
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

void CtrlMaster::enableStart()
{
    if (!enable_start)
    {
        bool enables_motors = ((Trq_m_enable[0] && Trq_m_enable[1]) || !awd) && Trq_m_enable[2] && Trq_m_enable[3];
        if (dv)
            enable_start = enables_motors;
        else
            enable_start = (throttle <= 0.1) && enables_motors;

        for (size_t wheel = 0; wheel < 4; ++wheel)
            Trq_final_enable[wheel] = enable_start;
    }
    else
    {
        for (size_t wheel = 0; wheel < 4; ++wheel)
            Trq_final_enable[wheel] = Trq_m_enable[wheel];
    }
}

void CtrlMaster::selectTargets()
{
    // Torque targets
    if (command < 0.0)
    {
        Trq_m_ref[0] = enable_cat * Trq_final_enable[0] * std::max((tv_trq[0] + rb_trq[0]), -Trq_m_max_regen);
        Trq_m_ref[1] = enable_cat * Trq_final_enable[1] * std::max((tv_trq[1] + rb_trq[1]), -Trq_m_max_regen);
        Trq_m_ref[2] = enable_cat * Trq_final_enable[2] * std::max((tv_trq[2] + rb_trq[2]), -Trq_m_max_regen);
        Trq_m_ref[3] = enable_cat * Trq_final_enable[3] * std::max((tv_trq[3] + rb_trq[3]), -Trq_m_max_regen);
    }
    else if (command >= 0.0)
    {
        Trq_m_ref[0] = enable_cat * Trq_final_enable[0] * std::min((tv_trq[0] + pc_trq[0] + tc_trq[0]), Trq_m_max);
        Trq_m_ref[1] = enable_cat * Trq_final_enable[1] * std::min((tv_trq[1] + pc_trq[1] + tc_trq[1]), Trq_m_max);
        Trq_m_ref[2] = enable_cat * Trq_final_enable[2] * std::min((tv_trq[2] + pc_trq[2] + tc_trq[2]), Trq_m_max);
        Trq_m_ref[3] = enable_cat * Trq_final_enable[3] * std::min((tv_trq[3] + pc_trq[3] + tc_trq[3]), Trq_m_max);
    }

    for (size_t motor = 0; motor < n_motors; ++motor)
        prev_Vel_ref[motor] = Vel_m_ref[motor];

    // Velocity targets
    if (enable_tc)
    {
        Vel_m_ref[0] = std::min(tc_vel[0], Vel_m_max);
        Vel_m_ref[1] = std::min(tc_vel[1], Vel_m_max);
        Vel_m_ref[2] = std::min(tc_vel[2], Vel_m_max);
        Vel_m_ref[3] = std::min(tc_vel[3], Vel_m_max);
    }
    else
    {
        Vel_m_ref[0] = Vel_m_max;
        Vel_m_ref[1] = Vel_m_max;
        Vel_m_ref[2] = Vel_m_max;
        Vel_m_ref[3] = Vel_m_max;
    }
}

void CtrlMaster::safetyLimitations()
{
    status_lim = 0; // clear all limitations
    checkPlausability();
    checkTemperaturesBat();
    checkTemperaturesMotors();
    checkTemperaturesInverters();
    checkIxt();
    checkVmax();
    checkAngularVelocity();

    double general_factors = temp_factor_bat * Vmax_factor;
    if (command > 0) 
        general_factors *= plausability;

    Trq_m_ref[0] *= temp_factor_mot[0] * temp_factor_inverter[0] * ixt_factor[0] * vel_factor[0] * general_factors;
    Trq_m_ref[1] *= temp_factor_mot[1] * temp_factor_inverter[1] * ixt_factor[1] * vel_factor[0] * general_factors;
    Trq_m_ref[2] *= temp_factor_mot[2] * temp_factor_inverter[2] * ixt_factor[2] * vel_factor[1] * general_factors;
    Trq_m_ref[3] *= temp_factor_mot[3] * temp_factor_inverter[3] * ixt_factor[3] * vel_factor[1] * general_factors;
}

void CtrlMaster::checkPlausability()
{
    // state 0 -> plausability on | state 1 -> plausability off
    if (plausability == 1.0 && throttle > safety_gas && brake > safety_brake)
        plausability = 0.0;
    else if (plausability == 0.0 && throttle < safety_gas && brake < safety_brake)
        plausability = 1.0;

    ctrl_msgs::PowerControl msg;
    msg.header.stamp = ros::Time::now();
    msg.frontLeftTorque = plausability;
    msg.frontRightTorque = plausability;
    msg.rearLeftTorque = plausability;
    msg.rearRightTorque = plausability;
    plausability_Pub.publish(msg);

    if (plausability < 1.0)
        status_lim |= PLAUSABILITY;
}

void CtrlMaster::checkTemperaturesBat()
{
    // If we don't pass the datasheed modification by Melasta
    // if (command < 0.0)
    //     temp_factor_bat = (T_bat >= 45) ? 0.0 : (T_bat >= 40) ? (40 - T_bat) / 5 : 1.0;
    // else
    //     temp_factor_bat = (T_bat >= 60) ? 0.0 : (T_bat >= 55) ? (55 - T_bat) / 5 : 1.0;

    // otherwise
    temp_factor_bat = computeSafetyFactor(T_bat, temp_bat_warning, temp_bat_limit);

    if (temp_factor_bat < 1.0)
        status_lim |= TEMP_BATTERY;
}

void CtrlMaster::checkTemperaturesMotors()
{
    // Validat per Niklas Fischer (27-02-2025 - 08:48 - mail powertrain)
    for (size_t wheel = 0; wheel < 4; ++wheel)
    {
        temp_factor_mot[wheel] = computeSafetyFactor(Temp_m_actual[wheel], temp_m_warning, temp_m_limit);
        if (temp_factor_mot[wheel] < 1.0)
            status_lim |= temp_motor_flags[wheel];
    }
}

void CtrlMaster::checkTemperaturesInverters()
{
    // Validat per Default Value del Datasheed (0x2901 / 0x03 i 0x04 - CEAA0AA061ADevice.xml)
    for (size_t wheel = 0; wheel < 4; ++wheel)
    {
        temp_factor_inverter[wheel] = computeSafetyFactor(Temp_inv_actual[wheel], temp_inv_warning, temp_inv_limit);
        if (temp_factor_inverter[wheel] < 1.0)
            status_lim |= temp_pm_flags[wheel];
    }
}

void CtrlMaster::checkIxt()
{
    for (size_t wheel = 0; wheel < 4; ++wheel)
    {
        ixt_factor[wheel] = computeSafetyFactor(Ixt[wheel], ixt_warning, ixt_limit);
        if (ixt_factor[wheel] < 1.0)
            status_lim |= ixt_pm_flags[wheel];
    }
}

void CtrlMaster::checkAngularVelocity()
{
    if (command < 0)
    {
        // Activate regenerative braking if both axle motors exceed ~350 RPM
        double velocity_enable;
        if ((Vel_m_actual[0] > 350 * M_PI / 30 && Vel_m_actual[1] > 350 * M_PI / 30) ||
            (Vel_m_actual[2] > 350 * M_PI / 30 && Vel_m_actual[3] > 350 * M_PI / 30))
            velocity_enable = 1.0;
        else
            velocity_enable = 0.0;

        double min_vel_f = std::min(Vel_m_actual[0], Vel_m_actual[1]);
        double min_vel_r = std::min(Vel_m_actual[2], Vel_m_actual[3]);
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
    else
    {
        vel_factor[0] = 1.0;
        vel_factor[1] = 1.0;
    }

    if (vel_factor[0] < 1.0)
        status_lim |= ANGULAR_VEL_FRONT_REGEN;
    if (vel_factor[1] < 1.0)
        status_lim |= ANGULAR_VEL_REAR_REGEN;
}

void CtrlMaster::checkVmax()
{
    // More reliable to use max cell voltage than SoC
    if (command < 0)
        Vmax_factor = computeSafetyFactor(Vmax, Vmax_warning, Vmax_limit);
    else
        Vmax_factor = 1.0;

    if (Vmax_factor < 1.0)
        status_lim |= VMAX_REGEN;
}

void CtrlMaster::statusLimitation()
{
    // Detect traction control
    for (size_t wheel = 0; wheel < 4; ++wheel)
    {
        float diff = Vel_m_actual[wheel] - prev_Vel_ref[wheel];
        bool was_active = prev_status_lim_tc & TC_MASKS[wheel];

        if (!was_active && diff > TC_HYST_ON)
            prev_status_lim_tc |= TC_MASKS[wheel];
        else if (was_active && diff < TC_HYST_OFF)
            prev_status_lim_tc &= ~TC_MASKS[wheel];

        if (prev_status_lim_tc & TC_MASKS[wheel])
            status_lim |= TC_MASKS[wheel];
    }

    // Detect power limiter or intensity limiter
    if (pc_enable || rb_enable)
        status_lim |= POWER_INTENSITY_LIMITER;

    // Detect Field Weakening operation
    for (size_t motor = 0; motor < 4; ++motor)
        if (FW_active[motor])
            status_lim |= fw_flags[motor];

    if (status_lim != last_status_lim)
    {
        shrd_msgs::StatusLimitation msg;
        msg.header.stamp = ros::Time::now();
        msg.StatusLimitation = status_lim;
        status_lim_Pub.publish(msg);
        last_status_lim = status_lim;
    }
}

void CtrlMaster::publish()
{
    // Publish Motor Inputs
    shrd_msgs::MotorInput msg;
    msg.header.stamp = ros::Time::now();

    msg.targetTorque = Trq_m_ref[0];
    msg.setpointVelocity = Vel_m_ref[0];
    flmotor_Pub.publish(msg);

    msg.targetTorque = Trq_m_ref[1];
    msg.setpointVelocity = Vel_m_ref[1];
    frmotor_Pub.publish(msg);

    msg.targetTorque = Trq_m_ref[2];
    msg.setpointVelocity = Vel_m_ref[2];
    rlmotor_Pub.publish(msg);

    msg.targetTorque = Trq_m_ref[3];
    msg.setpointVelocity = Vel_m_ref[3];
    rrmotor_Pub.publish(msg);

    // Publish Master (Used for antiwinups)
    ctrl_msgs::Master msg_master;
    msg_master.header.stamp = ros::Time::now();

    msg_master.frontLeftTorque = Trq_m_ref[0];
    msg_master.frontRightTorque = Trq_m_ref[1];
    msg_master.rearLeftTorque = Trq_m_ref[2];
    msg_master.rearRightTorque = Trq_m_ref[3];
    CtrlMaster_Pub.publish(msg_master);
}