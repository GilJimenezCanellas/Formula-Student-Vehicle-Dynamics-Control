#include "../include/CtrlMaster.h"
#include "../include/utils/Subscribers.h"

CtrlMaster::CtrlMaster() {}

void CtrlMaster::setup(ros::NodeHandle *nh)
{
    // Load parameters
    nh->param<bool>("/CTRL/AWD", awd, true);
    nh->param<bool>("/CTRL/dv_mode", dv, false);
    nh->param<double>("/CTRL/freq/CtrlMaster", freq, 100.0);
    nh->param<double>("/CTRL/vhcl/i", i, 9.05);
    nh->param<double>("/CTRL/vhcl/WheelRadius", r, 0.2032);
    nh->param<double>("/CTRL/safety/Gas", safety_gas, 0.1);
    nh->param<double>("/CTRL/safety/Brake", safety_brake, 0.35);
    nh->param<double>("/CTRL/SoC/NegLimit", soc_neg_limit, 95.0);

    subs = new Subscribers(this, *nh);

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
    first_time = true;
    first_time_enable_motors = false;
    first_time_throttle = false;
    plausability = 1;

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
    battery_arrived = false;

    // Timers
    calculationTimer = nh->createTimer(ros::Duration(ts), &CtrlMaster::calculationTimerCallback, this);
    calculationTimer.stop();

    Trq_m_actual.resize(4);
    Vel_m_actual.resize(4);
    Trq_m_enable.resize(4);
    Temp_m_actual.resize(4);
    Temp_inv_actual.resize(4);
    FW_active.resize(4);
    tc_trq.resize(4);
    tc_vel.resize(4);
    rb_trq.resize(4);
    pc_trq.resize(4);
    tv_trq.resize(4);
    Trq_m_ref.resize(4);
    Vel_m_ref.resize(4);
    prev_Vel_ref.resize(4);
    Trq_final_enable.resize(4);
    temp_factor_mot.resize(4);
    temp_factor_inverter.resize(4);
    ixt_factor.resize(4);
    Ixt.resize(4);
    vel_factor.resize(2);
}

void CtrlMaster::calculationTimerCallback(const ros::TimerEvent &event)
{
    enableStart();       // fill Trq_final_enable vector
    selectTargets();     // select the targets for the motors (trq, vel)
    safetyLimitations(); // apply individual and general limitations to the motors outputs
    statusLimitation();    // determine what is limiting the torque
    publish();           // publish the results
}

void CtrlMaster::modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg)
{
    enable_cat = (msg->EnableCAT) ? 1.0 : 0.0;
    enable_tv = msg->TVEnableMode;
    enable_rb = msg->RBEnableMode;
    enable_pc = msg->PCEnableMode;
    enable_tc = msg->TCEnableMode;
    Trq_m_max = msg->setpointTorque;                                    // Motor Torque max
    Trq_w_max = Trq_m_max * i;                                          // Wheel Torque max
    Fx_w_max = Trq_w_max / r;                                           // Wheel Force max
    Fx_v_max = Fx_w_max * n_motors;                                     // Vehicle Force max
    Vel_m_max = msg->desiredMaximumVelocity;                            // Maximum motor velocity in rad/s
    Trq_m_max_regen = msg->desiredMaximumRegenTorque / (n_motors * i);  // Motor Regen Torque max (Nm)
    if (!callbacks_arrived)
    {
        bool essential_callbacks =
            tc_arrived && rb_arrived && pc_arrived && tv_arrived && battery_arrived;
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
    {
        bool trq_final_enable = enable_motor * Trq_m_enable[wheel];
        Trq_final_enable[wheel] = (trq_final_enable) ? 1.0 : 0.0;
    }
}

void CtrlMaster::selectTargets()
{
    // Torque targets
    if (command < 0.0)
    {
        Trq_m_ref[0] = enable_cat * Trq_final_enable[0] * max((tv_trq[0] + rb_trq[0]), -Trq_m_max_regen);
        Trq_m_ref[1] = enable_cat * Trq_final_enable[1] * max((tv_trq[1] + rb_trq[1]), -Trq_m_max_regen);
        Trq_m_ref[2] = enable_cat * Trq_final_enable[2] * max((tv_trq[2] + rb_trq[2]), -Trq_m_max_regen);
        Trq_m_ref[3] = enable_cat * Trq_final_enable[3] * max((tv_trq[3] + rb_trq[3]), -Trq_m_max_regen);
    }
    else if (command >= 0.0)
    {
        Trq_m_ref[0] = enable_cat * Trq_final_enable[0] * min((tv_trq[0] + pc_trq[0] + tc_trq[0]), Trq_m_max);
        Trq_m_ref[1] = enable_cat * Trq_final_enable[1] * min((tv_trq[1] + pc_trq[1] + tc_trq[1]), Trq_m_max);
        Trq_m_ref[2] = enable_cat * Trq_final_enable[2] * min((tv_trq[2] + pc_trq[2] + tc_trq[2]), Trq_m_max);
        Trq_m_ref[3] = enable_cat * Trq_final_enable[3] * min((tv_trq[3] + pc_trq[3] + tc_trq[3]), Trq_m_max);
    }

    for (size_t motor; motor < n_motors; ++motor)
        prev_Vel_ref[motor] = Vel_m_ref[motor];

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
}

void CtrlMaster::safetyLimitations()
{
    status_lim = 0; // clear all limitations
    checkPlausability();
    checkTemperaturesBat();
    checkTemperaturesMotors();
    checkTemperaturesInverters();
    checkIxt();
    checkSoc();
    checkAngularVelocity();

    double general_factors = plausability * temp_factor_bat * soc_factor;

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
    else
        plausability = plausability;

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
    temp_factor_bat = (T_bat >= 60) ? 0.0 : (T_bat >= 55) ? (55 - T_bat) / 5 : 1.0;

    if (temp_factor_bat < 1.0)
        status_lim |= TEMP_BATTERY;
}

void CtrlMaster::checkTemperaturesMotors()
{
    // Validat per Niklas Fischer (27-02-2025 - 08:48 - mail powertrain)
    for (int wheel = 0; wheel < 4; ++wheel)
    {
        temp_factor_mot[wheel] = (Temp_m_actual[wheel] >= 130) ? 0.0 :
                                 (Temp_m_actual[wheel] >= 120) ? 1.0 + (120 - Temp_m_actual[wheel]) / 10 :
                                                                 1.0;
        if (temp_factor_mot[wheel] < 1.0)
        {
            switch (wheel)
            {
                case 0:
                    status_lim |= TEMP_MOTOR_FL;
                    break;
                case 1:
                    status_lim |= TEMP_MOTOR_FR;
                    break;
                case 2:
                    status_lim |= TEMP_MOTOR_RL;
                    break;
                case 3:
                    status_lim |= TEMP_MOTOR_RR;
                    break;
                default:
                    break;
            }
        }
    }
}

void CtrlMaster::checkTemperaturesInverters()
{
    // Validat per Default Value del Datasheed (0x2901 / 0x03 i 0x04 - CEAA0AA061ADevice.xml)
    for (int wheel = 0; wheel < 4; ++wheel)
    {
        temp_factor_inverter[wheel] = (Temp_inv_actual[wheel] >= 105) ? 0.0 :
                                      (Temp_inv_actual[wheel] >= 100) ? 1.0 + (100 - Temp_inv_actual[wheel]) / 5 :
                                                                        1.0;
        if (temp_factor_inverter[wheel] < 1.0)
        {
            switch (wheel)
            {
                case 0:
                    status_lim |= TEMP_PM_FL;
                    break;
                case 1:
                    status_lim |= TEMP_PM_FR;
                    break;
                case 2:
                    status_lim |= TEMP_PM_RL;
                    break;
                case 3:
                    status_lim |= TEMP_PM_RR;
                    break;
                default:
                    break;
            }
        }
    }
}

void CtrlMaster::checkIxt()
{
    for (int wheel = 0; wheel < 4; ++wheel)
    {
        ixt_factor[wheel] = (Ixt[wheel] >= 1.9) ? 0.0 :
                            (Ixt[wheel] >= 1.8) ? 1.0 + (1.8 - Ixt[wheel]) / 0.1 :
                                                  1.0;
        if (ixt_factor[wheel] < 1.0)
        {
            switch (wheel)
            {
                case 0:
                    status_lim |= IXT_PM_FL;
                    break;
                case 1:
                    status_lim |= IXT_PM_FR;
                    break;
                case 2:
                    status_lim |= IXT_PM_RL;
                    break;
                case 3:
                    status_lim |= IXT_PM_RR;
                    break;
                default:
                    break;
            }
        }
    }
}

void CtrlMaster::checkAngularVelocity()
{
    if (command < 0)
    {
        double velocity_enable;
        if ((Vel_m_actual[0] > 350 * M_PI / 30 && Vel_m_actual[1] > 350 * M_PI / 30) ||
            (Vel_m_actual[2] > 350 * M_PI / 30 && Vel_m_actual[3] > 350 * M_PI / 30))
            velocity_enable = 1.0;
        else
            velocity_enable = 0.0;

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

void CtrlMaster::checkSoc()
{
    if (command < 0) 
        // More reliable to use max cell voltage than SoC 
        // (SoC is initialy calculated with Vmin, and estimated with current integral)
        // soc_factor = (soc >= soc_neg_limit) ? 0.0 : (soc >= soc_neg_limit - 5.0) ? (soc_neg_limit - soc) / 5.0 : 1.0;
        soc_factor = (V_max >= 4.1) ? 0.0 : (V_max >= 4.0) ? (4.1 - V_max) / 0.1 : 1.0;
    else
        soc_factor = 1.0;

    if (soc_factor < 1.0)
        status_lim |= SOC_REGEN;
}

void CtrlMaster::statusLimitation()
{
    // Detect traction control 
    if (Vel_m_actual[0] > prev_Vel_ref[0])
        status_lim |= TC_FL_ACTIVE;
    if (Vel_m_actual[1] > prev_Vel_ref[1])
        status_lim |= TC_FR_ACTIVE;
    if (Vel_m_actual[2] > prev_Vel_ref[2])
        status_lim |= TC_RL_ACTIVE;
    if (Vel_m_actual[3] > prev_Vel_ref[3])
        status_lim |= TC_RR_ACTIVE;

    // Detect power limiter or intensity limiter
    if (pc_enable || rb_enable)
        status_lim |= POWER_INTENSITY_LIMITER;
    
    // Detect Field Weakening operation
    if (FW_active[0])
        status_lim |= FW_FL_ACTIVE;
    if (FW_active[1])
        status_lim |= FW_FR_ACTIVE;
    if (FW_active[2])
        status_lim |= FW_RL_ACTIVE;
    if (FW_active[3])
        status_lim |= FW_RR_ACTIVE;

    shrd_msgs::StatusLimitation msg;
    msg.header.stamp = ros::Time::now();
    msg.StatusLimitation = status_lim;
    status_lim_Pub.publish(msg);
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