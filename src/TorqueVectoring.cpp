#include "../include/TorqueVectoring.h"
#include "../include/utils/Subscribers.h"
#include "../include/modules/IdealBraking.h"

TorqueVectoring::TorqueVectoring() {}

void TorqueVectoring::setup(ros::NodeHandle *nh)
{
    string path;
    // Load parameters
    nh->param<string>("/CTRL/safety/path", path, "/home/gil/bcnemotorsport/src/CTRL/cat17x/");
    nh->param<bool>("/CTRL/AWD", awd, true);
    nh->param<bool>("/CTRL/dv_mode", dv, false);
    nh->param<bool>("/CTRL/TV/BrakeVectoring", brake_vectoring, false);
    nh->param<bool>("/CTRL/TV/IdealCurve", ideal_curve, false);
    nh->param<int>("/CTRL/TV/Tuning", tuning, 0);
    nh->param<double>("/CTRL/freq/TorqueVectoring", freq, 100.0);
    nh->param<double>("/CTRL/vhcl/lr", lr, 0.7944);
    nh->param<double>("/CTRL/vhcl/lf", lf, 0.7356);
    nh->param<double>("/CTRL/vhcl/i", i, 9.05);
    nh->param<double>("/CTRL/vhcl/tr", tr, 1.15);
    nh->param<double>("/CTRL/vhcl/tf", tf, 1.2);
    nh->param<double>("/CTRL/vhcl/m_ev", m, 300);
    nh->param<double>("/CTRL/vhcl/WheelRadius", r, 0.2032);
    nh->param<double>("/CTRL/TV/vp", vp, 1.0);
    nh->param<double>("/CTRL/TV/tn", tn, 1.0);
    nh->param<double>("/CTRL/TV/BrakeFactor", brake_factor, 0.25);
    nh->param<double>("/CTRL/TV/WeightFF", w_ff, 0.1);
    nh->param<double>("/CTRL/TV/CutoffFreqYawRef", fc_yaw, 10.0);
    nh->param<double>("/CTRL/TV/CutoffFreqCommand", fc_command, 10.0);
    nh->param<double>("/CTRL/TV/MaxSlopeCommand", max_slope_command, 25.0);
    nh->param<double>("/CTRL/TV/MaxSlopeBraking", max_slope_braking, 10.0);
    nh->param<double>("/CTRL/TV/Ku", Ku, 0.0);

    subs = new Subscribers(this, *nh);
    ideal_braking = new IdealBraking(this, *nh);

    // Publishers, subscribers and timers
    mode_Sub =
        nh->subscribe<ctrl_msgs::ModeParameters>("/CTRL/ModeParameters", 10, &TorqueVectoring::modeCallback, this);
    torqueVectoring_Pub = nh->advertise<ctrl_msgs::TorqueVectoring>("/CTRL/TorqueVectoring", 10, true);

    ts = 1 / freq;            // sample time
    n_motors = (awd) ? 4 : 2; // number of motors
    ev = !dv;                 // EV or DV mode
    t = (tr + tf) / 2;        // track width
    kp = vp;
    ki = vp / tn;
    kw = 1 / kp; // anti-windup gain
    alpha = 1.0;
    first_time = true;
    reset = true;
    callbacks_arrived = false;
    kin_arrived = false;
    dyn_arrived = false;
    pressures_arrived = false;
    imu_arrived = false;
    steering_arrived = false;
    throttle_arrived = false;
    as_commands_arrived = false;
    fl_arrived = false;
    fr_arrived = false;
    rl_arrived = false;
    rr_arrived = false;
    battery_arrived = false;
    brake_arrived = false;
    enable_tv = false;
    active_control = false;
    alpha_r = 1 - exp(-2 * M_PI * ts * fc_yaw);
    yawrate_ref = 0.0;
    alpha_c = 1 - exp(-2 * M_PI * ts * fc_command);
    command = 0.0;
    previous_command = 0.0;
    intensity_target = 0.0;
    carmode = 0;
    timer_reset = 0.0;

    calculationTimer = nh->createTimer(ros::Duration(ts), &TorqueVectoring::calculationTimerCallback, this);
    calculationTimer.stop();

    Fz_w_actual.resize(4);
    Vel_m_actual.resize(4);
    Trq_w_ref.resize(4);
    Trq_m_ref.resize(4);
    Trq_m_limit.resize(4);
    Trq_m_limit_regen.resize(4);

    path += "LLC/torque_vectoring";

    // Reference yaw rate & Mz luts
    yaw_rate_lut_1 = new LUT(path, "yaw_rate_1", "vx", "steering");
    yaw_rate_lut_2 = new LUT(path, "yaw_rate_2", "vx", "steering");
    yaw_rate_lut_3 = new LUT(path, "yaw_rate_3", "vx", "steering");
    Mz_ff_lut_1 = new LUT(path, "Mz_1", "vx", "steering");
    Mz_ff_lut_2 = new LUT(path, "Mz_2", "vx", "steering");
    Mz_ff_lut_3 = new LUT(path, "Mz_3", "vx", "steering");
    // Trq_m_curve = new LUT(pkgPath, "Trq_curve", "motor_vel");
}

void TorqueVectoring::calculationTimerCallback(const ros::TimerEvent &event)
{
    safetyCommand();
    calculateMaxTorques();
    forceRef();
    calculateYawRateRef();
    yawRateControl();
    prioritizeCommands();
    if (command >= 0.0)
    {
        if (enable_tv)
            allocateTorque();
        else
            rawTorque();
    }
    else
    {
        if (enable_tv && brake_vectoring)
        {
            if (dv || (!ideal_curve && ev))
                allocateTorque();
            else // if (ideal_curve && ev)
                // ideal_braking->computeIdealCurveBrakeVectoring();
                ideal_braking->computeIdealCurveRegen(); // no brake vectoring, only in DV
        }
        else
        {
            if (dv || !ideal_curve && ev)
                rawRegen();
            else // if (ideal_curve && ev)
                ideal_braking->computeIdealCurveRegen();
        }
    }
    publish();
}

void TorqueVectoring::modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg)
{
    enable_tv = msg->TVEnableMode;
    enable_rb = msg->RBEnableMode;
    Trq_m_max = msg->setpointTorque;                         // Motor Torque max (Nm)
    Trq_w_max = Trq_m_max * i;                               // Wheel Torque max (Nm)
    Trq_v_max = Trq_w_max * n_motors;                        // Vehicle Torque max (Nm)
    Trq_l_max = Trq_r_max = Trq_v_max / 2;                   // Torque left and right max (Nm)
    Fx_w_max = Trq_w_max / r;                                // Wheel Force max (N)
    Fx_v_max = Fx_w_max * n_motors;                          // Vehicle Force max (N)
    Trq_v_max_regen = msg->desiredMaximumRegenTorque;        // Vehicle Regen Torque max (Nm)
    Trq_l_max_regen = Trq_r_max_regen = Trq_v_max_regen / 2; // Torque left and right Regen max (Nm)
    Trq_w_max_regen = Trq_v_max_regen / n_motors;            // Wheel Regen Torque max (Nm)
    Trq_m_max_regen = Trq_w_max_regen / i;                   // Motor Regen Torque max (Nm)
    Fx_v_max_regen = Trq_v_max_regen / r;                    // Vehicle Regen Force max (N)
    Fx_w_max_regen = Trq_w_max_regen / r;                    // Wheel Regen Force max (N)
    Mz_max = t / (2 * r) * (Trq_r_max + Trq_l_max_regen);    // Vehicle Mz max (Nm)
    if (!callbacks_arrived)
    {
        bool common_callbacks =
            kin_arrived && dyn_arrived && imu_arrived && steering_arrived && battery_arrived;
        bool pressure_callback = pressures_arrived && ev && ideal_curve;
        if (ev)
            callbacks_arrived = common_callbacks && throttle_arrived && brake_arrived && pressure_callback;
        else
            callbacks_arrived = common_callbacks && as_commands_arrived;
    }
    if (first_time && callbacks_arrived)
    {
        calculationTimer.start();
        first_time = false;
    }
}

void TorqueVectoring::safetyCommand()
{
    // Choose command based on driver or AS commands
    double new_command = 0.0;
    if (brake > 0.0)
        new_command = -brake;
    else if (throttle >= 0.0)
        new_command = throttle;

    // If mode acceleration, with little throttle we interpret as full throttle
    // if (ev)
    // {
    //     if (carmode == 7 && new_command > 0.3)
    //         new_command = 1.0;
    //     else if (new_command > 0.9) // this is to avoid mechanical free plays in the throttle
    //         new_command = 1.0;
    // }

    // Filter the command for DV mode
    if (dv)
        new_command = command + alpha_c * (new_command - command);

    // Limit the slope of the command
    double diff = (new_command - previous_command) / ts;

    if (previous_command < 0.0 && diff < -max_slope_braking)
        command = previous_command - max_slope_braking * ts;
    else if (diff > max_slope_command)
        command = previous_command + max_slope_command * ts;
    else if (diff < -max_slope_command)
        command = previous_command - max_slope_command * ts;
    else
        command = new_command;

    // In braking mode
    if (command < 0.0 && !enable_rb)
        command = 0.0;

    previous_command = command;
}

void TorqueVectoring::calculateMaxTorques()
{
    Trq_m_limit.assign(4, 0.0);
    Trq_m_limit_regen.assign(4, 0.0);

    // Max torques due to motor curve
    for (size_t wheel = 4 - n_motors; wheel < 4; ++wheel)
    {
        Trq_m_limit[wheel] = Trq_m_max;             // min(Trq_m_curve->compute(Vel_m_actual[wheel]), Trq_m_max);
        Trq_m_limit_regen[wheel] = Trq_m_max_regen; // min(Trq_m_curve->compute(Vel_m_actual[wheel]), Trq_m_max_regen);
    }
    double Trq_m_total_limit = Trq_m_limit[0] + Trq_m_limit[1] + Trq_m_limit[2] + Trq_m_limit[3];
    double Trq_m_total_limit_regen =
        Trq_m_limit_regen[0] + Trq_m_limit_regen[1] + Trq_m_limit_regen[2] + Trq_m_limit_regen[3];

    // Modify max forces accordingly
    Fx_v_max = Trq_m_total_limit * i / r;
    Fx_v_max_regen = Trq_m_total_limit_regen * i / r;

    // Limit max moment
    double Trq_w_l_limit = (Trq_m_limit[0] + Trq_m_limit[2]) * i;
    double Trq_w_r_limit = (Trq_m_limit[1] + Trq_m_limit[3]) * i;
    double Trq_w_l_limit_regen = (Trq_m_limit_regen[0] + Trq_m_limit_regen[2]) * i;
    double Trq_w_r_limit_regen = (Trq_m_limit_regen[1] + Trq_m_limit_regen[3]) * i;
    Mz_max = t / (2 * r) * min(Trq_w_l_limit + Trq_w_r_limit_regen, Trq_w_r_limit + Trq_w_l_limit_regen);
}

void TorqueVectoring::forceRef()
{
    if (command < 0.0)
    {
        double Fx_command = Fx_v_max_regen * command;
        double Fx_regen = V_bat * intensity_target / vx;
        Fx_ref = max(Fx_command, Fx_regen);
    }
    else
        Fx_ref = Fx_v_max * command;
}

void TorqueVectoring::calculateYawRateRef()
{
    double new_yawrate_ref;
    if (tuning == 1)
    {
        new_yawrate_ref = yaw_rate_lut_1->compute(vx, steering);
        Mz_ff = Mz_ff_lut_1->compute(vx, steering);
    }
    else if (tuning == 2)
    {
        new_yawrate_ref = yaw_rate_lut_2->compute(vx, steering);
        Mz_ff = Mz_ff_lut_2->compute(vx, steering);
    }
    else if (tuning == 3)
    {
        new_yawrate_ref = yaw_rate_lut_3->compute(vx, steering);
        Mz_ff = Mz_ff_lut_3->compute(vx, steering);
    }
    else
    {
        // double new_yawrate_ref = (vx * tan(steering) * cos(atan((lr * tan(steering)) / (lf + lr)))) / (lf + lr);
        new_yawrate_ref = vx * steering / ((1 + Ku * vx * vx) * (lf + lr));
        Mz_ff = 0.0;
    }

    // yawrate_ref = yawrate_ref + alpha_r * (new_yawrate_ref - yawrate_ref);
    yawrate_ref = new_yawrate_ref;
}

void TorqueVectoring::yawRateControl()
{
    if (timer_reset > 0.1 && active_control)
    {
        active_control = false;
        integral = 0.0;
        anti_windup_mz = 0.0;
        timer_reset = 0.0;
        reset = true;
    }
    else if (fabs(steering) < 0.08 && active_control)
        timer_reset += ts;
    else if (fabs(steering) >= 0.08 && active_control)
        timer_reset = 0.0;
    else if (fabs(steering) > 0.1 && vx > 4.0 && !active_control)
        active_control = true;

    if (active_control)
    {
        error = yawrate_ref - yawrate_actual;
        integral += error * ki * ts; //(error + kw * anti_windup_mz) * ki * ts;

        Mz_fb = kp * error + integral;
        Mz_ref = Mz_ff; // + Mz_fb;
    }
    else
        Mz_ref = 0.0;
}

void TorqueVectoring::prioritizeCommands()
{
    // Alpha balances between prioritizing Mz vs Fx commands
    if (fabs(steering) < 0.1)
        alpha = 1.0;
    else if (fabs(steering) < 0.4)
        alpha = 1.0 - 0.5 / 0.3 * (fabs(steering) - 0.1);
    else
        alpha = 0.5;

    if (command < 0.0)
    {
        // Limit Mz if brake vectoring and EV
        if (enable_tv && brake_vectoring && ev)
        {
            Mz_limit = Mz_max / Fx_v_max_regen * (Fx_v_max_regen + Fx_ref);
            if (fabs(steering) <= 0.3)
                Mz_limit = 0.0;
            else
                Mz_limit = min(Mz_max * brake_factor * (fabs(steering) - 0.3) / (0.46 - 0.3), Mz_limit);
        }
        else if (enable_tv && brake_vectoring && dv) // Limit Mz if brake vectoring and DV
        {
            // Fx if we prioritize Mz, and Mz if we prioritize Fx
            double Mz_prior_fx = (Fx_v_max_regen - fabs(Fx_ref)) * Mz_max / Fx_v_max_regen;
            double Fx_prior_mz = -Fx_v_max_regen / Mz_max * fabs(Mz_ref) + Fx_v_max_regen;

            // Final reference values
            Mz_limit = (Mz_prior_fx - fabs(Mz_ref)) * alpha + fabs(Mz_ref);
            Fx_ref = -min((fabs(Fx_ref) - Fx_prior_mz) * alpha + Fx_prior_mz, fabs(Fx_ref));
        }
        else
            Mz_limit = 0.0;
    }
    else
    {
        if (enable_tv)
        {
            // Fx if we prioritize Mz, and Mz if we prioritize Fx
            double Mz_prior_fx = (Fx_v_max - Fx_ref) * Mz_max / Fx_v_max;
            double Fx_prior_mz = -Fx_v_max / Mz_max * fabs(Mz_ref) + Fx_v_max;

            // Final reference values
            Mz_limit = (Mz_prior_fx - fabs(Mz_ref)) * alpha + fabs(Mz_ref);
            Fx_ref = min((Fx_ref - Fx_prior_mz) * alpha + Fx_prior_mz, Fx_ref);
        }
        else
            Mz_limit = 0.0;
    }

    Mz_ref_sat = (Mz_ref > 0) ? min(Mz_ref, Mz_limit) : max(Mz_ref, -Mz_limit);

    // Limit Mz due to small velocities
    if (vx < 3.5)
        Mz_ref_sat = 0.0;
    else if (vx < 5.0)
        Mz_ref_sat = Mz_ref_sat * (vx - 3.5) / 1.5;
    else
        Mz_ref_sat = Mz_ref_sat;

    anti_windup_mz += (Mz_ref_sat > 0) ? (Mz_ref_sat - Mz_ref) : (Mz_ref_sat + Mz_ref);
}

void TorqueVectoring::allocateTorque()
{
    // Torque allocator
    Trq_r = r * (Fx_ref + Mz_ref_sat * (2 / t)) / 2;
    Trq_l = r * (Fx_ref - Mz_ref_sat * (2 / t)) / 2;

    if (awd)
    {
        Trq_w_ref[0] = Trq_l * (Fz_w_actual[0] / Fz_left);  // FL
        Trq_w_ref[1] = Trq_r * (Fz_w_actual[1] / Fz_right); // FR
        Trq_w_ref[2] = Trq_l * (Fz_w_actual[2] / Fz_left);  // RL
        Trq_w_ref[3] = Trq_r * (Fz_w_actual[3] / Fz_right); // RR

        Trq_m_ref[0] = Trq_w_ref[0] / i; // FL
        Trq_m_ref[1] = Trq_w_ref[1] / i; // FR
        Trq_m_ref[2] = Trq_w_ref[2] / i; // RL
        Trq_m_ref[3] = Trq_w_ref[3] / i; // RR

        if (command >= 0)
        {
            // Limit left axle torque
            if (Trq_m_ref[0] > Trq_m_max)
            {
                double leftover_left = Trq_m_ref[0] - Trq_m_max;
                Trq_m_ref[0] = Trq_m_max;
                Trq_m_ref[2] = Trq_m_ref[2] + leftover_left;

                // without leftover
                // Trq_m_ref[0] = Trq_m_max;
                // Trq_m_ref[2] = min(Trq_m_max * Fz_rear / Fz_front, Trq_m_max);
            }
            else if (Trq_m_ref[2] > Trq_m_max)
            {
                double leftover_left = Trq_m_ref[2] - Trq_m_max;
                Trq_m_ref[2] = Trq_m_max;
                Trq_m_ref[0] = Trq_m_ref[0] + leftover_left;

                // without leftover
                // Trq_m_ref[2] = Trq_m_max;
                // Trq_m_ref[0] = min(Trq_m_max * Fz_front / Fz_rear, Trq_m_max);
            }
            else if (Trq_m_ref[0] < -Trq_m_max_regen)
            {
                Trq_m_ref[0] = -Trq_m_max_regen;
                Trq_m_ref[2] = max(-Trq_m_max_regen * Fz_rear / Fz_front, -Trq_m_max_regen);
            }
            else if (Trq_m_ref[2] < -Trq_m_max_regen)
            {
                Trq_m_ref[2] = -Trq_m_max_regen;
                Trq_m_ref[0] = max(-Trq_m_max_regen * Fz_front / Fz_rear, -Trq_m_max_regen);
            }

            // Limit right axle torque
            if (Trq_m_ref[1] > Trq_m_max)
            {
                double leftover_right = Trq_m_ref[1] - Trq_m_max;
                Trq_m_ref[1] = Trq_m_max;
                Trq_m_ref[3] = Trq_m_ref[3] + leftover_right;

                // without leftover
                // Trq_m_ref[1] = Trq_m_max;
                // Trq_m_ref[3] = min(Trq_m_max * Fz_rear / Fz_front, Trq_m_max);
            }
            else if (Trq_m_ref[3] > Trq_m_max)
            {
                double leftover_right = Trq_m_ref[3] - Trq_m_max;
                Trq_m_ref[3] = Trq_m_max;
                Trq_m_ref[1] = Trq_m_ref[1] + leftover_right;

                // without leftover
                // Trq_m_ref[3] = Trq_m_max;
                // Trq_m_ref[1] = min(Trq_m_max * Fz_front / Fz_rear, Trq_m_max);
            }
            else if (Trq_m_ref[1] < -Trq_m_max_regen)
            {
                Trq_m_ref[1] = -Trq_m_max_regen;
                Trq_m_ref[3] = max(-Trq_m_max_regen * Fz_rear / Fz_front, -Trq_m_max_regen);
            }
            else if (Trq_m_ref[3] < -Trq_m_max_regen)
            {
                Trq_m_ref[3] = -Trq_m_max_regen;
                Trq_m_ref[1] = max(-Trq_m_max_regen * Fz_front / Fz_rear, -Trq_m_max_regen);
            }
        }
        else
        {
            // Limit left axle torque
            if (Trq_m_ref[0] < -Trq_m_max_regen)
            {
                Trq_m_ref[0] = -Trq_m_max_regen;
                Trq_m_ref[2] = max(-Trq_m_max_regen * Fz_rear / Fz_front, -Trq_m_max_regen);
            }
            else if (Trq_m_ref[2] < -Trq_m_max_regen)
            {
                Trq_m_ref[2] = -Trq_m_max_regen;
                Trq_m_ref[0] = max(-Trq_m_max_regen * Fz_front / Fz_rear, -Trq_m_max_regen);
            }

            // Limit right axle torque
            if (Trq_m_ref[1] < -Trq_m_max_regen)
            {
                Trq_m_ref[1] = -Trq_m_max_regen;
                Trq_m_ref[3] = max(-Trq_m_max_regen * Fz_rear / Fz_front, -Trq_m_max_regen);
            }
            else if (Trq_m_ref[3] < -Trq_m_max_regen)
            {
                Trq_m_ref[3] = -Trq_m_max_regen;
                Trq_m_ref[1] = max(-Trq_m_max_regen * Fz_front / Fz_rear, -Trq_m_max_regen);
            }
        }
    }
    else
    {
        // Si anessim 2WD s'ha de fer millor
        Trq_w_ref[2] = Trq_l; // RL
        Trq_w_ref[3] = Trq_r; // RR

        Trq_m_ref[2] = Trq_w_ref[2] / i; // RL
        Trq_m_ref[3] = Trq_w_ref[3] / i; // RR

        // Limit left axle torque
        if (Trq_m_ref[2] > Trq_m_max)
            Trq_m_ref[2] = Trq_m_max;
        else if (Trq_m_ref[2] < -Trq_m_max_regen)
            Trq_m_ref[2] = -Trq_m_max_regen;

        // Limit right axle torque
        if (Trq_m_ref[3] > Trq_m_max)
            Trq_m_ref[3] = Trq_m_max;
        else if (Trq_m_ref[3] < -Trq_m_max_regen)
            Trq_m_ref[3] = -Trq_m_max_regen;

        Trq_m_ref[0] = Trq_m_ref[1] = 0.0;
    }
}

void TorqueVectoring::rawTorque()
{
    if (awd)
    {
        double Trq_rear = Trq_m_max * command;
        double Trq_front = min(Trq_rear * Fz_front / Fz_rear, Trq_m_max);
        Trq_m_ref[0] = Trq_m_ref[1] = Trq_front; // Front
        Trq_m_ref[2] = Trq_m_ref[3] = Trq_rear;  // Rear
        if (carmode == 7)
            Trq_m_ref[0] = Trq_m_ref[1] = Trq_m_ref[2] = Trq_m_ref[3] = Trq_m_max * command;
    }
    else
    {
        Trq_m_ref[0] = Trq_m_ref[1] = 0.0;                 // Front
        Trq_m_ref[2] = Trq_m_ref[3] = Trq_m_max * command; // Rear
    }
}

void TorqueVectoring::rawRegen()
{
    if (enable_rb)
    {
        if (awd)
        {
            double Trq_front = Trq_m_max_regen * command;
            double Trq_rear = max(Trq_front * Fz_rear / Fz_front, -Trq_m_max_regen);
            Trq_m_ref[0] = Trq_m_ref[1] = Trq_front; // Front
            Trq_m_ref[2] = Trq_m_ref[3] = Trq_rear;  // Rear
        }
        else
        {
            // To be improved
            Trq_m_ref[0] = Trq_m_ref[1] = 0.0;                       // Front
            Trq_m_ref[2] = Trq_m_ref[3] = Trq_m_max_regen * command; // Rear
        }
    }
    else
        Trq_m_ref[0] = Trq_m_ref[1] = Trq_m_ref[2] = Trq_m_ref[3] = 0.0;
}

void TorqueVectoring::publish()
{
    ctrl_msgs::TorqueVectoring msg;
    msg.header.stamp = ros::Time::now();
    msg.desiredYawRate = yawrate_ref;
    msg.errorYawRate = error;
    msg.feedForwardMz = Mz_ff;
    msg.feedBackMz = Mz_fb;
    msg.actualMz = 0.0;
    msg.limitMz = 0.0;
    msg.desiredFx = Fx_ref;
    msg.actualFx = 0.0;
    msg.errorFx = 0.0;
    msg.limitFx = 0.0;
    msg.frontLeftTorque = Trq_m_ref[0];
    msg.frontRightTorque = Trq_m_ref[1];
    msg.rearLeftTorque = Trq_m_ref[2];
    msg.rearRightTorque = Trq_m_ref[3];
    msg.alpha1 = alpha;
    msg.alpha2 = 0.0;
    msg.enableTV = enable_tv;
    msg.resetTV = reset;
    msg.exitflag = command;

    torqueVectoring_Pub.publish(msg);
}