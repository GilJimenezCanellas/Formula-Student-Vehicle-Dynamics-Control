#include "../include/TorqueVectoring.h"

#include <Eigen/Sparse>
#include <chrono>
#include <algorithm>
#include <cmath>

#include "../include/modules/IdealBraking.h"
#include "../include/utils/Subscribers.h"
#include "osqp++.h"

TorqueVectoring::TorqueVectoring()
{
    for (auto &lut : yaw_rate_luts)
        delete lut;
    for (auto &lut : Mz_ff_luts)
        delete lut;
    delete Trq_m_curve;
}

void TorqueVectoring::setup(ros::NodeHandle *nh)
{
    double m_ev, m_dv;

    // Load parameters
    nh->param<bool>("/CTRL/AWD", awd, true);
    nh->param<bool>("/CTRL/dv_mode", dv, false);
    nh->param<bool>("/CTRL/TV/BrakeVectoring", brake_vectoring, false);
    nh->param<bool>("/CTRL/TV/IdealCurve", ideal_curve_param, false);
    nh->param<bool>("/CTRL/TV/BalanceFrontRear", balance_front_rear, false);
    nh->param<bool>("/CTRL/TV/FeedbackOn", feedback_on, true);
    nh->param<bool>("/CTRL/TV/FeedforwardOn", feedforward_on, true);
    nh->param<bool>("/CTRL/param/Simulation", simu_on, false);
    nh->param<int>("/CTRL/TV/Tuning", tuning, 0);
    nh->param<double>("/CTRL/freq/TorqueVectoring", freq, 100.0);
    nh->param<double>("/CTRL/vhcl/lr", lr, 0.7944);
    nh->param<double>("/CTRL/vhcl/lf", lf, 0.7356);
    nh->param<double>("/CTRL/vhcl/i", i, 9.05);
    nh->param<double>("/CTRL/vhcl/tr", tr, 1.15);
    nh->param<double>("/CTRL/vhcl/tf", tf, 1.2);
    nh->param<double>("/CTRL/vhcl/m_ev", m_ev, 300);
    nh->param<double>("/CTRL/vhcl/m_dv", m_dv, 220);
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
    nh->param<double>("/CTRL/TV/QFx", q_fx, 3.0);
    nh->param<double>("/CTRL/TV/QMz", q_mz, 15.0);
    nh->param<double>("/CTRL/TV/RFz", r_fz, 7.66);
    nh->param<double>("/CTRL/TC/FactorGrip", factor_grip, 1.4);

    subs = std::make_unique<Subscribers>(this, *nh);
    ideal_braking = std::make_unique<IdealBraking>(this, *nh);

    // Publishers, subscribers and timers
    mode_Sub =
        nh->subscribe<ctrl_msgs::ModeParameters>("/CTRL/ModeParameters", 10, &TorqueVectoring::modeCallback, this);
    torqueVectoring_Pub = nh->advertise<ctrl_msgs::TorqueVectoring>("/CTRL/TorqueVectoring", 10, true);

    ts = 1 / freq;            // sample time
    n_motors = (awd) ? 4 : 2; // number of motors
    ev = !dv;                 // EV or DV mode
    t = (tr + tf) / 2;        // track width
    m = (dv) ? m_dv : m_ev;

    // PI controller gains
    kp = vp;
    ki = vp / tn;
    kw = 1 / kp; // anti-windup gain

    // Cut-off frequencies of the filters
    alpha_r = 1 - exp(-2 * M_PI * ts * fc_yaw);
    alpha_c = 1 - exp(-2 * M_PI * ts * fc_command);

    calculationTimer = nh->createTimer(ros::Duration(ts), &TorqueVectoring::calculationTimerCallback, this);
    calculationTimer.stop();

    std::string path = ros::package::getPath("torque_vectoring");

    // Reference yaw rate & Mz luts
    yaw_rate_luts[0] = new LUT(path, "yaw_rate_1", "vx", "steering");
    yaw_rate_luts[1] = new LUT(path, "yaw_rate_2", "vx", "steering");
    yaw_rate_luts[2] = new LUT(path, "yaw_rate_3", "vx", "steering");
    Mz_ff_luts[0] = new LUT(path, "Mz_1", "vx", "steering");
    Mz_ff_luts[1] = new LUT(path, "Mz_2", "vx", "steering");
    Mz_ff_luts[2] = new LUT(path, "Mz_3", "vx", "steering");
    Trq_m_curve = new LUT(path, "Trq_curve", "motor_vel");
}

void TorqueVectoring::calculationTimerCallback(const ros::TimerEvent &event)
{
    auto tic = std::chrono::system_clock::now();
    safetyCommand();
    calculateMaxTorques();
    forceRef();
    calculateYawRateRef();
    yawRateControl();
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
    auto tac = std::chrono::system_clock::now();
    std::chrono::duration<double> elapsed_seconds = tac - tic;
    // std::cout << "Elapsed time: " << elapsed_seconds.count() * 1000 << " ms" << std::endl;
    publish();
}

void TorqueVectoring::modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg)
{
    bool tv_need_callbacks = kin_arrived && dyn_arrived && steering_arrived && imu_arrived;
    enable_tv = msg->TVEnableMode && tv_need_callbacks;
    enable_rb = msg->RBEnableMode && (brake_arrived || dv);
    Trq_m_max = msg->setpointTorque;                                   // Motor Torque max (Nm)
    Trq_m_max_regen = msg->desiredMaximumRegenTorque / (n_motors * i); // Motor Regen Torque max (Nm)

    // Enable ideal curve if pressures have arrived and the parameter is set
    if (enable_rb && ideal_curve_param && pressures_arrived && !ideal_curve)
        ideal_curve = true;

    if (!callbacks_arrived)
    {
        if (ev)
            callbacks_arrived = throttle_arrived;
        else
            callbacks_arrived = as_commands_arrived;
        if (!callbacks_arrived)
            printMissingCallbacks();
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

    // Filter the command for DV mode
    if (alpha_c != 0.0)
        new_command = command + alpha_c * (new_command - command);

    // Limit the slope of the command
    double diff = (new_command - command) / ts;
    if (command < 0.0 && diff < -max_slope_braking)
        command -= max_slope_braking * ts;
    else if (diff > max_slope_command)
        command += max_slope_command * ts;
    else if (diff < -max_slope_command)
        command -= max_slope_command * ts;
    else
        command = new_command;

    // In braking mode
    if (command < 0.0 && !enable_rb)
        command = 0.0;

    // Only output command if we are in r2d mode
    if (!r2d_enable && !simu_on)
        command = 0.0;
}

void TorqueVectoring::calculateMaxTorques()
{
    Trq_w_limit.fill(0.0);
    Trq_w_limit_regen.fill(0.0);

    // Max torques due to motor curve
    for (size_t wheel = 4 - n_motors; wheel < 4; ++wheel)
    {
        // In case of having lateral force estimation, we can use it to find torque limits as well
        double Vel_m_sat = std::clamp(Vel_m_actual[wheel], 0.0, 1675.0);
        Trq_w_limit[wheel] = std::min(Trq_m_curve->compute(Vel_m_sat), Trq_m_max) * i;
        Trq_w_limit_regen[wheel] = -std::min(Trq_m_curve->compute(Vel_m_sat), Trq_m_max_regen) * i;
    }

    // Max vehicle force
    Fx_v_max = 1 / r * (cos(steering) * (Trq_w_limit[0] + Trq_w_limit[1]) + Trq_w_limit[2] + Trq_w_limit[3]);
    Fx_v_min = 1 / r * (cos(steering) * (Trq_w_limit_regen[0] + Trq_w_limit_regen[1]) + Trq_w_limit_regen[2] +
               Trq_w_limit_regen[3]);

    // Calculate Mz limits 
    Mz_max = 1 / r *
             (Trq_w_limit_regen[0] * (-cos(steering) * tf / 2 + sin(steering) * lf) +
              Trq_w_limit[1] * (sin(steering) * lf + cos(steering) * tf / 2) - Trq_w_limit_regen[2] * tr / 2 +
              Trq_w_limit[3] * tr / 2);

    Mz_min = 1 / r *
             (Trq_w_limit[0] * (-cos(steering) * tf / 2 + sin(steering) * lf) +
              Trq_w_limit_regen[1] * (sin(steering) * lf + cos(steering) * tf / 2) - Trq_w_limit[2] * tr / 2 +
              Trq_w_limit_regen[3] * tr / 2);
}

void TorqueVectoring::forceRef()
{
    if (command < 0.0)
    {
        double Fx_command = Fx_v_min * std::fabs(command);
        double Fx_regen = V_bat * intensity_target / std::max(vx, 1.0);
        Fx_ref = std::max(Fx_command, Fx_regen);
    }
    else
        Fx_ref = Fx_v_max * command;
}

void TorqueVectoring::calculateYawRateRef()
{
    double new_yawrate_ref;
    if (ev)
    {
        double steering_sat = std::clamp(steering, -0.4, 0.4);
        double vx_sat = std::clamp(vx, 1.0, 20.0);
        if (tuning >= 1 && tuning <= 3)
        {
            int idx = tuning - 1;
            new_yawrate_ref = yaw_rate_luts[idx]->compute(vx_sat, steering_sat);
            Mz_ff = Mz_ff_luts[idx]->compute(vx_sat, steering_sat);
        }
        else
        {
            // new_yawrate_ref = (vx * tan(steering) * cos(atan((lr * tan(steering)) / (lf + lr)))) / (lf + lr);
            new_yawrate_ref = vx_sat * steering_sat / ((1 + Ku * vx_sat * vx_sat) * (lf + lr));
            Mz_ff = 0.0;
        }
    }
    else
    {
        new_yawrate_ref = as_yawrate_ref;
        Mz_ff = 0.0;
    }

    if (alpha_r == 0.0)
        yawrate_ref = new_yawrate_ref;
    else
        yawrate_ref += alpha_r * (new_yawrate_ref - yawrate_ref);
}

void TorqueVectoring::yawRateControl()
{
    // Perform the control loop
    if (updateEnable())
    {
        error = yawrate_ref - yawrate_actual;
        integral += error * ki * ts; //(error + kw * anti_windup_mz) * ki * ts;

        Mz_fb = kp * error + integral;
    }
    else
    {
        Mz_fb = 0.0;
        Mz_ff = 0.0;
	    integral = 0.0;
	    anti_windup_mz = 0.0;
    }

    // Select the reference Mz
    if (feedback_on && feedforward_on)
        Mz_ref = Mz_ff + Mz_fb;
    else if (feedback_on && !feedforward_on)
        Mz_ref = Mz_fb;
    else if (!feedback_on && feedforward_on)
        Mz_ref = Mz_ff;
    else
        Mz_ref = 0.0;

   if (command < 0)
   {
       Mz_ref = Mz_ref * 0.3;
   }
}

bool TorqueVectoring::updateEnable()
{
    switch (enable_state)
    {
        case EnableState::OFF:
            if (ev)
            {
                if (vx > 5.0 && (steering > 0.1 || steering < -0.1)  && command >= 0.0)
                {
                    enable_state = EnableState::ON;
                    activation_timer = 0.0;
                }
            }
            else // dv
            {
                if (vx > 5.0)
                {
                    enable_state = EnableState::ON;
                    activation_timer = 0.0;
                }
            }
            break;

        case EnableState::ON:
            if (ev)
            {
                if (brake > 0.0)
                {
                    activation_timer += ts;
                    if (activation_timer > 0.05)
                    {
                        enable_state = EnableState::OFF;
                        activation_timer = 0.0;
                    }
                }
                else
                    activation_timer = 0.0;
            }
            else // dv
            {
                if (vx <= 2.0)
                {
                    activation_timer += ts;
                    if (activation_timer > 0.05)
                    {
                        enable_state = EnableState::OFF;
                        activation_timer = 0.0;
                    }
                }
                else
                    activation_timer = 0.0;
            }
            break;
    }

    return (enable_state == EnableState::ON);
}

void TorqueVectoring::allocateTorque()
{
    if (awd)
    {
        // Calculate state and actuator effort weights
        //if (ev)
        //{
            alpha_fx = q_fx * std::pow((std::fabs(steering) + 1), -8);
            alpha_mz = q_mz * tanh(std::fabs(steering));
        //}
        //else
        //{
        //    alpha_fx = q_fx + 10.0;
        //    alpha_mz = q_mz * 0.05;
        //}

        Eigen::Vector4d diag_weights;
        if (ev)
	    {
	        diag_weights << r_fz * Fz_w_actual[2] / Fz_left, r_fz * Fz_w_actual[3] / Fz_right,
                    r_fz * Fz_w_actual[0] / Fz_left, r_fz * Fz_w_actual[1] / Fz_right;
	    }
	    else
	    {
            if (command >= 0)
                diag_weights << r_fz * 0.7, r_fz * 0.7, r_fz * 0.3, r_fz * 0.3;
            else
                diag_weights << r_fz * 0.3, r_fz * 0.3, r_fz * 0.7, r_fz * 0.7;
	    }
        Eigen::Matrix4d r_weights = diag_weights.asDiagonal();

        // Build matrices
        Bx = {cos(steering) / r, cos(steering) / r, 1 / r, 1 / r};
        Bz = {(sin(steering) * lf - cos(steering) * tf / 2) / r, (sin(steering) * lf + cos(steering) * tf / 2) / r,
              -tr / (2 * r), tr / (2 * r)};

        TFL = {1, 0, 0, 0};
        TFR = {0, 1, 0, 0};
        TRL = {0, 0, 1, 0};
        TRR = {0, 0, 0, 1};

        a1 = Bx.transpose() * Bx;
        a4 = Bz.transpose() * Bz;
        a2 = -2 * Bx.transpose() * Fx_ref;
        a5 = -2 * Bz.transpose() * Mz_ref;

        H = 2 * (alpha_fx * a1 + alpha_mz * a4 + r_weights);
        f = (alpha_fx * a2 + alpha_mz * a5);

        // Constraints
        Aineq << Bx, -Bx, Bz, -Bz, TFL, TFR, TRL, TRR, -TFL, -TFR, -TRL, -TRR;
        Bineq << Fx_v_max, -Fx_v_min, Mz_max, -Mz_min, Trq_w_limit[0], Trq_w_limit[1], Trq_w_limit[2], Trq_w_limit[3],
            -Trq_w_limit_regen[0], -Trq_w_limit_regen[1], -Trq_w_limit_regen[2], -Trq_w_limit_regen[3];

        Eigen::SparseMatrix<double> objective_matrix = H.sparseView();
        Eigen::SparseMatrix<double> constraint_matrix = Aineq.sparseView();

        // Solve the optimization problem
        const double kInfinity = std::numeric_limits<double>::infinity();
        osqp::OsqpInstance instance;
        instance.objective_matrix = objective_matrix;
        instance.objective_vector.resize(4);
        instance.objective_vector = f;
        instance.constraint_matrix = constraint_matrix;
        instance.lower_bounds = Eigen::VectorXd::Constant(12, -kInfinity);
        instance.upper_bounds = Bineq;

        osqp::OsqpSolver solver;
        osqp::OsqpSettings settings;

        settings.rho = 1e-3;
        settings.adaptive_rho = false;
        settings.eps_abs = 1e-2;
        settings.eps_rel = 1e-2;
        settings.max_iter = 200;
        settings.warm_start = false;
        settings.polish = false;
        settings.verbose = false;

        auto status = solver.Init(instance, settings);
        osqp::OsqpExitCode exit_code = solver.Solve();

        double optimal_objective = solver.objective_value();
        Eigen::VectorXd optimal_solution = solver.primal_solution();

        for (int wheel = 0; wheel < optimal_solution.size(); ++wheel)
            Trq_m_ref[wheel] = optimal_solution[wheel] / i;

        exit_flag = (static_cast<int>(exit_code) == 0) ? 1.0 : 0.0;

        // Calcular Mz actual i Fx actual
        Mz_actual = i / r *
                    (-cos(steering) * Trq_m_ref[0] * tf / 2 + cos(steering) * Trq_m_ref[1] * tf / 2 +
                     sin(steering) * Trq_m_ref[0] * lf + sin(steering) * Trq_m_ref[1] * lf - Trq_m_ref[2] * tr / 2 +
                     Trq_m_ref[3] * tr / 2);
        Fx_actual = i / r * (Trq_m_ref[0] * cos(steering) + Trq_m_ref[1] * cos(steering) + Trq_m_ref[2] + Trq_m_ref[3]);

        anti_windup_mz = Mz_ref - Mz_actual;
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
        double Trq_front;
        if (balance_front_rear && vx < 4.0)
            Trq_front = factor_grip * std::min(Trq_rear * Fz_front / Fz_rear, Trq_m_max);
        else
            Trq_front = Trq_m_max * command;
        Trq_m_ref[0] = Trq_m_ref[1] = Trq_front; // Front
        Trq_m_ref[2] = Trq_m_ref[3] = Trq_rear;  // Rear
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
            double Trq_rear = std::max(Trq_front * Fz_rear / Fz_front, -Trq_m_max_regen);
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
    msg.desiredMz = Mz_ref;
    msg.feedForwardMz = Mz_ff;
    msg.feedBackMz = Mz_fb;
    msg.actualMz = Mz_actual;
    msg.errorMz = Mz_ref - Mz_actual;
    msg.limitMz = Mz_max;
    msg.desiredFx = Fx_ref;
    msg.actualFx = Fx_actual;
    msg.errorFx = Fx_ref - Fx_actual;
    msg.limitFx = Fx_v_max;
    msg.frontLeftTorque = Trq_m_ref[0];
    msg.frontRightTorque = Trq_m_ref[1];
    msg.rearLeftTorque = Trq_m_ref[2];
    msg.rearRightTorque = Trq_m_ref[3];
    msg.alpha1 = alpha_fx;
    msg.alpha2 = alpha_mz;
    msg.enableTV = active_control;
    msg.resetTV = reset;
    msg.exitflag = exit_flag;
    msg.command = command;

    torqueVectoring_Pub.publish(msg);
}
