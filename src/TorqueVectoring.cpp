#include "../include/TorqueVectoring.h"

TorqueVectoring::TorqueVectoring() {}

void TorqueVectoring::setup(ros::NodeHandle *nh)
{
    // Load parameters
    nh->param<bool>("/CTRL/AWD", awd, true);
    nh->param<bool>("/CTRL/dv_mode", dv, false);
    nh->param<bool>("/CTRL/TV/BrakeVectoring", brake_vectoring, false);
    nh->param<double>("/CTRL/freq/TorqueVectoring", freq, 200.0);
    nh->param<double>("/CTRL/vhcl/lr", lr, 0.7944);
    nh->param<double>("/CTRL/vhcl/lf", lf, 0.7356);
    nh->param<double>("/CTRL/vhcl/i", i, 9.05);
    nh->param<double>("/CTRL/vhcl/tr", tr, 1.15);
    nh->param<double>("/CTRL/vhcl/tf", tf, 1.2);
    nh->param<double>("/CTRL/vhcl/WheelRadius", r, 0.2032);
    nh->param<double>("/CTRL/TV/Tunning", tunning, 1.0);
    nh->param<double>("/CTRL/TV/kp", kp, 1.0);
    nh->param<double>("/CTRL/TV/ki", ki, 0.0);
    nh->param<double>("/CTRL/TV/BrakeFactor", brake_factor, 0.5);
    nh->param<double>("/CTRL/TV/BrakeThMin", brake_min, 0.15);
    nh->param<double>("/CTRL/TV/BrakeThMax", brake_max, 0.7);
    nh->param<double>("/CTRL/TV/WeightFF", w_ff, 0.1);
    nh->param<double>("/CTRL/TV/CutoffFreqYawRef", fc_yaw, 10.0);
    nh->param<double>("/CTRL/TV/CutoffFreqCommand", fc_command, 10.0);
    nh->param<double>("/CTRL/TV/MaxSlopeCommand", max_slope_command, 0.1);
    nh->param<double>("/CTRL/safety/Gas", safety_gas, 0.1);
    nh->param<double>("/CTRL/safety/Brake", safety_brake, 0.35);

    // Publishers, subscribers and timers
    mode_Sub =
        nh->subscribe<ctrl_msgs::ModeParameters>("/CTRL/ModeParameters", 10, &TorqueVectoring::modeCallback, this);
    steering_Sub =
        nh->subscribe<el_msgs::GeneralSensor>("/EL/Sensors/Steering", 10, &TorqueVectoring::steeringCallback, this);
    throttle_Sub = nh->subscribe<el_msgs::GeneralSensor>("/EL/Sensors/ThrottleEncoder", 10,
                                                         &TorqueVectoring::throttleCallback, this);
    as_commands_Sub =
        nh->subscribe<as_msgs::CarCommands>("/AS/C/commands", 10, &TorqueVectoring::asCommandsCallback, this);
    brake_Sub =
        nh->subscribe<el_msgs::GeneralSensor>("/EL/Sensors/BrakeEncoder", 10, &TorqueVectoring::brakeCallback, this);
    imu_Sub = nh->subscribe<sensor_msgs::Imu>("/EL/Sensors/vectornav/IMU", 10, &TorqueVectoring::imuCallback, this);
    kinematic_Sub = nh->subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Kinematics", 10,
                                                         &TorqueVectoring::kinematicCallback, this);
    dynamic_Sub =
        nh->subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Dynamics", 10, &TorqueVectoring::dynamicCallback, this);
    battery_Sub = nh->subscribe<el_msgs::BatteryStatus>("/EL/Accumulator/AccumulatorStatus", 10,
                                                        &TorqueVectoring::batteryStatusCallback, this);
    soc_Sub = nh->subscribe<shrd_msgs::StateOfCharge>("/EL/Accumulator/SoC", 10, &TorqueVectoring::socCallback, this);
    rb_Sub =
        nh->subscribe<ctrl_msgs::RegenerativeBrake>("/CTRL/RegenerativeBrake", 10, &TorqueVectoring::rbCallback, this);
    torqueVectoring_Pub = nh->advertise<ctrl_msgs::TorqueVectoring>("/CTRL/TorqueVectoring", 10, true);
    plausability_Pub = nh->advertise<ctrl_msgs::PowerControl>("/CTRL/Plausability", 10, true);

    ts = 1 / freq;            // sample time
    n_motors = (awd) ? 4 : 2; // number of motors
    ev = !dv;                 // EV or DV mode
    t = (tr + tf) / 2;        // track width
    first_time = true;
    reset = true;
    callbacks_arrived = false;
    kin_arrived = false;
    dyn_arrived = false;
    imu_arrived = false;
    steering_arrived = false;
    throttle_arrived = false;
    as_commands_arrived = false;
    brake_arrived = false;
    rb_arrived = false;
    enable_tv = false;
    alpha_r = 1 - exp(-2 * M_PI * ts * fc_yaw);
    yawrate_ref = 0.0;
    alpha_c = 1 - exp(-2 * M_PI * ts * fc_command);
    command = 0.0;
    previous_command = 0.0;
    plausability = 1;

    calculationTimer = nh->createTimer(ros::Duration(ts), &TorqueVectoring::calculationTimerCallback, this);
    calculationTimer.stop();

    Fz_w_actual.resize(4);
    Trq_w_ref.resize(4);
    Trq_m_ref.resize(4);
    pc_trq.resize(4);
    rb_trq.resize(4);
    tc_trq.resize(4);
}

void TorqueVectoring::calculationTimerCallback(const ros::TimerEvent &event)
{
    safetyCommand();
    calculateYawRateRef();
    yawRateControl();
    forceReference();
    if (enable_tv)
        allocateTorque();
    else
        rawTorque();
    publish();
}

void TorqueVectoring::modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg)
{
    enable_tv = msg->TVEnableMode;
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
            kin_arrived && dyn_arrived && imu_arrived && steering_arrived && battery_arrived && soc_arrived;
        if (ev)
            callbacks_arrived = common_callbacks && throttle_arrived && brake_arrived && rb_arrived;
        else
            callbacks_arrived = common_callbacks && as_commands_arrived && rb_arrived;
    }
    if (first_time && callbacks_arrived)
    {
        calculationTimer.start();
        first_time = false;
    }
}

void TorqueVectoring::steeringCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    steering = msg->SensorValue;
    if (!steering_arrived)
        steering_arrived = true;
}

void TorqueVectoring::throttleCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    if (ev)
    {
        throttle = max(min((double)msg->SensorValue / 100.0, 1.0), 0.0);
        if (!throttle_arrived)
            throttle_arrived = true;
    }
}

void TorqueVectoring::asCommandsCallback(const as_msgs::CarCommands::ConstPtr &msg)
{
    if (dv)
    {
        throttle = max(min((double)msg->motor, 1.0), 0.0);
        brake = fabs(min(max((double)msg->motor, -1.0), 0.0));
        if (!as_commands_arrived)
            as_commands_arrived = true;
    }
}

void TorqueVectoring::brakeCallback(const el_msgs::GeneralSensor::ConstPtr &msg)
{
    if (ev)
    {
        double brake_encoder = (double)msg->SensorValue / 100.0;
        if (brake_encoder > brake_min)
            brake = min((brake_encoder - brake_min) / (brake_max - brake_min), 1.0);
        else
            brake = 0.0;
        if (!brake_arrived)
            brake_arrived = true;
    }
}

void TorqueVectoring::imuCallback(const sensor_msgs::Imu::ConstPtr &msg)
{
    yawrate_actual = msg->angular_velocity.z;
    if (!imu_arrived)
        imu_arrived = true;
}

void TorqueVectoring::kinematicCallback(const ctrl_msgs::Estimation::ConstPtr &msg)
{
    vx = msg->vxCOG;
    if (!kin_arrived)
        kin_arrived = true;
}

void TorqueVectoring::dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg)
{
    Fz_w_actual[0] = msg->frontLeftFZ;
    Fz_w_actual[1] = msg->frontRightFZ;
    Fz_w_actual[2] = msg->rearLeftFZ;
    Fz_w_actual[3] = msg->rearRightFZ;

    Fz_left = Fz_w_actual[0] + Fz_w_actual[2];
    Fz_right = Fz_w_actual[1] + Fz_w_actual[3];
    Fz_front = Fz_w_actual[0] + Fz_w_actual[1];
    Fz_rear = Fz_w_actual[2] + Fz_w_actual[3];
    Fz_total = Fz_left + Fz_right;

    if (!dyn_arrived)
        dyn_arrived = true;
}

void TorqueVectoring::batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr &msg)
{
    V_bat = msg->Vbat;
    T_bat = msg->Tmax;
    if (!battery_arrived)
        battery_arrived = true;
}

void TorqueVectoring::socCallback(const shrd_msgs::StateOfCharge::ConstPtr &msg)
{
    soc = msg->soc;
    if (!soc_arrived)
        soc_arrived = true;
}

void TorqueVectoring::rbCallback(const ctrl_msgs::RegenerativeBrake::ConstPtr &msg)
{
    intensity_target = msg->predictedIdc;
    if (!rb_arrived)
        rb_arrived = true;
}

// Limitations that apply to the four motors
void TorqueVectoring::safetyCommand()
{
    // Choose command based on driver or AS commands
    double new_command = 0.0;
    if (brake > 0.0)
        new_command = -brake;
    else if (throttle >= 0.0)
        new_command = throttle;

    // Filter the command
    command = command + alpha_c * (new_command - command);

    // Limit the slope of the command
    double diff = (command - previous_command) / ts;
    if (diff > max_slope_command)
        command = previous_command + max_slope_command;
    else if (diff < -max_slope_command)
        command = previous_command - max_slope_command;

    checkPlausability();
    command *= plausability;

    checkTemperaturesBat();
    command *= temp_factor_bat;

    // In braking mode
    if (command < 0.0)
    {
        checkSoc();
        command *= soc_factor;
    }
}

void TorqueVectoring::checkPlausability()
{
    // state 0 -> plausability on | state 1 -> plausability off
    if (plausability == 1 && throttle > safety_gas && brake > safety_brake)
        plausability = 0;
    else if (plausability == 0 && throttle < safety_gas && brake < safety_brake)
        plausability = 1;
    else
        plausability = plausability;

    ctrl_msgs::PowerControl msg;
    msg.header.stamp = ros::Time::now();
    msg.frontLeftTorque = plausability;
    msg.frontRightTorque = plausability;
    msg.rearLeftTorque = plausability;
    msg.rearRightTorque = plausability;
    plausability_Pub.publish(msg);
}

void TorqueVectoring::checkTemperaturesBat()
{
    if (command < 0.0)
        temp_factor_bat = (T_bat >= 45) ? 0.0 : (T_bat >= 40) ? (40 - T_bat) / 5 : 1.0;
    else
        temp_factor_bat = (T_bat >= 60) ? 0.0 : (T_bat >= 55) ? (55 - T_bat) / 5 : 1.0;
}

void TorqueVectoring::checkSoc() { soc_factor = (soc >= 95) ? 0.0 : (soc >= 90) ? (95 - soc) / 5 : 1.0; }

void TorqueVectoring::calculateYawRateRef()
{
    double new_yawrate_ref = (vx * tan(steering) * cos(atan((lr * tan(steering)) / (lf + lr)))) / (lf + lr);
    yawrate_ref = yawrate_ref + alpha_r * (new_yawrate_ref - yawrate_ref);
    Mz_ff = w_ff * 0.0; // possible feedforward through lut
}

void TorqueVectoring::yawRateControl()
{
    error = yawrate_ref - yawrate_actual;
    integral += error * ts;

    resetIntegral();
    Mz_fb = kp * error + ki * integral - (1 / kp) * anti_windup_mz;

    Mz_ref = Mz_fb + Mz_ff;

    if (vx < 4.0)
        Mz_ref = max(0.0, Mz_ref * (vx - 2.5) / 1.5);
    
    // Limit Mz with plausability, temp_factor_bat and soc_factor
    // This is because command only affects Fx_ref
    Mz_ref *= plausability * temp_factor_bat * soc_factor;
}

void TorqueVectoring::forceReference()
{
    if (command < 0.0)
    {
        double Fx_command = Fx_v_max_regen * command;
        double Fx_regen = V_bat * intensity_target / vx;
        Fx_ref = max(Fx_command, Fx_regen);
        cout << "brake = " << brake << endl;
        cout << "Fx_ref = " << Fx_ref << endl;
        Mz_ref =
            (brake_vectoring) ? Mz_ref * brake_factor : 0.0; // brake_factor should be function of the steering angle
    }
    else
        Fx_ref = Fx_v_max * command;
}

void TorqueVectoring::allocateTorque()
{
    if (Fx_ref < 0.0)
        Mz_limit = Mz_max / Fx_v_max_regen * (Fx_v_max_regen + Fx_ref);
    else
        Mz_limit = Mz_max / Fx_v_max * (Fx_v_max - Fx_ref);
    Mz_ref_sat = (Mz_ref > 0) ? min(Mz_ref, Mz_limit) : max(Mz_ref, -Mz_limit);
    anti_windup_mz += (Mz_ref_sat > 0) ? (Mz_ref_sat - Mz_limit) * ts : (Mz_ref_sat + Mz_limit) * ts;

    // Torque allocator
    Trq_r = r * (Fx_ref + Mz_ref_sat * (2 / t)) / 2;
    Trq_l = r * (Fx_ref - Mz_ref_sat * (2 / t)) / 2;

    Trq_r = max(min(Trq_r, Trq_r_max), -Trq_r_max_regen); // tot i que no hauria d'afectar si la funció per
    Trq_l = max(min(Trq_l, Trq_l_max), -Trq_l_max_regen); // limitar Mz_ref i Fx_ref està ben feta

    if (awd)
    {
        if (command >= 0)
        {
            Trq_w_ref[0] = Trq_l * (Fz_w_actual[0] / Fz_left);  // FL
            Trq_w_ref[1] = Trq_r * (Fz_w_actual[1] / Fz_right); // FR
            Trq_w_ref[2] = Trq_l * (Fz_w_actual[2] / Fz_left);  // RL
            Trq_w_ref[3] = Trq_r * (Fz_w_actual[3] / Fz_right); // RR

            Trq_m_ref[0] = Trq_w_ref[0] / i; // FL
            Trq_m_ref[1] = Trq_w_ref[1] / i; // FR
            Trq_m_ref[2] = Trq_w_ref[2] / i; // RL
            Trq_m_ref[3] = Trq_w_ref[3] / i; // RR

            if (Trq_m_ref[0] > Trq_m_max)
            {
                double leftover_left = Trq_m_ref[0] - Trq_m_ref[2]; // potser no val la pena el leftover, limitar
                Trq_m_ref[0] = Trq_m_max;                           // el maxim i l'altre amb Fz, com en frenada
                Trq_m_ref[2] = Trq_m_ref[2] + leftover_left;
            }
            else if (Trq_m_ref[2] > Trq_m_max)
            {
                double leftover_left = Trq_m_ref[2] - Trq_m_ref[0];
                Trq_m_ref[2] = Trq_m_max;
                Trq_m_ref[0] = Trq_m_ref[0] + leftover_left;
            }
            else if (Trq_m_ref[1] > Trq_m_max)
            {
                double leftover_right = Trq_m_ref[1] - Trq_m_ref[3];
                Trq_m_ref[1] = Trq_m_max;
                Trq_m_ref[3] = Trq_m_ref[3] + leftover_right;
            }
            else if (Trq_m_ref[3] > Trq_m_max)
            {
                double leftover_right = Trq_m_ref[3] - Trq_m_ref[1];
                Trq_m_ref[3] = Trq_m_max;
                Trq_m_ref[1] = Trq_m_ref[1] + leftover_right;
            }
        }
        else
        {
            Trq_w_ref[0] = Trq_l * (Fz_w_actual[0] / Fz_left);  // FL
            Trq_w_ref[1] = Trq_r * (Fz_w_actual[1] / Fz_right); // FR
            Trq_w_ref[2] = Trq_l * (Fz_w_actual[2] / Fz_left);  // RL
            Trq_w_ref[3] = Trq_r * (Fz_w_actual[3] / Fz_right); // RR

            Trq_m_ref[0] = Trq_w_ref[0] / i; // FL
            Trq_m_ref[1] = Trq_w_ref[1] / i; // FR
            Trq_m_ref[2] = Trq_w_ref[2] / i; // RL
            Trq_m_ref[3] = Trq_w_ref[3] / i; // RR

            if (Trq_m_ref[0] < -Trq_m_max_regen)
            {
                Trq_m_ref[0] = -Trq_m_max_regen;
                Trq_m_ref[2] = max(-Trq_m_max_regen * Fz_rear / Fz_front, -Trq_m_max_regen);
            }
            else if (Trq_m_ref[1] < -Trq_m_max_regen)
            {
                Trq_m_ref[1] = -Trq_m_max_regen;
                Trq_m_ref[3] = max(-Trq_m_max_regen * Fz_rear / Fz_front, -Trq_m_max_regen);
            }
            else if (Trq_m_ref[2] < -Trq_m_max_regen)
            {
                Trq_m_ref[2] = -Trq_m_max_regen;
                Trq_m_ref[0] = max(-Trq_m_max_regen * Fz_front / Fz_rear, -Trq_m_max_regen);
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
        Trq_w_ref[2] = Trq_l; // FL
        Trq_w_ref[3] = Trq_r; // FR

        Trq_m_ref[2] = max(min(Trq_w_ref[2] / i, Trq_m_max), -Trq_m_max_regen); // FL
        Trq_m_ref[3] = max(min(Trq_w_ref[3] / i, Trq_m_max), -Trq_m_max_regen); // FR

        if (Trq_m_ref[2] > Trq_m_max)
            Trq_m_ref[2] = Trq_m_max;
        else if (Trq_m_ref[3] > Trq_m_max)
            Trq_m_ref[3] = Trq_m_max;

        Trq_m_ref[0] = Trq_m_ref[1] = 0.0;
    }
}

void TorqueVectoring::rawTorque()
{
    if (awd)
    {
        if (command >= 0.0)
        {
            double Trq_rear = Trq_m_max * command;
            double Trq_front = min(Trq_rear * Fz_front / Fz_rear, Trq_m_max);
            Trq_m_ref[0] = Trq_m_ref[1] = Trq_front; // Front
            Trq_m_ref[2] = Trq_m_ref[3] = Trq_rear;  // Rear
        }
        else if (command < 0.0)
        {
            double Trq_front = Trq_m_max_regen * command;
            double Trq_rear = max(Trq_front * Fz_rear / Fz_front, -Trq_m_max_regen);
            Trq_m_ref[0] = Trq_m_ref[1] = Trq_front; // Front
            Trq_m_ref[2] = Trq_m_ref[3] = Trq_rear;  // Rear
        }
    }
    else
    {
        // Si anem 2WD també s'ha de fer millor
        if (command >= 0.0)
        {
            Trq_m_ref[0] = 0.0;                  // FL
            Trq_m_ref[1] = 0.0;                  // FR
            Trq_m_ref[2] = Trq_m_max * command; // RL
            Trq_m_ref[3] = Trq_m_max * command; // RR
        }
        else if (command < 0.0)
        {
            Trq_m_ref[0] = 0.0;                      // FL
            Trq_m_ref[1] = 0.0;                      // FR
            Trq_m_ref[2] = Trq_m_max_regen * command; // RL
            Trq_m_ref[3] = Trq_m_max_regen * command; // RR
        }
    }
}

void TorqueVectoring::resetIntegral()
{
    if (steering > -0.1 && steering < 0.1)
    {
        integral = 0.0;
        anti_windup_mz = 0.0;
        reset = true;
    }
    else
        reset = false;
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
    msg.alpha1 = 0.0;
    msg.alpha2 = 0.0;
    msg.enableTV = enable_tv;
    msg.resetTV = reset;
    msg.exitflag = 0.0;

    torqueVectoring_Pub.publish(msg);
}