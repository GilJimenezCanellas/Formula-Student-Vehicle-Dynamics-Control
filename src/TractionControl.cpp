#include "../include/TractionControl.h"

TractionControl::TractionControl() {}

void TractionControl::setup(ros::NodeHandle *nh)
{
    // Load parameters
    nh->param<bool>("CTRL/AWD",                      awd,          true);
	nh->param<bool>("/CTRL/TC/TrqEnable",            TrqEnable,    true);
	nh->param<bool>("/CTRL/TC/VelEnable",            VelEnable,    false);
    nh->param<double>("/CTRL/freq/TractionControl",  freq,         200.0);
    nh->param<double>("/CTRL/TC/SR_Des",             SR_Des,       0.225);
	nh->param<double>("/CTRL/TC/SR_factor",          SR_factor,    2.5);
	nh->param<double>("/CTRL/TC/LowestMargin",       LowestMargin, 4.7);
	nh->param<double>("/CTRL/TC/Kp",                 kp,           0);
	nh->param<double>("/CTRL/TC/Ki",                 ki,           0);
	nh->param<double>("/CTRL/TC/Ffwd_scale",         Ffwd_scale,   0.7);
    nh->param<double>("/CTRL/vhcl/i",                i,            9.05);
    nh->param<double>("/CTRL/vhcl/WheelRadius",      r,            0.2032);
    nh->param<double>("/CTRL/TC/B",                  B,            0.1);
    nh->param<double>("/CTRL/TC/C",                  C,            1.0);
    nh->param<double>("/CTRL/TC/D",                  D,            1.0);

    // Publishers, subscribers and timers
    mode_Sub = nh->subscribe<ctrl_msgs::ModeParameters>("/CTRL/ModeParameters", 10, &TractionControl::modeCallback, this);
    kinematic_Sub = nh->subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Kinematics", 10, &TractionControl::kinematicCallback, this);
    dynamic_Sub = nh->subscribe<ctrl_msgs::Estimation>("/CTRL/Estimation/Dynamics", 10, &TractionControl::dynamicCallback, this);
    TractionControl_Pub = nh->advertise<ctrl_msgs::TractionControl>("/CTRL/TractionControl", 10, true);
    
    calculationTimer = nh->createTimer(ros::Duration(freq), &TractionControl::calculationTimerCallback, this);
    calculationTimer.stop();

    ts = 1/freq; // sample time
    n_motors = (awd) ? 4 : 2; // number of motors
    firstTime = true;

    Fz.resize(4);
    Vel_max.resize(4);
    Trq_max.resize(4);
    desSR.resize(4);
    vx.resize(4);
    SA.resize(4);
    SR.resize(4);
    offset.resize(4);
}

void TractionControl::calculationTimerCallback(const ros::TimerEvent &event)
{
    for (wheel = 0; wheel < 4; wheel++)
    {
        calculateSRRef();
        calculateVelLimit();
        calculateTrqLimit();
    }
}

void TractionControl::modeCallback(const ctrl_msgs::ModeParameters::ConstPtr& msg)
{
    TCEnableMode = msg->TCEnableMode;
    desMaxVel = msg->desiredMaximumVelocity;
    desMaxTrq = msg->desiredMaximumTorque;
    n_motors = msg->motorOn;
    maxMotorTrq = desMaxTrq/(i*n_motors);
    if (firstTime) 
    {
        calculationTimer.start();
        firstTime = false;
    }
}

void TractionControl::kinematicCallback(const ctrl_msgs::Estimation::ConstPtr &msg)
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

void TractionControl::dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg)
{
    Fz[0] = msg->frontLeftFZ;
    Fz[1] = msg->frontRightFZ;
    Fz[2] = msg->rearLeftFZ;
    Fz[3] = msg->rearRightFZ;
}

void TractionControl::calculateSRRef()
{
    desSR[wheel] = SR_Des + (2.5*SR_factor)*SA[wheel]*SA[wheel];
}

void TractionControl::calculateVelLimit()
{
    if (TCEnableMode && VelEnable)
    {
        offset[wheel] = (LowestMargin > vx[wheel]) ? - vx[wheel] + LowestMargin : 0.0;
        double motor_vel = (vx[wheel] + offset[wheel])*i/r;
        Vel_max[wheel] = min(motor_vel/(1 - desSR[wheel]), desMaxVel);
    }
    else 
    {
        Vel_max[wheel] = desMaxVel;
    }
}

void TractionControl::calculateTrqLimit()
{
    if (TCEnableMode && TrqEnable)
    {
        torqueControl();
        torqueFeedForward();
        double maxTrq = (Trq_fb + Trq_ff)*i;
        Trq_max[wheel] = min(maxMotorTrq, maxTrq);
    }
    else
    {
        Trq_max[wheel] = maxMotorTrq;
    }
}

void TractionControl::torqueControl()
{
    error[wheel] = desSR[wheel] - SR[wheel];
    integral[wheel] += error[wheel]*ts;
    Trq_fb = kp*error[wheel] + ki*integral[wheel];
}

void TractionControl::torqueFeedForward()
{
    double Fx = D*Fz[wheel]*sin(C*atan(B*desSR[wheel])); // o lut(Fz, desSR, SA)
    Trq_ff = max(0.0, min(Ffwd_scale*Fx*r/i, maxMotorTrq));
}

void TractionControl::publish()
{
    ctrl_msgs::TractionControl msg;
    msg.header.stamp = ros::Time::now();
    msg.frontLeftMaxAngularVelocity  = Vel_max[0];
    msg.frontRightMaxAngularVelocity = Vel_max[1];
    msg.rearLeftMaxAngularVelocity   = Vel_max[2];
    msg.rearRightMaxAngularVelocity  = Vel_max[3];

    msg.frontLeftMaxTorque  = Trq_max[0];
    msg.frontRightMaxTorque = Trq_max[1];
    msg.rearLeftMaxTorque   = Trq_max[2];
    msg.rearRightMaxTorque  = Trq_max[3];

    msg.optSRFL = desSR[0];
    msg.optSRFR = desSR[1];
    msg.optSRRL = desSR[2];
    msg.optSRRR = desSR[3];

    msg.enableTorque   = TCEnableMode && TrqEnable;
    msg.enableVelocity = TCEnableMode && VelEnable;

    TractionControl_Pub.publish(msg);
}