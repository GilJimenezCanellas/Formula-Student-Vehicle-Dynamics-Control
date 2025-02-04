#ifndef TORQUE_VECTORING_H
#define TORQUE_VECTORING_H
#include "ros/ros.h"

// Messages
#include "ctrl_msgs/ModeParameters.h"
#include "ctrl_msgs/TractionControl.h"
#include "ctrl_msgs/Estimation.h"
#include "el_msgs/GeneralSensor.h"
#include "as_msgs/CarCommands.h"
#include "sensor_msgs/Imu.h"

// General includes
#include <vector>
#include <cmath>
#include <algorithm>

using namespace std;

class TractionControl
{
    public:
        TractionControl();
        void setup(ros::NodeHandle *nh);

        // Ros objects
        ros::Publisher TractionControl_Pub;
        ros::Subscriber mode_Sub;
        ros::Subscriber kinematic_Sub;
        ros::Subscriber dynamic_Sub;

        // Timers
        ros::Timer calculationTimer;

        // Flags
        bool TCEnableMode, TrqEnable, VelEnable, awd, firstTime;

        // Parameters
        double freq, i, r, kp, ki, ts, SR_Des, SR_factor, LowestMargin, Ffwd_scale, B, C, D;
        int n_motors, wheel;

        // Variables
        double vxCOG, Trq_fb, Trq_ff; // vx (m/s), Motor Trq feedback (Nm), Motor Trq feedforward (Nm)

        // Limitations
        double desMaxVel, desMaxTrq, maxMotorTrq; // max motor velocity (rad/s), max car torque (Nm), max motor torque (Nm)

        // Arrays
        vector<double> Fz, Vel_max, Trq_max, desSR, SA, SR, offset, vx,  error, integral;

        // Callbacks
        void modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg);
        void kinematicCallback(const ctrl_msgs::Estimation::ConstPtr &msg);
        void dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg);
        void calculationTimerCallback(const ros::TimerEvent &event);

        // Publish function
        void publish();

        // Functions
        void calculateSRRef();
        void calculateVelLimit();
        void calculateTrqLimit();
        void torqueControl();
        void torqueFeedForward();
};
#endif