#ifndef TORQUE_VECTORING_H
#define TORQUE_VECTORING_H
#include "ros/ros.h"

// Messages
#include "ctrl_msgs/ModeParameters.h"
#include "ctrl_msgs/TorqueVectoring.h"
#include "ctrl_msgs/Estimation.h"
#include "el_msgs/GeneralSensor.h"
#include "as_msgs/CarCommands.h"
#include "sensor_msgs/Imu.h"

// General includes
#include <vector>
#include <cmath>
#include <algorithm>

using namespace std;

class TorqueVectoring
{
    public:
        TorqueVectoring();
        void setup(ros::NodeHandle *nh);

        // Ros objects
        ros::Publisher torqueVectoring_Pub;
        ros::Subscriber mode_Sub;
        ros::Subscriber steering_Sub;
        ros::Subscriber throttle_Sub;
        ros::Subscriber as_commands_Sub;
        ros::Subscriber imu_Sub;
        ros::Subscriber kinematic_Sub;
        ros::Subscriber dynamic_Sub;

        // Timers
        ros::Timer calculationTimer;

        // Flags
        bool enable, awd, dv, ev, firstTime;

        // Parameters
        double freq, lr, lf, i, tr, tf, t, r, kp, ki, ts;
        int n_motors;

        // Variables
        double vx, yawrate, yawrate_ref, steering, throttle, Fx_ref, Trq_r, Trq_l, Fz_f,
              Fz_r, Fz_total, Mz_ref, Mz_ff, Mz_fb, error, integral;

        // Limitations
        double Tm_max, Tw_max, Fxw_max, Fx_max;

        // Arrays
        vector<double> Fz, Tw, Tm;

        // Callbacks
        void modeCallback(const ctrl_msgs::ModeParameters::ConstPtr &msg);
        void steeringCallback(const el_msgs::GeneralSensor::ConstPtr &msg);
        void throttleCallback(const el_msgs::GeneralSensor::ConstPtr &msg);
        void asCommandsCallback(const as_msgs::CarCommands::ConstPtr &msg);
        void imuCallback(const sensor_msgs::Imu::ConstPtr &msg);
        void kinematicCallback(const ctrl_msgs::Estimation::ConstPtr &msg);
        void dynamicCallback(const ctrl_msgs::Estimation::ConstPtr &msg);
        void calculationTimerCallback(const ros::TimerEvent &event);

        // Publish function
        void publish();

        // Functions
        void calculateYawRateRef();
        void yawRateControl();
        void allocateTorque();
        void rawTorque();
};
#endif