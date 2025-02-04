#ifndef POWER_CTRL_FEEDBCK_HH
#define POWER_CTRL_FEEDBCK_HH

#include <iostream>
#include <vector>
#include <ros/ros.h>
#include <limits>

#include "utils/buffer.hh"
#include "utils/lut.hh"


using namespace std;

class FeedBck{
    private:
        const bool is4WD, doTorqueControl;
        const int PowerLimit;
        const double MaxMotTrq, kp, ki;
        double dt;
        double max_eff, min_eff;

        /// @brief PI controller on the error between the battery power and the the motors power
        /// @param error: difference between the battery power assigned to a motor and the measured (or computed) motors power
        /// @param which: index of the motor
        double PI(const double &error, const int &which);

        /// @brief Saturates a value between a maximum and a minimum
        /// @param v: value to saturate
        /// @param max: maximum value
        /// @param min: minimum value
        /// @return Saturated value
        double saturate(const double &v, const double max, const double min) const;

        /// @brief Converts a velocity from rad/s to RPM
        double toRPM(const double &v) const;

        vector<double> efficency;

        /// @brief {Torque [Nm], w [RPM]} -> {Power [W]} 
        /// @param velocity: actual velocity from each motor
        /// @param actualTorques: actual torque from each motor
        /// @return Estimated power consumption vector
        vector<double> PowerLUT(const vector<double> &velocity, const vector<double> &actualTorques);

        /// @brief Assigns a percentage of the battery power to each motor proportionally to the motors power consumption
        /// @param Pbat: battery power
        /// @param motorsPower: actual power from each motor
        /// @return Power consumption vector
        vector<double> PowerBat(const double &Pbat, const vector<double> &lutPower);
        
        vector<Buffer<double>*> effMovingAv; // Moving average for smoothing purposes
        vector<Buffer<double>*> integralBuffer;  // Integral buffer for PI control

        /// @brief LUT object to compute the motors power based on the torque and velocity
        LUT *powerLUT;


    public:
        FeedBck(const int PowerLimit, const double MaxMotTrq, const double kp, const double ki, const int iWindowSize, const int effWindowSize, const int freq, const string &pkgPath, const bool is4WD, const bool doTorqueControl);
        ~FeedBck();

        /// @brief Computes the efficency between battery power and inverter power (motoring mode)
        /// @param Pbat: battery power
        /// @param motorVelocities: actualVelocity from each motor
        /// @param motorTorques: actualTorque from each motor
        /// @param motorPowers: actualPower from each motor
        /// @return efficency vector
        vector<double> computeEfficency();

        struct Inputs{
            vector<double> motorTorques;
            vector<double> motorVelocities;
            vector<double> motorPowers;
            double Pbat;
            bool RBactive;
        } in;

};



#endif // POWER_CTRL_FEEDBCK_HH