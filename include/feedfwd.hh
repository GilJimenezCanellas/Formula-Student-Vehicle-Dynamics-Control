#ifndef POWER_CTRL_FEEDFWD_HH
#define POWER_CTRL_FEEDFWD_HH


#include <iostream>
#include <vector>
#include <ros/ros.h>
#include <string>

#include "utils/lut.hh"

using namespace std;

class FeedFwd{
    private:
        const double MaxMotorTrq;
        const bool is4WD;

        /// @brief rad/s to RPM
        double toRPM(const double &v) const;

        /// @brief LUT object to compute torque from power and rpms
        LUT *trqLUT;

        /// @brief LUT object to compute power from torque and rpms
        LUT *pwrLUT;

    public:
        FeedFwd(const int PowerTarget, const double MaxMotTrq, const string &pkgPath, const bool is4WD);
        ~FeedFwd();

        /// @brief Allocat max torque to each wheel based on max Power, Fz distribution and rpms
        vector<double> torqueMAX();

        /// @brief Allocat max power to each wheel based on max Power, Fz distribution and rpms
        vector<double> powerMAX();
        struct Inputs{
            double frontFzRatio = 0.4;
            double rearFzRatio = 0.6;
            vector<double> motorVelocities;
        } in;
        int TargetPower;

};

#endif //POWER_CTRL_FEEDFWD_HH
