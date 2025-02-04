#ifndef DEGNERATE_HPP
#define DEGNERATE_HPP

#include <iostream>
#include <vector>
#include <cmath>
#include <string>
#include <fstream>

#include <ros/ros.h>
#include <ctrl_msgs/RegenerativeBrake.h>

#include "utils/buffer.hh"
#include "utils/params.hh"
#include "utils/lut.hh"
#include "modules/slip_controller.hpp"
#include "modules/intensity_controller.hpp"

#include <eigen3/Eigen/Dense>


using namespace std;


class RB{
    private:

        double total_dec=0.0;
        double predicted_intensity=0.0;
        double generating_power=0.0; 
        double VMaxFactor = 0;
        vector<double> Factor, VelocityFactor, hydTrq, elTrq, slipLimitTrq;

        bool isDV = false;
        bool isSim = false;

        /// @brief Compute SoC, Temperature and Velcity limitations. Scale each motors Factor accordingly
        void limitations();

        /// @brief Given the pressures measured on the front and rear brakes computes the hydraulic deceleration. .
        /// @param[out] ForceF (Out): The force exerted by the hydraulic system on the front brakes.
        /// @param[out] ForceR (Out): The force exerted by the hydraulic system on the rear brakes.
        /// @return The hydraulic deceleration of the vehicle.
        double compute_hyd_decc(double &FF, double &FR);

        /// @brief Computes the electric deceleration based on demanded brake and power balance (m*a*v = V*I)
        /// @param[in] motors_intensity_limit The limit on the intensity of the motors.
        /// @return The electric deceleration.
        double compute_electric_decc(const double &motors_intensity_limit);

        /// @brief Computes the ideal deceleration based on a given front braking force.
        /// @param[in] FF The given front braking force.
        /// @return The ideal deceleration.
         double compute_ideal_decc(const double &FF);

        /// @brief Computes the ideal front braking force based on the desired deceleration.
        /// @param[in] decceleration The desired deceleration of the vehicle.
        /// @return The ideal front braking force.
        double compute_ideal_forceF(const double &decceleration);
        
        /// @brief Alllocate trq for each wheel based on the ideal curve and the slip limit.
        /// Notice that for positive ForceF and ForceR, the returned torques are negative. 
        /// @param[in] idealCurveTrq The ideal curve torque for each wheel.
        /// @param[in] slipLimitTrq The max torque for each wheel to control the slip.
        /// @return A vector containing negative torque values for each wheel.
        vector<double> compute_trq(const vector<double> &Force, const vector<double> &slipLimitF);

        /// @brief Computes each wheel braking trq based on either the ideal braking curve or vertical load distribution, aiming to maximize the effective braking force.
        /// @param[in] elDec The desired electric deceleration.
        /// @return A vector containing positive trq values for each wheel.
        vector<double> ideal_braking_curve(const double &elDec);

        double saturate(double v, double min, double max);

        /// @brief  Slip controller object
        SlipController *SlipCtrl;

        /// @brief  Intensity controller object
        IntesityController *ICtrl;
        Parameters& p;

    public:
        RB(const string &path, const ros::NodeHandle &nh, Parameters &p_);
        ~RB();

        double Vbat = 600.;
        double Ibat = 10.0;
        double Tbat = 30.0;
        double SoC, vx, brake, throttle, pressureF, pressureR, regenTrqLimit, totalFZ;
        double setpoint1 = 100.0*M_PI/30, setpoint2 = 500.0*M_PI/30, setpoint3 = 1000.0*M_PI/30; // ~ 0.235, 1.17, 2.35 m/s
        double Vmax = 0;


        /* What limits legend:

        0. Ideal Braking Curve
        1. Power balance
        2. Slip ctrl
        3. Mode Parameters/Motors
        4. Factor */
        vector<int> whatLimits;
        vector<double> motorW, motorTrq, motorPwr, gen_power_limit, SR, SA, VX, Fz;
        
        bool RBEnableMode = true;
        bool time2Reset = false;

        /// @brief State machine: RB is active if: 
        /// 1. Both wheels of one of the axles are turning at over 350 rpms 
        /// 2. The throttle position is lower than the throttle disable value 
        /// 3. The brake position is pressed 
        /// 4. ModeParameters enable 
        bool isRBactive();

        /// @brief  Main function:  Computes the braking electric torque allocation for each wheel.
        /// Takes into account the maximum available generating intesity, an ideal torque allocation and a slip control.
        /// @return A vector containing the allocated torque for each wheel.
        vector<double> electric_trq();

        /// @brief Prepares the ROS message with data on the new solution.
        /// @param[out] msg Pointer to the ROS message to be populated.
        void prepare_msg(ctrl_msgs::RegenerativeBrake* msg);
};

#endif // DEGNERATE_HPP
