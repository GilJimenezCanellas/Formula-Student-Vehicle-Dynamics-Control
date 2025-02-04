#ifndef PARAMS_REGEN_CTRL_HPP
#define PARAMS_REGEN_CTRL_HPP
#include <ros/ros.h>

struct Parameters{
    // void defineParameters(const ros::NodeHandle &nh);
    Parameters(const ros::NodeHandle &nh);
    double g;
    double freq;
    double throttle_disable;
    bool isDV;
    bool isSim;
    bool is4wd;
    bool doIdealCurve;

    struct Vehicle{
        double mass;
        double radius;
        double i;
        double wheel_inertia;
        double lr;
        double lf;
        double CoG_z;

    } vhcl;

    struct hydraulics_parameters{
        double AC; // pistons area
        int nf, nr; // nº pistons
        double mud; // friction coeff. btw brake discs & pads
        double rm; //
    } Hyd;

    struct slip_controller{
        double Kp;
        double Ki;
        double SRref;
        bool on;
        int iBufferLen;
        int srBufferLen;
        double thldSRFeedFwd;
        double peakSR;
    } SlipCtrl;

    struct regen_controller{
        double iMax;
        double iNominal;
        bool estimate_eff;
        double base_efficency;
        int iBufferLen;
        int movAvLen;
        double kp;
        double ki;
    } RegenCtrl;

    struct brake_pedal{
        double Min;
        double Max;
    }bpe;
       
};

#endif