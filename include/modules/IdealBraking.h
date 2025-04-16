#ifndef IDEAL_BRAKING_H
#define IDEAL_BRAKING_H

#include <algorithm>
#include <cmath>

#include "../TorqueVectoring.h"

using namespace ros;
using std::max;
using std::min;
using std::pow;
using std::sqrt;

class IdealBraking
{
public:
    IdealBraking(TorqueVectoring* tv_ptr, ros::NodeHandle& nh);

    void computeIdealCurveRegen();
    void computeIdealCurveBrakeVectoring();
    double computeHydDecc();
    double computeIdealForceFront();
    double computeIdealDecc(double Fx_front);

private:
    TorqueVectoring* tv;

    // Parameters
    double brake_max, ac, nf, nr, mud, rm, h_cog, g;

    // Variables
    double ax_total_target, Fx_total_f, Fx_el_f, Fx_el_r, Fx_hy_actual_f, Fx_hy_actual_r;
};

#endif // IDEAL_BRAKING_H