#include "../../include/utils/params.hh"

Parameters::Parameters(const ros::NodeHandle &nh){
    nh.param<double>("/CTRL/vhcl/g", g, 9.81);
    nh.param<double>("/CTRL/freq/Braking", freq, 100);
    nh.param<double>("/CTRL/RB/GasDisable", throttle_disable, 0.1);
    nh.param<bool>("/CTRL/dv_mode", isDV, false);
    nh.param<bool>("CTRL/param/Simulation", isSim, false);
    nh.param<bool>("CTRL/AWD", is4wd, false);
    nh.param<bool>("/CTRL/RB/doIdealCurve", doIdealCurve, false);


    if(isDV) nh.param<double>("/CTRL/vhcl/m_dv", vhcl.mass, 225);
    else nh.param<double>("/CTRL/vhcl/m_ev",vhcl.mass, 300);

    nh.param<double>("/CTRL/vhcl/i", vhcl.i, 10);
    nh.param<double>("/CTRL/vhcl/WheelRadius", vhcl.radius, 0.3);
    nh.param<double>("/CTRL/vhcl/Wheel_Iz", vhcl.wheel_inertia, 0.5);
    nh.param<double>("/CTRL/vhcl/lr", vhcl.lr, 1.5);
    nh.param<double>("/CTRL/vhcl/lf", vhcl.lf, 1.5);
    nh.param<double>("/CTRL/vhcl/CoG_z", vhcl.CoG_z, 0.5);
    nh.param<double>("/CTRL/vhcl/AC", Hyd.AC, 0.1);
    nh.param<int>("/CTRL/vhcl/nf", Hyd.nf, 8);
    nh.param<int>("/CTRL/vhcl/nr", Hyd.nr, 4);
    nh.param<double>("/CTRL/vhcl/mud", Hyd.mud, 0.5);
    nh.param<double>("/CTRL/vhcl/rm", Hyd.rm, 0.5);

    nh.param<double>("/CTRL/RB/IntensityControl/Imax", RegenCtrl.iMax, 30.0);
    nh.param<double>("/CTRL/RB/IntensityControl/Inominal", RegenCtrl.iNominal, 30.0);
    nh.param<bool>("/CTRL/RB/IntensityControl/estimate_eff", RegenCtrl.estimate_eff, false);
    nh.param<double>("/CTRL/RB/IntensityControl/base_efficency", RegenCtrl.base_efficency, 0.9);
    nh.param<int>("/CTRL/RB/IntensityControl/iBufferSize", RegenCtrl.iBufferLen, 150);
    nh.param<int>("/CTRL/RB/IntensityControl/movAvLen", RegenCtrl.movAvLen, 10);
    nh.param<double>("/CTRL/RB/IntensityControl/kp", RegenCtrl.kp, 1.0);
    nh.param<double>("/CTRL/RB/IntensityControl/ki", RegenCtrl.ki, 1.0);

    nh.param<double>("/CTRL/RB/BrakeEnable", bpe.Min, 0.0);
    nh.param<double>("/CTRL/RB/BrakeMax", bpe.Max, 1.0);

    nh.param<bool>("/CTRL/RB/SlipCtrl/doSlipCtrl", SlipCtrl.on, false);
    nh.param<double>("/CTRL/RB/SlipCtrl/SRref", SlipCtrl.SRref, 1.0);
    nh.param<double>("/CTRL/RB/SlipCtrl/peakSR", SlipCtrl.peakSR, 0.13);
    nh.param<double>("/CTRL/RB/SlipCtrl/kp", SlipCtrl.Kp, 1.0);   
    nh.param<double>("/CTRL/RB/SlipCtrl/ki", SlipCtrl.Ki, 1.0);
    nh.param<int>("/CTRL/RB/SlipCtrl/iWindowSize", SlipCtrl.iBufferLen, 10);
}