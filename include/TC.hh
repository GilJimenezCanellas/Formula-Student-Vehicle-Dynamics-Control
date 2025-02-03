#ifndef TRACTION_CTRL_HH
#define TRACTION_CTRL_HH

#include <iostream>
#include <ros/ros.h>
#include <string>

#include "modules/Trq_limit.hh"
#include "modules/Vel_limit.hh"

using namespace std;

class TC {
  private:

		double SR_Des, SR_factor, LowestMargin, MaxMu, Ki, Kp, Ffwd_scale, gearRatio;
	  int freq, iWindowLen, wheel;
  	bool accMode, simu;

		double findDesSR();

	public:
		TC(const double SR_Des, const double SR_factor, const double LowestMargin, 
			 const bool accMode, const bool TrqEnable, const bool VelEnable, const 
			 double MaxMu, const double Ki, const double Kp, const double Ffwd_scale, 
			 const double gearRatio, const double wheelRadius, const int freq, const 
			 bool simu, const int iWindowLen, const string path);
		~TC();

		TRQ *Trq_limit;
		VEL *Vel_limit; 
		// VEL_control *Vel_control;

		double SA[4], SR[4], Fz[4], vx[4], TCmaxTrq[4], TCmaxVel[4], desSR[4], offset[4],
		    	 lowSpeedMargin, TCEnableMode, desMaxVel, desMaxTrq, EnableVelCtrl, motorOn,
					 Steering;

		bool TrqEnable, VelEnable;

		void computeLimitations();

};

#endif