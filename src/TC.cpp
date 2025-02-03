#include "../include/TC.hh"

// Constructor
TC::TC(const double SR_Des, const double SR_factor, const double LowestMargin, 
			 const bool accMode, const bool TrqEnable, const bool VelEnable, const 
			 double MaxMu, const double Ki, const double Kp, const double Ffwd_scale, 
			 const double gearRatio, const double wheelRadius, const int freq, const 
			 bool simu, const int iWindowLen, const string path) {

	this->SR_Des = SR_Des;
	this->SR_factor = SR_factor;
	this->LowestMargin = LowestMargin;
	this->accMode = accMode;
	this->TrqEnable = TrqEnable;
	this->VelEnable = VelEnable;
	this->MaxMu = MaxMu;
	this->simu = simu;

	Trq_limit = new TRQ(gearRatio, wheelRadius, Ffwd_scale, freq, Kp, Ki, path);
	Vel_limit = new VEL(LowestMargin, gearRatio, wheelRadius);
	// Vel_control = new VEL_control();
}

// Destructor
TC::~TC() {

	delete Trq_limit;
	delete Vel_limit;
	// delete Vel_control;
}

// PRINCIPAL FUNCTION
void TC::computeLimitations() {

  bool TrqEnableCalc;
  double maxTrq;
  double maxMotorTrq;

	for (wheel = 0; wheel < 4; wheel++) {
		// Find desired slip ratio
		double desSR_ = findDesSR();
		desSR[wheel] = desSR_;

		// Velocity Limitation
		VelEnable = TCEnableMode && VelEnable;
		if (VelEnable) {
			double maxVel = Vel_limit->compute(vx[wheel], desSR_);
			TCmaxVel[wheel] = min(desMaxVel, maxVel);
			offset[wheel] = Vel_limit->offset_;
		} else {
			TCmaxVel[wheel] = desMaxVel;
		}

		// Torque Limitation (only less than  m/s)
		TrqEnableCalc = TCEnableMode && TrqEnable;
		if (TrqEnableCalc) {
			maxTrq = Trq_limit->compute(vx[wheel], desSR_, SR[wheel], Fz[wheel], wheel);
			maxMotorTrq = desMaxTrq*gearRatio/motorOn;
			TCmaxTrq[wheel] = min(maxMotorTrq, maxTrq);
		} else {
			TCmaxTrq[wheel] = maxMotorTrq;
		}

		// // Velocity Control (It was an experiment, not used)
		// if (EnableVelCtrl) {
		// 	double velocity = Vel_control->compute(vy, steering, targetVelocity, YawRate);
		// }
	}

	lowSpeedMargin = 0;
	for (int i = 0; i < 4; ++i) {
		lowSpeedMargin += offset[i];
	}

	TrqEnable = TrqEnableCalc && (simu || lowSpeedMargin > 0);
	if (!TrqEnable) {
		for (int i = 0; i < 4; ++i) {
			TCmaxTrq[wheel] = maxMotorTrq;
		}
	}

	lowSpeedMargin /= 4;
}

// AUXILIAR FUNCTIONS

// Return desired SR, based on slip angle
double TC::findDesSR() {

	double m = 2.5*SR_factor;
	return SR_Des + m*SA[wheel]*SA[wheel];
}
