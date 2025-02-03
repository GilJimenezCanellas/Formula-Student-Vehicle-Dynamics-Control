#include "../../include/modules/Trq_limit.hh"

// Constructor
TRQ::TRQ(const double gearRatio, const double wheelRadius, const double Ffwd_scale, 
				 const int freq, const double Kp, const double Ki, const string path) {

	this->gearRatio = gearRatio;
	this->wheelRadius = wheelRadius;
	this->Ffwd_scale = Ffwd_scale;
	this->freq = freq;
	this->Kp = Kp;
	this->Ki = Ki;

	FxLUT = new LUT(path, "FxTable", "slipRatio", "Fz");
	stfLUT = new LUT(path, "stfTable", "slipRatio");
}

// Destructor
TRQ::~TRQ(){}

// PRINCIPAL FUNCTION: Finds max vel available
double TRQ::compute(const double vx, const double desSR, const double SR,
        					  const double Fz, const int wheel) {

	double Fwd_trq = FeedForward(desSR, Fz);

	double Bck_trq = FeedBack(SR, Fz, desSR, wheel);

	return max(0.0, min(27.5, Fwd_trq + Bck_trq));
}

// AUXILIAR FUNCTIONS
double TRQ::FeedForward(const double desSR, const double Fz) {

	// Find Fx, with the tire model (pacejka)
	double Fx = FxLUT->compute(desSR, Fz);

	// Set limitations, always between 0 and 27.5
	return max(0.0, min(27.5, Ffwd_scale*Fx*wheelRadius/gearRatio));
}

double TRQ::FeedBack(const double SR, const double Fz_, const double desSR, 
										 const int wheel) {

	tic = std::chrono::system_clock::now();
  	std::chrono::duration<double> dt = (tic-tac);
  	tac = tic;
	freq = 1/dt.count();

	double Fz = max(0.01, Fz_);
	double long_stiffness = fabs(Fz*stfLUT->compute(fabs(SR), 0));
	if (wheel < 2) {
		gainP = Kp * long_stiffness * 2 * freq;
		gainI = Ki * long_stiffness * 2 / freq; 
	} else {
		gainP = Kp * long_stiffness * freq;
		gainI = Ki * long_stiffness / freq;
	}

	double error = min(0.0, max(-1.0, desSR - SR));
	
	errorI += (error-last_error)/freq;
	last_error = error;

	return max(-27.5, min(0.0, error*gainP + errorI*gainI));
}

