#ifndef TRQ_LIMIT_HH
#define TRQ_LIMIT_HH

#include <iostream>
#include <ros/ros.h>
#include <string>

#include "../utils/lut.hh"

using namespace std;

class TRQ {
  private:

		double FeedForward(const double desSR, const double Fz);

		double FeedBack(const double SR, const double Fz, const double desSR, 
		  					    const int wheel);

		double errorI, last_error, gearRatio, wheelRadius, Ffwd_scale, Kp, Ki, gainP, gainI;
		int freq;
		string path;

	  std::chrono::_V2::system_clock::time_point tic;
  	std::chrono::_V2::system_clock::time_point tac;
		
		// LUT object to compute Fx function of the desired slip ratio and Fz
		LUT *FxLUT;

		// LUT object to compute stiffness function of slip ratio
		LUT *stfLUT;

	public:
		TRQ(const double gearRatio, const double wheelRadius, const double Ffwd_scale, 
				const int freq, const double Kp, const double Ki, const string path);

		~TRQ();

		double compute(const double vx, const double desSR, const double SR,
        					 const double Fz, const int wheel);
};

#endif