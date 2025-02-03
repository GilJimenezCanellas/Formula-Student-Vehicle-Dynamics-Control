#ifndef VEL_LIMIT_HH
#define VEL_LIMIT_HH

#include <iostream>
#include <ros/ros.h>

using namespace std;

class VEL {
  private:

		void offset(const double vx);

	public:
		VEL(const double LowestMargin, const double gearRatio, const double wheelRadius);

		~VEL();

		double compute(const double vx, const double desSR);

		double offset_, gearRatio, LowestMargin, wheelRadius;
};

#endif