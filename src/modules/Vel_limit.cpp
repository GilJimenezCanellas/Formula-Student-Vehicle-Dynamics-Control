#include "../../include/modules/Vel_limit.hh"

// Constructor
VEL::VEL(const double LowestMargin, const double gearRatio, const double wheelRadius) {

	this->LowestMargin = LowestMargin;
	this->gearRatio = gearRatio;
	this->wheelRadius = wheelRadius;
}

// Destructor
VEL::~VEL(){}

// PRINCIPAL FUNCTION: Finds max vel available
double VEL::compute(const double vx, const double desSR) {

	offset(vx);

	return (vx + offset_)*wheelRadius*gearRatio/desSR;
}

// AUXILIAR FUNCTIONS

// Finds offset of vx
void VEL::offset(const double vx) {

	offset_ = (- vx + LowestMargin > 0) ? - vx + LowestMargin : 0;
}

