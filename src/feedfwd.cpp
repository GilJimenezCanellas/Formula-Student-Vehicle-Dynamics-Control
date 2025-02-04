#include "../include/feedfwd.hh"

/*Constructor*/
FeedFwd::FeedFwd(const int PowerTarget, const double MaxMotTrq, const string &pkgPath, const bool is4WD)
    : TargetPower(PowerTarget), MaxMotorTrq(MaxMotorTrq), is4WD(is4WD)
    {
    in.motorVelocities.resize(4);
    in.motorVelocities = {0.0, 0.0, 0.0, 0.0};

    /* Build Look Up Table*/
    trqLUT = new LUT(pkgPath, "trqTable", "powerVector", "rpmsVector");
    pwrLUT = new LUT(pkgPath, "powerTable", "trqVector", "rpmsVector");

}

/*Destructor*/
FeedFwd::~FeedFwd(){
    delete trqLUT;
    delete pwrLUT;
}

/* Main Function */
vector<double> FeedFwd::torqueMAX(){
    vector<double> torqueMax(4,27.9); 
    
    double frontAssignedPower = TargetPower*in.frontFzRatio;
    double rearAssignedPower =(is4WD)?  TargetPower*in.rearFzRatio: TargetPower;

    torqueMax[2]=trqLUT->compute(min(rearAssignedPower*0.5,35000.), toRPM(in.motorVelocities[2]));
    torqueMax[3]=trqLUT->compute(min(rearAssignedPower*0.5,35000.), toRPM(in.motorVelocities[3]));
    if(not(is4WD)) return torqueMax;

    if((torqueMax[2] >=27.5 || torqueMax[3] >=27.5) && is4WD){
        double realPower_RL =pwrLUT->compute(27.5, toRPM(in.motorVelocities[2]));
        double realPower_RR =pwrLUT->compute(27.5, toRPM(in.motorVelocities[3]));
        double extraPower = rearAssignedPower - (realPower_RL + realPower_RR);
        frontAssignedPower += extraPower;
    }

    torqueMax[0]=trqLUT->compute(min(frontAssignedPower*0.5 , 35000.0),toRPM(in.motorVelocities[0]));
    torqueMax[1]=trqLUT->compute(min(frontAssignedPower*0.5 , 35000.0),toRPM(in.motorVelocities[1]));

    return torqueMax;
}

vector<double> FeedFwd::powerMAX(){
    vector<double> powerMax(4,0.0);

    double rearAssignedPower =(is4WD)?  TargetPower*in.rearFzRatio: TargetPower;

    powerMax[2]= rearAssignedPower*0.5;
    powerMax[3]= rearAssignedPower*0.5;

    if(not(is4WD)) return powerMax;

    double frontAssignedPower = TargetPower*in.frontFzRatio;
    powerMax[0]=frontAssignedPower*0.5;
    powerMax[1]=frontAssignedPower*0.5;

    return powerMax;
}

double FeedFwd::toRPM(const double &v) const{
    return v*30/M_PI;
}


