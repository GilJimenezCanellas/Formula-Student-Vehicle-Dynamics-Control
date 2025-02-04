#include "../include/feedbck.hh"

FeedBck::FeedBck(const int PowerLimit, const double MaxMotTrq, const double kp, 
                const double ki, const int iWindowSize, const int effWindowSize, 
                const int freq ,const string &pkgPath, const bool is4WD, const bool doTorqueControl)
                : PowerLimit(PowerLimit), MaxMotTrq(MaxMotTrq), kp(kp), ki(ki), is4WD(is4WD), doTorqueControl(doTorqueControl)
                {
    efficency.resize(4,1);
    in.motorTorques.resize(4);
    in.motorVelocities.resize(4);
    in.motorPowers.resize(4);

    max_eff = 1.0;
    min_eff =(doTorqueControl)? 0.1:0.6; 

    this-> dt = 1.0/saturate(freq, 200, 1);

    /* Build Look Up Table */
    powerLUT = new LUT(pkgPath, "powerTable", "trqVector", "rpmsVector");
    
    for(int i = 0; i<4; i++){
        integralBuffer.push_back(new Buffer<double>(iWindowSize));
        effMovingAv.push_back(new Buffer<double>(effWindowSize));
    }
}

FeedBck::~FeedBck(){
    delete powerLUT;
    for(auto& elem: integralBuffer){delete elem;}
    for(auto& elem: effMovingAv){delete elem;}
}

vector<double> FeedBck::computeEfficency(){
    
    vector<double> motorsPower =(doTorqueControl)? PowerLUT(in.motorVelocities, in.motorTorques): in.motorPowers;
    vector<double> batPower = PowerBat(in.Pbat,motorsPower);
    for(int i = 0; i<4; i++){
        if(in.motorTorques[i]<=0.0) continue;
        double error = motorsPower[i]/efficency[i]-batPower[i];
        double u = PI(error,i);
        double ae = 1.0+u/batPower[i];
        effMovingAv[i]->addElement(ae);
        efficency[i] = saturate(effMovingAv[i]->getAverage(), max_eff, min_eff);
    }
    if(not(is4WD)) efficency[0] = efficency[1] = 1.0;

    return efficency;
}


vector<double> FeedBck::PowerLUT(const vector<double> &velocity, const vector<double> &actualTorques){

    vector<double> mPower(4,0.0);
    mPower[2]=saturate(powerLUT->compute(actualTorques[2],toRPM(velocity[2])), 35000, 1.0);
    mPower[3]=saturate(powerLUT->compute(actualTorques[3],toRPM(velocity[3])), 35000, 1.0);
    if(not(is4WD)) return mPower;

    mPower[0]=saturate(powerLUT->compute(actualTorques[0],toRPM(velocity[0])), 35000, 1.0);
    mPower[1]=saturate(powerLUT->compute(actualTorques[1],toRPM(velocity[1])), 35000, 1.0);
    return mPower;

}

vector<double> FeedBck::PowerBat(const double &Pbat, const vector<double> &motorsPower){
    vector<double> motorsBatPower(4);

    double sum;
    for(auto& elem: motorsPower){sum+=elem;}

    for(int i=0; i<4; i++){
        motorsBatPower[i] = saturate(Pbat,numeric_limits<double>::max(),0.0) * motorsPower[i]/saturate(sum,numeric_limits<double>::max(),1.0);
        
    }
    return motorsBatPower;
}

double FeedBck::PI(const double &error, const int &which){
    double p = kp*error;
    double ae = ki*error*dt;
    integralBuffer[which]->addElement(ae);
    double i = integralBuffer[which]->getSum(); 

    return p+i;
}

double FeedBck::toRPM(const double &v) const{
    return v*30./M_PI;
}

double FeedBck::saturate(const double &v, const double max, const double min) const{
    if(v>max){return max;}
    if(v<min){return min;}
    return v;
}
