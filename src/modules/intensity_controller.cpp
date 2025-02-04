#include "../../include/modules/intensity_controller.hpp"

IntesityController::IntesityController(const string &pkgPath, const bool doTorqueControl, Parameters &p_)
                :p(p_), kp(p_.RegenCtrl.kp), ki(p_.RegenCtrl.ki), is4WD(p_.is4wd), doTorqueControl(doTorqueControl)
                {
    efficency.resize(4,1);

    // this->p = p_;
    max_eff = 1.1;
    min_eff =(doTorqueControl)? 0.1:0.8; 

    this-> dt = 1.0/saturate(p.freq, 200, 1);

    /* Build Look Up Table */
    powerLUT = new LUT(pkgPath, "intensity_controller/powerTable", "intensity_controller/trqVector", "intensity_controller/rpmsVector");
    
    for(int i = 0; i<4; i++){
        integralBuffer.push_back(new Buffer<double>(p.RegenCtrl.iBufferLen));
        effMovingAv.push_back(new Buffer<double>(p.RegenCtrl.movAvLen));
    }
}

IntesityController::~IntesityController(){
    delete powerLUT;
    for(auto& elem: integralBuffer){delete elem;}
    for(auto& elem: effMovingAv){delete elem;}
}

double IntesityController::computeMaxIntesity(const double &Pbat, const double Ibat, const vector<double>& motorVelocities, 
                                                const vector<double>& motorTorques, const vector<double>& motorPowers){
    double max_current_bat = cellsDatasheet(Ibat); 

    efficency.clear();
    efficency =(p.RegenCtrl.estimate_eff)? computeEfficency(Pbat, motorVelocities, motorTorques, motorPowers)
                                                    : vector<double>(4,p.RegenCtrl.base_efficency);

    double chosen_eff = max(*min_element(efficency.begin(), efficency.end()),min_eff);
    double max_current_motors = max_current_bat*chosen_eff;

    return max_current_motors;
}

double IntesityController::predictedIntensity(const double &Vbat, const double &vx, const vector<double>& targetTorques){

    double total_intensity = 0.0;
    for(int i = 0; i<4; i++){
        total_intensity += (targetTorques[i]*p.vhcl.i/p.vhcl.radius*vx)*efficency[i] / Vbat; 
    }
    return total_intensity;
}


double IntesityController::cellsDatasheet(const double Ibat){
    double i;
    if(Ibat >= p.RegenCtrl.iMax || (peakRegenTimer >= 3.0 && Ibat >= p.RegenCtrl.iNominal)){
        peakRegenTimer += 1/p.freq; 
    } else {
        peakRegenTimer = 0.0;
    }
    
    if(peakRegenTimer >= 2.5 && peakRegenTimer < 3.0){
        i = (peakRegenTimer-2.5)*(p.RegenCtrl.iNominal - p.RegenCtrl.iMax)/(0.5)  + p.RegenCtrl.iMax;
    } else if(peakRegenTimer >= 3.0){
        i = p.RegenCtrl.iNominal;
    } else{
        i = p.RegenCtrl.iMax;
    } 

    return i;
}

vector<double> IntesityController::computeEfficency(const double &Pbat, const vector<double>& motorVelocities, 
                                            const vector<double>& motorTorques, const vector<double>& motorPowers){
    
    vector<double> motorsPower = (doTorqueControl)? PowerLUT(motorVelocities, motorTorques): motorPowers;
    vector<double> batPower = PowerBat(Pbat,motorsPower);
    for(int i = 0; i<4; i++){
        if(motorTorques[i]>0.0){
            efficency[i] = 1.0;
            continue;
        } 
        double error = motorsPower[i]/efficency[i] - batPower[i];
        double u = PI(error,i);
        double ae = 1.0+u/batPower[i];
        effMovingAv[i]->addElement(ae);
        efficency[i] = saturate(effMovingAv[i]->getAverage(), max_eff, min_eff);
    }
    if(not(is4WD)) efficency[0] = efficency[1] = 1.0;

    return efficency;
}

vector<double> IntesityController::PowerBat(const double &Pbat, const vector<double> &motorsPower){
    vector<double> motorsBatPower(4);

    double sum;
    for(auto& elem: motorsPower){sum+=elem;}

    for(int i=0; i<4; i++){
        motorsBatPower[i] = saturate(Pbat,0.0,-35000.*4.) * motorsPower[i]/saturate(sum,-1.0,-35000.*4.);
    }
    return motorsBatPower;
}

double IntesityController::PI(const double &error, const int &which){
    double p = kp*error;
    double ae = ki*error*dt;
    integralBuffer[which]->addElement(ae);
    double i = integralBuffer[which]->getSum(); 

    return p+i;
}

vector<double> IntesityController::PowerLUT(const vector<double> &velocity, const vector<double> &actualTorques){

    vector<double> motorsPower(4);
    // Although the option for using the torque control is left,
    // keep in mind that the LUT has been built for the power control (i.e. Power consumption > 0)
    for(int j = 0; j<4; j++){
        double power_abs = powerLUT->compute(fabs(actualTorques[j]),toRPM(velocity[j]));
        double power = (actualTorques[j] < 0 ? -1.0 : 1.0)*power_abs;
        motorsPower[j]=saturate(power, -1., -35000.0);
    }

    return motorsPower;

}

double IntesityController::toRPM(const double &v) const{
    return v*30./M_PI;
}

double IntesityController::saturate(const double v, const double max, const double min) const{
    if(v>max){return max;}
    if(v<min){return min;}
    return v;
}
