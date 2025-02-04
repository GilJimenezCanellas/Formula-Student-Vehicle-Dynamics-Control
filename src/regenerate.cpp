#include "../include/regenerate.hpp"

RB::RB(const string &path, const ros::NodeHandle &nh, Parameters &p_): 
    hydTrq(4,0.0),
    motorW(4,0.0), 
    motorTrq(4,0.0),
    motorPwr(4,0.0),
    SR(4), 
    SA(4), 
    VX(4),
    Fz(4), 
    whatLimits(4,0), 
    Factor(4),
    slipLimitTrq(4,0.0),
    elTrq(4,0.0),
    gen_power_limit(4,0.0),
    p(p_)
{
    SlipCtrl = new SlipController(this->p.SlipCtrl.iBufferLen, path, this->p.SlipCtrl.SRref, this->p.SlipCtrl.peakSR, p_);
    ICtrl = new IntesityController(path, false, p_);
}


RB::~RB(){
    delete SlipCtrl;
    delete ICtrl;
}


//////////////////////////////////////////////////////////////////////////
//////////////////////////// START ///////////////////////////////////////
//////////////////////////////////////////////////////////////////////////

bool RB::isRBactive(){
    bool VelocityEnable = (motorW[0] > 350*M_PI/30) && (motorW[1] > 350*M_PI/30) || 
                            (motorW[2] > 350*M_PI/30) && (motorW[3] > 350*M_PI/30); 

    bool RBactive = (throttle <= p.throttle_disable) && (brake > 0) && (RBEnableMode) && (VelocityEnable);
    std::cout << "RBactive: " << RBactive << std::endl;
    // Empty buffers if RB is not active
    if(!RBactive){
        SlipCtrl->resetBuffers();
        return false;
    } 
    limitations();

    return true;
}

void RB::limitations(){
    // SoC Limitation
    double SoCFactor;
    if(SoC >= 95) SoCFactor = 0; 
    else if (SoC >= 90) SoCFactor = (95-SoC)/5; // Check w/ powertrain whether this is necessary -> It is, the SoC estimation isn't reliable
    else SoCFactor = 1;
    
    // Temperature Limitation
    double TempFactor;
    if(Tbat >= 60) TempFactor = 0;
    else if (Tbat >= 55) TempFactor = (55-Tbat)/5;
    else TempFactor = 1;

    // No nos fiamos del soc pq powers y electronicos son muuuuy malos
    if(Vmax<4.2) VMaxFactor=1;

    // double TempFactor;
    // if(Vmax >= 4.3) VMaxFactor = 0;
    // else if (Vmax >= 4.2) VMaxFactor = (4.2-Tbat)/0.1;
    // else VMaxFactor = 1;

    if(p.isSim){
        SoCFactor = 1;
        TempFactor = 1;
    }

    // Minimum velocity Limitation 
    VelocityFactor.clear();
    double VelocityFactorF, VelocityFactorR;
    double minVelR = min(motorW[0],motorW[1]);
    double minVelF = min(motorW[2],motorW[3]);

    if(minVelR<setpoint1) VelocityFactorR = 0;
    else if(minVelR<setpoint2) VelocityFactorR = 0.1*(minVelR-setpoint1)/(setpoint2-setpoint1);     // 0 - 0.1
    else if(minVelR<setpoint3) VelocityFactorR = 0.9*(minVelR-setpoint2)/(setpoint3-setpoint2)+0.1; // 0.1 - 1
    else VelocityFactorR = 1; 
    VelocityFactor.push_back(VelocityFactorR);

    if(minVelF<setpoint1) VelocityFactorF = 0;
    else if(minVelF<setpoint2) VelocityFactorF = 0.1*(minVelF-setpoint1)/(setpoint2-setpoint1);     // 0 - 0.1
    else if(minVelF<setpoint3) VelocityFactorF = 0.9*(minVelF-setpoint2)/(setpoint3-setpoint2)+0.1; // 0.1 - 1
    else VelocityFactorF = 1;
    VelocityFactor.push_back(VelocityFactorF);
    
    for(unsigned int i = 0; i<4; i++){
        Factor[i] = VMaxFactor*SoCFactor*VelocityFactor[floor(i/2)]*TempFactor;
        if(Factor[i] < 1) whatLimits[i] = 4;        
    }
}


////////////////////////////////////////////////////////////////////////
///////////////////////// COMPUTE TORQUE ///////////////////////////////
////////////////////////////////////////////////////////////////////////

vector<double> RB::electric_trq(){
    elTrq.clear();
    slipLimitTrq = {27.5,27.5,27.5,27.5};    

    double motors_intensity_limit = ICtrl->computeMaxIntesity(Vbat, Ibat, motorW, motorTrq, motorPwr);
    generating_power = motors_intensity_limit*Vbat;
    
    double electric_deceleration =  compute_electric_decc(motors_intensity_limit); 

    vector<double> idealTrq = ideal_braking_curve(electric_deceleration); 

    if(p.SlipCtrl.on) slipLimitTrq = SlipCtrl->computeTorque(vx, SR, Fz, VX);
    
    elTrq = compute_trq(idealTrq, slipLimitTrq); // allocate torque
    return elTrq;
}

////////////////////////////////////////////////////////////////////////
/////////////////////////SECONDARY FUNCTIONS//////////////////////////////
////////////////////////////////////////////////////////////////////////


double RB::compute_electric_decc(const double &motors_intensity_limit){
    double dec_driver= (regenTrqLimit / (p.vhcl.radius*p.vhcl.mass))*brake;

    double dec_power_balance = Vbat*motors_intensity_limit/(max(0.5,vx)*p.vhcl.mass); // Power balance-> m*a*v = V*I

    double dec = min(dec_driver, dec_power_balance); 
    
    // Debug
    if(dec_driver > dec_power_balance) fill(whatLimits.begin(),whatLimits.end(),1);
    else fill(whatLimits.begin(),whatLimits.end(),0);
    
    return dec;
}

vector<double> RB::ideal_braking_curve(const double &elDec){
    vector<double> trq(4);
    double elForceFR, elForceFL, elForceRR, elForceRL;
    double hydForceF, hydForceR;

    if(p.is4wd){
        double hydDec = compute_hyd_decc(hydForceF,hydForceR);
        total_dec = hydDec + elDec;

        if(p.doIdealCurve){
            /* Given the total deceleration, compute the front braking force 
            following the ideal braking curve and allocate trq accordingly */

            double ForceF = compute_ideal_forceF(total_dec);
            double elForceF= min(ForceF - hydForceF, (regenTrqLimit / (p.vhcl.radius*2)));

            if(elForceF == (regenTrqLimit / (p.vhcl.radius*2))){
                total_dec = compute_ideal_decc(hydForceF + elForceF);
                whatLimits[2] = whatLimits[3] = 3;
            } 

            double elForceR = min(total_dec*p.vhcl.mass - hydForceF - hydForceR - elForceF, elDec*p.vhcl.mass/2);
            elForceFR = elForceFL = elForceF/2;
            elForceRR = elForceRL = elForceR/2;
        } else {
            /* Given the total deceleration and allocate trq proportionally 
            to vertial load */

            elForceRR = min(elDec* p.vhcl.mass*(Fz[0]/totalFZ) - hydForceR/2, regenTrqLimit / (p.vhcl.radius*4));
            elForceRL = min(elDec* p.vhcl.mass*(Fz[1]/totalFZ) - hydForceR/2, regenTrqLimit / (p.vhcl.radius*4));
            elForceFR = min(elDec* p.vhcl.mass*(Fz[2]/totalFZ) - hydForceF/2, regenTrqLimit / (p.vhcl.radius*4));
            elForceFL = min(elDec* p.vhcl.mass*(Fz[3]/totalFZ) - hydForceF/2, regenTrqLimit / (p.vhcl.radius*4));
        }

    }else{

        double elMaxForce = elDec *p.vhcl.mass/2.;
        if(p.isDV){
            elForceRR = elForceRL = elMaxForce;
        }else{
             /* Given the actual front braking force, compute the expected decceleration 
            following the ideal braking curve and allocate trq accordingly */
            if(brake < p.bpe.Max){
                elForceRR = elForceRL = elMaxForce;
            } else {
                double hyd_decc = compute_hyd_decc(hydForceF,hydForceR);
                total_dec = compute_ideal_decc(hydForceF);
                double elForce_HydStart = (regenTrqLimit / p.vhcl.radius)*p.bpe.Max/2.;
                double idealElectricForce = (total_dec*p.vhcl.mass - hydForceF- hydForceR)/2.;
                elForceRR = elForceRL = saturate(idealElectricForce, min(elForce_HydStart,elMaxForce), elMaxForce); // Lower saturation to ensure continuity, upper to for security
                // elForceRR = elForceRL = min((total_dec*p.vhcl.mass - hydForceF- hydForceR)/2. , elMaxForce);

            }
        }
        elForceFR = elForceFL = 0.0;
    }

    hydTrq = {hydForceR, hydForceR, hydForceF, hydForceF};
    for(double& elem : hydTrq) elem *= p.vhcl.radius/(p.vhcl.i*2.);

    trq = {elForceRR, elForceRL, elForceFR, elForceFL};
    for(double& elem : trq) elem *= p.vhcl.radius/(p.vhcl.i);
    return trq;

}


vector<double> RB::compute_trq(const vector<double> &idealCurveTrq, const vector<double> &slipLimitTrq){
    vector<double> trq(4);
    double total_trq = 0.001;
    for(unsigned int i = 0; i < 4; i++){
        trq[i] = - min( min( slipLimitTrq[i], idealCurveTrq[i])*Factor[i] , 27.5 );
        
        // Debug
        if(trq[i] == -27.5) whatLimits[i] = 3;
        else if(trq[i] == slipLimitTrq[i]) whatLimits[i] = 2;
        total_trq += trq[i];   
    }
    // Power limitation
    gen_power_limit = {generating_power*trq[0]/total_trq, generating_power*trq[1]/total_trq, generating_power*trq[2]/total_trq, generating_power*trq[3]/total_trq};
    // MechanicalPower*efficiency = V_dc*I_dc
    predicted_intensity = ICtrl->predictedIntensity(Vbat, vx, trq);

    return trq;
}

////////////////////////////////////////////////////////////////
////////////////////// AUXILIAR FUNCTIONS //////////////////////
////////////////////////////////////////////////////////////////

double RB::compute_hyd_decc(double &ForceF, double &ForceR){
    double FBrakesF = (p.Hyd.AC*p.Hyd.nf*p.Hyd.mud) * pressureF;
    double FBrakesR = (p.Hyd.AC*p.Hyd.nr*p.Hyd.mud) * pressureR;
    ForceF = (p.Hyd.rm / p.vhcl.radius) * FBrakesF;
    ForceR = (p.Hyd.rm / p.vhcl.radius) * FBrakesR;
    double FHyd = ForceF + ForceR;
    double hyd_decc = FHyd / p.vhcl.mass;
    return hyd_decc;
}

double RB::compute_ideal_forceF(const double &decceleration){
    return  decceleration*p.vhcl.mass*(p.vhcl.lr+p.vhcl.CoG_z*decceleration/p.g)/(p.vhcl.lf+p.vhcl.lr);
}

double RB::compute_ideal_decc(const double &FF){
    return (-p.vhcl.lr*p.g/(2.*p.vhcl.CoG_z))+sqrt(pow(p.vhcl.lr*p.g/(2.*p.vhcl.CoG_z),2)+((p.vhcl.lf+p.vhcl.lr)*p.g/(p.vhcl.mass*p.vhcl.CoG_z))*FF);
}



void RB::prepare_msg(ctrl_msgs::RegenerativeBrake *msg){ 
    msg->frontHydTorque = this->hydTrq[2]*2.;
    msg->rearHydTorque = this->hydTrq[0]*2.;
    msg->frontTotalTorque = this->hydTrq[2]*2. + this->elTrq[2] + this->elTrq[3];
    msg->rearTotalTorque = this->hydTrq[0]*2. + this->elTrq[0] + this->elTrq[1];
    msg->axCOG = -total_dec;

    // Debug
    msg->RRwhatLimits = this->whatLimits[0];   
    msg->RLwhatLimits= this->whatLimits[1];
    msg->FRwhatLimits= this->whatLimits[2];
    msg->FLwhatLimits= this->whatLimits[3];

    msg->RRslipLimitTrq = this->slipLimitTrq[0];
    msg->RLslipLimitTrq = this->slipLimitTrq[1];
    msg->FRslipLimitTrq = this->slipLimitTrq[2];
    msg->FLslipLimitTrq = this->slipLimitTrq[3];

    msg->RRtargetAngularVelocity = SlipCtrl->desiredVel[0]*p.vhcl.i/p.vhcl.radius;
    msg->RLtargetAngularVelocity = SlipCtrl->desiredVel[1]*p.vhcl.i/p.vhcl.radius;
    msg->FRtargetAngularVelocity = SlipCtrl->desiredVel[2]*p.vhcl.i/p.vhcl.radius;
    msg->FLtargetAngularVelocity = SlipCtrl->desiredVel[3]*p.vhcl.i/p.vhcl.radius;
    msg->predictedIdc = this->predicted_intensity;
}

double RB::saturate(double v, double min, double max){
    if(v<min) return min;
    else if(v>max) return max;
    else return v;
}