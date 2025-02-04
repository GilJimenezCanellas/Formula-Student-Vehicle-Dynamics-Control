#include "../../include/modules/slip_controller.hpp"

SlipController::SlipController(const int &integral_window, const string &path, const double &desiredSR, const double &peakSR, Parameters &p_)
    : desiredVel(4,0.0), desiredSR(desiredSR), p(p_)
{
    // this->p=*p_;

    Fx = new LUT(path,"slip_controller/fxGrid","slip_controller/fzVector","slip_controller/srVector2");
    LS = new LUT(path,"slip_controller/lngStfVector","slip_controller/srVector2");
    for(int i=0; i<4; i++){
        integralBuffers.push_back(new Buffer<double>(integral_window));
    }
   
    scaleCoefficients(desiredSR,peakSR);

}

SlipController::~SlipController(){
    delete Fx;
    delete LS;
    for(Buffer<double>* &elem : integralBuffers) delete elem;

}

///////////////////////////////////////////////////////////////////////////////
////////////////////////////////// SLIP CTRL //////////////////////////////////
///////////////////////////////////////////////////////////////////////////////

vector<double> SlipController::computeTorque(const double &vx, const vector<double> &SR, 
                                            const vector<double> &FZ, vector<double> VX){

    desiredVel.clear();
    for (double &elem : VX) desiredVel.push_back(elem*(1.0+desiredSR)); 

    vector<double> trq(4);
    vector<double> trq_fwd = feedForward(vx, FZ);     // > 0
    vector<double> trq_bck = feedBack(SR,FZ); // <= 0

    for(int i = 0; i<4; i++) trq[i] = trq_fwd[i] + min(trq_bck[i],0.0);

    return trq;
}

vector<double> SlipController::feedForward(const double &vx, const vector<double> &FZ){

    vector<double> trq(4);
    double torque;

    for(int i = 0; i<4; i++){
        double sr = scaleSr(desiredSR);
        torque = - Fx->compute(FZ[i],sr)*p.vhcl.radius/p.vhcl.i; 
        // trq is positive (Fx is negative for sr < 0)
        trq[i] = min(27.5,torque);
    }
    return trq;
}

vector<double> SlipController::feedBack(const vector<double> &SR, const vector<double> &FZ){
   
    proportional.clear();
    integral.clear();

    vector<double> reduceTrq;
    reduceTrq.reserve(4);

    for(int i = 0; i < 4; i++){

        double slip_error = -(desiredSR-SR[i]);// < 0 when we have passed the SR* 

        double sr = scaleSr(-fabs(SR[i])); // LS is (effecitvely) symmetric 
        double longitudinal_stiffness = LS->compute(sr)*(FZ[i]);
        double gain = (2-floor(i/2)) * fabs(longitudinal_stiffness); // 2 for rear, 1 for front

        double prp = p.SlipCtrl.Kp*p.freq*gain* min(slip_error,0.0); 
        proportional.push_back(prp*p.vhcl.radius/p.vhcl.i); 

        double new_element = p.SlipCtrl.Ki*(1/p.freq)*gain* min(slip_error,0.0); 
        integralBuffers[i]->addElement(new_element);
        integral.push_back(integralBuffers[i]->getSum()*p.vhcl.radius/p.vhcl.i);

        double slipTrq = (integral[i] + proportional[i]);

        reduceTrq.push_back(slipTrq);
    }
    return reduceTrq;
}

////////////////////// AUXILIAR FUNCTIONS //////////////////////

void SlipController::scaleCoefficients(double x1, double y1){
    Eigen::Matrix3d A;
    Eigen::Vector3d b;

    A << 0, 0, 1,
         x1*x1, x1, 1,
         1, -1, 1;
    
    b << 0,
         y1,
         -1;

    Eigen::Vector3d coefficients = A.colPivHouseholderQr().solve(b);
    poly2.a = coefficients(0);
    poly2.b = coefficients(1);
    poly2.c = coefficients(2);
}


double SlipController::scaleSr(const double x){
    return poly2.a*x*x + poly2.b*x + poly2.c;
}

void SlipController::resetBuffers(){
    for(Buffer<double>* &elem : integralBuffers) if(!elem->isEmpty()) elem->reset();
}
