#include <iostream>
#include <vector>
#include <string>

#include <casadi/casadi.hpp>
#include <ros/ros.h>

#include "../include/feedfwd.hh"
#include "../include/feedbck.hh"

#include <ctrl_msgs/ModeParameters.h>
#include <ctrl_msgs/PowerControl.h>
#include <ctrl_msgs/Estimation.h>
#include <ctrl_msgs/RegenerativeBrake.h>
#include <el_msgs/Isabella.h>
#include <shrd_msgs/MotorOutput.h>
#include <shrd_msgs/StateOfCharge.h>
#include <shrd_msgs/MotorInput.h>
#include <shrd_msgs/CarMode.h>

FeedFwd *F_Fwd;
FeedBck *F_Bck;

bool enableMode = false;
bool is4WD = true;

void callbackMode(const shrd_msgs::CarMode::ConstPtr &data){
    int CarMode = data->carMode_;
    switch(CarMode){
        case 0: F_Fwd->TargetPower = 10000; break;
        case 1: F_Fwd->TargetPower = 10000; break;
        case 2: F_Fwd->TargetPower = 10000; break;
        case 3: F_Fwd->TargetPower = 10000; break;
        case 4: F_Fwd->TargetPower = 10000; break;
        case 5: F_Fwd->TargetPower = 10000; break;
        case 6: F_Fwd->TargetPower = 20000; break;
        case 7: F_Fwd->TargetPower = 20000; break;
        case 8: F_Fwd->TargetPower = 20000; break;
        case 9: F_Fwd->TargetPower = 20000; break;
    }
    std::cout << "CarMode: " << CarMode << std::endl;
    std::cout << "TargetPower: " << F_Fwd->TargetPower << std::endl;
}

void fill_msg(ctrl_msgs::PowerControl &msg, const vector<double> &eff, const vector<double> &powerMAX, const vector<double> &torqueMAX, const bool &PCactive){

    msg.header.stamp = ros::Time::now();
    msg.frontLeftTorque =torqueMAX[0];
    msg.frontRightTorque = torqueMAX[1];
    msg.rearLeftTorque = torqueMAX[2];
    msg.rearRightTorque = torqueMAX[3];
    msg.enablePC = PCactive;

    msg.frontLeftEfficency = eff[0];
    msg.frontRightEfficency = eff[1];
    msg.rearLeftEfficency = eff[2];
    msg.rearRightEfficency = eff[3];

    msg.frontLeftMaxPower = powerMAX[0];
    msg.frontRightMaxPower = powerMAX[1];
    msg.rearLeftMaxPower = powerMAX[2];
    msg.rearRightMaxPower = powerMAX[3];

}

void callback_Motors(const shrd_msgs::MotorOutput::ConstPtr& data, const int which){
    
    F_Fwd->in.motorVelocities[which]=data->actualVelocity; 
    F_Bck->in.motorVelocities[which]=data->actualVelocity; 
    F_Bck->in.motorTorques[which]=data->actualTorque;
    F_Bck->in.motorPowers[which]=data->actualPower;

}   

void callback_FLMotor(const shrd_msgs::MotorOutput::ConstPtr& data){callback_Motors(data, 0);}
void callback_FRMotor(const shrd_msgs::MotorOutput::ConstPtr& data){callback_Motors(data, 1);}
void callback_RLMotor(const shrd_msgs::MotorOutput::ConstPtr& data){callback_Motors(data, 2);}
void callback_RRMotor(const shrd_msgs::MotorOutput::ConstPtr& data){callback_Motors(data, 3);}

void callback_Accumulator(const el_msgs::Isabella::ConstPtr& data){
    F_Bck->in.Pbat = data->Voltage1*data->Current; 
    std::cout << "Pbat" << F_Bck->in.Pbat << std::endl;
}

void callback_EnableMode(const ctrl_msgs::ModeParameters::ConstPtr& data){
    enableMode = data->PCEnableMode;    
}


void callback_DynEstimation(const ctrl_msgs::Estimation::ConstPtr& data){
    vector<double> Fz = {data->frontLeftFZ, data->frontRightFZ, 
                        data->rearLeftFZ, data->rearRightFZ};

    double sum=0.01;
    for(double& elem: Fz){sum += elem;}

    F_Fwd->in.frontFzRatio = (Fz[0]+Fz[1])/sum;
    F_Fwd->in.rearFzRatio =(Fz[2]+Fz[3])/sum;
}

void load_Params(ros::NodeHandle *nh, double &MaxMotTrq, double &kp, double &ki,
                int &PowerTarget, int &freq, int &iWindow, int &effWindow, bool &doFeedBack,
                bool &doTorqueControl, bool &isSimulation){

    nh->param<int>("/CTRL/PC/PowerTarget", PowerTarget, 75000);
    nh->param<int>("/CTRL/freq/PowerControl", freq,100);
    nh->param<double>("/CTRL/safety/MaxTrq", MaxMotTrq, 27.5);
    nh->param<double>("/CTRL/PC/kp",kp,0);
    nh->param<double>("/CTRL/PC/ki",ki,0);
    nh->param<int>("/CTRL/PC/integralWindowSize",iWindow,50);
    nh->param<int>("/CTRL/PC/efficencyWindowSize",effWindow,20);
    nh->param<bool>("/CTRL/PC/doFeedBack",doFeedBack,false);
    nh->param<bool>("/CTRL/AWD", is4WD, true);
    nh->param<bool>("/CTRL/PC/doTorqueControl", doTorqueControl, true);
    nh->param<bool>("/CTRL/param/Simulation", isSimulation, false);
}

void subscribers(ros::NodeHandle *nh, ros::Subscriber &sub_FL_inv, ros::Subscriber &sub_FR_inv, 
                ros::Subscriber &sub_RL_inv, ros::Subscriber &sub_RR_inv, ros::Subscriber &sub_Enable, 
                ros::Subscriber &sub_Accu, ros::Subscriber &sub_DynEstimation){

    sub_FL_inv  = nh->subscribe("/EL/Inverter/FrontLeftMotor", 1, &callback_FLMotor);
    sub_FR_inv  = nh->subscribe("/EL/Inverter/FrontRightMotor", 1, &callback_FRMotor);
    sub_RL_inv  = nh->subscribe("/EL/Inverter/RearLeftMotor", 1, &callback_RLMotor);
    sub_RR_inv  = nh->subscribe("/EL/Inverter/RearRightMotor", 1, &callback_RRMotor);
    sub_Enable   = nh->subscribe("/CTRL/ModeParameters", 1, &callback_EnableMode);
    sub_Accu = nh->subscribe("/EL/Accumulator/Isabella", 1, &callback_Accumulator);
    sub_DynEstimation = nh->subscribe("/CTRL/Filtering/Estimation/Dynamic",1, &callback_DynEstimation);
}


int main(int argc, char **argv){
    ros::init(argc, argv, "power_control");
    ros::NodeHandle priv_nh("~"), pub_nh;

    /*set params*/

    bool doFeedBack, doTorqueControl, isSimulation;

    std::string path;
    priv_nh.param<std::string>("/power_control/Path",path,"");

    double MaxMotTrq, kp, ki;
    int PowerTarget, freq, iWindow, effWindow;
    load_Params(&pub_nh, MaxMotTrq, kp, ki, PowerTarget, freq, iWindow, effWindow, doFeedBack, doTorqueControl, isSimulation);

    /*subscribers*/
    ros::Subscriber sub_FL_inv, sub_FR_inv, sub_RL_inv, sub_RR_inv, sub_Enable, sub_Accu, sub_DynEstimation;
    subscribers(&priv_nh, sub_FL_inv, sub_FR_inv, sub_RL_inv, sub_RR_inv, sub_Enable, sub_Accu, sub_DynEstimation);
    ros::Subscriber CMode = priv_nh.subscribe("/EL/Dashboard/CarMode", 1, &callbackMode);// /EL/Dashboard/CarMode

    /*publishers*/  
    ros::Publisher pub_PowerControl = priv_nh.advertise<ctrl_msgs::PowerControl>("/CTRL/PowerControl", 10);

    F_Fwd = new FeedFwd(PowerTarget, MaxMotTrq, path, is4WD);
    F_Bck = new FeedBck(PowerTarget, MaxMotTrq, kp, ki, iWindow, effWindow, freq, path, is4WD, doTorqueControl);

    vector<double> eff(4,1.0); 

    ros::Rate loop_rate(freq);
    while(ros::ok()){

        ros::spinOnce();

        vector<double> torqueMAX(4,28.0);
        vector<double> powerMAX(4,0.0); // IMPORTANT: if the power control is not performed using the inverter's internal control, the setPointPower has to be set to 0
        bool PCactive = false;

/*      Check if the vehicle is moving
        double velocitySum = std::accumulate(F_Fwd->in.motorVelocities.begin(), F_Fwd->in.motorVelocities.end(), 0.0);
        double velocityAv = velocitySum/4.0 *(30/M_PI);
        if(not(is4WD)) velocityAv *=2;
*/
        // F_Bck->in.Pbat > 5000 &&
        if( enableMode){ 

            if(doFeedBack) eff = F_Bck->computeEfficency();

            if(doTorqueControl){
                
                vector<double> torque = F_Fwd->torqueMAX();
                for(int i = 0; i<4; i++){
                    if(torque[i] > 28.0) continue;
                    torqueMAX[i] = min(torqueMAX[i] , torque[i]*eff[i]);
                    if(torqueMAX[i] == torque[i]*eff[i]) PCactive = true;
                }

            }
            if(!doTorqueControl || isSimulation){

                powerMAX = F_Fwd->powerMAX();
                for(int i = 0; i<4; i++){
                    powerMAX[i] *= eff[i];
                }  
                PCactive = true;
            }
        }

        ctrl_msgs::PowerControl msg;
        
        fill_msg(msg, eff, powerMAX, torqueMAX, PCactive);
        
        pub_PowerControl.publish(msg);

        loop_rate.sleep();
    }
    return 4;

}
