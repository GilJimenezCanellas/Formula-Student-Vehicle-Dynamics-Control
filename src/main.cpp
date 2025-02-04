#include <iostream>
#include <vector> 
#include <string>


#include <ros/ros.h>

#include <el_msgs/BatteryStatus.h>
#include <el_msgs/GeneralSensor.h>

#include <shrd_msgs/MotorOutput.h>
#include <shrd_msgs/Pressures.h>
#include <shrd_msgs/StateOfCharge.h>
#include <shrd_msgs/MotorInput.h>

#include <nav_msgs/Odometry.h>

#include <ctrl_msgs/ModeParameters.h>
#include <ctrl_msgs/RegenerativeBrake.h>
#include <ctrl_msgs/Estimation.h>

#include <as_msgs/CarCommands.h>

#include <std_msgs/Float32.h>

#include "../include/regenerate.hpp"
#include "../include/utils/params.hh"

RB* RB_;
Parameters* p;

ros::Subscriber sub_batteryStatus, sub_soc, sub_throttle, sub_brake, sub_pressures, 
                sub_mode, sub_asCommands, sub_motorRR, sub_motorRL, sub_motorFR,
                sub_motorFL, sub_EstimationKin, sub_EstimationDyn;

// ros::Publisher pub_integralRR, pub_integralRL, pub_integralFR, pub_integralFL, 
            //    pub_proportionalRR, pub_proportionalRL, pub_proportionalFR, pub_proportionalFL;

void batteryStatusCallback(const el_msgs::BatteryStatus::ConstPtr& msg){
    RB_->Vbat = msg->Vbat;
    RB_->Ibat = msg->Current;
    RB_->Tbat = msg->Tavg;
    RB_->Vmax = msg->Vmax;
}

void socCallback(const shrd_msgs::StateOfCharge::ConstPtr& msg){  RB_->SoC = msg->soc;}

void throttleCallback(const el_msgs::GeneralSensor::ConstPtr& msg){
    if(!p->isDV) RB_->throttle = msg->SensorValue/100.0; 
} 

void brakeCallback(const el_msgs::GeneralSensor::ConstPtr& msg){
    if(!p->isDV){
        double bpe = msg->SensorValue/100.0;
        if(bpe > p->bpe.Min) RB_->brake = min((bpe -  p->bpe.Min)/(p->bpe.Max -  p->bpe.Min),1.0);
        else RB_->brake = 0.0;
    }
}

void pressuresCallback(const shrd_msgs::Pressures::ConstPtr& msg){
    RB_->pressureF = msg->BSEFront.SensorValue*(1e5);
    RB_->pressureR = msg->BSERear.SensorValue*(1e5);
}

void modeCallback(const ctrl_msgs::ModeParameters::ConstPtr& msg){
    RB_->regenTrqLimit = msg->desiredMaximumRegenTorque;
    RB_->RBEnableMode = msg->RBEnableMode;
}

void asCommandsCallback(const as_msgs::CarCommands::ConstPtr& msg){
    if(p->isDV){
        RB_->throttle =  max( min((double)msg->motor, 1.0) , 0.0);
        RB_->brake = fabs(min( max( (double)msg->motor, -1.0) , 0.0));
    } 
}

void motorCallback(const shrd_msgs::MotorOutput::ConstPtr& msg, const int i){
    RB_->motorW[i] = msg->actualVelocity;
    RB_->motorTrq[i] = msg->actualTorque;
    RB_->motorPwr[i] = msg->actualPower;
}
void motorRRCallback(const shrd_msgs::MotorOutput::ConstPtr& msg){   motorCallback(msg, 0);}
void motorRLCallback(const shrd_msgs::MotorOutput::ConstPtr& msg){   motorCallback(msg, 1);}
void motorFRCallback(const shrd_msgs::MotorOutput::ConstPtr& msg){   motorCallback(msg, 2);}
void motorFLCallback(const shrd_msgs::MotorOutput::ConstPtr& msg){   motorCallback(msg, 3);}

void kinCallback(const ctrl_msgs::Estimation::ConstPtr& data){
    RB_->vx     = data->vxCOG;
    RB_->SA[0]     = data->rearRightSA;
    RB_->SA[1]     = data->rearLeftSA;
    RB_->SA[2]     = data->frontRightSA;
    RB_->SA[3]     = data->frontLeftSA;

    RB_->SR[0]     = data->rearRightSR;
    RB_->SR[1]     = data->rearLeftSR;
    RB_->SR[2]     = data->frontRightSR;
    RB_->SR[3]     = data->frontLeftSR;
    
    RB_->VX[0]     = data->rearRightVX;
    RB_->VX[1]     = data->rearLeftVX;
    RB_->VX[2]     = data->frontRightVX;
    RB_->VX[3]     = data->frontLeftVX;
}

void dynCallback(const ctrl_msgs::Estimation::ConstPtr& data){
    RB_->Fz[0]     = data->rearRightFZ;
    RB_->Fz[1]     = data->rearLeftFZ;
    RB_->Fz[2]     = data->frontRightFZ;
    RB_->Fz[3]     = data->frontLeftFZ;
    RB_->totalFZ = accumulate(RB_->Fz.begin(),RB_->Fz.end(),0.0);

}

void subscribers(ros::NodeHandle* nh){
    sub_batteryStatus = nh->subscribe("/EL/Accumulator/AccumulatorStatus", 1, batteryStatusCallback);
    sub_soc = nh->subscribe("/EL/Accumulator/SoC", 1, socCallback);
    sub_throttle = nh->subscribe("/EL/Sensors/ThrottleEncoder", 1, throttleCallback);
    sub_brake = nh->subscribe("/EL/Sensors/BrakeEncoder", 1, brakeCallback);
    sub_pressures = nh->subscribe("/EL/Sensors/Pressures", 1, pressuresCallback);
    sub_mode = nh->subscribe("/CTRL/ModeParameters", 1, modeCallback);
    sub_asCommands = nh->subscribe("/AS/C/commands", 1, asCommandsCallback);
    sub_motorRR = nh->subscribe("/EL/Inverter/RearRightMotor", 1, motorRRCallback);
    sub_motorRL = nh->subscribe("/EL/Inverter/RearLeftMotor", 1, motorRLCallback);
    sub_motorFR = nh->subscribe("/EL/Inverter/FrontRightMotor", 1, motorFRCallback);
    sub_motorFL = nh->subscribe("/EL/Inverter/FrontLeftMotor", 1, motorFLCallback);
    sub_EstimationKin = nh->subscribe("/CTRL/Filtering/Estimation/Kinematics", 1, kinCallback);
    sub_EstimationDyn = nh->subscribe("/CTRL/Filtering/Estimation/Dynamics", 1, dynCallback);
}

int main(int argc, char **argv){
    ros::init(argc, argv, "regenerative_control");
    ros::NodeHandle priv_nh("~"), pub_nh;

    subscribers(&priv_nh);

    ros::Publisher pub_RB = priv_nh.advertise<ctrl_msgs::RegenerativeBrake>("/CTRL/RegenerativeBrake", 1);
    
    string path; 
    pub_nh.param<string>("/regenerative_control/path",path,"");

    p = new Parameters(pub_nh);
    RB_ = new RB(path, pub_nh, *p);
    ros::Rate r(p->freq);
    while(ros::ok()){
        ctrl_msgs::RegenerativeBrake msg;
        std_msgs::Float32 floatMsg;
        vector<double> trq(4,0.0), gen_pwr_limit(4,0.0);

        if(RB_->isRBactive()){
            trq = RB_->electric_trq();
            gen_pwr_limit = RB_->gen_power_limit;
            msg.RBEnable = true;
            RB_->prepare_msg(&msg);
        } else {
            msg.RBEnable = false;
        }

        msg.header.stamp = ros::Time::now();
        msg.rearRightTorque = trq[0];
        msg.rearLeftTorque = trq[1];
        msg.frontRightTorque = trq[2];
        msg.frontLeftTorque = trq[3];
        msg.rearRightMaxGenPower = gen_pwr_limit[0];
        msg.rearLeftMaxGenPower = gen_pwr_limit[1];
        msg.frontRightMaxGenPower = gen_pwr_limit[2];
        msg.frontLeftMaxGenPower = gen_pwr_limit[3];

        pub_RB.publish(msg);
               
        ros::spinOnce();
        r.sleep();
    }
    
    delete RB_;
    delete p;

    return 4;
}
