#include <iostream>
#include <vector>
#include <string>

#include <ros/ros.h>

#include "../include/TC.hh"

#include <ctrl_msgs/ModeParameters.h>
#include <ctrl_msgs/TractionControl.h>
#include <ctrl_msgs/Estimation.h>

TC *TC_;

void fill_msg(ctrl_msgs::TractionControl &msg) {

  msg.header.stamp = ros::Time::now();
  msg.frontLeftMaxAngularVelocity  = TC_->TCmaxVel[0];
  msg.frontRightMaxAngularVelocity = TC_->TCmaxVel[1];
  msg.rearLeftMaxAngularVelocity   = TC_->TCmaxVel[2];
  msg.rearRightMaxAngularVelocity  = TC_->TCmaxVel[3];

  msg.frontLeftMaxTorque  = TC_->TCmaxTrq[0];
  msg.frontRightMaxTorque = TC_->TCmaxTrq[1];
  msg.rearLeftMaxTorque   = TC_->TCmaxTrq[2];
  msg.rearRightMaxTorque  = TC_->TCmaxTrq[3];

  msg.optSRFL = TC_->desSR[0];
  msg.optSRFR = TC_->desSR[1];
  msg.optSRRL = TC_->desSR[2];
  msg.optSRRR = TC_->desSR[3];

  msg.lowSpeedMargin = TC_->lowSpeedMargin;
  msg.enableTorque   = TC_->TrqEnable;
  msg.enableVelocity = TC_->VelEnable;
}

void callback_EnableMode(const ctrl_msgs::ModeParameters::ConstPtr& data) {

  TC_->TCEnableMode = data->TCEnableMode;
  TC_->desMaxVel = data->desiredMaximumVelocity;
  TC_->desMaxTrq = data->desiredMaximumTorque;
  TC_->EnableVelCtrl = data->velocitycontrol;
  TC_->motorOn = data->motorOn;
}

void callback_KinEstimation(const ctrl_msgs::Estimation::ConstPtr& data) {

  TC_->vx[0] = data->frontLeftVX;
  TC_->vx[1] = data->frontRightVX;
  TC_->vx[2] = data->rearLeftVX;
  TC_->vx[3] = data->rearRightVX;

  TC_->SA[0] = data->frontLeftSA;
  TC_->SA[1] = data->frontRightSA;
  TC_->SA[2] = data->rearLeftSA;
  TC_->SA[3] = data->rearRightSA;

  TC_->SR[0] = data->frontLeftSR;
  TC_->SR[1] = data->frontRightSR;
  TC_->SR[2] = data->rearLeftSR;
  TC_->SR[3] = data->rearRightSR;
}

void callback_DynEstimation(const ctrl_msgs::Estimation::ConstPtr& data) {

  TC_->Fz[0] = data->frontLeftFZ;
  TC_->Fz[1] = data->frontRightFZ;
  TC_->Fz[2] = data->rearLeftFZ;
  TC_->Fz[3] = data->rearRightFZ;
}

// void callback_IMU(const sensor_msgs::Imu::ConstPtr& data) {

//   TC->ax = data->linear_acceleration.x;
//   TC->ay = data->linear_acceleration.y;
// }

// void callback_Steering(const shrd_msgs::GeneralSensor::ConstPtr& data) {

//   TC->Steering = data->SensorValue;
// }

void load_Params(ros::NodeHandle *nh, double &SR_Des, double &SR_factor, double 
                 &LowestMargin, bool &accMode, bool &TrqEnable, bool &VelEnable, 
                 double &MaxMu, double &Ki, double &Kp, double &Ffwd_scale, double 
                 &gearRatio, double &wheelRadius, int &freq, bool &simu, 
                 int &iWindowLen) {

	nh->param<double>("/CTRL/TC/SR_Des", SR_Des, 0.225);
	nh->param<double>("/CTRL/TC/SR_factor", SR_factor, 2.5);
	nh->param<double>("/CTRL/TC/LowestMargin", LowestMargin, 4.7);
	nh->param<double>("/CTRL/TC/MaxMu", MaxMu, 1.5);
	nh->param<double>("/CTRL/TC/Kp", Kp, 0);
	nh->param<double>("/CTRL/TC/Ki", Ki, 0);
	nh->param<double>("/CTRL/TC/Ffwd_scale", Ffwd_scale, 0.7);
	nh->param<double>("/CTRL/vhcl/i", gearRatio, 9.05);
	nh->param<double>("/CTRL/vhcl/wheelRadius", wheelRadius, 0.2032);
	nh->param<int>("/CTRL/TC/iWindowLen", iWindowLen, 80);
  nh->param<int>("/CTRL/freq/TractionControl", freq, 100);
  nh->param<bool>("/CTRL/TC/Acceleration", accMode, false);
	nh->param<bool>("/CTRL/TC/TrqEnable", TrqEnable, true);
	nh->param<bool>("/CTRL/TC/VelEnable", VelEnable, false);
  nh->param<bool>("/CTRL/param/Simulation", simu, false);
}

void subscribers(ros::NodeHandle *nh, ros::Subscriber &sub_FL_inv, ros::Subscriber &sub_FR_inv, 
                 ros::Subscriber &sub_RL_inv, ros::Subscriber &sub_RR_inv, ros::Subscriber &sub_Enable, 
                 ros::Subscriber &sub_DynEstimation, ros::Subscriber &sub_KinEstimation, 
								 ros::Subscriber &sub_IMU, ros::Subscriber &sub_Steer) {

  sub_Enable   = nh->subscribe("/CTRL/ModeParameters", 1, &callback_EnableMode);
  sub_DynEstimation = nh->subscribe("/CTRL/Filtering/Estimation/Dynamic",1, &callback_DynEstimation);
  sub_KinEstimation = nh->subscribe("/CTRL/Filtering/Estimation/Kinematics", 1, &callback_KinEstimation);
	// sub_IMU = nh->subscribe("/EL/Filtering/vectornav/IMU", 1, &callback_IMU);
	// sub_Steer = nh->subscribe("/EL/Filtering/Steering", 1, &callback_Steering);
}

int main(int argc, char **argv) {

	// Initialize node
  ros::init(argc, argv, "traction_control");
  ros::NodeHandle priv_nh("~"), pub_nh;

  // Set Params
  std::string path;
  priv_nh.param<std::string>("/traction_control/Path", path, "");

  double SR_Des, SR_factor, LowestMargin, MaxMu, Ki, Kp, Ffwd_scale, gearRatio,
         wheelRadius;
  int freq, iWindowLen;
  bool accMode, TrqEnable, VelEnable, simu;
  load_Params(&pub_nh, SR_Des, SR_factor, LowestMargin, accMode, TrqEnable, VelEnable,
              MaxMu, Ki, Kp, Ffwd_scale, gearRatio, wheelRadius, freq, simu, iWindowLen);

  // Set Subscribers
  ros::Subscriber sub_FL_inv, sub_FR_inv, sub_RL_inv, sub_RR_inv, sub_Enable, 
									sub_DynEstimation, sub_KinEstimation, sub_IMU, sub_Steer;
  subscribers(&priv_nh, sub_FL_inv, sub_FR_inv, sub_RL_inv, sub_RR_inv, sub_Enable, 
							sub_DynEstimation, sub_KinEstimation, sub_IMU, sub_Steer);

  // Set Publishers
  ros::Publisher pub_TractionControl = priv_nh.advertise<ctrl_msgs::TractionControl>("/CTRL/TractionControl", 10);

	// Initialize the Traction Control object
  TC_ = new TC(SR_Des, SR_factor, LowestMargin, accMode, TrqEnable, VelEnable,
              MaxMu, Ki, Kp, Ffwd_scale, gearRatio, wheelRadius, freq, simu, 
              iWindowLen, path);

  ros::Rate loop_rate(freq);
  while(ros::ok()){

    ros::spinOnce();

    TC_->computeLimitations();

    ctrl_msgs::TractionControl msg;
        
    fill_msg(msg);
        
    pub_TractionControl.publish(msg);

    loop_rate.sleep();
  }
  return 4;
}
