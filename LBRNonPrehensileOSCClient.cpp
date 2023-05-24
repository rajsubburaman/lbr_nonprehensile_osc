/**
 * 
 * The following license terms and conditions apply, unless a redistribution
 * agreement or other license is obtained by KUKA Roboter GmbH, Augsburg, Germany.
 * 
 * SCOPE
 * 
 * The software "KUKA Sunrise.Connectivity FRI Client SDK" is targeted to work in
 * conjunction with the "KUKA Sunrise.Connectivity FastRobotInterface" toolkit.
 * In the following, the term "software" refers to all material directly
 * belonging to the provided SDK "Software development kit", particularly source
 * code, libraries, binaries, manuals and technical documentation.
 * 
 * COPYRIGHT
 * 
 * All Rights Reserved
 * Copyright (C)  2014-2019 
 * KUKA Roboter GmbH
 * Augsburg, Germany
 * 
 * LICENSE 
 * 
 * Redistribution and use of the software in source and binary forms, with or
 * without modification, are permitted provided that the following conditions are
 * met:
 * a) The software is used in conjunction with KUKA products only. 
 * b) Redistributions of source code must retain the above copyright notice, this
 * list of conditions and the disclaimer.
 * c) Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the disclaimer in the documentation and/or other
 * materials provided with the distribution. Altered source code of the
 * redistribution must be made available upon request with the distribution.
 * d) Modification and contributions to the original software provided by KUKA
 * must be clearly marked and the authorship must be stated.
 * e) Neither the name of KUKA nor the trademarks owned by KUKA may be used to
 * endorse or promote products derived from this software without specific prior
 * written permission.
 * 
 * DISCLAIMER OF WARRANTY
 * 
 * The Software is provided "AS IS" and "WITH ALL FAULTS," without warranty of
 * any kind, including without limitation the warranties of merchantability,
 * fitness for a particular purpose and non-infringement. 
 * KUKA makes no warranty that the Software is free of defects or is suitable for
 * any particular purpose. In no event shall KUKA be responsible for loss or
 * damages arising from the installation or use of the Software, including but
 * not limited to any indirect, punitive, special, incidental or consequential
 * damages of any character including, without limitation, damages for loss of
 * goodwill, work stoppage, computer failure or malfunction, or any and all other
 * commercial damages or losses. 
 * The entire risk to the quality and performance of the Software is not borne by
 * KUKA. Should the Software prove defective, KUKA is not liable for the entire
 * cost of any service and repair.
 * 
 * 
 * 
 * \file
 * \version {1.15}
 */
#include <cstring>
#include <cstdio>
#include "LBRNonPrehensileOSCClient.h"
#include <fri/friLBRState.h>
#include <kdl_control/kdl_object.h>
#include <kdl_control/kdl_robot.h>
#include "kdl_parser/kdl_parser.hpp"

// Visual studio needs extra define to use math constants
#define _USE_MATH_DEFINES
#include <math.h>

#define USE_OSC_CTRL 1
#define USE_QP 1
#define USE_ID_CTRL 0
#define DEBUG 0
#define SAVE_DATA 0
#define ADAPTIVE_TILT 1

using namespace KUKA::FRI;
//******************************************************************************
LBRNonPrehensileOSCClient::LBRNonPrehensileOSCClient(double freqHz, double *q0) 
: _freqHz(freqHz)
{
    printf("LBRNonPrehensileOSCClient initialized:\n"
    "\tfrequency (Hz): %f\n",
           freqHz);
    
    obj_initial_pos << 0.0,0.0,0.0; // initial pose should be updated with actual value
    obj_target_pos << 0.0,0.0,0.0;
    obj_ee_off << 0.0,0.095,0.04; // offset position wrt endEffector
    
    q_ini << q0[0],q0[1],q0[2],q0[3],q0[4],q0[5],q0[6];
    
    record_data = "false";
    
    // Activate QP optimization
    #if USE_QP
    QP_OPTIMIZE = true;
    #else
    QP_OPTIMIZE = false;
    #endif
    
    read_controlConfigFile("/home/hp/Documents/PostDoc_PRISMA/FastRobotInterface/apps/LBRNonPrehensileOSC/config/controller_config.csv");
    std::cout<<"dt: "<<dt<<std::endl;
    std::cout<<"f_coeff: "<<f_coeff<<std::endl;
    std::cout<<"traj_type: "<<traj_type<<std::endl;
    if(traj_type == "Single")
    {
        std::cout<<"trajDuration: "<<traj_duration<<std::endl;
        std::cout<<"target_cmd: "<<target_cmd.transpose()<<std::endl;
    }
    else if(traj_type == "Multiple")
    {
        for(unsigned int i=0; i<time_knots.size(); i++)
        {
            std::cout<<"t_"<<i<<": "<<time_knots[i]<<std::endl;
            std::cout<<"rel_cmd "<<": "<<rel_tgt_knots[i].transpose()<<std::endl;
        }
    }
    else if(traj_type == "Arc")
    {
        for(unsigned int i=0; i<time_knots.size(); i++)
        {
            std::cout<<"t_"<<i<<": "<<time_knots[i]<<std::endl;
            std::cout<<"ang_knots "<<": "<<arcAng_knots[i].transpose()<<std::endl;
        }
    }
    std::cout<<"log_filename: "<<logFileName<<std::endl;
    std::cout<<"record_data: "<<record_data<<std::endl;
    
    // object dynamic properties
    if(obj_type == "dummy")
    {
        obj_mass = 0.01;   // 0.38
        obj_inertia << 1.0e-5,0.0,0.0,
        0.0,1.0e-5,0.0,
        0.0,0.0,1.0e-5;
        std::cout<<"Dummy object selected !!!"<<std::endl;
    }
    else if(obj_type == "real")
    {
        obj_mass = 0.366;   // 0.38
        obj_inertia << 3.49e-4,0.0,0.0,
        0.0,3.49e-4,0.0,
        0.0,0.0,3.96e-4;
        std::cout<<"REAL object selected !!!"<<std::endl;
    }
    
    std::fill_n(obj_pose,6,0.0);
    std::fill_n(obj_twist,6,0.0);
    //std::fill_n(q_meas,7,0.0);
    std::fill_n(qd_meas,7,0.0);    
    std::fill_n(tau_meas,7,0.0);
    std::fill_n(tau_ctrl,7,0.0);
    
    tau.setZero();
    pd_tau.setZero();
    q_final.setZero();
    q_des.setZero();
    qd_des.setZero();
    
    q_final = q_ini;
    
    //f_coeff = 0.25;
    quat_h = dt;
    traj_plan_ready = false;
    ROB_MOVE = true;
    JOINT_POS = false;
    TRAJ_ENABLED = false;
    safety_factor = 0.95;
    g = 9.81;
    
    OSC_kp = 35; OSC_kd = std::sqrt(OSC_kp)*2.0;
    OSC_ort_kp = 380; OSC_ort_kd = std::sqrt(OSC_ort_kp)*2.0;  // 400,2.0 for y
    elb_kp = 5; elb_kd = std::sqrt(elb_kp);
    jnt_damp = -2.5;
    ID_kp = 35; ID_kd = std::sqrt(ID_kp)*2.0;
    PD_kp = 35; PD_kd = sqrt(PD_kp)*2.0;
    
    //traj_duration = 1.0;
    _count = 0;
    t = 0.0; 
    //dt = 0.003;
    
    // Define the joint limits
    robLimits = new lbr7_limits;
    robLimits->tau << 176, 176, 110, 110, 110, 40, 40;
    robLimits->jPos << 2.9671, 2.0944, 2.9671, 2.0944, 2.9671, 2.0944, 3.0543;
    robLimits->jVel << 1.9104, 1.9104, 1.9453, 2.2689, 2.4435, 3.1416, 3.1416;
    
    // Object data structure
    objDataStruct = new log_data;
    
    // Joint friction parameters
    JcolCoeff << 0.4071, 0.0586, 0.2132, 0.2211, 0.1978, 0.1006, 0.1676; 
    JvisCoeff << 0.1173, 0.1819, 0.0901, 0.1074, 0.0343, 0.0546, 0.0000;
    Foff << -0.3886, -0.0761, -0.0952, 0.3239, 0.0309, -0.1068, 0.1086;
    
    // log file
    std::string log_loc;
    log_loc = "/home/hp/Documents/PostDoc_PRISMA/FastRobotInterface/apps/LBRNonPrehensileOSC/data/";
    //logFileName = log_loc + "nonprehensileID_05_025_201022.txt";
    logFileName = log_loc + logFileName;
    if(record_data == "true")
    {
        data_file.open(logFileName);
        data_file.close();
    }
    KDL::Tree robot_tree;
    std::string urdf_file;
    urdf_file = "/home/hp/Documents/catkin_ws/src/nonprehensile-object-transp/models/lbr_iiwa7/lbr_iiwa7_description/urdf/lbr_iiwa7.urdf";
    if (!kdl_parser::treeFromFile(urdf_file, robot_tree))
    {
        std::cout<<"Failed to read the urdf file and construct kdl tree"<<std::endl;
    }
    KDLRobot _robot(robot_tree);
    rob_mod = new KDLRobot(robot_tree);   
    n_dof = rob_mod->getNrJnts();
    
    
    memcpy(q_meas, q0,n_dof*sizeof(double));
    
    // Initialization
    
    if(_count==0)
    {
        //Creat robot model and update it  
        //createRobot("/home/hp/Documents/catkin_ws/src/nonprehensile-object-transp/models/lbr_iiwa/lbr_iiwa_description/urdf/lbr_iiwa_ee.urdf");
        auto start_ini = high_resolution_clock::now();  
        ctrlMode = "HOLD";
        Extract_data();
        update_robotModel();
        
        
        // Add EndEffector
        Vector3d pos_offset(0.0,0.0,0.0507); // 0.016
        addEndEff(pos_offset);
        
        KDL::Frame ee_Frame = rob_mod->getEEFrame();    
        obj_pose[0] = ee_Frame.p.x() + obj_ee_off(0); 
        obj_pose[1] = ee_Frame.p.y() + obj_ee_off(1);
        obj_pose[2] = ee_Frame.p.z() + obj_ee_off(2) + pos_offset(2);
        
        // Create object
        createObject();
        
        
        // Relative object target pos
        if(traj_type == "Single")
        {
            Vector3d rel_target_pos(0.0,0.0,0.0);
            rel_target_pos = target_cmd;
            set_TargetPos(rel_target_pos);
        }
        else
        {
            set_TargetKnots();   
        }
        
        
        initialize_controller(); 
        
        
        rob_mod->setJointFrictionParams(Foff,JcolCoeff,JvisCoeff);
        
        auto stop_ini = high_resolution_clock::now();        
        auto duration_ini = duration_cast<microseconds>(stop_ini-start_ini);
        std::cout<<"initialization time: "<<duration_ini.count()<<" microseconds"<<std::endl;
    }
    
    // Activate Adaptive tilting
    #if ADAPTIVE_TILT
    ENABLE_TILT = true;
    #else
    ENABLE_TILT = false;
    #endif
    
    if(!traj_plan_ready)
    {
        auto start4 = high_resolution_clock::now(); 
        plan_quintic_traj(traj_duration);
        
        auto stop4 = high_resolution_clock::now();        
        auto duration4 = duration_cast<microseconds>(stop4-start4);
        std::cout<<"plan_quintic_traj time: "<<duration4.count()<<" microseconds"<<std::endl;
    }
}

//******************************************************************************
LBRNonPrehensileOSCClient::~LBRNonPrehensileOSCClient()
{
    data_file.close();
}

//******************************************************************************
void LBRNonPrehensileOSCClient::onStateChange(ESessionState oldState, ESessionState newState)
{
    LBRClient::onStateChange(oldState, newState);
    // (re)initialize sine parameters when entering Monitoring
    switch (newState)
    {
        case MONITORING_READY:
        {
            break;
        }
        default:
        {
            break;
        }
    }
}

void LBRNonPrehensileOSCClient::waitForCommand()
{
    // In waitForCommand(), the joint values have to be mirrored. Which is done, by calling
    // the base method.
    LBRClient::waitForCommand();
    
    // If we want to command torques, we have to command them all the time; even in
    // waitForCommand(). This has to be done due to consistency checks. In this state it is 
    // only necessary, that some torque values are sent. The LBR does not take the 
    // specific value into account.
    if (robotState().getClientCommandMode() == TORQUE)
    {
        robotCommand().setTorque(tau_ctrl);
    }
}

//******************************************************************************
void LBRNonPrehensileOSCClient::command()
{
    LBRClient::command();
    auto start1 = high_resolution_clock::now();
    update_time();
    if(ROB_MOVE)
    {
        
        Extract_data();
        update_robotModel();
        
        // Extract desired pose
        get_desPose_quintic_dt(traj_duration,t);
        
        //if(ROB_MOVE)
        //{
        #if USE_OSC_CTRL
        compute_Tau("OSC_CTRL");
        #endif
        /*}
         *        else
         *        {
         *            //double hold_kp = 50, hold_kd = 0.25*sqrt(hold_kp);
         *            jointPD_Tau();
    }*/
        
        #if USE_ID_CTRL
        //double Kp = 50.0, Kd = sqrt(Kp);
        if(t==0)
            JOINT_POS = false;
        else
            JOINT_POS = true;
        compute_Tau("ID_CTRL");
        #endif
        
        /*
         * Control modes:
         * 1. check - to debug the code by applying only gravity compensation torque 
         * 2. hold - to hold the robot position
         * 3. track - to track a desired trajectory
         *
         */    
        
        if(ROB_MOVE)
            pub_Tau("track"); 
        else
        {
            jointPD_Tau();
            pub_Tau("hold");
        }
        
    }
    else
    {
        //double hold_kp = 50, hold_kd = 0.25*sqrt(hold_kp);
        jointPD_Tau();
        pub_Tau("hold");              
        Extract_data();
        update_robotModel();
        get_ObjState2();
    }
    
    //double jointPos[LBRState::NUMBER_OF_JOINTS];
    //memcpy(jointPos, robotState().getIpoJointPosition(), LBRState::NUMBER_OF_JOINTS * sizeof(double));
    _count = _count + 1;
    auto stop1 = high_resolution_clock::now();
    
    auto duration1 = duration_cast<microseconds>(stop1-start1);
    //std::cout<<"total time: "<<duration1.count()<<" microseconds"<<std::endl;
    exec_time = duration1.count();
    if(record_data=="true")
        log_robotState(logFileName);
    
}
//******************************************************************************
void LBRNonPrehensileOSCClient::update_time()
{
    dt = robotState().getSampleTime();
    t = _count*dt;
    //std::cout<<"t: "<<t<<std::endl;
}

//******************************************************************************
void LBRNonPrehensileOSCClient::start_block(const char* block_name)
{
    //std::cout<<"/************************************************** "<<block_name<<" ***************************************/"<<std::endl;
}

//******************************************************************************
void LBRNonPrehensileOSCClient::end_block(const char* block_name)
{
    //std::cout<<"/------------------------------------------------------"<<"End of "<<block_name<<"-----------------------------------------------------/"<<std::endl;
}

//******************************************************************************
void LBRNonPrehensileOSCClient::Extract_data()
{
    /**
     * \brief Object position and velocity estimate is required here.
     * 
     */
    // Get robot joint state
    unsigned int n_dof = LBRState::NUMBER_OF_JOINTS;
    double q_temp[n_dof];
    if(_count>0)
    {
        if(_count>=1)
        {
            memcpy(q_temp, robotState().getMeasuredJointPosition(),n_dof*sizeof(double));
            for(unsigned int i=0; i<n_dof; i++)
                qd_meas[i] = (q_temp[i] - q_meas[i])/dt;
        }
        memcpy(q_meas, robotState().getMeasuredJointPosition(),n_dof*sizeof(double));
        memcpy(tau_meas, robotState().getMeasuredTorque(),n_dof*sizeof(double));
    }
}

//******************************************************************************
double LBRNonPrehensileOSCClient::compute_tilting_angle(double &_acc_est, const char *_acc_dir)
{
    std::string accDir;
    accDir = _acc_dir;
    
    double des_tilt = 0.0;
    if(std::abs(_acc_est)>f_coeff*g)
    {
        if((accDir=="y")||(accDir=="Y"))
        {
            //std::cout<<"tilt correction for Y acc !!!"<<std::endl;
            if(_acc_est >= 0.0)
            {
                //std::cout<<"-ve tilt"<<std::endl;
                des_tilt = std::atan((-1*std::abs(_acc_est) + f_coeff*g)/(g + f_coeff*std::abs(_acc_est)));
            }
            else
            {
                //std::cout<<"+ve tilt"<<std::endl;
                des_tilt = std::atan((std::abs(_acc_est) - f_coeff*g)/(g + f_coeff*std::abs(_acc_est)));
            }
        }
        else if((accDir=="x")||(accDir=="X"))
        {
            //std::cout<<"tilt correction for X acc !!!"<<std::endl;
            if(_acc_est >= 0.0)
            {
                //std::cout<<"+ve tilt"<<std::endl;
                des_tilt = std::atan((std::abs(_acc_est) - f_coeff*g)/(g + f_coeff*std::abs(_acc_est)));
            }
            else
            {
                //std::cout<<"-ve tilt"<<std::endl;                
                des_tilt = std::atan((-1*std::abs(_acc_est) + f_coeff*g)/(g + f_coeff*std::abs(_acc_est)));
            }
        }
    }
    
    return des_tilt;
}


//******************************************************************************
void LBRNonPrehensileOSCClient::createRobot(const char* filename)
{
    KDL::Tree robot_tree;
    std::string urdf_file;
    urdf_file = filename;
    if (!kdl_parser::treeFromFile(urdf_file, robot_tree))
    {
        std::cout<<"Failed to read the urdf file and construct kdl tree"<<std::endl;
    }
    
    rob_mod = new KDLRobot(robot_tree);
    n_dof = rob_mod->getNrJnts();
    tau.setZero();
}

//******************************************************************************
void LBRNonPrehensileOSCClient::createObject()
{
    start_block("createObject");
    std::cout<<"object mass: "<<obj_mass<<std::endl;
    std::cout<<"object inertia: "<<obj_inertia<<std::endl;
    
    std::vector<KDL::Frame> contacts(4);
    contacts.at(0).p = KDL::Vector(-0.03, 0.03,-0.035);
    contacts.at(1).p = KDL::Vector(0.03, 0.03,-0.035);
    contacts.at(2).p = KDL::Vector(0.03,-0.03,-0.035);
    contacts.at(3).p = KDL::Vector(-0.03,-0.03,-0.035);
    obj_mod = new KDLObject(obj_mass, obj_inertia, contacts, f_coeff);
    std::cout << toEigen(obj_mod->getFrame().M) << std::endl;
    //KDL::Wrench Fb(obj_mod->getFrame().M.Inverse()*KDL::Vector(0,0,9.81*obj_mass), KDL::Vector(0,0,0));
    
    obj_mod->setFrame(toKDL(obj_pose));    
    
    //Add object
    rob_mod->addObj(*obj_mod);
    end_block("createObject");
}

//******************************************************************************
void LBRNonPrehensileOSCClient::update_robotModel()
{
    std::vector<double> _q{ q_meas[0], q_meas[1], q_meas[2], q_meas[3], q_meas[4], q_meas[5], q_meas[6]};
    std::vector<double> _qd{ qd_meas[0], qd_meas[1], qd_meas[2], qd_meas[3], qd_meas[4], qd_meas[5], qd_meas[6]};
    start_block("update_robotModel");
    rob_mod->update(_q,_qd);
    end_block("update_robotModel");
}

//******************************************************************************
bool LBRNonPrehensileOSCClient::get_ObjState(Eigen::Matrix<double,5,6> &_obj_data,
                                             Eigen::Matrix<double, 16, 1>_lambda)
{
    KDL::Frame objF = obj_mod->getFrame();
    KDL::Rotation objR = objF.M;
    double r = 0.0, p = 0.0, y = 0.0;
    objR.GetRPY(r,p,y);
    
    KDL::Twist objTwist_s = obj_mod->getSpatialVelocity();
    Eigen::Matrix<double, 6, 1> obj_velV; 
    obj_velV = toEigen(objTwist_s);
    s_linVel_norm = obj_velV.head(3).norm();
    s_angVel_norm = obj_velV.tail(3).norm();
    
    objDataStruct->pose << toEigen(objF.p),r,p,y;
    objDataStruct->twist = obj_velV;
    objDataStruct->des_pose = pose_d;
    objDataStruct->des_twist = twist_d;
    objDataStruct->des_acc = acc_d;
    
    objDataStruct->b_Fb = _obj_data.row(0);
    objDataStruct->s_Fb = _obj_data.row(1);
    objDataStruct->b_Fb_opt = _obj_data.row(2);
    objDataStruct->ctrl_acc = _obj_data.row(3);
    objDataStruct->opt_acc = _obj_data.row(4);
    
    objDataStruct->lambda = _lambda;
    
    return 1;    
}

//******************************************************************************
bool LBRNonPrehensileOSCClient::get_ObjState2()
{
    KDL::Frame objF = obj_mod->getFrame();
    KDL::Rotation objR = objF.M;
    double r = 0.0, p = 0.0, y = 0.0;
    objR.GetRPY(r,p,y);
    
    KDL::Twist objTwist_s = obj_mod->getSpatialVelocity();
    Eigen::Matrix<double, 6, 1> obj_velV; 
    obj_velV = toEigen(objTwist_s);
    s_linVel_norm = obj_velV.head(3).norm();
    s_angVel_norm = obj_velV.tail(3).norm();
    
    Eigen::Matrix<double, 6, 1> cur_pose;
    cur_pose << toEigen(objF.p), rotMtoEigen(objR);
    
    Eigen::Matrix<double, 6,1> pose_err, twist_err;
    compute_pos_ort_errors(pose_d,twist_d,cur_pose,obj_velV,pose_err,twist_err);
    s_linPos_norm = pose_err.head(3).norm();
    s_linOrt_norm = pose_err.tail(3).norm();
    
    objDataStruct->pose << toEigen(objF.p),r,p,y;
    objDataStruct->twist = obj_velV;
    objDataStruct->des_pose = pose_d;
    objDataStruct->des_twist = twist_d;
    objDataStruct->des_acc = acc_d;
    
    return 1;    
}


//******************************************************************************
bool LBRNonPrehensileOSCClient::get_ObjDynProp(double &_obj_mass, Matrix3d &_obj_inertia)
{
    // Object dynamic properties taken from Mario's TRO paper
    _obj_mass = 0.38;
    /*_obj_inertia << 4.096e-4,1e-6,1e-6,
     *    1e-6,4.096e-4,1e-6,
     *    1e-6,1e-6,4.096e-4;*/
    _obj_inertia << 2.79e-4,0.0,0.0,
    0.0,2.78e-4,0.0,
    0.0,0.0,2.35e-4;
    
    std::cout << "Object mass: " << _obj_mass << std::endl;
    std::cout << "Object inertia: " << std::endl << _obj_inertia << std::endl;
    obj_mass = _obj_mass;
    obj_inertia = _obj_inertia;
    return 1;
}
//******************************************************************************
void LBRNonPrehensileOSCClient::addEndEff(Vector3d &_pos_offset)
{
    KDL::Frame f_T_ee = KDL::Frame::Identity();
    for(unsigned int i=0; i<_pos_offset.size(); i++)
        f_T_ee.p[i] = _pos_offset[i]; // plate height
        rob_mod->addEE(f_T_ee);
    KDL::Frame ee_Frame = rob_mod->getEEFrame();
    std::cout<<"EndEffector frame: "<<ee_Frame.p.x()<<" "<<ee_Frame.p.y()<<" "<<ee_Frame.p.z()<<std::endl;
}

//******************************************************************************
void LBRNonPrehensileOSCClient::set_TargetPos(Vector3d &_rel_tgt_pos)
{
    start_block("set_TargetPos");
    // Initial object frame
    KDL::Frame init_cart_pose = obj_mod->getFrame();
    obj_initial_pos << init_cart_pose.p.x(), init_cart_pose.p.y(), init_cart_pose.p.z(); 
    std::cout<<"initial pos: "<<obj_initial_pos.transpose()<<std::endl;
    
    // Final object frame
    obj_target_pos << init_cart_pose.p.x()+_rel_tgt_pos(0), init_cart_pose.p.y()+_rel_tgt_pos(1), init_cart_pose.p.z()+_rel_tgt_pos(2);
    std::cout<<"target pos: "<<obj_target_pos.transpose()<<std::endl;
    end_block("set_TargetPos");
}

//******************************************************************************
void LBRNonPrehensileOSCClient::set_TargetKnots()
{
    Vector3d tempPos(0.0,0.0,0.0);
    
    pos_knots.clear();
    vel_knots.clear();
    acc_knots.clear();
    
    // Initial Object Frame
    KDL::Frame init_cart_pose = obj_mod->getFrame();
    obj_initial_pos << init_cart_pose.p.x(), init_cart_pose.p.y(), init_cart_pose.p.z(); 
    
    if(traj_type == "Multiple")
    {
        for(unsigned int ii=0; ii<rel_tgt_knots.size(); ii++)
        {
            if(ii == 0)
                pos_knots.push_back(obj_initial_pos + rel_tgt_knots[ii]);
            else
                pos_knots.push_back(pos_knots[ii-1] + rel_tgt_knots[ii]);
        }
        
        std::cout<<"Absolute target pos (Multiple traj): "<<std::endl;
        for(unsigned int ii=0; ii<pos_knots.size(); ii++)
        {
            std::cout<<"pos_"<<ii<<": "<<pos_knots[ii].transpose()<<std::endl;   
        }
        
    }
    ROB_MOVE = true;
    TRAJ_ENABLED = true;
    
}

//******************************************************************************
void LBRNonPrehensileOSCClient::plan_quintic_traj(double &_traj_duration)
{
    start_block("plan_quintic_traj");
    unsigned int n_traj;
    quintic_traj = new QuinticPlanner();
    
    
    std::vector<Eigen::Vector3d>acc_limits;
    std::vector<Eigen::Vector3d>time_limits;
    
    if(!TRAJ_ENABLED)
    {
        std::vector<double> t_vec = {0.0, _traj_duration};
        std::vector<Eigen::Vector3d> posV = {obj_initial_pos, obj_target_pos};
        Eigen::Vector3d zeroV(0.0,0.0,0.0);
        std::vector<Eigen::Vector3d> velV = {zeroV, zeroV};
        std::vector<Eigen::Vector3d> accV = {zeroV, zeroV};
        
        des_pose = KDL::Frame::Identity();
        
        n_traj = t_vec.size() - 1;
        //         for(unsigned int j=0; j<n_traj; j++)
        //         {
        //             velV[j] = (posV[j+1] - posV[j])/5.0; 
        //         }
        
        quintic_traj->init_quintic_traj_gen(t_vec,posV,velV,accV);
        quintic_traj->get_acc_limits(acc_limits, time_limits);
    }
    else
    {
        if(traj_type == "Arc")
        {
            quintic_arc_traj = new ArcQuinticPlan();
            unsigned int n_traj;
            n_traj = time_knots.size()-1;
            Eigen::Vector3d arc_center(obj_initial_pos(0)*0.0,obj_initial_pos(1)*0.0,obj_initial_pos(2));
            quintic_arc_traj->create_arc_plan_struct(n_traj,obj_initial_pos,arc_center);
            
            Eigen::Vector3d eul_B(0.0,0.0,0.0), eul_C(0.0,0.0,0.0);
            Vector4d q0(1.0,0.0,0.0,0.0);
            Eigen::Vector3d zeroV(0.0,0.0,0.0);
            std::vector<Vector4d>quat_knots;
            std::vector<Eigen::Vector3d> w_limits, al_limits;
            w_limits.push_back(zeroV);
            al_limits.push_back(zeroV);
            
            quat_knots.push_back(q0);
            Vector4d axisAng(0.0,0.0,0.0,0.0);
            Eigen::Vector3d axis(0.0,0.0,0.0);
            for(unsigned int jj=0; jj<=n_traj; jj++)
            {   
                axisAng.setZero();
                axis.setZero();
                if(jj<n_traj)
                {
                    axisAng = euler_to_axisAng(arcAng_knots[jj+1]);
                    axis = axisAng.segment(0,3);
                    std::cout<<"axis :"<<axis.transpose()<<std::endl;
                    std::cout<<"axisAngle :"<<axisAng(3)<<std::endl;
                    quat_knots.push_back(axisAng_to_quat(axis,axisAng(3)));
                    //quat_knots.push_back(euler_to_quat(arcAng_knots[jj+1]));                
                    if(jj<n_traj-1)
                    {
                        w_limits.push_back((axisAng(3))*axis);
                        al_limits.push_back(axisAng(3)*axis);
                    }
                    else
                    {
                        w_limits.push_back(zeroV);
                        al_limits.push_back(zeroV);
                    }
                    al_limits.push_back(zeroV);
                }                    
                
                std::cout<<"time_knots["<<jj<<"] :"<<time_knots[jj]<<std::endl;
            }
            double arc_dt = 0.02;
            quintic_arc_traj->arc_plan_init(arc_dt,quat_knots,time_knots,w_limits,al_limits);
            quintic_arc_traj->get_arc_acc_limits(acc_limits,time_limits);
        }
        else if(traj_type == "Multiple")
        {
            
            vel_knots.clear();
            acc_knots.clear();
            n_traj = time_knots.size() - 1;
            Eigen::Vector3d zeroV(0.0,0.0,0.0);
            for(unsigned int jj=0; jj<time_knots.size(); jj++)
            {
                //          if(jj < n_traj)
                //              vel_knots.push_back((pos_knots[jj+1] - pos_knots[jj])/5.0);
                //          else
                vel_knots.push_back(zeroV);
                acc_knots.push_back(zeroV);
            }
            quintic_traj->init_quintic_traj_gen(time_knots,pos_knots,vel_knots,acc_knots);
            quintic_traj->get_acc_limits(acc_limits, time_limits);
        }
    }
    
    plan_quintic_ort_traj(acc_limits, time_limits);
    traj_plan_ready = true;
    
    acc_limits.clear();
    time_limits.clear();
    
    std::vector<double> q_fix{q_meas[0],q_meas[1],q_meas[2],q_meas[3],q_meas[4],q_meas[5],q_meas[6]};
    rob_mod->set_q_fix(q_fix);
    
    //     if(TRAJ_ENABLED)
    //         pauseSim();
    
    end_block("plan_quintic_traj");
}


//******************************************************************************
void LBRNonPrehensileOSCClient::get_desPose_quintic_dt(double &_traj_duration, double& _t)
{
    //std::cout<<"t :"<<_t<<std::endl;
    Eigen::Vector3d pos_dt(0.0,0.0,0.0), vel_dt(0.0,0.0,0.0), acc_dt(0.0,0.0,0.0);
    
    des_cart_vel = KDL::Twist::Zero(); des_cart_acc = KDL::Twist::Zero();
    
    double traj_duration = 0.0;
    
    if(TRAJ_ENABLED)
        traj_duration = time_knots.back();
    else
        traj_duration = _traj_duration;
    
    if(_t <= traj_duration)
    {
        if((traj_type == "Single") || (traj_type == "Multiple"))
        {
            quintic_traj->interp_quintic_traj(_t,pos_dt,vel_dt,acc_dt);
            des_pose.p = toKDL(pos_dt);
            des_cart_vel = KDL::Twist(toKDL(vel_dt),KDL::Vector::Zero());
            des_cart_acc = KDL::Twist(toKDL(acc_dt),KDL::Vector::Zero());
            
            //         std::cout<<"des pos: "<<pos_dt.transpose()<<std::endl;
            //         std::cout<<"des vel: "<<vel_dt.transpose()<<std::endl;
            //         std::cout<<"des acc: "<<acc_dt.transpose()<<std::endl;
            
            pose_d.head(3) = pos_dt;
            twist_d.head(3) = vel_dt;
            acc_d.head(3) = acc_dt;
            interp_quintic_ort_traj(_t, dt);
            pose_d.tail(3) = eul_k_p1;
            twist_d.tail(3) = w_k_p1;
            acc_d.tail(3) = wd_k_p1;
        }
        else if(traj_type == "Arc")
        {
            interp_quintic_arc_traj(_t,dt);   
        }
        else
        {
            std::cout<<"No valid trajectory (Single/Multiple/Arc) selected !!!"<<std::endl;
        }
        /*std::cout<<"OSC ref traj:"<<std::endl;
         *        std::cout<<"pose: "<<pose_d.transpose()<<std::endl;
         *        std::cout<<"twist: "<<twist_d.transpose()<<std::endl;
         *        std::cout<<"acc: "<<acc_d.transpose()<<std::endl;*/
        
    }
    else if((_t > traj_duration)&&((s_linVel_norm>0.02)||(s_angVel_norm>0.02)))
    {
        if((traj_type=="Single")||(traj_type=="Multiple"))
        {
            quintic_traj->interp_quintic_traj(traj_duration,pos_dt,vel_dt,acc_dt);
            des_pose.p = toKDL(pos_dt);
            des_cart_vel = KDL::Twist(toKDL(vel_dt),KDL::Vector::Zero());
            des_cart_acc = KDL::Twist(toKDL(acc_dt),KDL::Vector::Zero());
            
            pose_d.head(3) = pos_dt;
            twist_d.head(3) = vel_dt;
            acc_d.head(3) = acc_dt;
            interp_quintic_ort_traj(traj_duration, dt);
            pose_d.tail(3) = eul_k_p1;
            twist_d.tail(3) = w_k_p1;
            acc_d.tail(3) = wd_k_p1;
        }
        else if(traj_type == "Arc")
        {
            interp_quintic_arc_traj(traj_duration,dt);
        }
        else
        {
            std::cout<<"No valid trajectory (Single/Multiple/Arc) selected !!!"<<std::endl;
        }
        
    }
    else
    {
        std::cout<<"stops robot motion !!!"<<std::endl;
        traj_plan_ready = false;
        ROB_MOVE = false;        
    }
    /*else if((_t > traj_duration) && (_t < 1.1*traj_duration))
     *    {
     *        twist_d.setZero();
     *        acc_d.setZero();
}
else if(_t > 1.1*traj_duration && s_linVel_norm<0.02 && s_angVel_norm<0.02)  // 0.1, 0.3
{
//std::cout<<"stops robot motion !!!"<<std::endl;
traj_plan_ready = false;
ROB_MOVE = false;
}*/
    
    // Store the joint position for pd_tau computation
    for (unsigned int j=0; j<n_dof; j++)
    {
        q_final(j) = q_meas[j];
    }
    
    //std::cout<<"Max jVel: "<<*max_element(jnt_vel.begin(), jnt_vel.end())<<std::endl;
    //std::cout<<"Min jVel: "<<*min_element(jnt_vel.begin(), jnt_vel.end())<<std::endl;
    
}
//******************************************************************************
void LBRNonPrehensileOSCClient::plan_quintic_ort_traj(std::vector<Eigen::Vector3d> &_acc_knot, std::vector<Eigen::Vector3d> &_t_acc_knot)
{
    Vector3d eul_B(0.0,0.0,0.0), eul_C(0.0,0.0,0.0);
    Vector4d q0(1.0,0.0,0.0,0.0);
    std::vector<Vector4d>quat_knots;
    std::vector<Eigen::Vector3d> w_limits, al_limits;
    std::vector<double> t_vec_;
    quat_knots.push_back(q0);
    unsigned int sInd, eInd;
    
    for(unsigned int jj=0; jj<_acc_knot.size()/2; jj++)
    {
        sInd = jj*2;
        eInd = (jj*2)+1;
        // initial acc/deacc
        if(ENABLE_TILT)
        {
            eul_B(0) = compute_tilting_angle(_acc_knot[sInd](1),"y"); // tilting about X-axis for acc_y
            eul_B(1) = compute_tilting_angle(_acc_knot[sInd](0),"x"); // tilting about Y-axis for acc_x
            
            
            eul_C(0) = compute_tilting_angle(_acc_knot[eInd](1),"y"); // tilting about
            eul_C(1) = compute_tilting_angle(_acc_knot[eInd](0),"x");
        }
        std::cout<<"eul_B: "<<eul_B.transpose()<<std::endl;
        std::cout<<"eul_C: "<<eul_C.transpose()<<std::endl;
        
        quat_knots.push_back(euler_to_quat(eul_B));
        quat_knots.push_back(euler_to_quat(eul_C));
        quat_knots.push_back(q0);        
        
    }    
    Eigen::Vector3d zeroV(0.0,0.0,0.0);
    for(unsigned int jj=0; jj<_t_acc_knot.size(); jj++)
    {
        t_vec_.push_back(_t_acc_knot[jj].maxCoeff());
        w_limits.push_back(zeroV);
        al_limits.push_back(zeroV);
    }
    
    unsigned int n_traj = t_vec_.size()-1;
    ort_quintic_traj = new QuatQuinticPlan();
    ort_quintic_traj->create_quat_plan_struct(n_traj);    
    ort_quintic_traj->quat_plan_init(dt,quat_knots,t_vec_,w_limits,al_limits);
    
    t_vec_.clear();
    w_limits.clear();
    al_limits.clear();
    quat_knots.clear();
    
    quat_h = dt;
    quat_count = 0;    
}

//******************************************************************************
void LBRNonPrehensileOSCClient::interp_quintic_ort_traj(double &_t, double &_dt)
{
    Vector4d qbar_k_p1;
    double t_k, t_k_p1;
    t_k = _t;
    t_k_p1 = _t + quat_h;
    ort_quintic_traj->quat_plan_interp(t_k, t_k_p1, quat_count, qbar_k_p1, w_k_p1, wd_k_p1, "fixed");
    eul_k_p1 = quat_to_euler(qbar_k_p1);
    quat_count = quat_count + 1;
}

//******************************************************************************
void LBRNonPrehensileOSCClient::interp_quintic_arc_traj(double& _t, double& _dt)
{
    Eigen::Vector3d pos_dt(0.0,0.0,0.0), vel_dt(0.0,0.0,0.0), acc_dt(0.0,0.0,0.0);
    
    des_cart_vel = KDL::Twist::Zero(); des_cart_acc = KDL::Twist::Zero();
    Eigen::Vector3d zeroV(0.0,0.0,0.0);
    
    double t_k, t_k_p1;
    t_k = _t;
    t_k_p1 = _t + quat_h;
    quintic_arc_traj->arc_plan_interp(t_k,t_k_p1,quat_count,pos_dt,vel_dt,acc_dt,"fixed");
    
    des_pose.p = toKDL(pos_dt);
    des_cart_vel = KDL::Twist(toKDL(vel_dt),KDL::Vector::Zero());
    des_cart_acc = KDL::Twist(toKDL(acc_dt),KDL::Vector::Zero());
    
    pose_d.head(3) = pos_dt;
    twist_d.head(3) = vel_dt;
    acc_d.head(3) = acc_dt;
    /*if(_t >= time_knots.back())
     *    {
     *        twist_d.head(3) = zeroV;
     *        acc_d.head(3) = zeroV;
     *        des_cart_vel = KDL::Twist(KDL::Vector::Zero(),KDL::Vector::Zero());
     *        des_cart_acc = KDL::Twist(KDL::Vector::Zero(),KDL::Vector::Zero());
}*/
    interp_quintic_ort_traj(_t, dt);
    pose_d.tail(3) = eul_k_p1;
    twist_d.tail(3) = w_k_p1;
    acc_d.tail(3) = wd_k_p1;    
}

//******************************************************************************
void LBRNonPrehensileOSCClient::initialize_controller()
{
    robCtrlr = new KDLController(*rob_mod, *obj_mod);
    Eigen::Vector3d elb_pos;
    elb_pos = toEigen(rob_mod->getElbowFrame().p);
    robCtrlr->initialize_ctrl_vars(q_ini,elb_pos);
    robCtrlr->OSQP_solverMat_initialization();
}

//******************************************************************************
void LBRNonPrehensileOSCClient::compute_Tau(const char *ctrl_type)
{
    start_block("compute_Tau");
    Eigen::Matrix<double, 5, 6> obj_data;
    obj_data.setZero();
    Eigen::Matrix<double, 16, 1> lambda;
    lambda.setZero();
    //Eigen::Matrix<double, 5, 7>ffwd_data;
    //ffwd_data.setZero();
    
    std::string controller_type;
    controller_type = ctrl_type;
    //auto start = high_resolution_clock::now();
    if(controller_type=="OSC_CTRL")
    {        
        tau.setZero();
        tau = robCtrlr->oscCtrl(pose_d,twist_d,acc_d,q_des,qd_des,OSC_kp,OSC_kd,dt,
                                OSC_ort_kp,OSC_ort_kd,jnt_damp,elb_kp,elb_kd,obj_data,lambda,QP_OPTIMIZE);                    
    }
    else if(controller_type=="ID_CTRL")
    {
        //std::cout<<"Using inverse dynamics control !!!"<<std::endl;
        tau.setZero();
        tau = robCtrlr->idCntr(des_pose, des_cart_vel, des_cart_acc,q_des,qd_des,ID_kp, ID_kd,dt,JOINT_POS);
    }
    else
        std::cout<<"No valid controller selected !!!"<<std::endl;
    /*auto stop = high_resolution_clock::now();
     *    
     *    auto duration = duration_cast<microseconds>(stop-start);
     *    std::cout<<"ctrl_exec time: "<<duration.count()<<" microseconds"<<std::endl;*/
    get_ObjState(obj_data,lambda);
    end_block("compute_Tau");
}

//******************************************************************************
void LBRNonPrehensileOSCClient::jointPD_Tau()
{
    pd_tau.setZero();
    for(unsigned int i=0; i<n_dof; i++)
    {
        pd_tau[i] = ID_kp*(q_final[i]-q_meas[i]) + ID_kd*(0-qd_meas[i]);
    }
}

//******************************************************************************
void LBRNonPrehensileOSCClient::pub_Tau(const char *ctrl_mode)
{
    
    std::string tau_mode;
    tau_mode = ctrl_mode;
    
    // Joint friction torque
    Vector7d _qd_meas;
    _qd_meas.setZero();
    _qd_meas << qd_meas[0], qd_meas[1], qd_meas[2], qd_meas[3], qd_meas[4], qd_meas[5], qd_meas[6];
    
    // Friction tau is computed inside the OSC_ctrl routine with the desired jVel (kdl_control class)
    /*fric_tau.setZero();
     *    fric_tau = rob_mod->getFrictionTau(_qd_meas);*/
    
    // Set torques
    if(tau_mode=="track")
    {
        ctrlMode = "TRACK";
        for(unsigned int j=0; j<n_dof; j++)
            tau_ctrl[j] = tau[j];
    }
    else if(tau_mode=="hold")
    {
        ctrlMode = "HOLD";
        for(unsigned int j=0; j<n_dof; j++)
            tau_ctrl[j]= tau[j] + pd_tau[j];
    }
    else if(tau_mode=="check")
    {
        ctrlMode = "CHECK";
        jointPD_Tau();
        for(unsigned int j=0; j<n_dof; j++)
            tau_ctrl[j]= pd_tau[j];    
    }
    
    // Tau limit check
    Vector7d valid_tau;
    valid_tau.setZero();
    valid_tau << tau_ctrl[0], tau_ctrl[1], tau_ctrl[2], tau_ctrl[3], tau_ctrl[4], tau_ctrl[5], tau_ctrl[6];
    
    tauLimit_check(valid_tau);
    for(unsigned int j=0; j<7; j++)
        tau_ctrl[j] = valid_tau(j);
    
    // Publish
    if(tau_mode == "track")
        robotCommand().setJointPosition(q_meas);
    else if(tau_mode == "hold")
    {
        double q_fix[LBRState::NUMBER_OF_JOINTS];
        for(unsigned int j=0; j<n_dof; j++)
            q_fix[j] = q_final(j);
        robotCommand().setJointPosition(q_fix);
    }
    else
        robotCommand().setJointPosition(q_meas);
    
    //double jointPos[LBRState::NUMBER_OF_JOINTS];
    //memcpy(jointPos, robotState().getIpoJointPosition(), LBRState::NUMBER_OF_JOINTS * sizeof(double));
    
    //robotCommand().setJointPosition(jointPos);
    robotCommand().setTorque(tau_ctrl);
    
    //std::cout<<"published tau: "<<tau.transpose()<<std::endl;
}

//******************************************************************************
void LBRNonPrehensileOSCClient::log_robotState(const std::string &log_filename)
{
    unsigned int n_dof = LBRState::NUMBER_OF_JOINTS;
    double jointPos[n_dof];
    double jointPos_cmd[n_dof];
    double jointTorques_meas[n_dof];
    double jointTorques_cmd[n_dof];
    memcpy(jointTorques_meas, robotState().getMeasuredTorque(), LBRState::NUMBER_OF_JOINTS * sizeof(double));
    memcpy(jointTorques_cmd, robotState().getCommandedTorque(), LBRState::NUMBER_OF_JOINTS * sizeof(double));
    memcpy(jointPos, robotState().getMeasuredJointPosition(), LBRState::NUMBER_OF_JOINTS * sizeof(double));
    memcpy(jointPos_cmd, robotState().getIpoJointPosition(), LBRState::NUMBER_OF_JOINTS * sizeof(double));
    
    data_file.open(log_filename, std::ios_base::app);
    
    // Joint data
    data_file << "time: "<<t<< "\n";
    data_file << "exec_t: "<<exec_time<<"\n";
    data_file << "CTRL_MODE: "<<ctrlMode<<"\n";
    data_file << "q: "<< jointPos[0] << " " << jointPos[1] << " " << jointPos[2] << " " << jointPos[3] << " " << jointPos[4] << " " << jointPos[5] << " " << jointPos[6] << "\n";
    data_file << "qd: "<< qd_meas[0] << " " << qd_meas[1] << " " << qd_meas[2] << " " << qd_meas[3] << " " << qd_meas[4] << " " << qd_meas[5] <<
    " " << qd_meas[6] << "\n";
    data_file << "q_final: "<<q_final.transpose()<< "\n";
    data_file << "q_des: "<<q_des.transpose()<<"\n";
    data_file << "qd_des: "<<qd_des.transpose()<<"\n";
    data_file << "tau_cmd: " <<jointTorques_cmd[0] << " " << jointTorques_cmd[1] << " " << jointTorques_cmd[2] << " " << jointTorques_cmd[3] << " " << jointTorques_cmd[4] << " " << jointTorques_cmd[5] << " " << jointTorques_cmd[6] << "\n";
    data_file << "tau_meas: "<< jointTorques_meas[0] << " " << jointTorques_meas[1] << " " << jointTorques_meas[2] << " " << jointTorques_meas[3] << " " << jointTorques_meas[4] << " " << jointTorques_meas[5] << " " << jointTorques_meas[6] << "\n";
    data_file << "tau_ctrl: " << tau_ctrl[0] <<" "<< tau_ctrl[1] << " "<< tau_ctrl[2] << " " <<tau_ctrl[3]<<" "<<tau_ctrl[4]<<" "<<tau_ctrl[5]<<" "<<tau_ctrl[6]<<std::endl;
    
    // Object data
    data_file << "pose: "<< objDataStruct->pose.transpose() << "\n";
    data_file << "twist: "<< objDataStruct->twist.transpose() << "\n";
    data_file << "pose_des: "<< objDataStruct->des_pose.transpose() << "\n";
    data_file << "twist_des: "<< objDataStruct->des_twist.transpose() << "\n";
    data_file << "acc_des: " << objDataStruct->des_acc.transpose() << "\n";
    data_file << "acc_ctrl: " << objDataStruct->ctrl_acc.transpose() << "\n";
    data_file << "acc_opt: " << objDataStruct->opt_acc.transpose() << "\n";
    data_file << "s_Fb: " << objDataStruct->s_Fb.transpose() << "\n";
    data_file << "b_Fb: " << objDataStruct->b_Fb.transpose() << "\n";
    data_file << "b_Fb_opt: " << objDataStruct->b_Fb_opt.transpose() << "\n";
    data_file << "Lambda: " << objDataStruct->lambda.transpose() << "\n";
    data_file << "linVel_norm: " << s_linVel_norm << "\n";
    data_file << "angVel_norm: " << s_angVel_norm << "\n";
    data_file <<"/************************************************************************************************************/"<<"\n";
    data_file.close();
}

//******************************************************************************
void LBRNonPrehensileOSCClient::tauLimit_check(Vector7d &_tau)
{
    for(unsigned int j=0; j<n_dof; j++)
    {
        if(abs(_tau(j))>robLimits->tau(j)*safety_factor)
            _tau(j) = valueSign(_tau(j))*robLimits->tau(j)*safety_factor;
    }
}

//******************************************************************************
void LBRNonPrehensileOSCClient::qdLimit_check(Vector7d &_qd)
{
    for(unsigned int j=0; j<n_dof; j++)
    {
        if(abs(_qd(j))>robLimits->jVel(j)*safety_factor)
            _qd(j) = valueSign(_qd(j))*robLimits->jVel(j)*safety_factor;
    }
}

//******************************************************************************
void LBRNonPrehensileOSCClient::qLimit_check(Vector7d &_q)
{
    for(unsigned int j=0; j<n_dof; j++)
    {
        if(abs(_q(j))>robLimits->jPos(j)*safety_factor)
            _q(j) = valueSign(_q(j))*robLimits->jPos(j)*safety_factor;
    }
}

//******************************************************************************
void LBRNonPrehensileOSCClient::test_readFile(const char* filename, std::vector<std::vector<double>> & _v)
{
    std::ifstream ifs(filename);
    std::string tempstr;
    int tempint;
    char delimiter;
    
    while (std::getline(ifs, tempstr)) {
        std::istringstream iss(tempstr);
        std::vector<double> tempv;
        while (iss >> tempint) {
            tempv.push_back(tempint);
            iss >> delimiter;
        }
        _v.push_back(tempv);
    }
    //std::cout<<"rows: "<<_v.size()<<std::endl;
    
    /*for (auto row : _v) {
     *        for (auto el : row) {
     *            std::cout << el << ' ';
}
std::cout << "\n";
}*/
}

//******************************************************************************
void LBRNonPrehensileOSCClient::read_controlConfigFile(const char* filename)
{
    std::ifstream ifs(filename);
    std::string tempstr, storeStr;
    Eigen::Vector3d tempV;
    double tempint;
    char delimiter;
    bool data_store = false;
    unsigned int count; 
    count = 0;
    
    while(std::getline(ifs, tempstr))
    {
        std::istringstream iss(tempstr);
        if(!data_store)
        {
            storeStr = tempstr;
            data_store = true;
            std::cout<<"storeStr: "<<storeStr<<std::endl;
        }
        else
        {
            while (iss >> tempint) 
            {
                if(storeStr == "dt:")
                    dt = tempint;
                else if(storeStr == "fricCoeff:")
                    f_coeff = tempint;
                else if(storeStr == "trajDuration:")
                {
                    if(traj_type == "Single")
                        traj_duration = tempint;
                    else
                        time_knots.push_back(tempint);
                }
                else if(storeStr == "Target:")
                {
                    tempV(count) = tempint;
                    count++;
                }
                
                iss >> delimiter;
            }   
            
            if(storeStr == "trajType:")
                traj_type = tempstr;
            else if(storeStr == "objType:")
                obj_type = tempstr;
            else if(storeStr == "logFileName:")
                logFileName = tempstr;
            else if(storeStr == "recordData:")
                record_data = tempstr;
            
            if(storeStr == "Target:")
            {
                if(traj_type == "Single")
                    target_cmd = tempV;
                else if(traj_type == "Multiple")
                    rel_tgt_knots.push_back(tempV);
                else if(traj_type == "Arc")
                    arcAng_knots.push_back(tempV);
            }
            
            /*if((storeStr == "dt:")||(storeStr == "fricCoeff:")||(storeStr == "trajType:")||(storeStr == "trajDuration:")||(storeStr == "logFileName:"))
             *                data_store = false;*/
            if(storeStr == "Target:")
            {
                if((traj_type == "Multiple")||(traj_type == "Arc"))
                {
                    if((rel_tgt_knots.size() == time_knots.size())||(arcAng_knots.size() == time_knots.size()))
                        data_store = false;
                }
                else
                {
                    data_store = false;
                }
            }
            else
            {
                data_store = false;   
            }
        }
        count = 0;
    }
}

// clean up additional defines
#ifdef _USE_MATH_DEFINES
#undef _USE_MATH_DEFINES
#endif
