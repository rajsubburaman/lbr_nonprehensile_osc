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
 * \file
 * \version {1.15}
 */
#ifndef _KUKA_FRI_LBR_NONPREHENSILE_OSC_CLIENT_H
#define _KUKA_FRI_LBR_NONPREHENSILE_OSC_CLIENT_H

//#include "General_Func.h"
#include <fri/friLBRClient.h>
#include <iostream>
#include <fstream>
#include <chrono>
#include <sstream>
#include <string>
#include <vector>
#include <eigen3/Eigen/Dense>
#include <Eigen/Core>
#include <Eigen/src/Core/DenseBase.h>

#include <kdl_control/kdl_robot.h>
#include <kdl_control/kdl_control.h>
#include <kdl_control/kdl_object.h>
#include <kdl_control/kdl_planner.h>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl_control/utils.h>
#include <OsqpEigen/OsqpEigen.h>

typedef Eigen::Matrix<double,4,1> Vector4d;
typedef Eigen::Matrix<double,6,1> Vector6d;
typedef Eigen::Matrix<double,7,1> Vector7d;

struct log_data
{
    Vector6d pose, twist, des_pose, des_twist, des_acc, ctrl_acc, opt_acc;
    Vector6d s_Fb, b_Fb, b_Fb_opt;
    Eigen::Matrix<double, 16, 1> lambda;
    double obj_slip;
};

struct lbr7_limits
{
    Vector7d tau, jPos, jVel;
};

using namespace Eigen;
using namespace std::chrono;

/**
 * \brief Test client that can overlay interpolator joint positions with sine waves.
 */
class LBRNonPrehensileOSCClient : public KUKA::FRI::LBRClient
{
    
public:
    
    /**
     * \brief Constructor.
     * 
     * @param freqHz Sine frequency in hertz
     */
    LBRNonPrehensileOSCClient(double freqHz, double *iniConfig);
    
    /** 
     * \brief Destructor.
     */
    ~LBRNonPrehensileOSCClient();
    
    /**
     * \brief Callback for FRI state changes.
     * 
     * @param oldState
     * @param newState
     */
    virtual void onStateChange(KUKA::FRI::ESessionState oldState, KUKA::FRI::ESessionState newState);
    
    /**
    * \brief Callback for the FRI session state 'Commanding Wait'.
    */
   virtual void waitForCommand();
    
    /**
     * \brief Callback for the FRI state 'Commanding Active'.
     */
    virtual void command();
    
    void update_time();
    
    void start_block(const char* block_name);
    
    void end_block(const char* block_name);
    
    void Extract_data();
    
    double compute_tilting_angle(double &_acc_est, const char *_acc_dir);
    
    void createRobot(const char *filename);
    
    void get_robModel(KDLRobot &_rob_mod);
    
    void createObject();
    
    void update_robotModel();
    
    bool get_ObjState(Eigen::Matrix<double,5,6> &_obj_data,
                      Eigen::Matrix<double, 16, 1>_lambda);
    
    bool get_ObjState2();
    
    bool set_robIniConfig(VectorXd &_jointV);
    
    bool get_ObjDynProp(double &_obj_mass, Matrix3d &_obj_inertia);
    
    void addEndEff(Vector3d &_pos_offset);
    
    void set_TargetPos(Vector3d &_rel_tgt_pos);
    
    void set_TargetKnots();
    
    void plan_quintic_traj(double &_traj_duration);
    
    void get_desPose_quintic_dt(double &_traj_duration, double &_t);

    void plan_quintic_ort_traj(std::vector<Eigen::Vector3d> &_acc_knot,
                               std::vector<Eigen::Vector3d> &_t_acc_knot);
    
    void interp_quintic_ort_traj(double &_t, double &_dt);
    
    void interp_quintic_arc_traj(double &_t, double &_dt);
    
    void initialize_controller();
    
    void compute_Tau(const char *ctrl_type);
    
    void jointPD_Tau();
    
    void pub_Tau(const char *ctrl_mode);
    
    bool pose_check();

    bool traj_plan_ready, ROB_MOVE, JOINT_POS, TRAJ_ENABLED, ENABLE_TILT, QP_OPTIMIZE;
    
    
    double computeJpos(double &_t, unsigned int _traj_type, unsigned int &_jId);
    
    double polyIni_pos(double &_t, unsigned int &_Jid);
    
    double polyEnd_pos(double &_t, unsigned int &_Jid);
    
    double fourier_pos(double &_t, unsigned int &_Jid);
    
    void test_readFile(const char* filename, std::vector<std::vector<double>> & _v);
    
    void log_robotState(const std::string &log_filename);
    
    void tauLimit_check(Vector7d &_tau);
   
    void qdLimit_check(Vector7d &_qd);
   
    void qLimit_check(Vector7d &_q);
    
    void read_controlConfigFile(const char*filename);
    
private:
    
    // Models
    KDLRobot *rob_mod;
    KDLObject *obj_mod;
    //KDLPlanner traj_plan;
    KDLController *robCtrlr;
    QuinticPlanner *quintic_traj;
    QuatQuinticPlan *ort_quintic_traj;
    ArcQuinticPlan *quintic_arc_traj;
    
    lbr7_limits *robLimits;
    log_data *objDataStruct;
    
    trajectory_point p;
    KDL::Frame des_pose;
    KDL::Twist des_cart_vel, des_cart_acc;
    
    std::string logFileName, traj_type, record_data, obj_type, ctrlMode;
    double dt,t1,t2,t;
    double ini_time, final_time, current_time, exec_time;
    double poly_a, poly_b, poly_c;
    double obj_mass, s_linVel_norm, s_angVel_norm, s_linPos_norm, s_linOrt_norm;
    double f_coeff, quat_h, g;
    double _freqHz, traj_duration, safety_factor; 
    double OSC_kp, OSC_kd, OSC_ort_kp, OSC_ort_kd, elb_kp, elb_kd, jnt_damp, ID_kp, ID_kd, PD_kp, PD_kd; 
    uint32_t execute_pose;
    uint32_t pose;
    unsigned int quat_count, _count, n_dof;
    double q_meas[7], qd_meas[7],tau_meas[7], tau_ctrl[7], obj_pose[6], obj_twist[6];
    
    Vector3d obj_initial_pos, obj_target_pos, obj_ee_off;
    Vector3d eul_k_p1, w_k_p1, wd_k_p1;
    Vector3d target_cmd;
    Vector6d pose_d, twist_d, acc_d;
    Vector7d tau, pd_tau, fric_tau, q_final, q_ini, q_des, qd_des;
    Vector7d Foff, JcolCoeff, JvisCoeff;
    
    Matrix3d obj_inertia;
    
    std::vector<Eigen::Vector3d> pos_knots;
    std::vector<Eigen::Vector3d> vel_knots;
    std::vector<Eigen::Vector3d> acc_knots;
    std::vector<Eigen::Vector3d> rel_tgt_knots;
    std::vector<Eigen::Vector3d> arcAng_knots;
    std::vector<double> time_knots;
    
    std::ofstream data_file;
};

#endif // _KUKA_FRI_LBR_NONPREHENSILE_OSC_CLIENT_H
