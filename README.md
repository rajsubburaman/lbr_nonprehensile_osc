# LBRNonprehensileOSC

This repository includes the code to carryout nonprehensile object transportation task on a torque controlled lbr-iiwa7 manipulator using a QP based control. For the torque control, fast robot interface (FRI) has been used. More details about the theory, implementation, simulation and experiment results can be found in the paper:

*R. Subburaman, M. Selvaggio, and F. Ruggiero, "A Non-prehensile Object Transportation Framework with Adaptive Tilting based on Quadratic Programming", IEEE Robotics and Automation Letters (RA-L), 2023.

### Citing
```
@article{subburaman2023non,
  title={A Non-Prehensile Object Transportation Framework With Adaptive Tilting Based on Quadratic Programming},
  author={Subburaman, Rajesh and Selvaggio, Mario and Ruggiero, Fabio},
  journal={IEEE Robotics and Automation Letters},
  year={2023},
  publisher={IEEE}
}
```

This repository in particular includes the code to run the controller on a real system setup. For simulations, please refer to the repository [NonPrehensileSimulation](https://bitbucket.org/rajesh_subburaman/nonprehensile-object-transp/src/robot_control_OSC_qp_iiwa7/).

# Install

### Prerequisites
1. Eigen3 library
2. [OSQP-Eigen](https://github.com/robotology/osqp-eigen)
3. [FRI](https://github.com/KCL-BMEIS/fri) 
4. [kdl_control](https://bitbucket.org/rajesh_subburaman/kdl_control/src/master/)

### Build 
This step assumes that the above prerequisites are already installed on the system. To build the controller, go to the *apps/* folder inside the FRI directory and do the following steps:
1. Clone the repository
```bash
cd apps/
git clone https://rajesh_subburaman@bitbucket.org/rajesh_subburaman/lbrnonprehensileosc.git
```

2. Open the *CMakeLists.txt* inside the apps folder of FRI *~/FastRobotInterface/apps/CMakeLists.txt*  and include the following lines at the end of the file
```bash
### LBRNonPrehensileOSC                      
add_executable(lbrNonPrehensileOSC LBRNonPrehensileOSC/LBRNonPrehensileOSCApp.cpp LBRNonPrehensileOSC/LBRNonPrehensileOSCClient.cpp)
target_include_directories(lbrNonPrehensileOSC
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/LBRNonPrehensileOSC
        #${orocos_kdl_INCLUDE_DIRS}
        ${EIGEN3_INCLUDE_DIRS}
        ${kdl_parser_INCLUDE_DIRS}
        ${KDL_CTRL_INCLUDE_DIR}
)

target_link_libraries(lbrNonPrehensileOSC 
                      FRI::FRI
                      #${orocos_kdl_LIBRARIES}
                      ${kdl_parser_LIBRARIES}
                      ${KDL_CTRL_LIBRARY}
                      /home/hp/Documents/PostDoc_PRISMA/FastRobotInterface/third_party/kdl_control/lib/liborocos-kdl.so
                      #osqp::osqp
                      OsqpEigen::OsqpEigen) 
                      
```
3. Cut the configuration file *'LBRNonPrehensileOSC/Findkdl_control-config.cmake'* and paste it inside the apps folder *'apps/'*. This file is necessary to located the *kdl_control* library and link it to the controller.

4. Build the controller by moving to the *build/* folder inside *apps/* and running the build command:
```bash
cd ~/FastRobotInterface/apps/build/
cmake --build . --config Release           # builds the apps in Release mode
```

### Robot model
The location of the robot model in '.urdf' format should be specified in the file *'LBRNonPrehensileOSCClient.cpp'*.

### Running the controller
To run the controller please refer to the instructions given under *Run the Apps* section in the *README.md* file of FRI.

 
## Controller Configuration

The controller configuration file *controller_config.csv* is available inside the folder *apps/LBRNonPrehensileOSC/config/*. This includes a set of parameters which the user can define to carryout a specific control action. The list of parameters and their respective options are given below

* __dt__: this specifies the control rate in seconds *(default: 0.003)*. The value should match with the timestep set inside the KUKA controller else the KUKA controller will display an error and stop.
* __fricCoeff__: the friction coefficient of the object to be carried can be set.
* __objType__: the type of object can be specified here. *Options: i) dummy and ii) real*. The 'dummy' option is used to run the controller without any object and the 'real' option to run the controller with an object whose dynamic properties are known. The object's dynamic properties can be set inside the file *LBRNonPrehensileOSCClient.cpp*
* __trajType__: the type of motion can be specified here. *Options: i) Single, ii) Multiple, and iii)Arc*. The options 'Single', 'Multiple', and 'Arc' denote the single segment, multiple segments, and arc motions.
* __trajDuration__: the duration of the trajectory is specified here in seconds. For multiple segments and arc, the duration for each segments are provided with comma separation.
* __Target__: the target pose is provided in *x,y,z* format. For the single segment, the target pose will be directly specified and hence it will be a single line. Whereas for multiple segments and arc, it is necessary to provide the initial and end pose of each segment, i.e., if the no. of segments is 2 then the no. of targets would be 2x2 = 4.
* __logFileName__: the name of log file can be specified here.
* __recordData__: this is boolean parameter to enable the data logging. *Options: True/False*.

An example configuration file for 'multiple segments' and 'arc' motion are provided in the folder *config/* for reference.

## Controller Activation

Three different types of controllers are considered here: 1) Classical inverse dynamics (ID), 2) Operational Space Control, 3) Nonprehensile Object Transportation Controller. The different controllers can be activated by setting appropriate boolean variables in the file *'LBRNonPrehensileOSCClient.cpp'* as explained below:

* __ID__: Set *USE_ID_CTRL* to 1.
* __OSC__: Set *USE_OSC_CTRL* to 1.
* __NoT__: Set *USE_OSC_CTRL* and *USE_QP* and *ADAPTIVE_TILT* to 1

