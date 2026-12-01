/***********************************************************************************************************************
 * Copyright (c) 2025 Giri M. Kumar, Mattia Gramuglia, Andrea L'Afflitto. All rights reserved.
 * 
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
 * following conditions are met:
 * 
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
 *    disclaimer.
 * 
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 *    following disclaimer in the documentation and/or other materials provided with the distribution.
 * 
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
 *    products derived from this software without specific prior written permission.
 * 
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS “AS IS” AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 **********************************************************************************************************************/

 /***********************************************************************************************************************
 * File:        pid-quaternion-qrbp.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        March 09, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Header file for pid quaternion controller for the QRBP.
 * 
 * GitHub:    https://github.com/andrealaffly/acsl-chrono-simulator.git
 **********************************************************************************************************************/

#ifndef PID_QUATERNION_QRBP_HPP_
#define PID_QUATERNION_QRBP_HPP_

#include "sim-control-base.hpp"     // Include for the base class of a controller defined in the simualtor 
#include "qrbp-parameter-file.hpp"  // Include for the hardcoded qrbp parameters that are common for all controllers

namespace _acsl_
{

namespace _qrbp_
{

namespace _pid_quaternion_
{

// Define the number of states in the boost array for integration
constexpr int NSI = 17;

// Structure for all parameter members of the controller
struct controller_internal_parameters {
    Eigen::Matrix<double, 3, 3> Kp_tran;            // Proportional Gains for the translational control
    Eigen::Matrix<double, 3, 3> Ki_tran;            // Integral Gains for the translational control
    Eigen::Matrix<double, 3, 3> Kd_tran;            // Derivative Gains for the translational control
    Eigen::Matrix<double, 3, 3> Kp_att;             // Proportional Gains for the rotational control
    Eigen::Matrix<double, 3, 3> Kd_att;             // Derivative Gains for the rotational control
    Eigen::Matrix<double, 2, 2> A_filter_Qd;        // Differentiator A matrix for q_d
    Eigen::Matrix<double, 2, 1> B_filter_Qd;        // Differentiator B matrix for q_d
    Eigen::Matrix<double, 1, 2> C_filter_Qd;        // Differentiator C matrix for q_d
    Eigen::Matrix<double, 2, 2> A_filter_omega_d;   // Differentiator A matrix for omega_d
    Eigen::Matrix<double, 2, 1> B_filter_omega_d;   // Differentiator B matrix for omega_d
    Eigen::Matrix<double, 1, 2> C_filter_omega_d;   // Differentiator C matrix for omega_d
};

// Structure for all the members that are mapped to the rk4 vector AFTER integration
struct controller_integrated_state_members {
    Eigen::Matrix<double, 2, 1> state_q_d0_filter;      // States for filter
    Eigen::Matrix<double, 2, 1> state_q_d1_filter;      // States for filter
    Eigen::Matrix<double, 2, 1> state_q_d2_filter;      // States for filter
    Eigen::Matrix<double, 2, 1> state_q_d3_filter;      // States for filter
    Eigen::Matrix<double, 2, 1> state_omega_x_d_filter; // States for filter
    Eigen::Matrix<double, 2, 1> state_omega_y_d_filter; // States for filter
    Eigen::Matrix<double, 2, 1> state_omega_z_d_filter; // States for filter
    Eigen::Matrix<double, 3, 1> e_tran_pos_I;           // Translational integral error
};

// Structure for all the internal members of the controller
struct controller_internal_members {
    double t;                                                      // Time
    Eigen::Matrix<double, 3, 1> r_user;                            // Translational user position command
    Eigen::Matrix<double, 3, 1> r_dot_user;                        // Translational user veloctiy command
    Eigen::Matrix<double, 3, 1> r_ddot_user;                       // Translational user acceleration command 
    double psi_user;                                               // Rotational command for psi
    double psi_user_unwrapped;                                     // Rotational command for psi without the -pi to pi jumps but as a continuous signal
    Eigen::Matrix<double, 3, 1> x_tran_pos;                        // Translational position
    Eigen::Matrix<double, 3, 1> x_tran_vel;                        // Translational velocity
    Eigen::Matrix<double, 3, 1> e_tran_pos;                        // Translational error in position
    Eigen::Matrix<double, 3, 1> e_tran_vel;                        // Translational error in velocity
    Eigen::Matrix<double, 3, 1> mu_tran_baseline;                  // Baseline control input
    Eigen::Matrix<double, 3, 1> mu_tran_I;                         // Virtual control action in the inertial frame
    Eigen::Matrix<double, 3, 1> mu_tran_J;                         // Virtual control action in the body frame
    
    Eigen::Matrix<double, 3, 3> Rji;                               // Rotation matrix from the body to the inertial frame
    Eigen::Matrix<double, 3, 3> Rij;                               // Rotation matrix from the inertial to the body frame
    double f_d;                                                    // Desired total thrust force
    Eigen::Matrix<double, 3, 1> f_d_hat_I;                         // Desired axis of the thrust
    Eigen::Quaterniond q_align;                                    // Desired alignment quaternion
    Eigen::Quaterniond q_align_star;                               // Desired alignment quaternion with unwinding contraint 
    Eigen::Quaterniond q_yaw;                                      // Desired yaw quaternion
    Eigen::Quaterniond q_d;                                        // Desried quaternion 
    Eigen::Quaterniond q_signal_dot;                               // Raw differentiated desried quaternion
    Eigen::Quaterniond q_align_dot;                                // Desired quaternion rate for roll and pitch
    Eigen::Matrix<double, 3, 1> omega_d;                           // Desired angular velocity 
    Eigen::Matrix<double, 3, 1> alpha_d;                           // Desired angular acceleration
    Eigen::Matrix<double, 2, 1> internal_state_q_d0_filter;        // Internal States for filter
    Eigen::Matrix<double, 2, 1> internal_state_q_d1_filter;        // Internal States for filter
    Eigen::Matrix<double, 2, 1> internal_state_q_d2_filter;        // Internal States for filter
    Eigen::Matrix<double, 2, 1> internal_state_q_d3_filter;        // Internal States for filter
    Eigen::Matrix<double, 2, 1> internal_state_omega_x_d_filter;   // Internal States for filter
    Eigen::Matrix<double, 2, 1> internal_state_omega_y_d_filter;   // Internal States for filter
    Eigen::Matrix<double, 2, 1> internal_state_omega_z_d_filter;   // Internal States for filter    

    Eigen::Quaterniond q;                                          // Quaternion
    Eigen::Matrix<double, 3, 1> omega;                             // Angular velocity
    Eigen::Quaterniond q_e;                                        // Error Quaternion
    Eigen::Matrix<double, 3, 1> q_e_vec;                           // Error Quaternion vector used in the baseline 
    Eigen::Matrix<double, 3, 1> omega_e;                           // Error in the angular velocities
    Eigen::Matrix<double, 3, 1> tau_rot_baseline;                  // Baseline rotational control input 
    Eigen::Matrix<double, 3, 1> tau_rot;                           // Rotational Control action

    Eigen::Matrix<double, 4, 1> u;                                 // [thrust; mx; my; mz]
    Eigen::Matrix<double, 4, 1> Thrust;                            // Newtons
    Eigen::Matrix<double, 4, 1> Sat_Thrust;                        // Saturated thrust 
    double alg_duration;                                           // Control execution duration
    std::chrono::high_resolution_clock::time_point alg_start_time; // Algorithm Start timepoint
    std::chrono::high_resolution_clock::time_point alg_end_time;   // Algorithm End timepoint
};


// =========================================================================================================
// pid_quaternion.hpp   -- QRBP PID quaternion Controller
//   - Implements a PID controller for quaternino and angular rates on the QRBP platform.
//   - Inherits base routines and actuator interface from controller_base.
//   - Inherits base routines from blackbox to setup the logging.
// =========================================================================================================
class pid_quaternion : public ::_acsl_::_control_::controller_base , public ::_acsl_::_logger_::blackbox
{

public:
    // -------------------------------------------------------------------------
    // Constructor:
    //   - Accepts simlog reference for logging duties.
    //   - Passes simlog to controller_base for unified logging.
    // -------------------------------------------------------------------------
    pid_quaternion(_acsl_::_logger_::simlog& logger, ::_acsl_::_trajectory_::trajectorybase& trajectory);

    // -------------------------------------------------------------------------
    // Destructor:
    //   - Allows cleanup in derived class.
    // -------------------------------------------------------------------------
    virtual ~pid_quaternion() = default;

    
    // -------------------------------------------------------------------------
    // Override: update()
    //   - Update controller state (to be implemented in pid_quaternion.cpp).
    //   - Provide logic in the source file.
    // -------------------------------------------------------------------------
    void update([[maybe_unused]] double time,
                [[maybe_unused]] double x,
                [[maybe_unused]] double y,
                [[maybe_unused]] double z,
                [[maybe_unused]] double vx,
                [[maybe_unused]] double vy,
                [[maybe_unused]] double vz,
                [[maybe_unused]] double q0,
                [[maybe_unused]] double q1,
                [[maybe_unused]] double q2,
                [[maybe_unused]] double q3,
                [[maybe_unused]] double roll,
                [[maybe_unused]] double pitch,
                [[maybe_unused]] double yaw,
                [[maybe_unused]] double w_x,
                [[maybe_unused]] double w_y,
                [[maybe_unused]] double w_z) override;

    // -------------------------------------------------------------------------
    // Override: init()
    //   - Provides the initiation of the controller. This includes reading the
    //     parameter files.
    // -------------------------------------------------------------------------
    void init() override;

    // ------------------------------------------------------------------------
    // Blackbox functions for the physics logger.
    // ------------------------------------------------------------------------
    // -------------------------------------------
    // Function: InitiateLogging
    //   - Initiates the logging for controller.
    //   - Creates the log folder structure.
    //   - Copies the gains to the logs.
    // -------------------------------------------
    bool InitiateLogging() override;

    // -------------------------------------------
    // Function: ConfigureHeaders
    //   - Simple function that has an oss stream 
    //     and writes the headers to the log file
    // -------------------------------------------
    void ConfigureHeaders() override;
        
    // -------------------------------------------
    // Function: LogData
    //   - Simple function that has an oss stream 
    //     and writes the data corresponding to 
    //     the headers to the log file.
    // ------------------------------------------
    void LogData() override;

    // -------------------------------------------------------------------------
    // Override: run()
    //   - Provides the entire logic of the controller.
    // -------------------------------------------------------------------------
    void run([[maybe_unused]] const double time_step_rk4_) override;

    // -------------------------------------------------------------------------
    // Override: read_params()
    //   - Reads in the paramters for the controller
    // -------------------------------------------------------------------------
    void read_params([[maybe_unused]] const std::string& jsonFile) override;

private:
    // -------------------------------------------------------------------------
    // NON API FUNCTIONS NECESSARY FOR ALL CONTROLLERS - MUST BE IMPLEMENTED
    // -------------------------------------------------------------------------
    // Define the state vector
    _control_::rk4_array<double, NSI> y;
    _control_::rk4_array<double, NSI> dy;

    // Define the model
    void model(const _control_::rk4_array<double, NSI> &y, _control_::rk4_array<double, NSI> &dy, double t);

    // Create a RungeKutta object for integration functionality.
    boost::numeric::odeint::runge_kutta4<_control_::rk4_array<double, NSI>> rk4;

    // Define the internal parameter members of the controller 
    ::_acsl_::_qrbp_::_pid_quaternion_::controller_internal_parameters cip;

    // Define the internal members of the controller
    ::_acsl_::_qrbp_::_pid_quaternion_::controller_internal_members cim;   

    // Define the internal integrated state members of the controller
    ::_acsl_::_qrbp_::_pid_quaternion_::controller_integrated_state_members csm; 

    // Member to unwrap the heading for heading command
    ::_shared_::_compute_::SimplePsiUnwrapState psiState;

private:
    // -------------------------------------------------------------------------
    // NON API CONTROLLER SPECIFIC FUNCTIONS - WILL BE DIFF FOR DIFF CONTROLLERS
    // -------------------------------------------------------------------------
    // Function to compute the translational control in the inertial frame
    void compute_translational_control_in_I();

    // Function to compute the thrust (u1) and the desired quaternion
    void compute_u1_q_d();

    // Function to compute the rotational control input
    void compute_rotational_control();

    // Function to compute the normalized thrust
    void compute_normalized_thrusts();

    // Assign the values from rk4 to controller internal members
    void assign_from_rk4();

};

}   // namespace _pid_quaternion_

}   // namespace _qrbp_
    
}   // namespace _acsl_


#endif  //  PID_QUATERNION_QRBP_HPP_

