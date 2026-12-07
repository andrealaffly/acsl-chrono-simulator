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
 * File:        mrac-geometric-2l-constrained-quadm.cpp
 * Author:      Andrea L'Afflitto
 * Date:        December 7, 2026
 * For info:    Andrea L'Afflitto
 *              a.lafflitto@vt.edu
 *
 * Description: Constrained two-layer MRAC with geometric and angular velocities for the QUADM. The outer loop uses
 *              the constrained two-layer MRAC law in constrained-two-layer-mrac.hpp. Inherts the class controller_base
 *              for the basic functionality that is to be used for all control algorithms.
 *              For reference: A. L'Afflitto, "Robust Adaptive Systems", Ch. 7, Sec. 7.6.4.5, Eq. (7.270), Theorem 7.14.
 *
 * GitHub:    https://github.com/andrealaffly/acsl-chrono-simulator.git
 **********************************************************************************************************************/

#include "mrac-geometric-2l-constrained-quadm.hpp"

namespace _acsl_
{

namespace _quadm_
{

namespace _mrac_geometric_2l_constrained_
{

// -------------------------------------------------------------------------
// Constructor Implementation:
//   - Calls the base (controller_base) constructor and passes
//     both logger and trajectory.
// -------------------------------------------------------------------------
mrac_geometric_2l_constrained::mrac_geometric_2l_constrained(_acsl_::_logger_::simlog& logger, ::_acsl_::_trajectory_::trajectorybase& trajectory)
                              : ::_acsl_::_control_::controller_base(logger, trajectory)
{
    // Initial Conditions
    init();
}

// -------------------------------------------------------------------------
// read_params Implementation:
// - Takes the hardcoded path for the gains and parameters and reads it in
// -------------------------------------------------------------------------
void mrac_geometric_2l_constrained::read_params(const std::string& jsonFile)
{
    // Implementation here
    std::ifstream file(jsonFile);
    nlohmann::json j;
    file >> j;

    // Controller matrices ----------------------------------------------------------------------------------------------
    // Translational parameters
    cip.Kp_refmod_tran = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["TRANSLATIONAL"]["KP_refmod_translational"], 3, 3);
	cip.Ki_refmod_tran = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["TRANSLATIONAL"]["KI_refmod_translational"], 3, 3);
	cip.Kd_refmod_tran = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["TRANSLATIONAL"]["KD_refmod_translational"], 3, 3);
    cip.Kp_tran = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["TRANSLATIONAL"]["KP_translational"], 3, 3);
    cip.Ki_tran = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["TRANSLATIONAL"]["KI_translational"], 3, 3);
    cip.Kd_tran = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["TRANSLATIONAL"]["KD_translational"], 3, 3);
    cip.Gamma_x_tran = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["TRANSLATIONAL"]["Gamma_x_translational"], 6, 6);
	cip.Gamma_r_tran = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["TRANSLATIONAL"]["Gamma_r_translational"], 3, 3);
	cip.Gamma_Theta_tran = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["TRANSLATIONAL"]["Gamma_Theta_translational"], 6, 6);
	cip.Q_tran = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["TRANSLATIONAL"]["Q_translational"], 6, 6);

    // Two-layer MRAC parameters
    cip.Kp_aux_tran = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["TRANSLATIONAL"]["KP_aux_translational"], 3, 3);
    cip.Kd_aux_tran = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["TRANSLATIONAL"]["KD_aux_translational"], 3, 3);
    cip.Gamma_g_tran = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["TRANSLATIONAL"]["Gamma_g_translational"], 6, 6);

    // Rotational parameters
    cip.Kp_omega_ref = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["ROTATIONAL"]["KP_omega_ref"], 3, 3);
	cip.Ki_omega_ref = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["ROTATIONAL"]["KI_omega_ref"], 3, 3);
    cip.Kp_att = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["ROTATIONAL"]["KP_rotational"], 3, 3);
    cip.Kd_att = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["ROTATIONAL"]["KD_rotational"], 3, 3);
    cip.Ka_att = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["ROTATIONAL"]["Ka_rotational"], 3, 1);
    cip.Gamma_x_rot = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["ROTATIONAL"]["Gamma_x_rotational"], 3, 3);
	cip.Gamma_r_rot = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["ROTATIONAL"]["Gamma_r_rotational"], 3, 3);
	cip.Gamma_Theta_rot = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["ROTATIONAL"]["Gamma_Theta_rotational"], 6, 6);
	cip.Q_rot = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["ROTATIONAL"]["Q_rotational"], 3, 3);

    // Differentiator matrices
    cip.A_filter_mu = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["FILTERS"]["A_filter_mu"], 2, 2);
    cip.B_filter_mu = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["FILTERS"]["B_filter_mu"], 2, 1);
    cip.C_filter_mu = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["FILTERS"]["C_filter_mu"], 1, 2);
    cip.A_filter_omega_d = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["FILTERS"]["A_filter_omega_d"], 2, 2);
    cip.B_filter_omega_d = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["FILTERS"]["B_filter_omega_d"], 2, 1);
    cip.C_filter_omega_d = ::_shared_::_deserialize_::jsonToScaledMatrixXd(j["FILTERS"]["C_filter_omega_d"], 1, 2);

    // Robustification Parameters
    cip.dead_zone_delta_rotational = j["ROBUSTIFICATION"]["dead_zone_delta_rotational"];
	cip.dead_zone_e0_rotational = j["ROBUSTIFICATION"]["dead_zone_e0_rotational"];
    cip.sigma_x_rotational = j["ROBUSTIFICATION"]["sigma_x_rotational"];
	cip.sigma_r_rotational = j["ROBUSTIFICATION"]["sigma_r_rotational"];
	cip.sigma_Theta_rotational = j["ROBUSTIFICATION"]["sigma_Theta_rotational"];
    cip.projection_x_max_x_rotational = j["ROBUSTIFICATION"]["projection_x_max_x_rotational"];
	cip.projection_epsilon_x_rotational = j["ROBUSTIFICATION"]["projection_epsilon_x_rotational"];
    cip.projection_x_max_r_rotational = j["ROBUSTIFICATION"]["projection_x_max_r_rotational"];
	cip.projection_epsilon_r_rotational = j["ROBUSTIFICATION"]["projection_epsilon_r_rotational"];
    cip.projection_x_max_Theta_rotational = j["ROBUSTIFICATION"]["projection_x_max_Theta_rotational"];
	cip.projection_epsilon_Theta_rotational = j["ROBUSTIFICATION"]["projection_epsilon_Theta_rotational"];

    // Constraint Parameters
    // Tracking error bounds on e = x - x_ref, not on x - user trajectory (7.144), (7.166):
    // NED position [m], NED velocity [m/s]
    if (!j["CONSTRAINTS"]["tracking_error_bounds"].is_array() || j["CONSTRAINTS"]["tracking_error_bounds"].size() != 6) {
        _message_::SIMULATOR_ERROR("[SIMCTL]: CONSTRAINED 2L MRAC: tracking_error_bounds MUST CONTAIN SIX ENTRIES");
    }
    for (int i = 0; i < 6; ++i) {
        constraint_config.error_bounds(i) = j["CONSTRAINTS"]["tracking_error_bounds"][i].get<double>();
    }
    constraint_config.transient_fraction = j["CONSTRAINTS"]["transient_fraction"].get<double>();
    constraint_config.minimum_barrier = j["CONSTRAINTS"]["minimum_barrier"].get<double>();
    constraint_config.projection_shell = j["CONSTRAINTS"]["projection_shell"].get<double>();
    constraint_config.gain_radii = j["CONSTRAINTS"]["joint_projection_block_radii"].get<std::array<double, 4>>();
}

// Implementing virutal functions from controller_base
void mrac_geometric_2l_constrained::init(){
    // Reading in the parameters
    read_params("../chrono-assets/parameters/quadm/MRAC_GEOMETRIC_2L_CONSTRAINED/gains_MRAC_GEOMETRIC_2L_CONSTRAINED.json");

    // Set the inital conditions
    y.fill(0.0);
    dy.fill(0.0);

    // Setup the logging
    InitiateLogging();
    ConfigureHeaders();

    /// Translational - Initialize matrices
	// Initialize to zero the 6x6 matrix and set the top-right 3x3 block as follows
	::_shared_::_initiate_::initMat(cip.A_tran);
	cip.A_tran.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();

	// Initialize to zero the 6x3 matrix and set the bottom 3x3 block as follows
	::_shared_::_initiate_::initMat(cip.B_tran);
	cip.B_tran.block<3, 3>(3, 0) = Eigen::Matrix3d::Identity();

	// Initialize to zero the 6x6 matrix
	::_shared_::_initiate_::initMat(cip.A_ref_tran);
	// Set the top-right 3x3 block as follows
	cip.A_ref_tran.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
	// Set the bottom-left 3x3 block as follows
	cip.A_ref_tran.block<3, 3>(3, 0) = -cip.Kp_refmod_tran;
	// Set the bottom-right 3x3 block as follows
	cip.A_ref_tran.block<3, 3>(3, 3) = -cip.Kd_refmod_tran;

	// Initialize to zero the 6x3 matrix and set the bottom 3x3 block as follows
	::_shared_::_initiate_::initMat(cip.B_ref_tran);
	cip.B_ref_tran.block<3, 3>(3, 0) = (1.0 / MASS) * Eigen::Matrix3d::Identity();

	// Book (7.68): auxiliary (transient) error model  e_aux_dot = A_aux * e_aux,  A_aux = [0 I; -Kp_aux -Kd_aux]
	::_shared_::_initiate_::initMat(cip.A_aux_tran);
	cip.A_aux_tran.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
	cip.A_aux_tran.block<3, 3>(3, 0) = -cip.Kp_aux_tran;
	cip.A_aux_tran.block<3, 3>(3, 3) = -cip.Kd_aux_tran;

	// Book (7.71): this check concerns the faster transient-rate interval (7.72).
	//   Re(lambda_max(A_aux)) < Re(lambda_min(A_ref))
	const double re_lambda_max_aux = cip.A_aux_tran.eigenvalues().real().maxCoeff();
	const double re_lambda_min_ref = cip.A_ref_tran.eigenvalues().real().minCoeff();
	if (re_lambda_max_aux >= re_lambda_min_ref) {
		_message_::SIMULATOR_WARNING("[SIMCTL]: MRAC GEOMETRIC 2L - A_aux_tran is NOT faster than A_ref_tran "
		                             "(Re(lambda_max(A_aux)) = " + std::to_string(re_lambda_max_aux) +
		                             " >= Re(lambda_min(A_ref)) = " + std::to_string(re_lambda_min_ref) + ")");
	}

	// Solve the continuous Lyapunov equation to compute P_translational
	// Book (7.79): P solves A_aux^T P + P A_aux = -Q
	cip.P_tran = ::_lyapunov_solver_::RealContinuousLyapunovEquation(cip.A_aux_tran, cip.Q_tran);

    /// Rotational - Initialize matrices
	// Intialize to zero the 3x3 matrix
	::_shared_::_initiate_::initMat(cip.A_rot);

	// Initlize to identity the 3x3 matrix
	cip.B_rot = Eigen::Matrix3d::Identity();

	// Set the 3x3 matrix as follows
	cip.A_ref_rot << -cip.Kp_omega_ref;

	// Set the 3x3 matrix as follows
	cip.B_ref_rot = Eigen::Matrix3d::Identity();

	// Solve the continuous Lyapunov eequation to compute P_rotational
	cip.P_rot = ::_lyapunov_solver_::RealContinuousLyapunovEquation(cip.A_ref_rot, cip.Q_rot);

    // Constrained two-layer MRAC: stack the outer loop adaptive gains Gamma = diag(Gamma_x, Gamma_r, Gamma_Theta, Gamma_g)
    // for the stacked gains [K_hat_x; K_hat_r; Theta_hat; K_hat_g] (7.82g)
    ::_shared_::_constrained_two_layer_mrac_::Mat21 Gamma = ::_shared_::_constrained_two_layer_mrac_::Mat21::Zero();
    Gamma.block<6, 6>(0, 0) = cip.Gamma_x_tran;
    Gamma.block<3, 3>(6, 6) = cip.Gamma_r_tran;
    Gamma.block<6, 6>(9, 9) = cip.Gamma_Theta_tran;
    Gamma.block<6, 6>(15, 15) = cip.Gamma_g_tran;

    // Configure the outer loop law: checks A_aux, P_tran, Q_tran and Gamma, and builds the constraint ellipsoids.
    // P_tran is solved with A_aux (7.79), not A_ref. M = P / rho_eps^2 gives (7.171), and the geometry of the
    // constraint set is checked at start up (7.166).
    outer_law.configure(cip.A_aux_tran, cip.P_tran, cip.Q_tran, Gamma, constraint_config);

    // Initial values of the two-layer and constraint members
    cim.e_aux_tran_initialized = false;
    cim.constraint_fault = 0;
    cim.dead_zone_value_translational = 1.;
    cim.constraint_h = 1.;
    cim.constraint_V = 0.;
    cim.constraint_box_ratio = 0.;
    cim.constraint_gain_level = 0.;
    cim.constraint_projection.setZero();
}

// Update function for the controller
void mrac_geometric_2l_constrained::update(double time,
                            double x,
                            double y,
                            double z,
                            double vx,
                            double vy,
                            double vz,
                            double q0,
                            double q1,
                            double q2,
                            double q3,
                            double roll,
                            double pitch,
                            double yaw,
                            double w_x,
                            double w_y,
                            double w_z)
{
    // 1. Assign all the states ----------------------------------------------------
    cim.t = time;

    // Assign the Translational States
    cim.x_tran_pos << x,y,z;
    cim.x_tran_vel << vx, vy, vz;
    cim.x_tran << cim.x_tran_pos,
                  cim.x_tran_vel;

    // Assign the quaternions and ensure it is normalized
    // q0 = w, q1 = x, q2 = y, q3 = z
    cim.q = Eigen::Quaterniond(q0, q1, q2, q3).normalized();

    // Assign the rotation matrices
    cim.Rji = cim.q.toRotationMatrix(); // rotation from the body to the inertial frame
    cim.Rij = cim.Rji.transpose();      // rotation from the inertial to the body frame

    // Asign the angular velocity
    cim.omega << w_x, w_y, w_z;

    // 2. Get the reference trajectory ---------------------------------------------
    m_traj.UpdateModule(time);
    cim.r_user = m_traj.GetPosition();
    cim.r_dot_user = m_traj.GetVelocity();
    cim.r_ddot_user = m_traj.GetAcceleration();
    cim.psi_user = m_traj.GetEulerAngle()(2);
    cim.psi_user_unwrapped = ::_shared_::_compute_::unwrapPsiSimple(cim.psi_user, this->psiState);
    cim.psi_dot_user = m_traj.GetEulerRate()(2);

    // 3. Capture the time before the execution of the controller ------------------
    cim.alg_start_time = std::chrono::high_resolution_clock::now();

    // 4. Assign the values from the integrator ------------------------------------
    assign_from_rk4();
}

// Function to assign elements from the rk4 integrator
void mrac_geometric_2l_constrained::assign_from_rk4()
{
    int index = 0;

    //------------ assign after integration  ------------//
    ::_shared_::_deserialize_::assignElementsToMembers(csm.state_mu_x_filter, y, index);
    ::_shared_::_deserialize_::assignElementsToMembers(csm.state_mu_y_filter, y, index);
    ::_shared_::_deserialize_::assignElementsToMembers(csm.state_mu_z_filter, y, index);
    ::_shared_::_deserialize_::assignElementsToMembers(csm.state_omega_x_d_filter, y, index);
    ::_shared_::_deserialize_::assignElementsToMembers(csm.state_omega_y_d_filter, y, index);
    ::_shared_::_deserialize_::assignElementsToMembers(csm.state_omega_z_d_filter, y, index);

    ::_shared_::_deserialize_::assignElementsToMembers(csm.e_tran_pos_I, y, index);
    ::_shared_::_deserialize_::assignElementsToMembers(csm.e_tran_pos_ref_I, y, index);
    ::_shared_::_deserialize_::assignElementsToMembers(csm.x_tran_ref, y, index);
    ::_shared_::_deserialize_::assignElementsToMembers(csm.K_hat_x_tran, y, index);
	::_shared_::_deserialize_::assignElementsToMembers(csm.K_hat_r_tran, y, index);
	::_shared_::_deserialize_::assignElementsToMembers(csm.Theta_hat_tran, y, index);

    ::_shared_::_deserialize_::assignElementsToMembers(csm.e_omega_ref_I, y, index);
    ::_shared_::_deserialize_::assignElementsToMembers(csm.omega_ref, y, index);
	::_shared_::_deserialize_::assignElementsToMembers(csm.K_hat_x_rot, y, index);
	::_shared_::_deserialize_::assignElementsToMembers(csm.K_hat_r_rot, y, index);
	::_shared_::_deserialize_::assignElementsToMembers(csm.Theta_hat_rot, y, index);

    // Two-layer MRAC states
    cim.e_aux_tran_rk4_index = index;
    ::_shared_::_deserialize_::assignElementsToMembers(csm.e_aux_tran, y, index);
    ::_shared_::_deserialize_::assignElementsToMembers(csm.K_hat_g_tran, y, index);
}

// Model function for integration
void mrac_geometric_2l_constrained::model(const _control_::rk4_array<double, NSI> &y, _control_::rk4_array<double, NSI> &dy, double t)
{
    int index = 0;

    //------------ Fill up the dy for integration  ------------//
    ::_shared_::_serialize_::assignElementsToDxdt(cim.internal_state_mu_x_filter, dy, index);
    ::_shared_::_serialize_::assignElementsToDxdt(cim.internal_state_mu_y_filter, dy, index);
    ::_shared_::_serialize_::assignElementsToDxdt(cim.internal_state_mu_z_filter, dy, index);
    ::_shared_::_serialize_::assignElementsToDxdt(cim.internal_state_omega_x_d_filter, dy, index);
    ::_shared_::_serialize_::assignElementsToDxdt(cim.internal_state_omega_y_d_filter, dy, index);
    ::_shared_::_serialize_::assignElementsToDxdt(cim.internal_state_omega_z_d_filter, dy, index);

    ::_shared_::_serialize_::assignElementsToDxdt(cim.e_tran_pos, dy, index);
    ::_shared_::_serialize_::assignElementsToDxdt(cim.e_tran_pos_ref, dy, index);
    ::_shared_::_serialize_::assignElementsToDxdt(cim.x_tran_ref_dot, dy, index);
    ::_shared_::_serialize_::assignElementsToDxdt(cim.K_hat_x_tran_dot, dy, index);
	::_shared_::_serialize_::assignElementsToDxdt(cim.K_hat_r_tran_dot, dy, index);
	::_shared_::_serialize_::assignElementsToDxdt(cim.Theta_hat_tran_dot, dy, index);

    ::_shared_::_serialize_::assignElementsToDxdt(cim.e_omega_ref, dy, index);
    ::_shared_::_serialize_::assignElementsToDxdt(cim.omega_ref_dot, dy, index);
    ::_shared_::_serialize_::assignElementsToDxdt(cim.K_hat_x_rot_dot, dy, index);
	::_shared_::_serialize_::assignElementsToDxdt(cim.K_hat_r_rot_dot, dy, index);
	::_shared_::_serialize_::assignElementsToDxdt(cim.Theta_hat_rot_dot, dy, index);

    // Two-layer MRAC states
    ::_shared_::_serialize_::assignElementsToDxdt(cim.e_aux_tran_dot, dy, index);
    ::_shared_::_serialize_::assignElementsToDxdt(cim.K_hat_g_tran_dot, dy, index);
}


// Function to compute the outerloop control in I
void mrac_geometric_2l_constrained::compute_translational_control_in_I()
{
    // Compute the error in the states
    cim.e_tran_pos << cim.x_tran_pos - csm.x_tran_ref.head<3>();
    cim.e_tran_vel << cim.x_tran_vel - csm.x_tran_ref.tail<3>();
    cim.e_tran << cim.e_tran_pos,
                  cim.e_tran_vel;

    // Compute the translational position error between the reference model and the user defined trajectory
    cim.e_tran_pos_ref << csm.x_tran_ref.head<3>() - cim.r_user;

    // Compute the refernce command input [reference model - user_defined_trajectory]
    cim.r_cmd_tran << MASS * ( - cip.Ki_refmod_tran * csm.e_tran_pos_ref_I      // Integral term
                               + cip.Kp_refmod_tran * cim.r_user                // Proportional term
                               + cip.Kd_refmod_tran * cim.r_dot_user            // Derivative term
                               + cim.r_ddot_user );                             // Feedforward term

    // Reference model
    cim.x_tran_ref_dot << cip.A_ref_tran * csm.x_tran_ref
                        + cip.B_ref_tran * cim.r_cmd_tran;

    // Compute the baseline control input
    cim.mu_tran_baseline << MASS*( - cip.Kp_tran * cim.e_tran_pos               // Proportional term
                                   - cip.Kd_tran * cim.e_tran_vel               // Derivative term
                                   - cip.Ki_tran * csm.e_tran_pos_I             // Integral term
                                   + cim.x_tran_ref_dot.tail<3>() )             // Feedforward term
                                   - MASS * G * e3_basis;                       // Weight Dynamic inversion term

    // Outer loop regressor (aerodynamic drag term)
    // Compute velocity in body frame J: v_J = R_ij * v_I
    Eigen::Matrix<double, 3, 1> v_J = cim.Rij * cim.x_tran_vel;
    double v_J_norm = v_J.norm();
    cim.outer_loop_regressor << -0.5 * v_J * v_J_norm;

    // Compute the augmented regressor vector
    cim.augmented_outer_loop_regressor << cim.mu_tran_baseline,
										  cim.outer_loop_regressor;

    // Two-layer MRAC: auxiliary (transient) error model -------------------------------------------
    // e_aux is e_ref,tran in (7.68). Initial condition e_aux(t0) = e(t0), hence eps(t0) = 0 (7.78). Also written into
    // the integrator state vector. This is done only once, never every cycle.
    if (!cim.e_aux_tran_initialized) {
        outer_law.start(cim.e_tran);    // Checks the initial error against the transient budget (7.166)
        csm.e_aux_tran = cim.e_tran;
        for (int i = 0; i < 6; ++i) {
            y[cim.e_aux_tran_rk4_index + i] = cim.e_tran(i);
        }
        cim.e_aux_tran_initialized = true;
    }

    // Constrained two-layer MRAC: stack the outer loop adaptive gains [K_hat_x; K_hat_r; Theta_hat; K_hat_g] with the
    // regressor [x; r; -Phi; e] (7.82b,c,g). The minus sign on Phi matches the -Theta_hat^T * Phi convention.
    ::_shared_::_constrained_two_layer_mrac_::Gains gains;
    gains << csm.K_hat_x_tran, csm.K_hat_r_tran, csm.Theta_hat_tran, csm.K_hat_g_tran;

    // Evaluate the outer loop law: eps = e - e_aux, the barrier h, the numerical guards and the projected adaptive
    // law (7.270)
    const auto evaluated = outer_law.evaluate(cim.e_tran,
                                              csm.e_aux_tran,
                                              cim.x_tran,
                                              cim.r_cmd_tran,
                                              cim.augmented_outer_loop_regressor,
                                              gains,
                                              control_dt);

    // Two-layer error and constraint outputs
    cim.eps_tran = evaluated.epsilon;                               // eps = e - e_aux (7.78), not the user tracking error e
    cim.constraint_h = evaluated.h;                                 // Barrier h = 1 - eps^T M eps (7.164), (7.165)
    cim.constraint_V = evaluated.V;                                 // Barrier Lyapunov function (7.169), 0 on a fault
    cim.constraint_box_ratio = evaluated.box_ratio;                 // Largest |e_i| / bound_i
    cim.constraint_gain_level = evaluated.gain_level;               // Largest k^T D k over the gain columns
    cim.constraint_fault = static_cast<int>(evaluated.fault);       // Latched fault code
    for (int j = 0; j < 3; ++j) {
        cim.constraint_projection(j) = evaluated.projected[j];      // Projection activation per gain column
    }

    // Adaptive laws - projected constrained law (7.270), using P_tilde = P / h^2 (7.168). No dead-zone or
    // e-modification in the outer loop. The inner loop adaptive laws are unchanged.
    cim.K_hat_x_tran_dot = evaluated.rate.topRows<6>();
    cim.K_hat_r_tran_dot = evaluated.rate.middleRows<3>(6);
    cim.Theta_hat_tran_dot = evaluated.rate.middleRows<6>(9);
    cim.K_hat_g_tran_dot = evaluated.rate.bottomRows<6>();

    // There is no translational dead-zone in this controller: 1 while the outer loop adapts, 0 after a fault
    cim.dead_zone_value_translational = (cim.constraint_fault == 0) ? 1. : 0.;

    // The projection acts on whole gain columns, so the projection flags are true if any column was projected
    const bool projected = evaluated.projected[0] || evaluated.projected[1] || evaluated.projected[2];
    cim.proj_op_activated_K_hat_x_translational = projected;
    cim.proj_op_activated_K_hat_r_translational = projected;
    cim.proj_op_activated_Theta_hat_translational = projected;
    cim.proj_op_activated_K_hat_g_translational = projected;

    if (cim.constraint_fault != 0) {
        // A fault is latched: stop adapting and freeze the auxiliary model. The outer loop uses only the
        // baseline control input. This fallback is outside Theorem 7.14, so the constraints are no longer
        // guaranteed after this point.
        cim.e_aux_tran_dot.setZero();
        cim.mu_tran_two_layer.setZero();
        cim.mu_tran_adaptive.setZero();
        cim.mu_tran_I = cim.mu_tran_baseline;
        if (!cim.mu_tran_I.allFinite()) {
            _message_::SIMULATOR_ERROR("[SIMCTL]: CONSTRAINED 2L MRAC: NONFINITE BASELINE CONTROL INPUT AFTER A CONSTRAINT FAULT");
        }
    }
    else {
        // Auxiliary error model derivative (7.68). The trapezoidal step of advance_transient() is written as a
        // derivative, (e_aux(k+1) - e_aux(k)) / dt, so that the RK4 reproduces that step and keeps the transient
        // budget (7.166). This is a numerical implementation choice, not a book equation.
        cim.e_aux_tran_dot = (outer_law.advance_transient(csm.e_aux_tran, control_dt) - csm.e_aux_tran) / control_dt;

        // Two-layer MRAC: tracking error feedback term K_hat_g^T e (7.76), (7.80). Uses e, not eps.
        cim.mu_tran_two_layer << csm.K_hat_g_tran.transpose() * cim.e_tran;

        // Adaptive control law
        cim.mu_tran_adaptive << csm.K_hat_x_tran.transpose() * cim.x_tran
                              + csm.K_hat_r_tran.transpose() * cim.r_cmd_tran
                              - csm.Theta_hat_tran.transpose() * cim.augmented_outer_loop_regressor
                              + cim.mu_tran_two_layer;

        // Compute with the dynamic inversion without aerodynamics
        cim.mu_tran_I << cim.mu_tran_baseline + cim.mu_tran_adaptive;
    }
}

// Function to compute the outerloop translational control rate in I using the differentiator
void mrac_geometric_2l_constrained::compute_translational_control_rate()
{
    // Compute the internal state for rate of change of mu
    cim.internal_state_mu_x_filter << cip.A_filter_mu * csm.state_mu_x_filter
                                    + cip.B_filter_mu * cim.mu_tran_I(0);

    cim.internal_state_mu_y_filter << cip.A_filter_mu * csm.state_mu_y_filter
                                    + cip.B_filter_mu * cim.mu_tran_I(1);

    cim.internal_state_mu_z_filter << cip.A_filter_mu * csm.state_mu_z_filter
                                    + cip.B_filter_mu * cim.mu_tran_I(2);

    // Compute the rate of change of the translational virtual control input
    cim.mu_tran_I_dot(0) = cip.C_filter_mu * csm.state_mu_x_filter;
    cim.mu_tran_I_dot(1) = cip.C_filter_mu * csm.state_mu_y_filter;
    cim.mu_tran_I_dot(2) = cip.C_filter_mu * csm.state_mu_z_filter;
}

// Compute the orientation commands and the desired total thrust
void mrac_geometric_2l_constrained::compute_u1_R_d()
{
	// Compute the desired total thrust
    cim.u(0) = cim.mu_tran_I.norm();

    // Compute the desired body frame z axis
    cim.b3d = -cim.mu_tran_I / cim.u(0);

    // Compute the desired "heading" vector
    cim.c1 << std::cos(cim.psi_user),
              std::sin(cim.psi_user),
               0.0;

    // Construct an orthonormal triad
    cim.n_hat = cim.b3d.cross(cim.c1);
    cim.sigma = cim.n_hat.norm();
    cim.b2d =  cim.n_hat / cim.sigma;

    cim.b1d = cim.b2d.cross(cim.b3d);

    // Construct the desired rotation matrix
    cim.R_d.col(0) = cim.b1d;
    cim.R_d.col(1) = cim.b2d;
    cim.R_d.col(2) = cim.b3d;

    // Compute R_d_dot
    Eigen::Matrix3d I = Eigen::Matrix3d::Identity();

    // compute b3d_dot
    cim.b3d_dot = -1.0 * (1/cim.mu_tran_I.norm()) * (I - cim.b3d * cim.b3d.transpose()) * cim.mu_tran_I_dot;

    // compute b2d_dot
    cim.c1_dot << -1.0 * cim.psi_dot_user * std::sin(cim.psi_user),
                   cim.psi_dot_user * std::cos(cim.psi_user),
                   0.0;

    cim.n_hat_dot = cim.b3d_dot.cross(cim.c1) + cim.b3d.cross(cim.c1_dot);

    cim.b2d_dot = (1/cim.sigma) * (I - cim.b2d * cim.b2d.transpose()) * cim.n_hat_dot;

    // compute b1d_dot
    cim.b1d_dot = cim.b2d_dot.cross(cim.b3d) + cim.b2d.cross(cim.b3d_dot);

    // assign to R_d_dot
    cim.R_d_dot.col(0) = cim.b1d_dot;
    cim.R_d_dot.col(1) = cim.b2d_dot;
    cim.R_d_dot.col(2) = cim.b3d_dot;

    Eigen::Matrix3d omega_d_K_skew;
    omega_d_K_skew = cim.R_d.transpose() * cim.R_d_dot;

    // build the desired angular velocity in the desired frame R_d from the skew symmetric matric omega_d_K_skew
    // omega_d_K_skew = [   0 -wd3  wd2]
    //                  [ wd3    0 -wd1]
    //                  [-wd2  wd1    0]
    cim.omega_d_in_K(0) = omega_d_K_skew(2, 1);
    cim.omega_d_in_K(1) = omega_d_K_skew(0, 2);
    cim.omega_d_in_K(2) = omega_d_K_skew(1, 0);

    // transform the desired angular velocity in the desired frame R_d to the current body frame J
    cim.omega_d = cim.Rji.transpose() * cim.R_d * cim.omega_d_in_K;

    // Compute the internal state for angular acceleration
    cim.internal_state_omega_x_d_filter << cip.A_filter_omega_d * csm.state_omega_x_d_filter
                                         + cip.B_filter_omega_d * cim.omega_d(0);

    cim.internal_state_omega_y_d_filter << cip.A_filter_omega_d * csm.state_omega_y_d_filter
                                         + cip.B_filter_omega_d * cim.omega_d(1);

    cim.internal_state_omega_z_d_filter << cip.A_filter_omega_d * csm.state_omega_z_d_filter
                                         + cip.B_filter_omega_d * cim.omega_d(2);

    // Compute the desired angular acceleration
    Eigen::Matrix<double, 3, 1> omega_dot_d_J;
    omega_dot_d_J(0) = cip.C_filter_omega_d * csm.state_omega_x_d_filter;
    omega_dot_d_J(1) = cip.C_filter_omega_d * csm.state_omega_y_d_filter;
    omega_dot_d_J(2) = cip.C_filter_omega_d * csm.state_omega_z_d_filter;

    cim.alpha_d = omega_dot_d_J + cim.omega.cross(cim.omega_d);
}

// Compute the rotational control
void mrac_geometric_2l_constrained::compute_rotational_control()
{
    // Compute the error in the attitude
    Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
    Eigen::Matrix<double, 3, 1> e1 = I.col(0);
    Eigen::Matrix<double, 3, 1> e2 = I.col(1);
    Eigen::Matrix<double, 3, 1> e3 = I.col(2);
    Eigen::Vector3d a1e1 = cip.Ka_att(0) * e1;
    Eigen::Vector3d a2e2 = cip.Ka_att(1) * e2;
    Eigen::Vector3d a3e3 = cip.Ka_att(2) * e3;
    Eigen::Vector3d r1 = cim.R_d.transpose() * cim.Rji * e1;
    Eigen::Vector3d r2 = cim.R_d.transpose() * cim.Rji * e2;
    Eigen::Vector3d r3 = cim.R_d.transpose() * cim.Rji * e3;

    cim.Xi_e = a1e1.cross(r1) + a2e2.cross(r2) + a3e3.cross(r3);

    // Compute the error in the angular velocities
    cim.omega_e << cim.omega - csm.omega_ref;

    // Compute the error between the angular velocity reference model and the desired angular velocity
    cim.e_omega_ref << csm.omega_ref - cim.omega_d;

    // Compute the command angular velocity
    cim.omega_cmd << cip.Kp_omega_ref * cim.omega_d - cip.Ki_omega_ref * csm.e_omega_ref_I + cim.alpha_d;

    // Compute the derivative of the refernce angular velocity
    cim.omega_ref_dot << cip.A_ref_rot * csm.omega_ref + cip.B_ref_rot * cim.omega_cmd;

    // Cache the feedforward term
    Eigen::Vector3d fft;
    fft = inertia_matrix_q * ( cim.omega.cross(inertia_matrix_q * cim.omega) - cim.alpha_d );

    // Compute the baseline control input
    cim.tau_rot_baseline << inertia_matrix_q * ( - cip.Kp_att * cim.Xi_e        // Proportional term
                                                 - cip.Kd_att * cim.omega_e)    // Derivative term
                                                 + fft;                         // Feedforward term

    // Inner loop regressor
    cim.inner_loop_regressor << cim.omega(1) * cim.omega(2),
                                cim.omega(0) * cim.omega(2),
                                cim.omega(0) * cim.omega(1);

    // Compute the augmented regressor vector
    cim.augmented_inner_loop_regressor << cim.tau_rot_baseline, cim.inner_loop_regressor;

    // Cache the transpose of the tracking error * P * B
    Eigen::Matrix<double, 1, 3> e_transpose_p_b = cim.omega_e.transpose() * cip.P_rot * cip.B_rot;

    // Computing the scalar value output from the dead-zone modification modulation function
	cim.dead_zone_value_rotational = ::_shared_::_deadzone_operator_::deadZoneModulationFunction(cim.omega_e.transpose(),
																								 cip.dead_zone_delta_rotational,
																								 cip.dead_zone_e0_rotational);

	// Adaptive laws
	cim.K_hat_x_rot_dot = ::_shared_::_adaptive_laws_::AdaptiveLawDeadZoneEMod(-cip.Gamma_x_rot,
																				cim.dead_zone_value_rotational,
																				cim.omega,
																				e_transpose_p_b,
																				cip.sigma_x_rotational,
																				csm.K_hat_x_rot);

	cim.K_hat_r_rot_dot = ::_shared_::_adaptive_laws_::AdaptiveLawDeadZoneEMod(-cip.Gamma_r_rot,
																				cim.dead_zone_value_rotational,
																				cim.omega_cmd,
																				e_transpose_p_b,
																				cip.sigma_r_rotational,
																				csm.K_hat_r_rot);

	cim.Theta_hat_rot_dot = ::_shared_::_adaptive_laws_::AdaptiveLawDeadZoneEMod(cip.Gamma_Theta_rot,
																				  cim.dead_zone_value_rotational,
																				  cim.augmented_inner_loop_regressor,
																				  e_transpose_p_b,
																				  cip.sigma_Theta_rotational,
																				  csm.Theta_hat_rot);

    // Projection operator - Ball
    // Projection operator K_hat_x
    ::_shared_::_projection_operator_::MatrixProjectionOutput<decltype(csm.K_hat_x_rot)> proj_op_output_K_hat_x_rotational =
        ::_shared_::_projection_operator_::_ball_::projectionMatrix(csm.K_hat_x_rot,
                                                                    cim.K_hat_x_rot_dot,
                                                                    cip.projection_x_max_x_rotational,
                                                                    cip.projection_epsilon_x_rotational);

    cim.K_hat_x_rot_dot = proj_op_output_K_hat_x_rotational.projected_matrix;
    cim.proj_op_activated_K_hat_x_rotational = proj_op_output_K_hat_x_rotational.projection_operator_activated;

    // Projection operator K_hat_r
    ::_shared_::_projection_operator_::MatrixProjectionOutput<decltype(csm.K_hat_r_rot)> proj_op_output_K_hat_r_rotational =
        ::_shared_::_projection_operator_::_ball_::projectionMatrix(csm.K_hat_r_rot,
                                                                    cim.K_hat_r_rot_dot,
                                                                    cip.projection_x_max_r_rotational,
                                                                    cip.projection_epsilon_r_rotational);

    cim.K_hat_r_rot_dot = proj_op_output_K_hat_r_rotational.projected_matrix;
    cim.proj_op_activated_K_hat_r_rotational = proj_op_output_K_hat_r_rotational.projection_operator_activated;

    // Projection operator Theta_hat
    ::_shared_::_projection_operator_::MatrixProjectionOutput<decltype(csm.Theta_hat_rot)> proj_op_output_Theta_hat_rotational =
        ::_shared_::_projection_operator_::_ball_::projectionMatrix(csm.Theta_hat_rot,
                                                                    cim.Theta_hat_rot_dot,
                                                                    cip.projection_x_max_Theta_rotational,
                                                                    cip.projection_epsilon_Theta_rotational);

    cim.Theta_hat_rot_dot = proj_op_output_Theta_hat_rotational.projected_matrix;
    cim.proj_op_activated_Theta_hat_rotational = proj_op_output_Theta_hat_rotational.projection_operator_activated;

    // Adaptive control law
	cim.tau_rot_adaptive << csm.K_hat_x_rot.transpose() * cim.omega
						  + csm.K_hat_r_rot.transpose() * cim.omega_cmd
						  - csm.Theta_hat_rot.transpose() * cim.augmented_inner_loop_regressor;

	// Total rotational control input
	cim.tau_rot << cim.tau_rot_baseline + cim.tau_rot_adaptive;

    // Assing the control inputs
    cim.u(1) = cim.tau_rot(0);
    cim.u(2) = cim.tau_rot(1);
    cim.u(3) = cim.tau_rot(2);

    // Pass [thrust; mx; my; mz] to the rigid-body debug path (debug.treat_as_rigid_body)
    com_u = cim.u;
}

// Function to compute the normalized thrusts
void mrac_geometric_2l_constrained::compute_normalized_thrusts()
{
    // Compute the individual thrusts in Newtons
    cim.Thrust << mixer_matrix_quadm * cim.u;

    // Saturate each element of the Thrust vector between MIN_THRUST and MAX_THRUST
    cim.Sat_Thrust = (cim.Thrust.cwiseMin(MAX_THRUST).cwiseMax(MIN_THRUST));

    // Compute the final control inputs
    control_input(0) = ::_shared_::_compute_::evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(0));
    control_input(1) = ::_shared_::_compute_::evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(1));
    control_input(2) = ::_shared_::_compute_::evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(2));
    control_input(3) = ::_shared_::_compute_::evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(3));
}

// Function that is called in sim-bridge.cpp
void mrac_geometric_2l_constrained::run(const double time_step_rk4_) {

    // Store the controller time step, used by the outer loop law
    control_dt = time_step_rk4_;

    // Process the dynamics --------------------------------------------------------
    // 1. Compute the aerodynamics

    // 2. Compute the translational control input
    compute_translational_control_in_I();

    // 3. Compute the rate of change of the translational control input
    compute_translational_control_rate();

    // 4. Compute the thrust needed and the desired rotaion matrix
    compute_u1_R_d();

    // 5. Compute the rotational control input
    compute_rotational_control();

    // 6. Compute the normalized thrust - Final Step
    compute_normalized_thrusts();

    // 7. Do the integration
    rk4.do_step(boost::bind(&mrac_geometric_2l_constrained::model, this, bph::_1, bph::_2, bph::_3),
                y, cim.t, time_step_rk4_);

    // Capture the time after the execution of the controller
    cim.alg_end_time = std::chrono::high_resolution_clock::now();

    // Calculate the duration of the execution
    cim.alg_duration = std::chrono::duration_cast<std::chrono::microseconds>(
                            cim.alg_end_time - cim.alg_start_time).count();

    // 8. Log the Data after all the calculataions
    this->LogData();

}

// Function that is called during the constructor.
bool mrac_geometric_2l_constrained::InitiateLogging()
{
    auto status = _logger_::_filesystem_::setupControllerLogging(this->m_logger, "quadm" ,"MRAC_GEOMETRIC_2L_CONSTRAINED");
    return status;
}

// Funciton that setups up the headers for the log file
void mrac_geometric_2l_constrained::ConfigureHeaders()
{

    // Create the oss object
    std::ostringstream oss;

    oss << ", "
        << "Controller Time [s], "
        << "Algorithm Execution Time [us], "
        << "Position x [m], "
        << "Position y [m], "
        << "Position z [m], "
        << "Velocity x [m/s], "
        << "Velocity y [m/s], "
        << "Velocity z [m/s], "
		<< "Reference Position x [m], "
        << "Reference Position y [m], "
        << "Reference Position z [m], "
        << "Reference Velocity x [m/s], "
        << "Reference Velocity y [m/s], "
        << "Reference Velocity z [m/s], "
		<< "Reference Acceleration x [m/s^2], "
        << "Reference Acceleration y [m/s^2], "
        << "Reference Acceleration z [m/s^2], "
        << "User Position x [m], "
        << "User Position y [m], "
        << "User Position z [m], "
        << "User Velocity x [m/s], "
        << "User Velocity y [m/s], "
        << "User Velocity z [m/s], "
        << "User Acceleration x [m/s^2], "
        << "User Acceleration y [m/s^2], "
        << "User Acceleration z [m/s^2], "
		<< "Error in x [m], "
        << "Error in y [m], "
        << "Error in z [m], "
        << "Error in vx [m/s], "
        << "Error in vy [m/s], "
        << "Error in vz [m/s], "
        << "Integral Error in x [m s], "
        << "Integral Error in y [m s], "
        << "Integral Error in z [m s], "
        << "Reference Error in x [m], "
        << "Reference Error in y [m], "
        << "Reference Error in z [m], "
        << "Integral Reference Error in x [m s], "
        << "Integral Reference Error in y [m s], "
        << "Integral Reference Error in z [m s], "
        << "Reference Command in x [-], "
        << "Reference Command in y [-], "
        << "Reference Command in z [-], "
        << "mu_baseline x [N], "
        << "mu_baseline y [N], "
        << "mu_baseline z [N], "
        << "mu_adaptive x [N], "
        << "mu_adaptive y [N], "
        << "mu_adaptive z [N], "
        << "mu_I x [N], "
        << "mu_I y [N], "
        << "mu_I z [N], "
        << "Desired w_x [rad/s], "
        << "Desired w_y [rad/s], "
        << "Desired w_z [rad/s], "
        << "Desired w_x_dot [rad/s^2], "
        << "Desired w_y_dot [rad/s^2], "
        << "Desired w_z_dot [rad/s^2], "
        << "w_x [rad/s], "
        << "w_y [rad/s], "
        << "w_z [rad/s], "
        << "Command w_x [rad/s], "
        << "Command w_y [rad/s], "
        << "Command w_z [rad/s], "
        << "Reference w_x [rad/s], "
        << "Reference w_y [rad/s], "
        << "Reference w_z [rad/s], "
        << "Reference alpha_x [rad/s^2], "
        << "Reference alpha_y [rad/s^2], "
        << "Reference alpha_z [rad/s^2], "
        << "Reference error in w_x [rad/s], "
        << "Reference error in w_y [rad/s], "
        << "Reference error in w_z [rad/s], "
        << "Xi_e x [-], "
        << "Xi_e y [-], "
        << "Xi_e z [-], "
        << "Error in w_x [rad/s], "
        << "Error in w_y [rad/s], "
        << "Error in w_z [rad/s], "
        << "Integral reference error in w_x [rad], "
        << "Integral reference error in w_y [rad], "
        << "Integral reference error in w_z [rad], "
        << "Tau x baseline [Nm], "
        << "Tau y baseline [Nm], "
        << "Tau z baseline [Nm], "
        << "Tau x adaptive [Nm], "
        << "Tau y adaptive [Nm], "
        << "Tau z adaptive [Nm], "
        << "Control input 1 [N], "
        << "Control input 2 [N], "
        << "Control input 3 [N], "
        << "Control input 4 [N], "
        << "Thrust Motor 1 [N], "
        << "Thrust Motor 2 [N], "
        << "Thrust Motor 3 [N], "
        << "Thrust Motor 4 [N], "
        << "Normalized Thrust 1 [-], "
        << "Normalized Thrust 2 [-], "
        << "Normalized Thrust 3 [-], "
        << "Normalized Thrust 4 [-], "
        << "dead_zone_value_translational [-], "
        << "dead_zone_value_rotational [-], "
        << "proj_op_activated_K_hat_x_translational [-], "
        << "proj_op_activated_K_hat_r_translational [-], "
        << "proj_op_activated_Theta_hat_translational [-], "
        << "proj_op_activated_K_hat_x_rotational [-], "
        << "proj_op_activated_K_hat_r_rotational [-], "
        << "proj_op_activated_Theta_hat_rotational [-], "
        // Two-layer MRAC scalar columns
        << "e_aux x [m], "
        << "e_aux y [m], "
        << "e_aux z [m], "
        << "e_aux vx [m/s], "
        << "e_aux vy [m/s], "
        << "e_aux vz [m/s], "
        << "eps x [m], "
        << "eps y [m], "
        << "eps z [m], "
        << "eps vx [m/s], "
        << "eps vy [m/s], "
        << "eps vz [m/s], "
        << "mu_two_layer x [N], "
        << "mu_two_layer y [N], "
        << "mu_two_layer z [N], "
        << "proj_op_activated_K_hat_g_translational [-], "
        // Constrained two-layer MRAC scalar columns
        << "constraint_h [-], "
        << "constraint_V [-], "
        << "tracking_box_ratio [-], "
        << "joint_gain_level [-], "
        << "constraint_fault [-], "
        << "joint_projection_x [-], "
        << "joint_projection_y [-], "
        << "joint_projection_z [-], "
        ;

        // Use the helper function to create the header for the matrix data
        ::_shared_::_serialize_::generateMatrixHeaders(oss, "R_d", cim.R_d, "[-]");
        ::_shared_::_serialize_::generateMatrixHeaders(oss, "R_d_dot", cim.R_d_dot, "[-]" );
        ::_shared_::_serialize_::generateMatrixHeaders(oss, "R_ji", cim.Rji, "[-]");
        ::_shared_::_serialize_::generateMatrixHeaders(oss, "K_hat_x_translational", csm.K_hat_x_tran, "[-]");
        ::_shared_::_serialize_::generateMatrixHeaders(oss, "K_hat_r_translational", csm.K_hat_r_tran, "[-]");
        ::_shared_::_serialize_::generateMatrixHeaders(oss, "Theta_hat_translational", csm.Theta_hat_tran, "[-]");
        ::_shared_::_serialize_::generateMatrixHeaders(oss, "K_hat_x_rotational", csm.K_hat_x_rot, "[-]");
        ::_shared_::_serialize_::generateMatrixHeaders(oss, "K_hat_r_rotational", csm.K_hat_r_rot, "[-]");
        ::_shared_::_serialize_::generateMatrixHeaders(oss, "Theta_hat_rotational", csm.Theta_hat_rot, "[-]");
        ::_shared_::_serialize_::generateMatrixHeaders(oss, "K_hat_g_translational", csm.K_hat_g_tran, "[-]");  // Two-layer MRAC


    try {
        BOOST_LOG_SCOPED_THREAD_TAG("Tag", "ControllerTag");

        BOOST_LOG(m_logger.GetControlLogger()) << oss.str();

        _message_::SIMULATOR_INFO("[SIMCTL]: WROTE MRAC GEOMETRIC 2L CONSTRAINED LOG HEADER DATA");
    }
    catch (const std::exception& e) {
        _message_::SIMULATOR_ERROR("[SIMCTL]: FAILED TO WRITE MRAC GEOMETRIC 2L CONSTRAINED LOG HEADER DATA", e.what());
    }

}

void mrac_geometric_2l_constrained::LogData()
{
    // Log the data
    std::ostringstream oss;

    oss << ", "
        << cim.t << ", "
        << cim.alg_duration << ", "
        << cim.x_tran(0) << ", "
        << cim.x_tran(1) << ", "
        << cim.x_tran(2) << ", "
        << cim.x_tran(3) << ", "
        << cim.x_tran(4) << ", "
        << cim.x_tran(5) << ", "
        << csm.x_tran_ref(0) << ", "
        << csm.x_tran_ref(1) << ", "
        << csm.x_tran_ref(2) << ", "
        << csm.x_tran_ref(3) << ", "
        << csm.x_tran_ref(4) << ", "
        << csm.x_tran_ref(5) << ", "
        << cim.x_tran_ref_dot(3) << ", "
        << cim.x_tran_ref_dot(4) << ", "
        << cim.x_tran_ref_dot(5) << ", "
        << cim.r_user(0) << ", "
        << cim.r_user(1) << ", "
        << cim.r_user(2) << ", "
        << cim.r_dot_user(0) << ", "
        << cim.r_dot_user(1) << ", "
        << cim.r_dot_user(2) << ", "
        << cim.r_ddot_user(0) << ", "
        << cim.r_ddot_user(1) << ", "
        << cim.r_ddot_user(2) << ", "
        << cim.e_tran(0) << ", "
        << cim.e_tran(1) << ", "
        << cim.e_tran(2) << ", "
        << cim.e_tran(3) << ", "
        << cim.e_tran(4) << ", "
        << cim.e_tran(5) << ", "
        << csm.e_tran_pos_I(0) << ", "
        << csm.e_tran_pos_I(1) << ", "
        << csm.e_tran_pos_I(2) << ", "
        << cim.e_tran_pos_ref(0) << ", "
        << cim.e_tran_pos_ref(1) << ", "
        << cim.e_tran_pos_ref(2) << ", "
        << csm.e_tran_pos_ref_I(0) << ", "
        << csm.e_tran_pos_ref_I(1) << ", "
        << csm.e_tran_pos_ref_I(2) << ", "
        << cim.r_cmd_tran(0) << ", "
        << cim.r_cmd_tran(1) << ", "
        << cim.r_cmd_tran(2) << ", "
        << cim.mu_tran_baseline(0) << ", "
        << cim.mu_tran_baseline(1) << ", "
        << cim.mu_tran_baseline(2) << ", "
        << cim.mu_tran_adaptive(0) << ", "
        << cim.mu_tran_adaptive(1) << ", "
        << cim.mu_tran_adaptive(2) << ", "
        << cim.mu_tran_I(0) << ", "
        << cim.mu_tran_I(1) << ", "
        << cim.mu_tran_I(2) << ", "
        << cim.omega_d(0) << ", "
        << cim.omega_d(1) << ", "
        << cim.omega_d(2) << ", "
        << cim.alpha_d(0) << ", "
        << cim.alpha_d(1) << ", "
        << cim.alpha_d(2) << ", "
        << cim.omega(0) << ", "
        << cim.omega(1) << ", "
        << cim.omega(2) << ", "
        << cim.omega_cmd(0) << ", "
        << cim.omega_cmd(1) << ", "
        << cim.omega_cmd(2) << ", "
        << csm.omega_ref(0) << ", "
        << csm.omega_ref(1) << ", "
        << csm.omega_ref(2) << ", "
        << cim.omega_ref_dot(0) << ", "
        << cim.omega_ref_dot(1) << ", "
        << cim.omega_ref_dot(2) << ", "
        << cim.e_omega_ref(0) << ", "
        << cim.e_omega_ref(1) << ", "
        << cim.e_omega_ref(2) << ", "
        << cim.Xi_e(0) << ", "
        << cim.Xi_e(1) << ", "
        << cim.Xi_e(2) << ", "
        << cim.omega_e(0) << ", "
        << cim.omega_e(1) << ", "
        << cim.omega_e(2) << ", "
        << csm.e_omega_ref_I(0) << ", "
        << csm.e_omega_ref_I(1) << ", "
        << csm.e_omega_ref_I(2) << ", "
        << cim.tau_rot_baseline(0) << ", "
        << cim.tau_rot_baseline(1) << ", "
        << cim.tau_rot_baseline(2) << ", "
        << cim.tau_rot_adaptive(0) << ", "
        << cim.tau_rot_adaptive(1) << ", "
        << cim.tau_rot_adaptive(2) << ", "
        << cim.u(0) << ", "
        << cim.u(1) << ", "
        << cim.u(2) << ", "
        << cim.u(3) << ", "
        << cim.Sat_Thrust(0) << ", "
        << cim.Sat_Thrust(1) << ", "
        << cim.Sat_Thrust(2) << ", "
        << cim.Sat_Thrust(3) << ", "
        << this->control_input(0) << ", "
        << this->control_input(1) << ", "
        << this->control_input(2) << ", "
        << this->control_input(3) << ", "
        << cim.dead_zone_value_translational << ", "
        << cim.dead_zone_value_rotational << ", "
        << cim.proj_op_activated_K_hat_x_translational << ", "
        << cim.proj_op_activated_K_hat_r_translational << ", "
        << cim.proj_op_activated_Theta_hat_translational << ", "
        << cim.proj_op_activated_K_hat_x_rotational << ", "
        << cim.proj_op_activated_K_hat_r_rotational << ", "
        << cim.proj_op_activated_Theta_hat_rotational << ", "
        // Two-layer MRAC scalar columns
        << csm.e_aux_tran(0) << ", "
        << csm.e_aux_tran(1) << ", "
        << csm.e_aux_tran(2) << ", "
        << csm.e_aux_tran(3) << ", "
        << csm.e_aux_tran(4) << ", "
        << csm.e_aux_tran(5) << ", "
        << cim.eps_tran(0) << ", "
        << cim.eps_tran(1) << ", "
        << cim.eps_tran(2) << ", "
        << cim.eps_tran(3) << ", "
        << cim.eps_tran(4) << ", "
        << cim.eps_tran(5) << ", "
        << cim.mu_tran_two_layer(0) << ", "
        << cim.mu_tran_two_layer(1) << ", "
        << cim.mu_tran_two_layer(2) << ", "
        << cim.proj_op_activated_K_hat_g_translational << ", "
        // Constrained two-layer MRAC scalar columns
        << cim.constraint_h << ", "
        << cim.constraint_V << ", "
        << cim.constraint_box_ratio << ", "
        << cim.constraint_gain_level << ", "
        << cim.constraint_fault << ", "
        << cim.constraint_projection(0) << ", "
        << cim.constraint_projection(1) << ", "
        << cim.constraint_projection(2) << ", "
        ;

        // User helper functions to output the matrix data
        ::_shared_::_serialize_::appendEigenData(oss, cim.R_d);
        ::_shared_::_serialize_::appendEigenData(oss, cim.R_d_dot);
        ::_shared_::_serialize_::appendEigenData(oss, cim.Rji);
        ::_shared_::_serialize_::appendEigenData(oss, csm.K_hat_x_tran);
        ::_shared_::_serialize_::appendEigenData(oss, csm.K_hat_r_tran);
        ::_shared_::_serialize_::appendEigenData(oss, csm.Theta_hat_tran);
        ::_shared_::_serialize_::appendEigenData(oss, csm.K_hat_x_rot);
        ::_shared_::_serialize_::appendEigenData(oss, csm.K_hat_r_rot);
        ::_shared_::_serialize_::appendEigenData(oss, csm.Theta_hat_rot);
        ::_shared_::_serialize_::appendEigenData(oss, csm.K_hat_g_tran);  // Two-layer MRAC


    try {
        BOOST_LOG_SCOPED_THREAD_TAG("Tag", "ControllerTag");

        BOOST_LOG(m_logger.GetControlLogger()) << oss.str();
    }
    catch (const std::exception& e) {
        _message_::SIMULATOR_ERROR("[SIMCTL]: FAILED TO WRITE MRAC GEOMETRIC 2L CONSTRAINED LOG DATA", e.what());
    }
}


}   // namespace _mrac_geometric_2l_constrained_

}   // namespace quadm_

}   // namespace _acsl_
