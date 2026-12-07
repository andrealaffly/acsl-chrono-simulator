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
 * File:        constrained-two-layer-mrac.hpp
 * Author:      Andrea L'Afflitto
 * Date:        December 7, 2026
 * For info:    Andrea L'Afflitto
 *              a.lafflitto@vt.edu
 *
 * Description: Implementation of the outer-loop (translational) constrained two-layer MRAC law. It computes the
 *              auxiliary (transient) error model, the barrier function on the two-layer error, the stacked adaptive
 *              law and the Gamma-weighted columnwise projection operator. It also latches numerical faults so the
 *              controller can stop adapting and fall back to the baseline force.
 *              For reference: A. L'Afflitto, "Robust Adaptive Systems", Ch. 7, Sec. 7.6.4.5, Eq. (7.270),
 *              Theorem 7.14. Projection operator: Definition 4.4, Eq. (4.117).
 *
 * GitHub:    https://github.com/andrealaffly/acsl-chrono-simulator.git
 **********************************************************************************************************************/

#ifndef CONSTRAINED_TWO_LAYER_MRAC_HPP_
#define CONSTRAINED_TWO_LAYER_MRAC_HPP_

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "sim-messages.hpp"     // Include for the simulator error messages

namespace _shared_
{

namespace _constrained_two_layer_mrac_
{

// -------------------------------------------------------------------------------------------------------------------- //
// TYPE ALIASES
// -------------------------------------------------------------------------------------------------------------------- //
using Vec6 = Eigen::Matrix<double, 6, 1>;       // Translational state / error vector [p; v]
using Mat6 = Eigen::Matrix<double, 6, 6>;       // Translational state matrix
using Vec21 = Eigen::Matrix<double, 21, 1>;     // Stacked regressor [x; r; -Phi; e]
using Mat21 = Eigen::Matrix<double, 21, 21>;    // Stacked adaptive rate matrix Gamma
using Gains = Eigen::Matrix<double, 21, 3>;     // Stacked adaptive gains [Kx; Kr; Theta; Kg]

// -------------------------------------------------------------------------------------------------------------------- //
// FAULT CODES
//   - The first fault is latched. Once latched, the outer-loop adaptation and the auxiliary model stop updating.
//   - 0 means none of the numerical guards fired. It does not certify the theorem.
// -------------------------------------------------------------------------------------------------------------------- //
enum class Fault : int {
    none = 0,                       // No numerical guard latched
    initial_transient_budget = 1,   // Initial error exceeds the reserved transient budget
    barrier_margin = 2,             // Barrier margin h reached or exceeded the minimum
    tracking_box = 3,               // Tracking error left the requested box
    gain_domain = 4,                // Current adaptive gains are outside the outer projection set
    gain_step = 5,                  // Candidate discrete gain update would leave the outer projection set
    nonfinite_input = 6,            // Nonfinite input or derivative
    transient_budget = 8            // Auxiliary transient exceeds its reserved P-budget
};

// -------------------------------------------------------------------------------------------------------------------- //
// STRUCTURES
// -------------------------------------------------------------------------------------------------------------------- //

// Structure for the constraint parameters read from the gains file
struct Config {
    Vec6 error_bounds = (Vec6() << 1., 1., 1., 2., 2., 2.).finished();  // Bounds on x - x_ref: NED position [m], NED velocity [m/s]
    double transient_fraction = 0.35;                                  // Fraction of the tracking budget reserved for the transient
    double minimum_barrier = 0.02;                                     // Numerical guard on h (not a clamp of the barrier denominator)
    std::array<double, 4> gain_radii{{100., 100., 100., 100.}};        // Joint projection radii for [Kx; Kr; Theta; Kg]
    double projection_shell = 0.04;                                    // Projection tolerance between the inner and outer sets
};

// Structure for the output of one evaluation of the outer-loop law
struct Evaluation {
    Vec6 epsilon = Vec6::Zero();                                    // Two-layer error epsilon = e - e_aux
    Eigen::RowVector3d barrier_row = Eigen::RowVector3d::Zero();    // epsilon^T * P_tilde * B
    Gains rate = Gains::Zero();                                     // Projected adaptive gain derivative
    double h = 1.;                                                  // Barrier function h = 1 - epsilon^T * M * epsilon
    double V = 0.;                                                  // Barrier Lyapunov function value
    double box_ratio = 0.;                                          // Largest |e_i| / bound_i
    double gain_level = 0.;                                         // Largest k^T * D * k over the gain columns
    std::array<bool, 3> projected{{false, false, false}};           // Projection activation per gain column
    Fault fault = Fault::none;                                      // Latched fault code
};

// -------------------------------------------------------------------------------------------------------------------- //
// CLASS: OuterLaw
//   - configure(): checks the matrices and the constraint parameters, then builds the constraint ellipsoids.
//   - start(): checks the initial error against the reserved transient budget.
//   - advance_transient(): propagates the auxiliary (transient) error model by one step.
//   - evaluate(): computes epsilon, the barrier and the projected adaptive gain derivative.
// -------------------------------------------------------------------------------------------------------------------- //
class OuterLaw {
public:
    // -------------------------------------------
    // Function: configure
    //   - Verifies P, Q and Gamma are symmetric positive definite and that A^T P + P A = -Q (7.79).
    //   - Verifies the constraint parameters.
    //   - Computes the largest P-ellipsoid inside the requested box (7.144), (7.166) and splits it into the
    //     transient budget (transient_fraction) and the epsilon budget (1 - transient_fraction).
    //   - Sets M = P / rho_epsilon^2, which gives A^T M + M A < 0 (7.171).
    //   - Note: the plant assumptions of Theorem 7.14 (matching conditions, ideal gains inside the projection sets,
    //     disturbance conditions (7.262), (7.271)) are not checked here.
    // -------------------------------------------
    void configure(const Mat6& A, const Mat6& P, const Mat6& Q,
                   const Mat21& Gamma, const Config& config) {
        configured_ = false;

        // Check the matrices (relative tolerance 1e-8 on A^T P + P A + Q = 0)
        require_spd(P, "[SIMCTL]: CONSTRAINED 2L MRAC: P MUST BE SYMMETRIC POSITIVE DEFINITE");
        require_spd(Q, "[SIMCTL]: CONSTRAINED 2L MRAC: Q MUST BE SYMMETRIC POSITIVE DEFINITE");
        require_spd(Gamma, "[SIMCTL]: CONSTRAINED 2L MRAC: GAMMA MUST BE SYMMETRIC POSITIVE DEFINITE");
        if (!A.allFinite() || (A.transpose() * P + P * A + Q).norm() > 1e-8 * std::max(1., Q.norm())) {
            ::_acsl_::_message_::SIMULATOR_ERROR("[SIMCTL]: CONSTRAINED 2L MRAC: A, P AND Q DO NOT SATISFY THE TRANSIENT LYAPUNOV EQUATION");
        }

        // Check the constraint parameters
        if (!config.error_bounds.allFinite() || config.error_bounds.minCoeff() <= 0. ||
            !std::isfinite(config.transient_fraction) || config.transient_fraction <= 0. ||
            config.transient_fraction >= 1. || !std::isfinite(config.minimum_barrier) ||
            config.minimum_barrier <= 0. || config.minimum_barrier >= 1. ||
            !std::isfinite(config.projection_shell) || config.projection_shell <= 0.) {
            ::_acsl_::_message_::SIMULATOR_ERROR("[SIMCTL]: CONSTRAINED 2L MRAC: INVALID CONSTRAINTS IN THE GAINS FILE");
        }

        // Store the configuration and the matrices
        config_ = config;
        A_ = A;
        P_ = P;
        Gamma_ = Gamma;

        // Largest P-ellipsoid inside the requested box |e_i| <= b_i (7.144), (7.166):
        // c = min_i b_i / sqrt((P^-1)_ii), rho_a = eta * c for e_aux, rho_epsilon = (1 - eta) * c for epsilon.
        // Since e = e_aux + epsilon, the triangle inequality in the P-norm keeps e inside the box.
        const Mat6 Pinv = P.ldlt().solve(Mat6::Identity());
        user_radius_ = std::numeric_limits<double>::infinity();
        for (int i = 0; i < 6; ++i) {
            user_radius_ = std::min(user_radius_, config.error_bounds(i) / std::sqrt(Pinv(i, i)));
        }
        transient_radius_ = config.transient_fraction * user_radius_;
        epsilon_radius_ = (1. - config.transient_fraction) * user_radius_;

        // Barrier matrix: h = 1 - epsilon^T * M * epsilon with M = P / rho_epsilon^2 (7.164), (7.165)
        M_ = P_ / (epsilon_radius_ * epsilon_radius_);
        if (!std::isfinite(user_radius_) || !M_.allFinite() || epsilon_radius_ <= 0.) {
            ::_acsl_::_message_::SIMULATOR_ERROR("[SIMCTL]: CONSTRAINED 2L MRAC: TRACKING ERROR BOUNDS GIVE AN INVALID ELLIPSOID");
        }

        // Projection metric D = diag(1/r_x^2 I6, 1/r_r^2 I3, 1/r_Theta^2 I6, 1/r_g^2 I6)
        const std::array<int, 4> block_rows{{6, 3, 6, 6}};
        int first_row = 0;
        for (int block = 0; block < 4; ++block) {
            const double radius = config.gain_radii[block];
            if (!std::isfinite(radius) || radius <= 0.) {
                ::_acsl_::_message_::SIMULATOR_ERROR("[SIMCTL]: CONSTRAINED 2L MRAC: PROJECTION RADII MUST BE FINITE AND POSITIVE");
            }
            metric_.segment(first_row, block_rows[block]).setConstant(1. / (radius * radius));
            first_row += block_rows[block];
        }

        // Clear the fault and the cached transition matrix
        fault_ = Fault::none;
        cached_dt_ = -1.;
        configured_ = true;
    }

    // -------------------------------------------
    // Function: start
    //   - Called once with the actual initial tracking error, e_aux(t0) = e(t0) (7.68).
    //   - Latches a fault if the initial error is outside the reserved transient budget.
    // -------------------------------------------
    void start(const Vec6& error) {
        require_configured();
        if (!error.allFinite()) {
            latch(Fault::nonfinite_input);
        }
        else if (error.dot(P_ * error) > transient_radius_ * transient_radius_) {
            latch(Fault::initial_transient_budget);
        }
    }

    // -------------------------------------------
    // Function: advance_transient
    //   - Propagates the unforced auxiliary model e_aux_dot = A_aux * e_aux (7.68) by one step using the
    //     trapezoidal map T = (I - dt/2 A)^-1 (I + dt/2 A).
    //   - Since A^T P + P A = -Q < 0, the P-norm of e_aux does not increase, so the transient budget is kept.
    //     This is an approximation of the exact solution (7.69).
    //   - T is cached and recomputed only when dt changes.
    // -------------------------------------------
    Vec6 advance_transient(const Vec6& auxiliary, double dt) {
        if (dt != cached_dt_) {
            transition_ = (Mat6::Identity() - 0.5 * dt * A_).partialPivLu().solve(Mat6::Identity() + 0.5 * dt * A_);
            cached_dt_ = dt;
        }
        return transition_ * auxiliary;
    }

    // -------------------------------------------
    // Function: evaluate
    //   - Computes epsilon = e - e_aux (7.78), the barrier h, the box ratio and the gain level.
    //   - Runs the numerical guards and latches the first fault. On a fault the rate is zero.
    //   - Computes the projected adaptive law (7.270) with P_tilde = P / h^2 (7.168).
    //   - No dead-zone or e-modification is used in this law.
    // -------------------------------------------
    Evaluation evaluate(const Vec6& error, const Vec6& auxiliary,
                        const Vec6& state, const Eigen::Vector3d& command,
                        const Vec6& regressor, const Gains& gains, double dt) {
        Evaluation result;

        // Check the inputs
        if (!error.allFinite() || !auxiliary.allFinite() || !state.allFinite() ||
            !command.allFinite() || !regressor.allFinite() || !gains.allFinite()) {
            latch(Fault::nonfinite_input);
            result.fault = fault_;
            return result;
        }

        // Two-layer error, barrier, box ratio and gain level
        result.epsilon = error - auxiliary;
        result.h = 1. - result.epsilon.dot(M_ * result.epsilon);
        result.box_ratio = error.cwiseAbs().cwiseQuotient(config_.error_bounds).maxCoeff();
        result.gain_level = gain_level(gains);

        // Numerical guards, the first failure is latched
        // ||e_aux||_P <= rho_a (round-off tolerance 1e-10)
        if (auxiliary.dot(P_ * auxiliary) > transient_radius_ * transient_radius_ * (1. + 1e-10)) {
            latch(Fault::transient_budget);
        }
        // |e_i| <= b_i
        if (result.box_ratio > 1.) {
            latch(Fault::tracking_box);
        }
        // h > minimum_barrier
        if (result.h <= config_.minimum_barrier) {
            latch(Fault::barrier_margin);
        }
        // Gains inside the outer projection set
        if (outside_outer_projection_set(result.gain_level)) {
            latch(Fault::gain_domain);
        }
        if (fault_ != Fault::none) {
            result.fault = fault_;
            return result;
        }

        // Barrier Lyapunov function V = epsilon^T P epsilon / h (7.169)
        result.V = result.epsilon.dot(P_ * result.epsilon) / result.h;

        // epsilon^T * P_tilde * B with P_tilde = P / h^2 (7.168). B = [0; I], so this is the last three columns.
        result.barrier_row = (result.epsilon.transpose() * P_).rightCols<3>() / (result.h * result.h);

        // Stacked regressor [x; r; -Phi; e] (7.82b,c,g). The minus sign on Phi matches the -Theta_hat^T * Phi
        // convention used in the simulator.
        Vec21 stacked_regressor;
        stacked_regressor << state, command, -regressor, error;

        // Adaptive law before projection (7.278), then the projection (7.270)
        const Gains unprojected_rate = -Gamma_ * stacked_regressor * result.barrier_row;
        result.rate = project(gains, unprojected_rate, result.projected);

        // The RK4 holds the derivative fixed over the step, so the gain update is an Euler step.
        // Latch a fault if that step would leave the outer projection set.
        if (!result.rate.allFinite()) {
            latch(Fault::nonfinite_input);
        }
        else if (outside_outer_projection_set(gain_level(gains + dt * result.rate))) {
            latch(Fault::gain_step);
        }

        // On a fault, stop adapting
        result.fault = fault_;
        if (fault_ != Fault::none) {
            result.rate.setZero();
        }
        return result;
    }

    // -------------------------------------------
    // Function: project
    //   - Gamma-weighted projection operator applied to each column of the gains (Definition 4.4, Eq. (4.117)).
    //   - Convex function f = (k^T D k - 1) / shell. Inner set f <= 0, outer set f <= 1.
    //   - When f > 0 and the update points outward, the outward component is removed using Gamma * n and
    //     n^T * Gamma * n (4.109).
    // -------------------------------------------
    Gains project(const Gains& gains, const Gains& unprojected_rate,
                  std::array<bool, 3>& active) const {
        Gains projected_rate = unprojected_rate;
        for (int j = 0; j < 3; ++j) {
            active[j] = false;
            const Vec21 gain_column = gains.col(j);

            // Convex function f and its gradient n
            const double f = (gain_column.dot(metric_.cwiseProduct(gain_column)) - 1.) / config_.projection_shell;
            const Vec21 n = (2. / config_.projection_shell) * metric_.cwiseProduct(gain_column);

            const double outward_rate = n.dot(unprojected_rate.col(j));

            // f > 0 and n^T y > 0: remove the outward component (4.109)
            if (f > 0. && outward_rate > 0.) {
                const Vec21 weighted_n = Gamma_ * n;
                projected_rate.col(j) -= f * weighted_n * (outward_rate / n.dot(weighted_n));
                active[j] = true;
            }
        }
        return projected_rate;
    }

    // -------------------------------------------
    // Function: gain_level
    //   - Returns the largest k^T D k over the three gain columns. 1 is the inner projection set boundary.
    // -------------------------------------------
    double gain_level(const Gains& gains) const {
        double level = 0.;
        for (int j = 0; j < 3; ++j) {
            level = std::max(level, gains.col(j).dot(metric_.cwiseProduct(gains.col(j))));
        }
        return level;
    }

    // Getters
    Fault fault() const { return fault_; }
    const Mat6& M() const { return M_; }
    double user_radius() const { return user_radius_; }
    double transient_radius() const { return transient_radius_; }
    double epsilon_radius() const { return epsilon_radius_; }
    const Config& config() const { return config_; }

private:
    // Exit with an error if the matrix is not finite, symmetric and positive definite
    template<class T> static void require_spd(const T& matrix, const char* message) {
        if (!matrix.allFinite() || !matrix.isApprox(matrix.transpose(), 1e-10) ||
            Eigen::LLT<T>(matrix).info() != Eigen::Success) {
            ::_acsl_::_message_::SIMULATOR_ERROR(message);
        }
    }

    // Exit with an error if configure() was not called
    void require_configured() const {
        if (!configured_) {
            ::_acsl_::_message_::SIMULATOR_ERROR("[SIMCTL]: CONSTRAINED 2L MRAC: CONFIGURE THE OUTER LAW BEFORE USE");
        }
    }

    // True if k^T D k > 1 + projection_shell (round-off tolerance 1e-12)
    bool outside_outer_projection_set(double level) const {
        return level > 1. + config_.projection_shell + 1e-12;
    }

    // Keep only the first fault
    void latch(Fault fault) {
        if (fault_ == Fault::none) {
            fault_ = fault;
        }
    }

    Config config_;                                     // Constraint parameters
    Mat6 A_ = Mat6::Zero();                             // Auxiliary model matrix A_aux
    Mat6 P_ = Mat6::Identity();                         // Lyapunov solution of A_aux^T P + P A_aux = -Q
    Mat6 M_ = Mat6::Identity();                         // Barrier matrix M = P / rho_epsilon^2
    Mat6 transition_ = Mat6::Identity();                // Cached trapezoidal transition matrix
    Mat21 Gamma_ = Mat21::Identity();                   // Stacked adaptive rate matrix
    Vec21 metric_ = Vec21::Ones();                      // Projection metric diagonal D
    double user_radius_ = 0.;                           // P-radius c of the ellipsoid inside the box
    double transient_radius_ = 0.;                      // Transient budget rho_a = eta * c
    double epsilon_radius_ = 0.;                        // Epsilon budget rho_epsilon = (1 - eta) * c
    double cached_dt_ = -1.;                            // Time step of the cached transition matrix
    bool configured_ = false;                           // True after configure()
    Fault fault_ = Fault::none;                         // Latched fault
};

}   // namespace _constrained_two_layer_mrac_

}   // namespace _shared_

#endif  // CONSTRAINED_TWO_LAYER_MRAC_HPP_
