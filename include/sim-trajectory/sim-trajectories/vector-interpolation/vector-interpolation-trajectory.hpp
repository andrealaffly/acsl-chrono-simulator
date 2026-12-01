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
 * File:        vector-interpolation-trajectory.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        Sep 16, 2025
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Vector Interpolation trajectory which works with the transform_trajectory module of matlab. Inherits 
 *              the trajectorybase API.
 * 
 * GitHub:    https://github.com/andrealaffly/acsl-chrono-simulator.git
 **********************************************************************************************************************/

#ifndef VECTOR_INTERPOLATION_TRAJECTORY_HPP_
#define VECTOR_INTERPOLATION_TRAJECTORY_HPP_

#include "sim-trajectory.hpp"

namespace _acsl_
{

namespace _trajectory_
{

class interpolation : public trajectorybase {
public:
    interpolation() = default;
    // Owns the 36 interpolators created in InitiateModule(); free them on destruction
    virtual ~interpolation() {
        for (NDInterpolator_1_ML* p : {interp_x, interp_y, interp_z, interp_vx, interp_vy, interp_vz,
                                       interp_ax, interp_ay, interp_az,
                                       interp_eul_roll, interp_eul_pitch, interp_eul_yaw,
                                       interp_eul_rate_r, interp_eul_rate_p, interp_eul_rate_y,
                                       interp_eul_acc_r, interp_eul_acc_p, interp_eul_acc_y,
                                       interp_quat_w, interp_quat_x, interp_quat_y, interp_quat_z,
                                       interp_quat_rate_w, interp_quat_rate_x, interp_quat_rate_y, interp_quat_rate_z,
                                       interp_quat_acc_w, interp_quat_acc_x, interp_quat_acc_y, interp_quat_acc_z,
                                       interp_angvel_x, interp_angvel_y, interp_angvel_z,
                                       interp_angacc_x, interp_angacc_y, interp_angacc_z}) {
            delete p;   // delete on nullptr is a no-op if InitiateModule() never ran
        }
    }
    // Raw owning pointers: a copy would double-delete, so forbid copying
    interpolation(const interpolation&) = delete;
    interpolation& operator=(const interpolation&) = delete;

    // Update trajectory module
    void UpdateModule(const double t) override;

    // Getter and Setter for file name
    void SetFileName(const std::string& file) override { this->m_file = file; }
    const std::string& GetFileName() const override { return this->m_file; }

    // Function to initate the trajectory module
    void InitiateModule() override;

    // Getter for Tmax
    double GetTmax() const override { return this->tmax; }

    // Getter for the visual shape
    const std::shared_ptr<chrono::ChVisualShapeLine>& GetVisualShape() const override { return this->visualshape; }

    // Getters for user trajectory variables
    double GetTime() const override { return this->c_state.time; }
    const Eigen::Vector3d& GetPosition() const override { return this->c_state.position; }
    const Eigen::Vector3d& GetVelocity() const override { return this->c_state.velocity; }
    const Eigen::Vector3d& GetAcceleration() const override { return this->c_state.acceleration; }
    const Eigen::Vector3d& GetEulerAngle() const override { return this->c_state.euler; }
    const Eigen::Vector3d& GetEulerRate() const override { return this->c_state.euler_rate; }
    const Eigen::Vector3d& GetEulerAcc() const override { return this->c_state.euler_acceleration; }
    const Eigen::Quaterniond& GetQuat() const override { return this->c_state.quaternion; }
    const Eigen::Quaterniond& GetQuatRate() const override { return this->c_state.quaternion_rate; }
    const Eigen::Quaterniond& GetQuatAcc() const override { return this->c_state.quaternion_acceleration; }
    const Eigen::Vector3d& GetAngVel() const override { return this->c_state.angular_velocity; }
    const Eigen::Vector3d& GetAngAcc() const override { return this->c_state.angular_acceleration; }

protected:
    // Setter for Tmax
    void SetTmax(double Tmax) override { this->tmax = Tmax; }
    
    // Setters for user trajectory variables
    void SetTime(double t) override { this->c_state.time = t; }
    void SetPosition(const Eigen::Vector3d& pos) override { this->c_state.position = pos; }
    void SetVelocity(const Eigen::Vector3d& vel) override { this->c_state.velocity = vel; }
    void SetAcceleration(const Eigen::Vector3d& acc) override { this->c_state.acceleration = acc; }
    void SetEulerAngle(const Eigen::Vector3d& euler) override { this->c_state.euler = euler; }
    void SetEulerRate(const Eigen::Vector3d& euler_rate) override { this->c_state.euler_rate = euler_rate; }
    void SetEulerAcc(const Eigen::Vector3d& euler_acc) override { this->c_state.euler_acceleration = euler_acc; }
    void SetQuat(const Eigen::Quaterniond& quat) override { this->c_state.quaternion = quat; }
    void SetQuatRate(const Eigen::Quaterniond& quat_rate) override { this->c_state.quaternion_rate = quat_rate; }
    void SetQuatAcc(const Eigen::Quaterniond& quat_accel) override { this->c_state.quaternion_acceleration = quat_accel; }
    void SetAngVel(const Eigen::Vector3d& ang_vel) override { this->c_state.angular_velocity = ang_vel; }
    void SetAngAcc(const Eigen::Vector3d& ang_accel) override { this->c_state.angular_acceleration = ang_accel; }

private:
    // Class objects unique to vector-interpolation-trajectory
    // Inerpolators
    NDInterpolator_1_ML* interp_x = nullptr;
    NDInterpolator_1_ML* interp_y = nullptr;
    NDInterpolator_1_ML* interp_z = nullptr;

    NDInterpolator_1_ML* interp_vx = nullptr;
    NDInterpolator_1_ML* interp_vy = nullptr;
    NDInterpolator_1_ML* interp_vz = nullptr;

    NDInterpolator_1_ML* interp_ax = nullptr;
    NDInterpolator_1_ML* interp_ay = nullptr;
    NDInterpolator_1_ML* interp_az = nullptr;

    NDInterpolator_1_ML* interp_eul_roll = nullptr;
    NDInterpolator_1_ML* interp_eul_pitch = nullptr;
    NDInterpolator_1_ML* interp_eul_yaw = nullptr;

    NDInterpolator_1_ML* interp_eul_rate_r = nullptr;
    NDInterpolator_1_ML* interp_eul_rate_p = nullptr;
    NDInterpolator_1_ML* interp_eul_rate_y = nullptr;

    NDInterpolator_1_ML* interp_eul_acc_r = nullptr;
    NDInterpolator_1_ML* interp_eul_acc_p = nullptr;
    NDInterpolator_1_ML* interp_eul_acc_y = nullptr;

    NDInterpolator_1_ML* interp_quat_w = nullptr;
    NDInterpolator_1_ML* interp_quat_x = nullptr;
    NDInterpolator_1_ML* interp_quat_y = nullptr;
    NDInterpolator_1_ML* interp_quat_z = nullptr;

    NDInterpolator_1_ML* interp_quat_rate_w = nullptr;
    NDInterpolator_1_ML* interp_quat_rate_x = nullptr;
    NDInterpolator_1_ML* interp_quat_rate_y = nullptr;
    NDInterpolator_1_ML* interp_quat_rate_z = nullptr;

    NDInterpolator_1_ML* interp_quat_acc_w = nullptr;
    NDInterpolator_1_ML* interp_quat_acc_x = nullptr;
    NDInterpolator_1_ML* interp_quat_acc_y = nullptr;
    NDInterpolator_1_ML* interp_quat_acc_z = nullptr;

    NDInterpolator_1_ML* interp_angvel_x = nullptr;
    NDInterpolator_1_ML* interp_angvel_y = nullptr;
    NDInterpolator_1_ML* interp_angvel_z = nullptr;

    NDInterpolator_1_ML* interp_angacc_x = nullptr;
    NDInterpolator_1_ML* interp_angacc_y = nullptr;
    NDInterpolator_1_ML* interp_angacc_z = nullptr;
};


}  // namespace _trajectory_

}  // namespace _acsl_

#endif  // VECTOR_INTERPOLATION_TRAJECTORY_HPP_