/**
 * @file mpc_controller.cpp
 * @brief MPC controller implementation with OSQP QP solver
 * @author Barath Kumar JK
 * @date 2025
 */

#include "mpc_balance_controller/mpc_controller.hpp"
#include <osqp/osqp.h>
#include <cmath>
#include <algorithm>
#include <iostream>

namespace mpc_balance {

// ============================================================================
// MPC Controller Implementation
// ============================================================================

MPCController::MPCController(const MPCConfig& config) : config_(config) {
    // Initialize cost matrices
    Q_ = StateMatrix::Zero();
    Q_(0, 0) = config_.q_pitch;
    Q_(1, 1) = config_.q_pitch_rate;
    Q_(2, 2) = config_.q_position;
    Q_(3, 3) = config_.q_velocity;
    
    R_ = config_.r_torque;
    
    // Build model and QP
    discretizeModel();
    computeTerminalCost();
    buildPredictionMatrices();
    buildQPMatrices();
    
    // Initialize warm start
    prev_solution_ = Eigen::VectorXd::Zero(config_.prediction_horizon);
}

MPCController::~MPCController() = default;

void MPCController::computeContinuousModel(StateMatrix& Ac, InputMatrix& Bc) const {
    double M = config_.pendulum_mass;
    double m = config_.wheel_mass;
    double l = config_.pendulum_length;
    double g = config_.gravity;
    
    // Derived parameters for linearized inverted pendulum
    // d²θ/dt² = α·θ - β·τ
    // d²p/dt² = -α·γ·θ + β·γ·τ
    double total_mass = M + m;
    double alpha = total_mass * g / (M * l);  // ≈163.3 rad/s²
    double beta = 1.0 / (M * l);              // ≈33.3 1/(kg·m)
    double gamma = 1.0 / total_mass;          // ≈0.5 1/kg
    
    // State: [θ, θ̇, p, ṗ]
    // ẋ = Ac·x + Bc·u
    Ac = StateMatrix::Zero();
    Ac(0, 1) = 1.0;           // dθ/dt = θ̇
    Ac(1, 0) = alpha;         // d²θ/dt² = α·θ (unstable pole)
    Ac(2, 3) = 1.0;           // dp/dt = ṗ
    Ac(3, 0) = -alpha * gamma; // d²p/dt² coupling from θ
    
    Bc = InputMatrix::Zero();
    Bc(1) = -beta;            // Torque → angular acceleration
    Bc(3) = beta * gamma;     // Torque → linear acceleration
}

void MPCController::discretizeModel() {
    StateMatrix Ac;
    InputMatrix Bc;
    computeContinuousModel(Ac, Bc);
    
    double Ts = config_.sample_time;
    
    // Second-order Taylor series discretization
    // Ad ≈ I + Ac·Ts + 0.5·Ac²·Ts²
    // Bd ≈ (I·Ts + 0.5·Ac·Ts²)·Bc
    StateMatrix Ac2 = Ac * Ac;
    Ad_ = StateMatrix::Identity() + Ac * Ts + 0.5 * Ac2 * Ts * Ts;
    
    StateMatrix B_integral = StateMatrix::Identity() * Ts + 0.5 * Ac * Ts * Ts;
    Bd_ = B_integral * Bc;
}

void MPCController::computeTerminalCost() {
    if (config_.use_dare_terminal) {
        Qf_ = solveDARE(Ad_, Bd_, Q_, R_);
    } else {
        Qf_ = config_.terminal_weight * Q_;
    }
}

MPCController::StateMatrix MPCController::solveDARE(
    const StateMatrix& A, const InputMatrix& B,
    const StateMatrix& Q, double R) const {
    
    // Iterative DARE solution
    // P = Q + A'PA - A'PB(R + B'PB)^{-1}B'PA
    StateMatrix P = Q;
    
    for (int iter = 0; iter < 1000; ++iter) {
        StateMatrix P_prev = P;
        
        Eigen::VectorXd BtP = B.transpose() * P;
        double S = R + B.dot(P * B);
        Eigen::VectorXd K = BtP * A / S;
        
        P = Q + A.transpose() * P * A - A.transpose() * P * B * K.transpose();
        P = 0.5 * (P + P.transpose());  // Ensure symmetry
        
        if ((P - P_prev).norm() < 1e-9) break;
    }
    
    return P;
}

void MPCController::buildPredictionMatrices() {
    int N = config_.prediction_horizon;
    int n = STATE_DIM;
    int m = CONTROL_DIM;
    
    // X = Sx·x0 + Su·U
    // where X = [x1; x2; ...; xN], U = [u0; u1; ...; u_{N-1}]
    
    Sx_.resize(N * n, n);
    Su_.resize(N * n, N * m);
    Su_.setZero();
    
    StateMatrix Ad_power = Ad_;
    
    for (int i = 0; i < N; ++i) {
        // Sx: [Ad; Ad²; ...; Ad^N]
        Sx_.block(i * n, 0, n, n) = Ad_power;
        
        // Su: lower triangular with Ad^j·Bd blocks
        StateMatrix Ad_j = StateMatrix::Identity();
        for (int j = 0; j <= i; ++j) {
            Su_.block(i * n, j * m, n, m) = Ad_j * Bd_;
            Ad_j = Ad_ * Ad_j;
        }
        
        Ad_power = Ad_ * Ad_power;
    }
}

void MPCController::buildQPMatrices() {
    int N = config_.prediction_horizon;
    int n = STATE_DIM;
    int m = CONTROL_DIM;
    
    // Q_bar = diag(Q, Q, ..., Q, Qf)
    Eigen::MatrixXd Q_bar = Eigen::MatrixXd::Zero(N * n, N * n);
    for (int i = 0; i < N - 1; ++i) {
        Q_bar.block(i * n, i * n, n, n) = Q_;
    }
    Q_bar.block((N-1) * n, (N-1) * n, n, n) = Qf_;
    
    // R_bar = diag(R, R, ..., R)
    Eigen::MatrixXd R_bar = Eigen::MatrixXd::Zero(N * m, N * m);
    for (int i = 0; i < N; ++i) {
        R_bar(i * m, i * m) = R_;
    }
    
    // Hessian: P = R_bar + Su'·Q_bar·Su
    P_ = R_bar + Su_.transpose() * Q_bar * Su_;
    P_ = 0.5 * (P_ + P_.transpose());
    P_ += 1e-6 * Eigen::MatrixXd::Identity(N * m, N * m);  // Regularization
    
    // Bounds
    lb_ = Eigen::VectorXd::Constant(N * m, -config_.max_torque);
    ub_ = Eigen::VectorXd::Constant(N * m, config_.max_torque);
    
    // Identity constraint matrix
    A_ineq_ = Eigen::MatrixXd::Identity(N * m, N * m);
}

MPCSolution MPCController::computeControl(const RobotState& state, 
                                          double velocity_ref) {
    MPCSolution solution;
    auto start = std::chrono::high_resolution_clock::now();
    
    // Current state
    StateVector x0 = state.toVector();
    
    // Velocity tracking: shift reference into error coordinates
    StateVector x0_error = x0;
    x0_error(3) -= velocity_ref;
    
    // Solve QP
    Eigen::VectorXd U_opt;
    solution.success = solveQP(x0_error, U_opt);
    
    auto end = std::chrono::high_resolution_clock::now();
    solution.solve_time_us = std::chrono::duration<double, std::micro>(end - start).count();
    
    if (solution.success) {
        // First control action
        solution.optimal_torque = std::clamp(U_opt(0), 
                                              -config_.max_torque, 
                                              config_.max_torque);
        
        // Full sequence
        int N = config_.prediction_horizon;
        solution.torque_sequence.resize(N);
        for (int i = 0; i < N; ++i) {
            solution.torque_sequence[i] = U_opt(i);
        }
        
        // Predicted states
        Eigen::VectorXd X_pred = Sx_ * x0 + Su_ * U_opt;
        solution.predicted_states.resize(N);
        for (int i = 0; i < N; ++i) {
            solution.predicted_states[i] = X_pred.segment<4>(i * 4);
        }
        
        // Warm start
        if (config_.warm_start) {
            prev_solution_ = U_opt;
            for (int i = 0; i < N - 1; ++i) {
                prev_solution_(i) = U_opt(i + 1);
            }
            prev_solution_(N - 1) = 0.0;
            has_warm_start_ = true;
        }
    } else {
        // Emergency fallback: proportional control
        solution.optimal_torque = std::clamp(
            -config_.q_pitch * x0(0) - 0.1 * config_.q_pitch_rate * x0(1),
            -config_.max_torque, config_.max_torque);
    }
    
    // Update status
    status_.active = true;
    status_.solve_time_us = solution.solve_time_us;
    status_.iterations = solution.iterations;
    status_.constraints_satisfied = std::abs(solution.optimal_torque) < 0.99 * config_.max_torque;
    
    return solution;
}

bool MPCController::solveQP(const StateVector& x0, Eigen::VectorXd& solution) {
    int N = config_.prediction_horizon;
    int n = STATE_DIM;
    int n_vars = N * CONTROL_DIM;
    int n_cons = n_vars;
    
    // Compute gradient: q = Su'·Q_bar·Sx·x0
    Eigen::MatrixXd Q_bar = Eigen::MatrixXd::Zero(N * n, N * n);
    for (int i = 0; i < N - 1; ++i) {
        Q_bar.block(i * n, i * n, n, n) = Q_;
    }
    Q_bar.block((N-1) * n, (N-1) * n, n, n) = Qf_;
    
    q_ = Su_.transpose() * Q_bar * Sx_ * x0;
    
    // Setup OSQP
    OSQPSettings settings;
    osqp_set_default_settings(&settings);
    settings.verbose = config_.verbose ? 1 : 0;
    settings.max_iter = config_.max_iterations;
    settings.eps_abs = config_.tolerance;
    settings.eps_rel = config_.tolerance;
    settings.warm_start = config_.warm_start ? 1 : 0;
    
    // Convert Hessian to CSC (upper triangular)
    std::vector<c_float> P_x;
    std::vector<c_int> P_i, P_p;
    P_p.push_back(0);
    
    for (int col = 0; col < n_vars; ++col) {
        for (int row = 0; row <= col; ++row) {
            if (std::abs(P_(row, col)) > 1e-10) {
                P_x.push_back(P_(row, col));
                P_i.push_back(row);
            }
        }
        P_p.push_back(P_x.size());
    }
    
    // Constraint matrix (identity)
    std::vector<c_float> A_x(n_cons, 1.0);
    std::vector<c_int> A_i(n_cons), A_p(n_cons + 1);
    for (int i = 0; i < n_cons; ++i) {
        A_i[i] = i;
        A_p[i] = i;
    }
    A_p[n_cons] = n_cons;
    
    // Vectors
    std::vector<c_float> q_vec(q_.data(), q_.data() + q_.size());
    std::vector<c_float> l_vec(lb_.data(), lb_.data() + lb_.size());
    std::vector<c_float> u_vec(ub_.data(), ub_.data() + ub_.size());
    
    // Create problem
    OSQPData data;
    data.n = n_vars;
    data.m = n_cons;
    data.P = csc_matrix(n_vars, n_vars, P_x.size(), P_x.data(), P_i.data(), P_p.data());
    data.A = csc_matrix(n_cons, n_vars, A_x.size(), A_x.data(), A_i.data(), A_p.data());
    data.q = q_vec.data();
    data.l = l_vec.data();
    data.u = u_vec.data();
    
    // Setup and solve
    OSQPWorkspace* work = nullptr;
    c_int flag = osqp_setup(&work, &data, &settings);
    
    if (flag != 0 || work == nullptr) {
        if (data.P) c_free(data.P);
        if (data.A) c_free(data.A);
        return false;
    }
    
    // Warm start
    if (config_.warm_start && has_warm_start_) {
        osqp_warm_start_x(work, prev_solution_.data());
    }
    
    // Solve
    osqp_solve(work);
    
    bool success = (work->info->status_val == OSQP_SOLVED ||
                    work->info->status_val == OSQP_SOLVED_INACCURATE);
    
    if (success) {
        solution.resize(n_vars);
        for (int i = 0; i < n_vars; ++i) {
            solution(i) = work->solution->x[i];
        }
    }
    
    // Cleanup
    osqp_cleanup(work);
    c_free(data.P);
    c_free(data.A);
    
    return success;
}

void MPCController::setConfig(const MPCConfig& config) {
    config_ = config;
    
    Q_(0, 0) = config_.q_pitch;
    Q_(1, 1) = config_.q_pitch_rate;
    Q_(2, 2) = config_.q_position;
    Q_(3, 3) = config_.q_velocity;
    R_ = config_.r_torque;
    
    discretizeModel();
    computeTerminalCost();
    buildPredictionMatrices();
    buildQPMatrices();
    
    has_warm_start_ = false;
}

void MPCController::reset() {
    has_warm_start_ = false;
    prev_solution_.setZero();
    status_ = MPCStatus();
}

bool MPCController::isSafe(const RobotState& state) const {
    return std::abs(state.pitch) < config_.max_pitch &&
           std::abs(state.velocity) < config_.max_velocity;
}

// ============================================================================
// PID Controller Implementation
// ============================================================================

PIDController::PIDController(const Gains& gains) : gains_(gains) {}

double PIDController::computeControl(const RobotState& state,
                                     double velocity_ref,
                                     double dt) {
    // Pitch PID (setpoint = 0)
    double pitch_error = -state.pitch;
    pitch_integral_ += pitch_error * dt;
    pitch_integral_ = std::clamp(pitch_integral_, -1.0, 1.0);
    
    double pitch_derivative = (state.pitch - prev_pitch_) / dt;
    prev_pitch_ = state.pitch;
    
    double pitch_torque = gains_.kp_pitch * pitch_error +
                          gains_.ki_pitch * pitch_integral_ +
                          gains_.kd_pitch * (-state.pitch_rate);
    
    // Velocity PI
    double velocity_error = velocity_ref - state.velocity;
    velocity_integral_ += velocity_error * dt;
    velocity_integral_ = std::clamp(velocity_integral_, -0.5, 0.5);
    
    double velocity_torque = gains_.kp_velocity * velocity_error +
                             gains_.ki_velocity * velocity_integral_;
    
    // Combine
    double total = pitch_torque + velocity_torque;
    return std::clamp(total, -gains_.max_torque, gains_.max_torque);
}

void PIDController::reset() {
    pitch_integral_ = 0.0;
    velocity_integral_ = 0.0;
    prev_pitch_ = 0.0;
}

}  // namespace mpc_balance
