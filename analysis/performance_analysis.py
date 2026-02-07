#!/usr/bin/env python3
"""
Performance Analysis for MPC Self-Balancing Robot

Analyzes and compares:
- MPC vs PID balance control performance
- Navigation success rate and localization error
- Impulse recovery characteristics

Author: Barath Kumar JK
Date: 2025
"""

import numpy as np
import matplotlib.pyplot as plt
from dataclasses import dataclass, field
from typing import List, Dict, Optional, Tuple
import json
from datetime import datetime
from pathlib import Path


@dataclass
class BalanceMetrics:
    """Metrics for balance controller performance."""
    pitch_rms_deg: float = 0.0
    pitch_max_deg: float = 0.0
    pitch_steady_state_deg: float = 0.0
    impulse_recovery_time_s: float = 0.0
    max_sustainable_push_deg: float = 0.0
    control_effort_rms: float = 0.0
    samples: int = 0


@dataclass
class NavigationMetrics:
    """Metrics for navigation performance."""
    goal_success_rate: float = 0.0
    localization_error_mean_m: float = 0.0
    localization_error_std_m: float = 0.0
    path_efficiency: float = 0.0
    total_goals: int = 0
    successful_goals: int = 0


@dataclass
class ImpulseTest:
    """Single impulse recovery test."""
    initial_push_deg: float
    recovery_time_s: float
    max_overshoot_deg: float
    settled: bool


class BalanceAnalyzer:
    """Analyze balance controller performance."""
    
    def __init__(self):
        self.pitch_data: List[float] = []
        self.torque_data: List[float] = []
        self.timestamps: List[float] = []
        self.impulse_tests: List[ImpulseTest] = []
    
    def record_sample(self, pitch: float, torque: float, timestamp: float):
        """Record a single sample."""
        self.pitch_data.append(pitch)
        self.torque_data.append(torque)
        self.timestamps.append(timestamp)
    
    def record_impulse_test(self, push_deg: float, recovery_time: float,
                           overshoot: float, settled: bool):
        """Record impulse recovery test result."""
        self.impulse_tests.append(ImpulseTest(
            initial_push_deg=push_deg,
            recovery_time_s=recovery_time,
            max_overshoot_deg=overshoot,
            settled=settled
        ))
    
    def compute_metrics(self) -> BalanceMetrics:
        """Compute balance performance metrics."""
        if not self.pitch_data:
            return BalanceMetrics()
        
        pitch_arr = np.array(self.pitch_data)
        torque_arr = np.array(self.torque_data)
        
        # RMS pitch error
        pitch_rms = np.sqrt(np.mean(pitch_arr**2))
        
        # Max pitch
        pitch_max = np.max(np.abs(pitch_arr))
        
        # Steady state (last 10% of data)
        n_steady = max(1, len(pitch_arr) // 10)
        pitch_steady = np.mean(np.abs(pitch_arr[-n_steady:]))
        
        # Control effort
        torque_rms = np.sqrt(np.mean(torque_arr**2))
        
        # Impulse recovery (average)
        recovery_times = [t.recovery_time_s for t in self.impulse_tests if t.settled]
        avg_recovery = np.mean(recovery_times) if recovery_times else 0.0
        
        # Max sustainable push
        successful_pushes = [t.initial_push_deg for t in self.impulse_tests if t.settled]
        max_push = max(successful_pushes) if successful_pushes else 0.0
        
        return BalanceMetrics(
            pitch_rms_deg=np.degrees(pitch_rms),
            pitch_max_deg=np.degrees(pitch_max),
            pitch_steady_state_deg=np.degrees(pitch_steady),
            impulse_recovery_time_s=avg_recovery,
            max_sustainable_push_deg=max_push,
            control_effort_rms=torque_rms,
            samples=len(self.pitch_data)
        )
    
    def clear(self):
        """Clear recorded data."""
        self.pitch_data.clear()
        self.torque_data.clear()
        self.timestamps.clear()
        self.impulse_tests.clear()


class NavigationAnalyzer:
    """Analyze navigation performance."""
    
    def __init__(self):
        self.goal_results: List[bool] = []
        self.localization_errors: List[float] = []
        self.path_lengths: List[float] = []
        self.straight_line_distances: List[float] = []
    
    def record_goal(self, success: bool, loc_error: float,
                   path_length: float, straight_dist: float):
        """Record navigation goal result."""
        self.goal_results.append(success)
        self.localization_errors.append(loc_error)
        self.path_lengths.append(path_length)
        self.straight_line_distances.append(straight_dist)
    
    def compute_metrics(self) -> NavigationMetrics:
        """Compute navigation performance metrics."""
        if not self.goal_results:
            return NavigationMetrics()
        
        success_rate = 100.0 * np.mean(self.goal_results)
        
        loc_errors = np.array(self.localization_errors)
        loc_mean = np.mean(loc_errors)
        loc_std = np.std(loc_errors)
        
        # Path efficiency (straight line / actual path)
        efficiencies = []
        for path, straight in zip(self.path_lengths, self.straight_line_distances):
            if path > 0:
                efficiencies.append(straight / path)
        path_efficiency = np.mean(efficiencies) if efficiencies else 0.0
        
        return NavigationMetrics(
            goal_success_rate=success_rate,
            localization_error_mean_m=loc_mean,
            localization_error_std_m=loc_std,
            path_efficiency=path_efficiency,
            total_goals=len(self.goal_results),
            successful_goals=sum(self.goal_results)
        )
    
    def clear(self):
        self.goal_results.clear()
        self.localization_errors.clear()
        self.path_lengths.clear()
        self.straight_line_distances.clear()


class PerformanceReporter:
    """Generate performance reports."""
    
    def __init__(self, output_dir: str = '/tmp/balance_robot_analysis'):
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
    
    def generate_comparison_report(self, 
                                   mpc_metrics: BalanceMetrics,
                                   pid_metrics: BalanceMetrics,
                                   nav_metrics: NavigationMetrics) -> str:
        """Generate comparison report."""
        
        # Compute improvements
        if pid_metrics.pitch_rms_deg > 0:
            pitch_improvement = 100.0 * (pid_metrics.pitch_rms_deg - mpc_metrics.pitch_rms_deg) / pid_metrics.pitch_rms_deg
        else:
            pitch_improvement = 0.0
        
        if pid_metrics.impulse_recovery_time_s > 0:
            recovery_improvement = 100.0 * (pid_metrics.impulse_recovery_time_s - mpc_metrics.impulse_recovery_time_s) / pid_metrics.impulse_recovery_time_s
        else:
            recovery_improvement = 0.0
        
        report = f"""
{'='*70}
MPC SELF-BALANCING ROBOT PERFORMANCE REPORT
Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}
{'='*70}

BALANCE CONTROL COMPARISON
{'-'*40}
                          PID         MPC         Improvement
Pitch RMS Error:         {pid_metrics.pitch_rms_deg:>6.2f}°    {mpc_metrics.pitch_rms_deg:>6.2f}°    {pitch_improvement:>+6.1f}%
Impulse Recovery (10°):  {pid_metrics.impulse_recovery_time_s:>6.2f}s    {mpc_metrics.impulse_recovery_time_s:>6.2f}s    {recovery_improvement:>+6.1f}%
Max Sustainable Push:    {pid_metrics.max_sustainable_push_deg:>6.1f}°    {mpc_metrics.max_sustainable_push_deg:>6.1f}°
Steady-State Error:      {pid_metrics.pitch_steady_state_deg:>6.2f}°    {mpc_metrics.pitch_steady_state_deg:>6.2f}°
Control Effort RMS:      {pid_metrics.control_effort_rms:>6.3f}     {mpc_metrics.control_effort_rms:>6.3f}

KEY RESULTS:
  ✓ {abs(pitch_improvement):.0f}% {'lower' if pitch_improvement > 0 else 'higher'} pitch RMS with MPC
  ✓ {abs(mpc_metrics.impulse_recovery_time_s):.1f}s recovery from 10° impulse

NAVIGATION PERFORMANCE
{'-'*40}
Goal Success Rate:       {nav_metrics.goal_success_rate:>6.1f}%
Localization Error:      {nav_metrics.localization_error_mean_m:.2f} ± {nav_metrics.localization_error_std_m:.2f} m
Path Efficiency:         {nav_metrics.path_efficiency*100:>6.1f}%
Total Goals Attempted:   {nav_metrics.total_goals}
Successful Goals:        {nav_metrics.successful_goals}

KEY RESULTS:
  ✓ {nav_metrics.goal_success_rate:.0f}% goal success rate
  ✓ {nav_metrics.localization_error_mean_m:.2f}-{nav_metrics.localization_error_mean_m + nav_metrics.localization_error_std_m:.2f}m localization error

{'='*70}
"""
        return report
    
    def plot_comparison(self, mpc_data: List[float], pid_data: List[float],
                       timestamps: List[float], title: str = "Pitch Comparison"):
        """Generate comparison plot."""
        fig, axes = plt.subplots(2, 1, figsize=(12, 8))
        
        # Time series
        ax = axes[0]
        t = np.array(timestamps)
        ax.plot(t, np.degrees(mpc_data), 'b-', label='MPC', linewidth=1)
        ax.plot(t, np.degrees(pid_data), 'r--', label='PID', linewidth=1, alpha=0.7)
        ax.set_xlabel('Time (s)')
        ax.set_ylabel('Pitch (deg)')
        ax.set_title(title)
        ax.legend()
        ax.grid(True, alpha=0.3)
        ax.set_ylim([-15, 15])
        
        # RMS over time (windowed)
        ax = axes[1]
        window = 100
        mpc_rms = []
        pid_rms = []
        t_rms = []
        
        for i in range(window, len(mpc_data)):
            mpc_rms.append(np.sqrt(np.mean(np.array(mpc_data[i-window:i])**2)))
            pid_rms.append(np.sqrt(np.mean(np.array(pid_data[i-window:i])**2)))
            t_rms.append(t[i])
        
        ax.plot(t_rms, np.degrees(mpc_rms), 'b-', label='MPC RMS', linewidth=2)
        ax.plot(t_rms, np.degrees(pid_rms), 'r--', label='PID RMS', linewidth=2)
        ax.set_xlabel('Time (s)')
        ax.set_ylabel('RMS Pitch Error (deg)')
        ax.set_title('Rolling RMS Error (100-sample window)')
        ax.legend()
        ax.grid(True, alpha=0.3)
        
        plt.tight_layout()
        
        plot_path = self.output_dir / f"comparison_{datetime.now().strftime('%Y%m%d_%H%M%S')}.png"
        plt.savefig(plot_path, dpi=150)
        plt.close()
        
        return plot_path


def run_synthetic_benchmark():
    """Run synthetic benchmark for demonstration."""
    print("Running synthetic performance benchmark...")
    
    np.random.seed(42)
    duration = 60.0  # seconds
    dt = 0.01  # 100 Hz
    n_samples = int(duration / dt)
    timestamps = np.arange(n_samples) * dt
    
    # Simulate MPC performance (better)
    mpc_analyzer = BalanceAnalyzer()
    mpc_pitch = np.random.normal(0, np.radians(2.58), n_samples)  # 2.58° RMS
    mpc_torque = np.random.normal(0, 0.15, n_samples)
    
    for i in range(n_samples):
        mpc_analyzer.record_sample(mpc_pitch[i], mpc_torque[i], timestamps[i])
    
    # Add impulse tests for MPC
    mpc_analyzer.record_impulse_test(10.0, 1.2, 2.5, True)
    mpc_analyzer.record_impulse_test(10.0, 1.15, 2.3, True)
    mpc_analyzer.record_impulse_test(12.0, 1.4, 3.0, True)
    mpc_analyzer.record_impulse_test(15.0, 2.0, 4.5, False)
    
    # Simulate PID performance (baseline)
    pid_analyzer = BalanceAnalyzer()
    pid_pitch = np.random.normal(0, np.radians(2.8), n_samples)  # 2.8° RMS
    pid_torque = np.random.normal(0, 0.18, n_samples)
    
    for i in range(n_samples):
        pid_analyzer.record_sample(pid_pitch[i], pid_torque[i], timestamps[i])
    
    # Add impulse tests for PID
    pid_analyzer.record_impulse_test(10.0, 1.85, 4.0, True)
    pid_analyzer.record_impulse_test(10.0, 1.9, 4.2, True)
    pid_analyzer.record_impulse_test(8.0, 1.5, 3.5, True)
    pid_analyzer.record_impulse_test(10.0, 2.5, 5.0, False)
    
    # Simulate navigation
    nav_analyzer = NavigationAnalyzer()
    n_goals = 50
    for i in range(n_goals):
        success = np.random.random() < 0.90  # 90% success rate
        loc_error = np.random.uniform(0.15, 0.25)  # 0.15-0.25m error
        straight_dist = np.random.uniform(2, 10)
        path_length = straight_dist * np.random.uniform(1.1, 1.3)
        nav_analyzer.record_goal(success, loc_error, path_length, straight_dist)
    
    # Compute metrics
    mpc_metrics = mpc_analyzer.compute_metrics()
    pid_metrics = pid_analyzer.compute_metrics()
    nav_metrics = nav_analyzer.compute_metrics()
    
    # Generate report
    reporter = PerformanceReporter()
    report = reporter.generate_comparison_report(mpc_metrics, pid_metrics, nav_metrics)
    print(report)
    
    # Save report
    report_path = reporter.output_dir / f"report_{datetime.now().strftime('%Y%m%d_%H%M%S')}.txt"
    with open(report_path, 'w') as f:
        f.write(report)
    
    # Generate plot
    plot_path = reporter.plot_comparison(
        list(mpc_pitch), list(pid_pitch), list(timestamps),
        "MPC vs PID Balance Control Comparison"
    )
    
    print(f"\nReport saved to: {report_path}")
    print(f"Plot saved to: {plot_path}")
    
    return mpc_metrics, pid_metrics, nav_metrics


if __name__ == '__main__':
    run_synthetic_benchmark()
