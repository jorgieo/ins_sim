"""How likely an INS-guided landing is after a longer and longer flight without aiding."""

import numpy as np

from ins_sim.config import default_imu_spec_path
from ins_sim.config.checks import read_mission_text
from ins_sim.evaluation.covariance import covariance_analysis
from ins_sim.evaluation.landing import landing_assessment, landing_prediction
from ins_sim.evaluation.monte_carlo import run_monte_carlo
from ins_sim.sensors.imu import load_imu_spec
from ins_sim.trajectory.kinematics import build_trajectory_from_config

# Straight in from the west to runway 08 at BQN, starting farther and farther out
MISSION = """
format: 2
simulation_time: {{dt_s: 1.0}}
start:
  airborne: {{lat_deg: 18.3, lon_deg: {lon_deg}, alt_ft: 5000, heading_deg: 80, speed_kt: 200}}
phases:
  - type: landing
    runway: {{airport: TJBQ, runway: "08"}}
    approach: {{speed_kt: 140}}
    touchdown: {{speed_kt: 125}}
"""
N_TRIALS = 100
spec = load_imu_spec(str(default_imu_spec_path()))

rows = []
for lon_deg in (-67.6, -68.2, -69.3):
    truth = build_trajectory_from_config(read_mission_text(MISSION.format(lon_deg=lon_deg))).truth
    predicted, = landing_prediction(truth, covariance_analysis(truth, spec))
    trials, = landing_assessment(truth, run_monte_carlo(truth, spec, N_TRIALS, seed=42))
    gate, (low, high) = trials.gate, trials.interval
    # First-order spreads, back from angles to metres at the gate
    across, off_path = gate.distance * np.sqrt(np.diag(predicted.cov_angles))
    rows.append(f"{gate.t / 60:5.0f} min {across:9.0f} m {off_path:9.0f} m {predicted.probability:10.1%}"
                f"   {trials.probability:4.0%} ({low:.0%} to {high:.0%})")

across_max = gate.distance * np.tan(gate.azimuth_limit)
glide = np.arctan2(gate.height, gate.distance)
low_m, high_m = gate.distance * np.tan(glide + gate.elevation_limit * np.array([-1, 1])) - gate.height
print(f"The gate is {gate.distance:.0f} m from the aim point and {gate.height:.0f} m above it.")
print(f"Within the limits: {across_max:.0f} m to either side, {-low_m:.0f} m low to {high_m:.0f} m high\n")
print("               1-sigma error at the gate             P(success)")
print(f"     Time      across  glide path  predicted   {N_TRIALS} trials (95% interval)")
print("\n".join(rows))
