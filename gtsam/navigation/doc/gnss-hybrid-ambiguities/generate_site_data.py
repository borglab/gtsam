"""Run all 5 GTSAM hybrid GNSS examples and export JSON data for the local Plotly showcase website.

Author: Frank Dellaert
"""

import json
import os
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[4]
_NAV_EXAMPLES_DIR = str(REPO_ROOT / "python" / "gtsam" / "examples" / "navigation" / "gnss")
if _NAV_EXAMPLES_DIR not in sys.path:
    sys.path.insert(0, _NAV_EXAMPLES_DIR)

try:
    import gtsam
except ImportError:
    sys.path.insert(0, str(REPO_ROOT / "build" / "python"))
    import gtsam

import numpy as np
import gnss_hybrid_ambiguity as gha


def _corr(Q: np.ndarray) -> list:
    s = np.sqrt(np.maximum(np.diag(Q), 1e-30))
    return (Q / np.outer(s, s)).round(4).tolist()


def _slice_scenario(scen: gha.GnssScenario, n_ep: int) -> gha.GnssScenario:
    code_sub = {k: v for k, v in scen.code_obs.items() if k[2] < n_ep}
    phase_sub = {k: v for k, v in scen.phase_obs.items() if k[2] < n_ep}
    obs_amb_sub = {k: v for k, v in scen.obs_amb_edge.items() if k[2] < n_ep}
    used_edges = sorted(set(obs_amb_sub.values()))
    old_to_new = {old: new for new, old in enumerate(used_edges)}
    new_edges = [
        gha.AmbiguityEdge(
            index=new_idx, receiver=scen.amb_edges[old_idx].receiver,
            satellite=scen.amb_edges[old_idx].satellite, freq=scen.amb_edges[old_idx].freq,
            slip_id=scen.amb_edges[old_idx].slip_id, key=scen.amb_edges[old_idx].key,
            true_integer=scen.amb_edges[old_idx].true_integer,
            true_float=scen.amb_edges[old_idx].true_float,
        )
        for new_idx, old_idx in enumerate(used_edges)
    ]
    obs_amb_remapped = {k: old_to_new[v] for k, v in obs_amb_sub.items()}
    odom_sub = {k: v for k, v in scen.odom_obs.items() if k[2] < n_ep}
    base_sub = {k: v for k, v in scen.baseline_obs.items() if k[2] < n_ep}
    return gha.GnssScenario(
        n_receivers=scen.n_receivers, n_satellites=scen.n_satellites,
        n_epochs=n_ep, dt_sec=scen.dt_sec, frequencies=scen.frequencies,
        ref_ecef=scen.ref_ecef, r_enu_ecef=scen.r_enu_ecef,
        true_positions=scen.true_positions[:, :n_ep, :],
        true_clocks_m=scen.true_clocks_m[:, :n_ep],
        true_sat_pos=scen.true_sat_pos[:, :n_ep, :],
        coarse_sat_clk_m=scen.coarse_sat_clk_m[:, :n_ep],
        coarse_atm_m=scen.coarse_atm_m[:, :n_ep],
        true_delta_u_m=scen.true_delta_u_m[:, :n_ep, :],
        true_phi_r=scen.true_phi_r, true_phi_s=scen.true_phi_s,
        code_obs=code_sub, phase_obs=phase_sub, obs_amb_edge=obs_amb_remapped,
        amb_edges=new_edges, sigma_code=scen.sigma_code, sigma_phase=scen.sigma_phase,
        odom_obs=odom_sub, baseline_obs=base_sub,
    )


def _pack_mixture(res, scen, r_idx: int, t_idx: int, grid_n: int = 75, pad_m=None) -> dict:
    true_enu = gha.ecef_to_enu(scen.true_positions[r_idx, t_idx], scen.ref_ecef, scen.r_enu_ecef)
    flt_enu = gha.ecef_to_enu(res.float_positions[r_idx, t_idx], scen.ref_ecef, scen.r_enu_ecef)
    bie_enu = gha.ecef_to_enu(res.bie_positions[r_idx, t_idx], scen.ref_ecef, scen.r_enu_ecef)
    map_enu = gha.ecef_to_enu(res.map_positions[r_idx, t_idx], scen.ref_ecef, scen.r_enu_ecef)
    mix = gha.evaluate_2d_enu_mixture(
        res.mode_positions[:, r_idx, t_idx, :],
        res.cond_pos_covs[r_idx, t_idx],
        res.weights,
        scen.ref_ecef,
        scen.r_enu_ecef,
        grid_n=grid_n,
        pad_m=pad_m,
    )
    k_show = min(15, len(res.weights))
    return {
        "e_cm": ((mix["e_grid"] - true_enu[0]) * 100.0).round(3).tolist(),
        "n_cm": ((mix["n_grid"] - true_enu[1]) * 100.0).round(3).tolist(),
        "density": mix["density"].round(5).tolist(),
        "modes_e_cm": ((mix["means_enu"][:k_show, 0] - true_enu[0]) * 100.0).round(3).tolist(),
        "modes_n_cm": ((mix["means_enu"][:k_show, 1] - true_enu[1]) * 100.0).round(3).tolist(),
        "weights": res.weights[:k_show].round(5).tolist(),
        "float_en_cm": [round(float((flt_enu[0] - true_enu[0]) * 100), 3), round(float((flt_enu[1] - true_enu[1]) * 100), 3)],
        "bie_en_cm": [round(float((bie_enu[0] - true_enu[0]) * 100), 3), round(float((bie_enu[1] - true_enu[1]) * 100), 3)],
        "map_en_cm": [round(float((map_enu[0] - true_enu[0]) * 100), 3), round(float((map_enu[1] - true_enu[1]) * 100), 3)],
    }


def main():
    out = {}

    # Equivalence check
    scen_eq = gha.simulate_gnss_scenario(n_satellites=7, n_epochs=1, n_receivers=2, sigma_code=0.6, sigma_phase=0.004, seed=42)
    res_cut = gha.solve_gnss_hybrid(scen_eq, gauge="cut_space", k_best=15)
    res_tree = gha.solve_gnss_hybrid(scen_eq, gauge="spanning_tree", k_best=15)
    x_dd, _ = gha.solve_classical_dd_float(scen_eq, pivot_sat=0)
    out["equivalence"] = {
        "err_cut_dd_m": float(np.linalg.norm(res_cut.float_positions[1, 0] - x_dd)),
        "err_tree_dd_m": float(np.linalg.norm(res_tree.float_positions[1, 0] - x_dd)),
        "max_q_diff": float(np.max(np.abs(res_cut.Q_dd - res_tree.Q_dd))),
    }

    # Example 1: Single Epoch (Cold Start)
    print("Running Example 1 (Single Epoch)...")
    scen1 = gha.simulate_gnss_scenario(n_satellites=7, n_epochs=1, n_receivers=2, sigma_code=0.75, sigma_phase=0.004, seed=17)
    res1 = gha.solve_gnss_hybrid(scen1, gauge="cut_space", k_best=25)
    tp1 = scen1.true_positions[1, 0]
    out["ex1"] = {
        "cond_before": round(float(np.linalg.cond(res1.Q_dd)), 1),
        "cond_after": round(float(np.linalg.cond(res1.Q_z)), 2),
        "corr_before": _corr(res1.Q_dd),
        "corr_after": _corr(res1.Q_z),
        "mixture": _pack_mixture(res1, scen1, 1, 0, grid_n=85),
        "err_cm": {
            "spp": round(float(np.linalg.norm(res1.coarse_positions[1, 0] - tp1) * 100), 1),
            "float": round(float(np.linalg.norm(res1.float_positions[1, 0] - tp1) * 100), 1),
            "map": round(float(np.linalg.norm(res1.map_positions[1, 0] - tp1) * 100), 2),
            "bie": round(float(np.linalg.norm(res1.bie_positions[1, 0] - tp1) * 100), 2),
        },
    }

    # Example 2: Multi-Epoch Continuous Lock (T = 1..10)
    print("Running Example 2 (Multi-Epoch T=1..10)...")
    T_MAX = 10
    scen2 = gha.simulate_gnss_scenario(
        n_satellites=7, n_epochs=T_MAX, n_receivers=2, dt_sec=20.0,
        sigma_code=0.75, sigma_phase=0.004, odom_sigma=0.05, seed=17,
    )
    ex2_steps = []
    for n_ep in range(1, T_MAX + 1):
        sub = _slice_scenario(scen2, n_ep)
        r = gha.solve_gnss_hybrid(sub, gauge="cut_space", k_best=20, build_gtsam_hybrid=False)
        t_last = n_ep - 1
        tp = scen2.true_positions[1, t_last]
        ex2_steps.append({
            "T": n_ep,
            "w0": round(float(r.weights[0]), 5),
            "map_matches_truth": r.map_matches_truth,
            "err_spp_cm": round(float(np.linalg.norm(r.coarse_positions[1, t_last] - tp) * 100), 2),
            "err_float_cm": round(float(np.linalg.norm(r.float_positions[1, t_last] - tp) * 100), 2),
            "err_map_cm": round(float(np.linalg.norm(r.map_positions[1, t_last] - tp) * 100), 2),
            "err_bie_cm": round(float(np.linalg.norm(r.bie_positions[1, t_last] - tp) * 100), 2),
            "mixture": _pack_mixture(r, sub, 1, t_last, grid_n=70),
        })
    out["ex2"] = {"steps": ex2_steps}

    # Example 3: Multi-Epoch with +7 Cycle Slip
    print("Running Example 3 (Multi-Epoch with +7 Cycle Slip)...")
    SLIP_SAT, SLIP_EPOCH, SLIP_DELTA = 2, 4, +7
    scen3 = gha.simulate_gnss_scenario(
        n_satellites=7, n_epochs=10, n_receivers=2, dt_sec=20.0,
        sigma_code=0.75, sigma_phase=0.004, odom_sigma=0.05,
        slips=[(1, SLIP_SAT, SLIP_EPOCH, SLIP_DELTA)], seed=17,
    )
    res3_aware = gha.solve_gnss_hybrid(scen3, gauge="cut_space", k_best=20, build_gtsam_hybrid=False)

    # Naive unmodeled slip
    old_e = scen3.obs_amb_edge[(1, SLIP_SAT, 0, 0)]
    new_e = scen3.obs_amb_edge[(1, SLIP_SAT, SLIP_EPOCH, 0)]
    naive_obs = {k: (old_e if v == new_e else (v - 1 if v > new_e else v)) for k, v in scen3.obs_amb_edge.items()}
    naive_edges = [
        gha.AmbiguityEdge(
            index=(e.index - 1 if e.index > new_e else e.index),
            receiver=e.receiver, satellite=e.satellite, freq=e.freq,
            slip_id=e.slip_id, key=e.key, true_integer=e.true_integer, true_float=e.true_float,
        )
        for e in scen3.amb_edges if e.index != new_e
    ]
    scen3_naive = gha.GnssScenario(
        n_receivers=scen3.n_receivers, n_satellites=scen3.n_satellites,
        n_epochs=scen3.n_epochs, dt_sec=scen3.dt_sec, frequencies=scen3.frequencies,
        ref_ecef=scen3.ref_ecef, r_enu_ecef=scen3.r_enu_ecef,
        true_positions=scen3.true_positions, true_clocks_m=scen3.true_clocks_m,
        true_sat_pos=scen3.true_sat_pos, coarse_sat_clk_m=scen3.coarse_sat_clk_m,
        coarse_atm_m=scen3.coarse_atm_m, true_delta_u_m=scen3.true_delta_u_m,
        true_phi_r=scen3.true_phi_r, true_phi_s=scen3.true_phi_s,
        code_obs=scen3.code_obs, phase_obs=scen3.phase_obs,
        obs_amb_edge=naive_obs, amb_edges=naive_edges,
        sigma_code=scen3.sigma_code, sigma_phase=scen3.sigma_phase, odom_obs=scen3.odom_obs,
    )
    res3_naive = gha.solve_gnss_hybrid(scen3_naive, gauge="cut_space", k_best=20, build_gtsam_hybrid=False)

    rover_col = {
        e.index: col
        for col, e in enumerate(e for e in scen3.amb_edges if e.receiver >= 1)
    }
    new_col = rover_col[new_e]
    old_col = rover_col[old_e]
    new_row = int(np.where(res3_aware.D_cycle[:, new_col] != 0)[0][0])
    old_rows = np.where(res3_aware.D_cycle[:, old_col] != 0)[0]
    if len(old_rows) == 1 and int(old_rows[0]) != new_row:
        old_row = int(old_rows[0])
        rec_slip = int(res3_aware.dd_candidates[0, new_row] - res3_aware.dd_candidates[0, old_row])
        flt_slip = float(res3_aware.N_dd_hat[new_row] - res3_aware.N_dd_hat[old_row])
    else:
        rec_slip = int(res3_aware.dd_candidates[0, new_row])
        flt_slip = float(res3_aware.N_dd_hat[new_row])

    out["ex3"] = {
        "slip_epoch": SLIP_EPOCH,
        "slip_sat": SLIP_SAT,
        "true_slip": SLIP_DELTA,
        "float_slip": round(flt_slip, 3),
        "recovered_slip": rec_slip,
        "map_matches_truth": res3_aware.map_matches_truth,
        "epochs": list(range(scen3.n_epochs)),
        "naive_err_cm": [round(float(np.linalg.norm(res3_naive.map_positions[1, t] - scen3.true_positions[1, t]) * 100), 2) for t in range(scen3.n_epochs)],
        "aware_float_cm": [round(float(np.linalg.norm(res3_aware.float_positions[1, t] - scen3.true_positions[1, t]) * 100), 2) for t in range(scen3.n_epochs)],
        "aware_map_cm": [round(float(np.linalg.norm(res3_aware.map_positions[1, t] - scen3.true_positions[1, t]) * 100), 2) for t in range(scen3.n_epochs)],
        "mixture": _pack_mixture(res3_aware, scen3, 1, scen3.n_epochs - 1, grid_n=75, pad_m=0.025),
    }

    # Ambitious Example 4: Cooperative Multi-Rover Network (R=3: Base + 2 Rovers, S=8, T=8)
    print("Running Ambitious Example 4 (Multi-Rover R=3, S=8)...")
    scen4 = gha.simulate_gnss_scenario(
        n_satellites=8, n_epochs=8, n_receivers=3, dt_sec=20.0,
        sigma_code=0.65, sigma_phase=0.004, odom_sigma=0.05, baseline_sigma=0.08, seed=31,
    )
    res4 = gha.solve_gnss_hybrid(scen4, gauge="cut_space", k_best=20, build_gtsam_hybrid=False)
    r1_true = gha.ecef_to_enu(scen4.true_positions[1], scen4.ref_ecef, scen4.r_enu_ecef)
    r2_true = gha.ecef_to_enu(scen4.true_positions[2], scen4.ref_ecef, scen4.r_enu_ecef)
    r1_map = gha.ecef_to_enu(res4.map_positions[1], scen4.ref_ecef, scen4.r_enu_ecef)
    r2_map = gha.ecef_to_enu(res4.map_positions[2], scen4.ref_ecef, scen4.r_enu_ecef)
    r1_flt = gha.ecef_to_enu(res4.float_positions[1], scen4.ref_ecef, scen4.r_enu_ecef)
    r2_flt = gha.ecef_to_enu(res4.float_positions[2], scen4.ref_ecef, scen4.r_enu_ecef)
    out["ex4"] = {
        "n_receivers": 3,
        "n_satellites": 8,
        "n_cycles": int(res4.D_cycle.shape[0]),
        "n_gauge": int(res4.B_cut.shape[0]),
        "cond_before": round(float(np.linalg.cond(res4.Q_dd)), 1),
        "cond_after": round(float(np.linalg.cond(res4.Q_z)), 2),
        "w0": round(float(res4.weights[0]), 5),
        "map_matches_truth": res4.map_matches_truth,
        "r1_true_enu": r1_true.round(3).tolist(),
        "r2_true_enu": r2_true.round(3).tolist(),
        "r1_map_enu": r1_map.round(3).tolist(),
        "r2_map_enu": r2_map.round(3).tolist(),
        "r1_err_float_cm": [round(float(np.linalg.norm(r1_flt[t] - r1_true[t]) * 100), 2) for t in range(8)],
        "r1_err_map_cm": [round(float(np.linalg.norm(r1_map[t] - r1_true[t]) * 100), 2) for t in range(8)],
        "r2_err_float_cm": [round(float(np.linalg.norm(r2_flt[t] - r2_true[t]) * 100), 2) for t in range(8)],
        "r2_err_map_cm": [round(float(np.linalg.norm(r2_map[t] - r2_true[t]) * 100), 2) for t in range(8)],
    }

    # Ambitious Example 5: Dual-Frequency (L1 + L2) Urban Canyon Dropout & Re-Acquisition (16 epochs)
    print("Running Ambitious Example 5 (Dual-Frequency L1+L2 Urban Canyon Dropout)...")
    dropouts5 = [
        (1, 3, 5, 9),   # Sat 3 blocked during canyon epochs 5..9
        (1, 5, 5, 9),   # Sat 5 blocked during canyon epochs 5..9
        (1, 6, 6, 10),  # Sat 6 blocked during canyon epochs 6..10
    ]
    slips5 = [
        (1, 1, 6, +11), # Slip on Sat 1 entering canyon
        (1, 2, 10, -5), # Slip on Sat 2 exiting canyon
    ]
    scen5 = gha.simulate_gnss_scenario(
        n_satellites=8, n_epochs=16, n_receivers=2, dt_sec=12.0,
        frequencies=("L1", "L2"), sigma_code=0.8, sigma_phase=0.004,
        odom_sigma=0.04, slips=slips5, dropouts=dropouts5, seed=55,
    )
    res5 = gha.solve_gnss_hybrid(scen5, gauge="cut_space", k_best=20, build_gtsam_hybrid=False)
    t5_true = gha.ecef_to_enu(scen5.true_positions[1], scen5.ref_ecef, scen5.r_enu_ecef)
    t5_spp = gha.ecef_to_enu(res5.coarse_positions[1], scen5.ref_ecef, scen5.r_enu_ecef)
    t5_flt = gha.ecef_to_enu(res5.float_positions[1], scen5.ref_ecef, scen5.r_enu_ecef)
    t5_map = gha.ecef_to_enu(res5.map_positions[1], scen5.ref_ecef, scen5.r_enu_ecef)
    vis_sats = [
        sum(1 for s in range(scen5.n_satellites) if (1, s, t, 0) in scen5.code_obs)
        for t in range(scen5.n_epochs)
    ]
    out["ex5"] = {
        "n_epochs": scen5.n_epochs,
        "n_cycles": int(res5.D_cycle.shape[0]),
        "n_amb_edges": len(scen5.amb_edges),
        "cond_before": round(float(np.linalg.cond(res5.Q_dd)), 1),
        "cond_after": round(float(np.linalg.cond(res5.Q_z)), 2),
        "w0": round(float(res5.weights[0]), 5),
        "map_matches_truth": res5.map_matches_truth,
        "epochs": list(range(scen5.n_epochs)),
        "visible_sats": vis_sats,
        "true_enu": t5_true.round(3).tolist(),
        "map_enu": t5_map.round(3).tolist(),
        "err_spp_cm": [round(float(np.linalg.norm(t5_spp[t] - t5_true[t]) * 100), 2) for t in range(scen5.n_epochs)],
        "err_float_cm": [round(float(np.linalg.norm(t5_flt[t] - t5_true[t]) * 100), 2) for t in range(scen5.n_epochs)],
        "err_map_cm": [round(float(np.linalg.norm(t5_map[t] - t5_true[t]) * 100), 2) for t in range(scen5.n_epochs)],
    }

    # Real-World Example 6: NOAA CORS ZOA1 -> P222 (5.96 km baseline, real GPS L1+L2 RINEX)
    print("Running Real-World Example 6 (NOAA CORS ZOA1 -> P222, 5.96 km, L1+L2)...")
    import real_rinex_example as rre
    real_steps = []
    for n_ep in (1, 2, 4, 8, 12):
        d = rre.run_real_cors_example("/tmp/cors_rinex", n_epochs=n_ep)
        real_steps.append({
            "T": n_ep,
            "w0": d["mixture"]["weights"][0],
            "horiz_spp_cm": round(float(np.hypot(d["enu_err_cm"]["spp"][0], d["enu_err_cm"]["spp"][1])), 2),
            "horiz_float_cm": round(float(np.hypot(d["enu_err_cm"]["float"][0], d["enu_err_cm"]["float"][1])), 2),
            "horiz_map_cm": round(float(np.hypot(d["enu_err_cm"]["map"][0], d["enu_err_cm"]["map"][1])), 2),
            "horiz_bie_cm": round(float(np.hypot(d["enu_err_cm"]["bie"][0], d["enu_err_cm"]["bie"][1])), 2),
            "enu_map_cm": d["enu_err_cm"]["map"],
            "enu_float_cm": d["enu_err_cm"]["float"],
        })
    real_t1 = rre.run_real_cors_example("/tmp/cors_rinex", n_epochs=1)
    real_t12 = rre.run_real_cors_example("/tmp/cors_rinex", n_epochs=12)
    out["ex6_real"] = {
        "station_base": real_t12["station_base"],
        "station_rover": real_t12["station_rover"],
        "date": real_t12["date"],
        "baseline_km": real_t12["baseline_km"],
        "n_sats": real_t12["n_sats"],
        "prns": real_t12["prns"],
        "n_cycles": real_t12["n_cycles"],
        "cond_before": real_t1["cond_before"],
        "cond_after": real_t1["cond_after"],
        "steps": real_steps,
        "mixture_t1": real_t1["mixture"],
    }

    # End-to-end C++ gtsam.Lattice timing benchmark (LLL vs KZ) across all 6 GNSS scenarios
    import time, gtsam
    def _time_lattice(Q_dd, N_dd_hat, k_best=25, reps=5):
        out_t = {}
        for name, red in (("lll", gtsam.LatticeReduction.LLL), ("kz", gtsam.LatticeReduction.KZ)):
            tr, ts = [], []
            for _ in range(reps):
                t0 = time.perf_counter()
                lat = gtsam.Lattice.FromCovariance(Q_dd, red)
                t1 = time.perf_counter()
                _ = lat.kClosestIntegers(N_dd_hat, k_best)
                t2 = time.perf_counter()
                tr.append((t1 - t0) * 1e6)
                ts.append((t2 - t1) * 1e6)
            mr, ms = float(np.median(tr)), float(np.median(ts))
            out_t[f"{name}_reduce_us"] = round(mr, 1)
            out_t[f"{name}_search_us"] = round(ms, 1)
            out_t[f"{name}_total_us"] = round(mr + ms, 1)
        return out_t

    res2_full = gha.solve_gnss_hybrid(scen2, gauge="cut_space", k_best=25, build_gtsam_hybrid=False)
    out["lattice_bench"] = [
        {"name": "Ex 1: Single Epoch (n=6)", "n": int(res1.Q_dd.shape[0]), **_time_lattice(res1.Q_dd, res1.N_dd_hat)},
        {"name": "Ex 2: Multi-Epoch (n=6)", "n": int(res2_full.Q_dd.shape[0]), **_time_lattice(res2_full.Q_dd, res2_full.N_dd_hat)},
        {"name": "Ex 3: Cycle Slip (n=7)", "n": int(res3_aware.Q_dd.shape[0]), **_time_lattice(res3_aware.Q_dd, res3_aware.N_dd_hat)},
        {"name": "Ex 4: Multi-Rover (n=14)", "n": int(res4.Q_dd.shape[0]), **_time_lattice(res4.Q_dd, res4.N_dd_hat)},
        {"name": "Ex 5: Canyon L1+L2 (n=24)", "n": int(res5.Q_dd.shape[0]), **_time_lattice(res5.Q_dd, res5.N_dd_hat)},
        {"name": "Ex 6: Real CORS (n=14)", "n": real_t1["n_cycles"], **real_t1["timing_us"]},
    ]
    print("C++ gtsam.Lattice End-to-End Benchmarks (us, K=25):")
    for row in out["lattice_bench"]:
        print(f"  {row['name']:26s} | LLL: {row['lll_reduce_us']:7.1f} + {row['lll_search_us']:5.1f} = {row['lll_total_us']:7.1f} us | "
              f"KZ: {row['kz_reduce_us']:7.1f} + {row['kz_search_us']:5.1f} = {row['kz_total_us']:7.1f} us")

    out_path = Path(__file__).resolve().parent / "data" / "examples_data.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(out, f)
    print(f"Exported all 5 examples to {out_path} ({out_path.stat().st_size / 1024:.1f} KB)")
    print("Ex4 Multi-Rover MAP==truth:", out["ex4"]["map_matches_truth"], "w0:", out["ex4"]["w0"], "final err (cm):", out["ex4"]["r1_err_map_cm"][-1], out["ex4"]["r2_err_map_cm"][-1])
    print("Ex5 Dual-Freq Canyon MAP==truth:", out["ex5"]["map_matches_truth"], "w0:", out["ex5"]["w0"], "max MAP err (cm):", max(out["ex5"]["err_map_cm"]))


if __name__ == "__main__":
    main()
