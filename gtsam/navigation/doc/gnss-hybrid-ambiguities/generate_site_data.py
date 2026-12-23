"""Run all 5 GTSAM hybrid GNSS examples and export JSON data for the local Plotly showcase website.

Author: Frank Dellaert
"""

import argparse
from dataclasses import replace
import json
import time
from pathlib import Path

import numpy as np

import gtsam
from gtsam.examples.navigation.gnss import gnss_hybrid_ambiguity as gha
from gtsam.examples.navigation.gnss import real_rinex_example as rre


def _corr(Q: np.ndarray) -> list:
    s = np.sqrt(np.maximum(np.diag(Q), 1e-30))
    return (Q / np.outer(s, s)).round(4).tolist()


def _pack_mixture(res, scen, r_idx: int, t_idx: int, grid_n: int = 75, pad_m=None) -> dict:
    true_enu = gtsam.gnss.enuFromEcef(scen.true_positions[r_idx, t_idx], scen.ref_ecef, scen.enu_R_ecef)
    flt_enu = gtsam.gnss.enuFromEcef(res.float_positions[r_idx, t_idx], scen.ref_ecef, scen.enu_R_ecef)
    bie_enu = gtsam.gnss.enuFromEcef(res.bie_positions[r_idx, t_idx], scen.ref_ecef, scen.enu_R_ecef)
    map_enu = gtsam.gnss.enuFromEcef(res.map_positions[r_idx, t_idx], scen.ref_ecef, scen.enu_R_ecef)
    mix = gha.evaluate_2d_enu_mixture(
        res.mode_positions[:, r_idx, t_idx, :],
        res.cond_pos_covs[r_idx, t_idx],
        res.weights,
        scen.ref_ecef,
        scen.enu_R_ecef,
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


def main(synthetic_only=False):
    out = {}

    # Equivalence check
    scen_eq = gha.GnssScenario.Atlanta(1, 15.0, code_sigma=0.6, seed=42)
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
    scen1 = gha.GnssScenario.Atlanta(1, 15.0, code_sigma=0.75, seed=17)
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
    scen2 = gha.GnssScenario.Atlanta(T_MAX, 20.0, code_sigma=0.75, odom_sigma=0.05, seed=17)
    ex2_steps = []
    for n_ep in range(1, T_MAX + 1):
        sub = gha.slice_scenario(scen2, n_ep)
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
    scen3 = gha.GnssScenario.Atlanta(
        10,
        20.0,
        code_sigma=0.75,
        odom_sigma=0.05,
        slips=[(1, SLIP_SAT, SLIP_EPOCH, SLIP_DELTA)],
        seed=17,
    )
    res3_aware = gha.solve_gnss_hybrid(scen3, gauge="cut_space", k_best=20, build_gtsam_hybrid=False)

    # Naive unmodeled slip
    old_e = scen3.obs_amb_edge[(1, SLIP_SAT, 0, 0)]
    new_e = scen3.obs_amb_edge[(1, SLIP_SAT, SLIP_EPOCH, 0)]
    naive_obs = {k: (old_e if v == new_e else (v - 1 if v > new_e else v)) for k, v in scen3.obs_amb_edge.items()}
    naive_edges = [replace(e, index=i) for i, e in enumerate(
        e for e in scen3.amb_edges if e.index != new_e
    )]
    scen3_naive = replace(scen3, obs_amb_edge=naive_obs, amb_edges=naive_edges)
    res3_naive = gha.solve_gnss_hybrid(scen3_naive, gauge="cut_space", k_best=20, build_gtsam_hybrid=False)

    sd_edges, sd_obs = gha.single_difference_ambiguities(scen3)
    contrast = np.zeros(len(sd_edges))
    contrast[sd_obs[(1, SLIP_SAT, SLIP_EPOCH, 0)]] = 1.0
    contrast[sd_obs[(1, SLIP_SAT, 0, 0)]] = -1.0
    coefficients = np.linalg.lstsq(res3_aware.D_cycle.T, contrast, rcond=None)[0]
    rec_slip = int(round(coefficients @ res3_aware.dd_candidates[0]))
    flt_slip = float(contrast @ res3_aware.N_tilde_hat)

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
    scen4 = gha.GnssScenario.Atlanta(
        8,
        20.0,
        satellites=8,
        rovers=2,
        code_sigma=0.65,
        odom_sigma=0.05,
        baseline_sigma=0.08,
        seed=31,
    )
    res4 = gha.solve_gnss_hybrid(scen4, gauge="cut_space", k_best=20, build_gtsam_hybrid=False)
    r1_true = gtsam.gnss.enuFromEcef(scen4.true_positions[1], scen4.ref_ecef, scen4.enu_R_ecef)
    r2_true = gtsam.gnss.enuFromEcef(scen4.true_positions[2], scen4.ref_ecef, scen4.enu_R_ecef)
    r1_map = gtsam.gnss.enuFromEcef(res4.map_positions[1], scen4.ref_ecef, scen4.enu_R_ecef)
    r2_map = gtsam.gnss.enuFromEcef(res4.map_positions[2], scen4.ref_ecef, scen4.enu_R_ecef)
    r1_flt = gtsam.gnss.enuFromEcef(res4.float_positions[1], scen4.ref_ecef, scen4.enu_R_ecef)
    r2_flt = gtsam.gnss.enuFromEcef(res4.float_positions[2], scen4.ref_ecef, scen4.enu_R_ecef)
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
    scen5 = gha.GnssScenario.Atlanta(
        16,
        12.0,
        satellites=8,
        dual_frequency=True,
        code_sigma=0.8,
        odom_sigma=0.04,
        slips=slips5,
        dropouts=dropouts5,
        seed=55,
    )
    res5 = gha.solve_gnss_hybrid(scen5, gauge="cut_space", k_best=20, build_gtsam_hybrid=False)
    t5_true = gtsam.gnss.enuFromEcef(scen5.true_positions[1], scen5.ref_ecef, scen5.enu_R_ecef)
    t5_spp = gtsam.gnss.enuFromEcef(res5.coarse_positions[1], scen5.ref_ecef, scen5.enu_R_ecef)
    t5_flt = gtsam.gnss.enuFromEcef(res5.float_positions[1], scen5.ref_ecef, scen5.enu_R_ecef)
    t5_map = gtsam.gnss.enuFromEcef(res5.map_positions[1], scen5.ref_ecef, scen5.enu_R_ecef)
    vis_sats = [
        sum(1 for s in range(scen5.n_satellites) if (1, s, t, 0) in scen5.obs_amb_edge)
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

    out_path = Path(__file__).resolve().parent / "data" / "examples_data.json"
    if synthetic_only:
        # Preserve the published CORS results and timing benchmarks offline.
        _write_results(out_path, json.loads(out_path.read_text()) | out)
        return

    # Real-World Example 6: NOAA CORS ZOA1 -> P222 (5.96 km baseline, real GPS L1+L2 RINEX)
    print("Running Real-World Example 6 (NOAA CORS ZOA1 -> P222, 5.96 km, L1+L2)...")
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

    _write_results(out_path, out)


def _write_results(out_path, out):
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(out, f)
    print(f"Exported all 5 examples to {out_path} ({out_path.stat().st_size / 1024:.1f} KB)")
    print("Ex4 Multi-Rover MAP==truth:", out["ex4"]["map_matches_truth"], "w0:", out["ex4"]["w0"], "final err (cm):", out["ex4"]["r1_err_map_cm"][-1], out["ex4"]["r2_err_map_cm"][-1])
    print("Ex5 Dual-Freq Canyon MAP==truth:", out["ex5"]["map_matches_truth"], "w0:", out["ex5"]["w0"], "max MAP err (cm):", max(out["ex5"]["err_map_cm"]))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--synthetic-only", action="store_true",
                        help="Refresh synthetic results in the published JSON without CORS files.")
    main(parser.parse_args().synthetic_only)
