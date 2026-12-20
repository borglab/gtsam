"""Real-data GNSS example: NOAA CORS ZOA1 (base) -> P222 (rover), Fremont, CA.

Parses real RINEX 2.11 GPS broadcast ephemerides (brdc0180.26n) and dual-station
observations (zoa10180.26o, p2220180.26o) with zero external GNSS dependencies,
then estimates the baseline using clock-projected double difference pseudorange and
carrier-phase factors with an AmbiguityCutSpaceFactor.

Author: Frank Dellaert
"""

from __future__ import annotations

import datetime
import math
import sys
import time
from pathlib import Path
from typing import Dict, List, Tuple

REPO_ROOT = Path(__file__).resolve().parents[4]
_NAV_EXAMPLES_DIR = str(REPO_ROOT / "python" / "gtsam" / "examples" / "navigation" / "gnss")
if _NAV_EXAMPLES_DIR not in sys.path:
    sys.path.insert(0, _NAV_EXAMPLES_DIR)

import numpy as np
try:
    import gtsam
except ImportError:
    sys.path.insert(0, str(REPO_ROOT / "build" / "python"))
    import gtsam
from gtsam.symbol_shorthand import B, C, N, U, X

import gnss_hybrid_ambiguity as gha

MU_GPS = 3.986005e14
OMGE_GPS = 7.2921151467e-5
C_LIGHT = 299792458.0
LAM_L1 = C_LIGHT / 1575.42e6
LAM_L2 = C_LIGHT / 1227.60e6


def _to_float(s: str) -> float:
    return float(s.replace("D", "E").replace("d", "e"))


def _ymd_hms_to_gpst(year: int, month: int, day: int, hour: int, minute: int, sec: float) -> Tuple[int, float]:
    if year < 80:
        year += 2000
    elif year < 100:
        year += 1900
    dt = datetime.datetime(year, month, day, hour, minute, int(sec), tzinfo=datetime.timezone.utc)
    gps_epoch = datetime.datetime(1980, 1, 6, 0, 0, 0, tzinfo=datetime.timezone.utc)
    delta = (dt - gps_epoch).total_seconds() + (sec - int(sec))
    week = int(delta // 604800)
    tow = delta - week * 604800.0
    return week, tow


def parse_rinex_nav(path: str) -> Dict[int, List[dict]]:
    """Parse GPS RINEX 2.11 broadcast navigation file."""
    ephs: Dict[int, List[dict]] = {}
    with open(path, "r", encoding="ascii", errors="ignore") as f:
        lines = f.readlines()
    idx = 0
    while idx < len(lines) and "END OF HEADER" not in lines[idx]:
        idx += 1
    idx += 1

    while idx + 7 < len(lines):
        l0 = lines[idx]
        if not l0.strip():
            idx += 1
            continue
        prn = int(l0[0:2])
        yr = int(l0[3:5])
        mo = int(l0[6:8])
        dy = int(l0[9:11])
        hr = int(l0[12:14])
        mn = int(l0[15:17])
        sc = float(l0[17:22])
        _, toc = _ymd_hms_to_gpst(yr, mo, dy, hr, mn, sc)
        af0 = _to_float(l0[22:41])
        af1 = _to_float(l0[41:60])
        af2 = _to_float(l0[60:79])

        def vals(line: str) -> List[float]:
            out = []
            for k in range(4):
                seg = line[3 + 19 * k : 3 + 19 * (k + 1)]
                out.append(_to_float(seg) if seg.strip() else 0.0)
            return out

        l1 = vals(lines[idx + 1])  # iode, crs, deln, M0
        l2 = vals(lines[idx + 2])  # cuc, e, cus, sqrtA
        l3 = vals(lines[idx + 3])  # toe, cic, OMG0, cis
        l4 = vals(lines[idx + 4])  # i0, crc, omg, OMGd
        l5 = vals(lines[idx + 5])  # idot, ...
        l6 = vals(lines[idx + 6])  # sva, svh, tgd, ...
        eph = dict(
            prn=prn, toc=toc, af0=af0, af1=af1, af2=af2,
            crs=l1[1], deln=l1[2], M0=l1[3],
            cuc=l2[0], e=l2[1], cus=l2[2], sqrtA=l2[3],
            toe=l3[0], cic=l3[1], OMG0=l3[2], cis=l3[3],
            i0=l4[0], crc=l4[1], omg=l4[2], OMGd=l4[3],
            idot=l5[0], svh=l6[1], tgd=l6[2],
        )
        if eph["svh"] == 0.0:
            ephs.setdefault(prn, []).append(eph)
        idx += 8
    return ephs


def sd_measurement_from_raw(raw_rover: float, raw_base: float,
                            sclk_rover: float, sclk_base: float) -> float:
    """Convert raw rover-minus-base measurement to geometry+rx-clock SD measurement.

    GTSAM raw models follow z = g(p_sat, p_rx) + c*(b_rx - b_sat) [+ lam*N], so
    raw_rover - raw_base contains -c*(b_sat,R - b_sat,B). Adding
    c*(b_sat,R - b_sat,B) removes the differential satellite clock term.
    """
    return (raw_rover - raw_base) + C_LIGHT * (sclk_rover - sclk_base)


def sat_pos_clk(ephs: Dict[int, List[dict]], prn: int, t_rx: float, pr_approx: float) -> Tuple[np.ndarray, float]:
    """Compute GPS satellite transmission-time ECEF position and clock bias [s].

    Returns the unrotated transmit-frame ECEF position because
    gtsam.gnss.geometricRange applies the first-order Sagnac Earth-rotation
    correction internally.
    """
    t_tx = t_rx - pr_approx / C_LIGHT
    eph = min(ephs[prn], key=lambda e: abs(t_tx - e["toe"]))

    # Clock bias (with relativistic term)
    dt_c = t_tx - eph["toc"]
    if dt_c > 302400: dt_c -= 604800
    elif dt_c < -302400: dt_c += 604800

    tk = t_tx - eph["toe"]
    if tk > 302400: tk -= 604800
    elif tk < -302400: tk += 604800

    A = eph["sqrtA"] ** 2
    n = math.sqrt(MU_GPS / (A ** 3)) + eph["deln"]
    M = eph["M0"] + n * tk
    E = M
    for _ in range(10):
        E = M + eph["e"] * math.sin(E)

    sinE, cosE = math.sin(E), math.cos(E)
    v = math.atan2(math.sqrt(1.0 - eph["e"] ** 2) * sinE, cosE - eph["e"])
    phi = v + eph["omg"]
    s2p, c2p = math.sin(2.0 * phi), math.cos(2.0 * phi)
    u = phi + eph["cus"] * s2p + eph["cuc"] * c2p
    r = A * (1.0 - eph["e"] * cosE) + eph["crs"] * s2p + eph["crc"] * c2p
    i = eph["i0"] + eph["idot"] * tk + eph["cis"] * s2p + eph["cic"] * c2p

    x_orb = r * math.cos(u)
    y_orb = r * math.sin(u)
    omg_k = eph["OMG0"] + (eph["OMGd"] - OMGE_GPS) * tk - OMGE_GPS * eph["toe"]
    co, so, ci, si = math.cos(omg_k), math.sin(omg_k), math.cos(i), math.sin(i)
    pos_tx = np.array([
        x_orb * co - y_orb * ci * so,
        x_orb * so + y_orb * ci * co,
        y_orb * si,
    ])
    dt_rel = -4.442807633e-10 * eph["e"] * eph["sqrtA"] * sinE
    clk = eph["af0"] + eph["af1"] * dt_c + eph["af2"] * dt_c * dt_c + dt_rel - eph["tgd"]
    return pos_tx, clk


def parse_rinex_obs(path: str, max_epochs: int = 25) -> Tuple[np.ndarray, Dict[float, Dict[int, Dict[str, float]]]]:
    """Parse GPS observations from a RINEX 2.11 observation file."""
    approx_xyz = np.zeros(3)
    obs_types: List[str] = []
    epochs: Dict[float, Dict[int, Dict[str, float]]] = {}

    with open(path, "r", encoding="ascii", errors="ignore") as f:
        lines = f.readlines()

    idx = 0
    while idx < len(lines):
        line = lines[idx]
        if "APPROX POSITION XYZ" in line:
            approx_xyz = np.array([float(x) for x in line[:60].split()[:3]])
        elif "# / TYPES OF OBSERV" in line:
            parts = line[:60].split()
            if not obs_types:
                obs_types.extend(parts[1:])
            else:
                obs_types.extend(parts)
        elif "END OF HEADER" in line:
            idx += 1
            break
        idx += 1

    n_types = len(obs_types)
    lines_per_sat = (n_types + 4) // 5

    while idx < len(lines) and len(epochs) < max_epochs:
        hdr = lines[idx]
        if len(hdr) < 32 or not hdr[:26].strip():
            idx += 1
            continue
        try:
            yr = int(hdr[1:3])
            mo = int(hdr[4:6])
            dy = int(hdr[7:9])
            hr = int(hdr[10:12])
            mn = int(hdr[13:15])
            sc = float(hdr[15:26])
            flag = int(hdr[28:29])
            nsat = int(hdr[29:32])
        except ValueError:
            idx += 1
            continue
        if flag != 0:
            idx += 1
            continue

        # Read satellite list (may wrap across multiple header lines if > 12 sats)
        sat_str = hdr[32:68].rstrip()
        idx += 1
        while len(sat_str) < 3 * nsat and idx < len(lines):
            sat_str += lines[idx][32:68].rstrip()
            idx += 1
        sats = [sat_str[3 * k : 3 * k + 3].strip() for k in range(nsat)]
        _, tow = _ymd_hms_to_gpst(yr, mo, dy, hr, mn, sc)
        tow = round(tow, 3)

        ep_data: Dict[int, Dict[str, float]] = {}
        for sat_code in sats:
            raw_vals = []
            for _ in range(lines_per_sat):
                if idx >= len(lines):
                    break
                ln = lines[idx]
                idx += 1
                for k in range(5):
                    chunk = ln[16 * k : 16 * k + 14].strip()
                    raw_vals.append(float(chunk) if chunk else math.nan)
            if sat_code.startswith("G"):
                prn = int(sat_code[1:])
                rec = {}
                for t_i, t_name in enumerate(obs_types):
                    if t_i < len(raw_vals) and math.isfinite(raw_vals[t_i]) and raw_vals[t_i] != 0.0:
                        rec[t_name] = raw_vals[t_i]
                if "C1" in rec and "L1" in rec:
                    ep_data[prn] = rec
        if ep_data:
            epochs[tow] = ep_data
    return approx_xyz, epochs


def run_real_cors_example(rinex_dir: str = "/tmp/cors_rinex", n_epochs: int = 12) -> dict:
    """Solve real NOAA CORS ZOA1 (base) -> P222 (rover) L1+L2 carrier phase with C++ GTSAM factors."""
    ephs = parse_rinex_nav(f"{rinex_dir}/brdc0180.26n")
    zoa1_xyz, zoa1_obs = parse_rinex_obs(f"{rinex_dir}/zoa10180.26o", max_epochs=n_epochs + 2)
    p222_xyz, p222_obs = parse_rinex_obs(f"{rinex_dir}/p2220180.26o", max_epochs=n_epochs + 2)

    common_tows = sorted(set(zoa1_obs.keys()) & set(p222_obs.keys()))[:n_epochs]
    # Keep GPS satellites present in ALL epochs at BOTH stations with valid C1, L1, P2, L2 and ephemeris
    common_prns = sorted(
        prn for prn in set(zoa1_obs[common_tows[0]].keys()) & set(p222_obs[common_tows[0]].keys())
        if prn in ephs and all(
            prn in zoa1_obs[t] and prn in p222_obs[t]
            and all(k in zoa1_obs[t][prn] for k in ("C1", "L1", "P2", "L2"))
            and all(k in p222_obs[t][prn] for k in ("C1", "L1", "P2", "L2"))
            for t in common_tows
        )
    )

    # Filter low-elevation satellites (< 15 deg) for clean real-world geometry
    lat_deg = 37.53924036
    lon_deg = -122.08326692
    r_enu = gha.enu_rotation(lat_deg, lon_deg)
    kept_prns = []
    for prn in common_prns:
        sp, _ = sat_pos_clk(ephs, prn, common_tows[0], zoa1_obs[common_tows[0]][prn]["C1"])
        enu = gha.ecef_to_enu(sp, zoa1_xyz, r_enu)
        el = math.degrees(math.atan2(enu[2], math.hypot(enu[0], enu[1])))
        if el > 15.0:
            kept_prns.append(prn)

    S = len(kept_prns)
    T = len(common_tows)
    freqs = ("L1", "L2")
    lams = (LAM_L1, LAM_L2)
    code_keys = ("C1", "P2")
    phase_keys = ("L1", "L2")

    # Build static-baseline single-rover graph with clock-projected double difference factors
    # (P222 is a real stationary monument 5.96 km from ZOA1; zero prior on X(1)!)
    graph = gtsam.NonlinearFactorGraph()
    init = gtsam.Values()
    base_pos = gtsam.Point3(*zoa1_xyz)

    # Coarse SPP bootstrap for P222 using PR #2983 batched PseudorangeFactor!
    spp_graph = gtsam.NonlinearFactorGraph()
    pf = gtsam.PseudorangeFactor(X(1), B(0))
    for prn in kept_prns:
        pr = p222_obs[common_tows[0]][prn]["C1"]
        sp, sclk = sat_pos_clk(ephs, prn, common_tows[0], pr)
        pf.add(gtsam.gnss.Pseudorange(gtsam.Point3(*sp), sclk), pr, 1.5)
    spp_graph.add(pf)
    spp_init = gtsam.Values()
    spp_init.insert(X(1), base_pos)
    spp_init.insert(B(0), 0.0)
    spp_res = gtsam.LevenbergMarquardtOptimizer(spp_graph, spp_init).optimize()
    p222_spp = np.asarray(spp_res.atPoint3(X(1)), dtype=float)
    init.insert(X(1), gtsam.Point3(*p222_spp))

    # Single-differenced ambiguity edges: S satellites x 2 frequencies (parallel edges
    # (receiver=1, satellite=0, freq=f_idx) -> (S-1) DD cycles + 1 zero-sum gauge/freq)
    cpp_edges = []
    edge_key_lookup: Dict[Tuple[int, int], int] = {}
    for f_idx in range(2):
        for s_idx in range(S):
            k = N(f_idx * S + s_idx)
            cpp_edges.append(gtsam.AmbiguityEdge(1, 0, f_idx, k))
            edge_key_lookup[(s_idx, f_idx)] = k
            init.insert(k, 0.0)

    amb_graph = gtsam.AmbiguityGraph(cpp_edges)
    D_cycle = np.round(np.asarray(amb_graph.cycleBasis(), dtype=float)).astype(int)

    # Batched per-epoch clock-projected double difference factors (satellite biases & differential clock
    # internalized analytically — zero dummy base nodes, zero nuisance variables!)
    sigma_code_sd = float(np.sqrt(2.0) * 1.0)
    sigma_phase_sd = float(np.sqrt(2.0) * 0.012)  # 1.2 cm/rx (5.96 km baseline residual atm)

    for f_idx in range(2):
        for t in range(T):
            tow = common_tows[t]
            code_factor = gtsam.DoubleDifferencePseudorangeFactor(X(1), gtsam.ClockElimination.Projection)
            phase_factor = gtsam.DoubleDifferenceCarrierPhaseFactor(X(1), gtsam.ClockElimination.Projection)
            for s_idx, prn in enumerate(kept_prns):
                obs_b = zoa1_obs[tow][prn]
                obs_r = p222_obs[tow][prn]
                pr_b = obs_b[code_keys[f_idx]]
                pr_r = obs_r[code_keys[f_idx]]
                cp_b = obs_b[phase_keys[f_idx]] * lams[f_idx]
                cp_r = obs_r[phase_keys[f_idx]] * lams[f_idx]
                sp_b, sclk_b = sat_pos_clk(ephs, prn, tow, obs_b["C1"])
                sp_r, sclk_r = sat_pos_clk(ephs, prn, tow, obs_r["C1"])
                sat_rover, sat_base = gtsam.Point3(*sp_r), gtsam.Point3(*sp_b)
                code_factor.add(
                    gtsam.gnss.DifferencedPseudorange(base_pos, sat_base, sat_rover),
                    sd_measurement_from_raw(pr_r, pr_b, sclk_r, sclk_b), sigma_code_sd,
                )
                phase_factor.add(
                    edge_key_lookup[(s_idx, f_idx)],
                    gtsam.gnss.DifferencedCarrierPhase(lams[f_idx], base_pos, sat_base, sat_rover),
                    sd_measurement_from_raw(cp_r, cp_b, sclk_r, sclk_b), sigma_phase_sd,
                )
            graph.add(code_factor)
            graph.add(phase_factor)

    # Unit-weight orthogonal cut-space gauge priors via C++ AmbiguityGraph
    graph.push_back(amb_graph.cutSpaceFactors(1.0))

    # Float optimization + pure-C++ hybrid ambiguity resolution (Marginals + Lattice + Mixture)
    lm_p = gtsam.LevenbergMarquardtParams()
    lm_p.setRelativeErrorTol(1e-12)
    float_vals = gtsam.LevenbergMarquardtOptimizer(graph, init, lm_p).optimize()

    target_keys = gtsam.KeyVector()
    target_keys.append(X(1))
    map_res = amb_graph.resolve(
        graph, float_vals, target_keys, False, gtsam.LatticeReduction.LLL
    )
    hyb_res = amb_graph.resolveHybrid(
        graph, float_vals, target_keys, 25, gtsam.LatticeReduction.LLL
    )

    x_float = np.asarray(float_vals.atPoint3(X(1)), dtype=float)
    marginals = gtsam.Marginals(graph, float_vals)
    amb_keys_vec = gtsam.KeyVector([e.key for e in cpp_edges])
    m_amb = len(cpp_edges)
    N_tilde_hat = np.array([float(float_vals.atDouble(e.key)) for e in cpp_edges], dtype=float)
    jm_amb = marginals.jointMarginalCovariance(amb_keys_vec)
    Q_N_tilde = np.zeros((m_amb, m_amb), dtype=float)
    for a in range(m_amb):
        for b in range(m_amb):
            Q_N_tilde[a, b] = float(jm_amb.at(cpp_edges[a].key, cpp_edges[b].key)[0, 0])
    N_dd_hat = D_cycle @ N_tilde_hat
    Q_dd = 0.5 * (D_cycle @ Q_N_tilde @ D_cycle.T + (D_cycle @ Q_N_tilde @ D_cycle.T).T)

    lat_lll = gtsam.Lattice.FromCovariance(Q_dd, gtsam.LatticeReduction.LLL)
    W_ag = np.round(np.asarray(lat_lll.unimodularTransform(), dtype=float)).astype(int)
    Z_lll = np.round(np.linalg.inv(W_ag.astype(float)).T).astype(int)
    Q_z = 0.5 * (Z_lll @ Q_dd @ Z_lll.T + (Z_lll @ Q_dd @ Z_lll.T).T)

    K = np.asarray(hyb_res.integerCandidates, dtype=float).shape[0]
    disc_marg = hyb_res.posterior.discreteMarginal()
    weights = np.zeros(K, dtype=float)
    mode_pos = np.zeros((K, 3), dtype=float)
    for mode_idx in range(K):
        dv = gtsam.DiscreteValues()
        dv[hyb_res.modeKey[0]] = mode_idx
        weights[mode_idx] = float(disc_marg.evaluate(dv))
        mode_vals = hyb_res.posterior.optimize(dv)
        mode_pos[mode_idx] = np.asarray(mode_vals.at(X(1)), dtype=float)

    Sigma_x_cond = np.asarray(map_res.targetCovariance, dtype=float)
    x_map = np.asarray(map_res.targetState, dtype=float)
    x_bie = np.asarray(hyb_res.bieState(), dtype=float)

    # Time LLL vs KZ reduction + search for end-to-end comparison
    t0 = time.perf_counter()
    lat = gtsam.Lattice.FromCovariance(Q_dd, gtsam.LatticeReduction.LLL)
    t1 = time.perf_counter()
    _ = lat.kClosestIntegers(N_dd_hat, 25)
    t2 = time.perf_counter()
    t3 = time.perf_counter()
    lat_kz = gtsam.Lattice.FromCovariance(Q_dd, gtsam.LatticeReduction.KZ)
    t4 = time.perf_counter()
    _ = lat_kz.kClosestIntegers(N_dd_hat, 25)
    t5 = time.perf_counter()
    timing_us = {
        "lll_reduce_us": round((t1 - t0) * 1e6, 1),
        "lll_search_us": round((t2 - t1) * 1e6, 1),
        "lll_total_us": round((t2 - t0) * 1e6, 1),
        "kz_reduce_us": round((t4 - t3) * 1e6, 1),
        "kz_search_us": round((t5 - t4) * 1e6, 1),
        "kz_total_us": round((t5 - t3) * 1e6, 1),
    }

    # Errors relative to P222 surveyed monument coordinates in ENU
    ref_enu_spp = gha.ecef_to_enu(p222_spp, p222_xyz, r_enu)
    ref_enu_flt = gha.ecef_to_enu(x_float, p222_xyz, r_enu)
    ref_enu_map = gha.ecef_to_enu(x_map, p222_xyz, r_enu)
    ref_enu_bie = gha.ecef_to_enu(x_bie, p222_xyz, r_enu)

    mix = gha.evaluate_2d_enu_mixture(mode_pos, Sigma_x_cond, weights, p222_xyz, r_enu, grid_n=85)
    k_show = min(15, len(weights))
    baseline_km = float(np.linalg.norm(p222_xyz - zoa1_xyz) / 1000.0)

    print(f"Real NOAA CORS ZOA1 -> P222 ({baseline_km:.2f} km baseline, {S} GPS sats: {kept_prns}, {T} epochs, L1+L2):")
    print(f"  LLL cond: {np.linalg.cond(Q_dd):,.1f} -> {np.linalg.cond(Q_z):.1f}")
    print(f"  Top-5 mode weights: {np.round(weights[:5], 4)}")
    print(f"  3D error vs surveyed monument — SPP: {np.linalg.norm(ref_enu_spp)*100:.1f} cm | "
          f"Float: {np.linalg.norm(ref_enu_flt)*100:.1f} cm | "
          f"Hybrid MAP: {np.linalg.norm(ref_enu_map)*100:.2f} cm | "
          f"Hybrid BIE: {np.linalg.norm(ref_enu_bie)*100:.2f} cm")

    return {
        "station_base": "ZOA1 (Fremont, CA)",
        "station_rover": "P222 (Coyote Hills, CA)",
        "date": "2026-01-18 UTC",
        "baseline_km": round(baseline_km, 2),
        "n_sats": S,
        "prns": kept_prns,
        "n_epochs": T,
        "n_cycles": int(D_cycle.shape[0]),
        "cond_before": round(float(np.linalg.cond(Q_dd)), 1),
        "cond_after": round(float(np.linalg.cond(Q_z)), 2),
        "timing_us": timing_us,
        "err_cm": {
            "spp": round(float(np.linalg.norm(ref_enu_spp) * 100), 1),
            "float": round(float(np.linalg.norm(ref_enu_flt) * 100), 2),
            "map": round(float(np.linalg.norm(ref_enu_map) * 100), 2),
            "bie": round(float(np.linalg.norm(ref_enu_bie) * 100), 2),
        },
        "enu_err_cm": {
            "spp": (ref_enu_spp * 100).round(2).tolist(),
            "float": (ref_enu_flt * 100).round(2).tolist(),
            "map": (ref_enu_map * 100).round(2).tolist(),
            "bie": (ref_enu_bie * 100).round(2).tolist(),
        },
        "mixture": {
            "e_cm": (mix["e_grid"] * 100.0).round(3).tolist(),
            "n_cm": (mix["n_grid"] * 100.0).round(3).tolist(),
            "density": mix["density"].round(5).tolist(),
            "modes_e_cm": (mix["means_enu"][:k_show, 0] * 100.0).round(3).tolist(),
            "modes_n_cm": (mix["means_enu"][:k_show, 1] * 100.0).round(3).tolist(),
            "weights": weights[:k_show].round(5).tolist(),
            "float_en_cm": [round(float(ref_enu_flt[0] * 100), 3), round(float(ref_enu_flt[1] * 100), 3)],
            "bie_en_cm": [round(float(ref_enu_bie[0] * 100), 3), round(float(ref_enu_bie[1] * 100), 3)],
            "map_en_cm": [round(float(ref_enu_map[0] * 100), 3), round(float(ref_enu_map[1] * 100), 3)],
        },
    }


if __name__ == "__main__":
    run_real_cors_example()
