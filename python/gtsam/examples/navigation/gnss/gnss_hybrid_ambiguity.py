"""Differential GNSS + Hybrid Integer Ambiguity Resolution in GTSAM.

Implements the factor-graph pipeline for differential GNSS (RTK / multi-rover /
multi-epoch / cycle-slip handling) without double-differenced measurement
factors or pivot-satellite bookkeeping:

1. Coarse bootstrap with the batched ``gtsam.PseudorangeFactor``.
2. Batched clock-projected double difference pseudorange and carrier-phase factors for a
   known base. Each epoch eliminates satellite biases and the differential
   receiver clock, leaving rover positions and float ambiguities.
3. Exact ambiguity gauge fixing via either:
   - ``gauge="spanning_tree"`` (pinning a spanning tree of K_{R,S} to 0), or
   - ``gauge="cut_space"`` (unit-weight vertex-sum priors orthogonal to cycles).
4. Single-pass shared-precision continuous elimination via GTSAM's
   ``GaussianFactorGraph.eliminatePartialSequential`` (zero discrete branching).
5. Cycle-space projection D, LLL unimodular decorrelation Z (M = Z D), and
   exact K-best Schnorr-Euchner sphere decoding to produce the exact K-mode
   Gaussian mixture posterior over rover poses (and a native
   ``gtsam.HybridGaussianFactorGraph``).

Author: Frank Dellaert
"""

from __future__ import annotations

from dataclasses import dataclass, field
import time
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import gtsam
from gtsam.symbol_shorthand import B, C, H, N, U, X

SPEED_OF_LIGHT = 299792458.0
LAMBDA_BY_FREQ = {
    "L1": SPEED_OF_LIGHT / 1575.42e6,  # ~0.19029367 m
    "L2": SPEED_OF_LIGHT / 1227.60e6,  # ~0.24421021 m
}


# --------------------------------------------------------------------------- #
# Geodetic / ENU helpers
# --------------------------------------------------------------------------- #
def lla_to_ecef(lat_deg: float, lon_deg: float, alt_m: float = 0.0) -> np.ndarray:
    """Convert WGS-84 (lat [deg], lon [deg], alt [m]) to ECEF [m]."""
    a = 6378137.0
    e2 = 6.69437999014e-3
    lat = np.deg2rad(lat_deg)
    lon = np.deg2rad(lon_deg)
    s_lat, c_lat = np.sin(lat), np.cos(lat)
    s_lon, c_lon = np.sin(lon), np.cos(lon)
    n_val = a / np.sqrt(1.0 - e2 * s_lat * s_lat)
    return np.array([
        (n_val + alt_m) * c_lat * c_lon,
        (n_val + alt_m) * c_lat * s_lon,
        (n_val * (1.0 - e2) + alt_m) * s_lat,
    ], dtype=float)


def enu_rotation(lat_deg: float, lon_deg: float) -> np.ndarray:
    """Return 3x3 rotation matrix R_enu_ecef mapping ECEF deltas to ENU."""
    lat = np.deg2rad(lat_deg)
    lon = np.deg2rad(lon_deg)
    s_lat, c_lat = np.sin(lat), np.cos(lat)
    s_lon, c_lon = np.sin(lon), np.cos(lon)
    return np.array([
        [-s_lon, c_lon, 0.0],
        [-s_lat * c_lon, -s_lat * s_lon, c_lat],
        [c_lat * c_lon, c_lat * s_lon, s_lat],
    ], dtype=float)


def ecef_to_enu(xyz: np.ndarray, ref_xyz: np.ndarray, r_enu_ecef: np.ndarray) -> np.ndarray:
    """Convert ECEF point(s) to local ENU relative to ref_xyz."""
    return (xyz - ref_xyz) @ r_enu_ecef.T


def enu_to_ecef(enu: np.ndarray, ref_xyz: np.ndarray, r_enu_ecef: np.ndarray) -> np.ndarray:
    """Convert local ENU offset(s) to ECEF."""
    return ref_xyz + enu @ r_enu_ecef


# --------------------------------------------------------------------------- #
# Realistic orbital geometry & synthetic short-baseline GNSS simulator
# --------------------------------------------------------------------------- #
@dataclass
class AmbiguityEdge:
    """One edge in the bipartite receiver-satellite ambiguity multigraph."""
    index: int
    receiver: int
    satellite: int
    freq: str
    slip_id: int
    key: int
    true_integer: int
    true_float: float  # integer ambiguity plus fractional phase biases


@dataclass
class GnssScenario:
    """Container for a simulated multi-receiver, multi-epoch GNSS scenario."""
    n_receivers: int  # receiver 0 is the known surveyed base; 1..R-1 are rovers
    n_satellites: int
    n_epochs: int
    dt_sec: float
    frequencies: Tuple[str, ...]
    ref_ecef: np.ndarray
    r_enu_ecef: np.ndarray
    # True states
    true_positions: np.ndarray        # (R, T, 3) ECEF [m]
    true_clocks_m: np.ndarray         # (R, T) [m]
    true_sat_pos: np.ndarray          # (S, T, 3) ECEF [m]
    coarse_sat_clk_m: np.ndarray      # (S, T) [m] (known coarse box)
    coarse_atm_m: np.ndarray          # (S, T) [m] (known coarse box)
    true_delta_u_m: np.ndarray        # (S, T, F) [m] (unknown common residual)
    true_phi_r: np.ndarray            # (R, F) [cycles] fractional receiver phase bias
    true_phi_s: np.ndarray            # (S, F) [cycles] fractional satellite phase bias
    # Observations: dicts keyed by (r, s, t, f_idx)
    code_obs: Dict[Tuple[int, int, int, int], float]
    phase_obs: Dict[Tuple[int, int, int, int], float]
    # Active ambiguity edge index per observation (r, s, t, f_idx) -> edge_idx
    obs_amb_edge: Dict[Tuple[int, int, int, int], int]
    amb_edges: List[AmbiguityEdge]
    # Noise parameters
    sigma_code: float
    sigma_phase: float
    # Optional odometry measurements: (r, t_prev, t_curr) -> (delta_xyz, sigma)
    odom_obs: Dict[Tuple[int, int, int], Tuple[np.ndarray, float]] = field(default_factory=dict)
    # Optional inter-rover baseline observations: (r1, r2, t) -> (delta_xyz, sigma)
    baseline_obs: Dict[Tuple[int, int, int], Tuple[np.ndarray, float]] = field(default_factory=dict)
    # Metadata on injected slips / dropouts
    slips: List[Tuple[int, int, int, int]] = field(default_factory=list)
    dropouts: List[Tuple[int, int, int, int]] = field(default_factory=list)

    @property
    def true_clocks_s(self) -> np.ndarray:
        """Receiver clock biases in seconds."""
        return self.true_clocks_m / SPEED_OF_LIGHT

    @property
    def coarse_sat_clk_s(self) -> np.ndarray:
        """Known satellite clock biases in seconds."""
        return self.coarse_sat_clk_m / SPEED_OF_LIGHT


def _generate_gps_constellation(
    ref_ecef: np.ndarray,
    r_enu_ecef: np.ndarray,
    n_satellites: int,
    n_epochs: int,
    dt_sec: float,
    seed: int = 42,
) -> np.ndarray:
    """Generate realistic moving MEO GPS satellite positions visible above 18 deg."""
    rng = np.random.default_rng(seed)
    r_orbit = 26560.0e3  # GPS orbital radius [m]
    omega_orb = 2.0 * np.pi / 43082.0  # ~11h 58m orbital period
    omega_earth = 7.2921151467e-5
    inc = np.deg2rad(55.0)

    # Sample 32-satellite Walker-like constellation, keep those visible at t=0
    candidates = []
    for plane in range(6):
        raan = plane * (2.0 * np.pi / 6.0) + 0.15
        for slot in range(6):
            u0 = slot * (2.0 * np.pi / 6.0) + 0.35 * plane + rng.uniform(-0.08, 0.08)
            traj = np.zeros((n_epochs, 3))
            for t in range(n_epochs):
                tau = t * dt_sec
                u = u0 + omega_orb * tau
                x_orb = r_orbit * np.cos(u)
                y_orb = r_orbit * np.sin(u)
                # ECI -> ECEF with Earth rotation
                raan_t = raan - omega_earth * tau
                c_r, s_r = np.cos(raan_t), np.sin(raan_t)
                c_i, s_i = np.cos(inc), np.sin(inc)
                traj[t, 0] = c_r * x_orb - s_r * c_i * y_orb
                traj[t, 1] = s_r * x_orb + c_r * c_i * y_orb
                traj[t, 2] = s_i * y_orb
            enu0 = ecef_to_enu(traj[0], ref_ecef, r_enu_ecef)
            el0 = np.rad2deg(np.arctan2(enu0[2], np.hypot(enu0[0], enu0[1])))
            enu_end = ecef_to_enu(traj[-1], ref_ecef, r_enu_ecef)
            el_end = np.rad2deg(np.arctan2(enu_end[2], np.hypot(enu_end[0], enu_end[1])))
            if el0 > 18.0 and el_end > 15.0:
                az0 = np.arctan2(enu0[0], enu0[1])
                candidates.append((el0, az0, traj))

    # Pick well-spread satellites across azimuths for realistic GDOP
    candidates.sort(key=lambda item: item[1])
    if len(candidates) < n_satellites:
        raise ValueError(f"Only {len(candidates)} satellites visible, requested {n_satellites}")
    idxs = np.linspace(0, len(candidates) - 1, n_satellites, dtype=int)
    selected = np.stack([candidates[i][2] for i in idxs], axis=0)
    return selected


def simulate_gnss_scenario(
    n_satellites: int = 7,
    n_epochs: int = 1,
    n_receivers: int = 2,
    dt_sec: float = 15.0,
    frequencies: Sequence[str] = ("L1",),
    sigma_code: float = 0.6,
    sigma_phase: float = 0.004,
    odom_sigma: Optional[float] = None,
    rover_velocities_enu: Optional[np.ndarray] = None,
    slips: Sequence[Tuple[int, int, int, int]] = (),
    dropouts: Sequence[Tuple[int, int, int, int]] = (),
    baseline_sigma: Optional[float] = None,
    seed: int = 7,
    satellite_bias_step_sigma_m: float = 0.03,
    receiver_clock_step_sigma_s: Optional[float] = None,
) -> GnssScenario:
    """Simulate a short-baseline GNSS scenario with fractional biases.

    Satellite common-mode errors follow a random walk with the specified
    per-epoch standard deviation in meters. Supply receiver_clock_step_sigma_s
    to simulate independent receiver clock random walks with that per-epoch
    standard deviation in seconds.
    """
    rng = np.random.default_rng(seed)
    freqs = tuple(frequencies)
    n_freq = len(freqs)

    # Atlanta / Georgia Tech reference coordinates
    lat_deg, lon_deg, alt_m = 33.7756, -84.3963, 290.0
    ref_ecef = lla_to_ecef(lat_deg, lon_deg, alt_m)
    r_enu_ecef = enu_rotation(lat_deg, lon_deg)

    # Receiver trajectories in ECEF
    true_pos = np.zeros((n_receivers, n_epochs, 3))
    # Receiver 0 = static surveyed base station at ref_ecef
    true_pos[0, :, :] = ref_ecef

    if rover_velocities_enu is None:
        rover_velocities_enu = np.zeros((n_receivers - 1, 3))
        for r_idx in range(n_receivers - 1):
            angle = r_idx * 0.9 + 0.3
            rover_velocities_enu[r_idx] = np.array([1.2 * np.cos(angle), 0.9 * np.sin(angle), 0.05])

    for r in range(1, n_receivers):
        base_offset_enu = np.array([120.0 * r, -85.0 * (r - 0.5), 4.0 * r])
        vel_enu = rover_velocities_enu[r - 1]
        for t in range(n_epochs):
            # Gentle curved kinematic path
            tau = t * dt_sec
            curve_enu = np.array([
                vel_enu[0] * tau + 2.5 * np.sin(0.03 * tau),
                vel_enu[1] * tau + 2.5 * (1.0 - np.cos(0.03 * tau)),
                vel_enu[2] * tau,
            ])
            true_pos[r, t] = enu_to_ecef(base_offset_enu + curve_enu, ref_ecef, r_enu_ecef)

    # Satellite orbits
    true_sat_pos = _generate_gps_constellation(
        ref_ecef, r_enu_ecef, n_satellites, n_epochs, dt_sec, seed=seed + 100
    )

    # Known coarse boxes (broadcast clock + coarse atmosphere)
    coarse_sat_clk_m = rng.uniform(-1.5e5, 1.5e5, size=(n_satellites, 1)) + np.linspace(
        0.0, 2.0, n_epochs
    )[None, :]
    coarse_atm_m = rng.uniform(2.0, 8.0, size=(n_satellites, n_epochs))

    # Unknown per-epoch receiver clocks [m] and residual common-mode errors delta_u [m]
    true_clocks_m = np.zeros((n_receivers, n_epochs))
    for r in range(n_receivers):
        if receiver_clock_step_sigma_s is None:
            c0 = rng.uniform(-25.0, 25.0)
            drift = rng.uniform(-1.5, 1.5)
            true_clocks_m[r] = c0 + drift * np.arange(n_epochs) + rng.normal(0.0, 0.4, n_epochs)
        else:
            initial_bias_s = rng.uniform(-80e-9, 80e-9)
            increments_s = rng.normal(0.0, receiver_clock_step_sigma_s, n_epochs - 1)
            clock_bias_s = initial_bias_s + np.r_[0.0, np.cumsum(increments_s)]
            true_clocks_m[r] = SPEED_OF_LIGHT * clock_bias_s

    true_delta_u_m = np.zeros((n_satellites, n_epochs, n_freq))
    for s in range(n_satellites):
        for f_idx in range(n_freq):
            u0 = rng.uniform(-3.5, 3.5)
            walk = np.cumsum(rng.normal(0.0, satellite_bias_step_sigma_m, n_epochs))
            true_delta_u_m[s, :, f_idx] = u0 + walk

    # Real-valued fractional hardware phase biases (make raw ambiguities non-integer!)
    true_phi_r = rng.uniform(0.05, 0.95, size=(n_receivers, n_freq))
    true_phi_s = rng.uniform(0.05, 0.95, size=(n_satellites, n_freq))

    # Build slip lookup: (r, s, t) -> delta_cycles
    slip_map: Dict[Tuple[int, int, int], int] = {}
    for (r, s, t_slip, delta_cyc) in slips:
        slip_map[(r, s, t_slip)] = slip_map.get((r, s, t_slip), 0) + delta_cyc

    # Helper to check dropout
    def is_dropped(r: int, s: int, t: int) -> bool:
        for (dr, ds, t_start, t_end) in dropouts:
            if r == dr and s == ds and t_start <= t <= t_end:
                return True
        return False

    # Allocate ambiguity edges (splitting whenever a slip occurs or after a dropout)
    amb_edges: List[AmbiguityEdge] = []
    obs_amb_edge: Dict[Tuple[int, int, int, int], int] = {}
    code_obs: Dict[Tuple[int, int, int, int], float] = {}
    phase_obs: Dict[Tuple[int, int, int, int], float] = {}

    next_amb_key_id = 0
    for f_idx, freq in enumerate(freqs):
        lam = LAMBDA_BY_FREQ[freq]
        for r in range(n_receivers):
            for s in range(n_satellites):
                slip_id = 0
                cur_int = int(rng.integers(-50, 50))
                cur_edge_idx: Optional[int] = None
                was_dropped = False

                for t in range(n_epochs):
                    if is_dropped(r, s, t):
                        was_dropped = True
                        continue

                    need_new_edge = cur_edge_idx is None
                    if (r, s, t) in slip_map:
                        cur_int += slip_map[(r, s, t)]
                        slip_id += 1
                        need_new_edge = True
                    elif was_dropped and cur_edge_idx is not None:
                        # Re-acquisition after dropout introduces a fresh integer ambiguity
                        cur_int += int(rng.integers(-15, 16))
                        slip_id += 1
                        need_new_edge = True
                    was_dropped = False

                    if need_new_edge:
                        edge_idx = len(amb_edges)
                        true_flt = cur_int + true_phi_r[r, f_idx] - true_phi_s[s, f_idx]
                        amb_edges.append(AmbiguityEdge(
                            index=edge_idx,
                            receiver=r,
                            satellite=s,
                            freq=freq,
                            slip_id=slip_id,
                            key=N(next_amb_key_id),
                            true_integer=cur_int,
                            true_float=true_flt,
                        ))
                        next_amb_key_id += 1
                        cur_edge_idx = edge_idx

                    obs_amb_edge[(r, s, t, f_idx)] = cur_edge_idx
                    edge = amb_edges[cur_edge_idx]

                    sat = true_sat_pos[s, t]
                    rx = true_pos[r, t]
                    geom = float(
                        np.linalg.norm(sat - rx)
                        + 7.2921151467e-5 * (sat[0] * rx[1] - sat[1] * rx[0]) / 299792458.0
                    )
                    common = true_clocks_m[r, t] - coarse_sat_clk_m[s, t] + true_delta_u_m[s, t, f_idx]
                    # Code and phase measurements (including known coarse atm)
                    pr = geom + common + coarse_atm_m[s, t] + rng.normal(0.0, sigma_code)
                    cp = geom + common - coarse_atm_m[s, t] + lam * edge.true_float + rng.normal(0.0, sigma_phase)
                    code_obs[(r, s, t, f_idx)] = pr
                    phase_obs[(r, s, t, f_idx)] = cp

    # Optional rover odometry between epochs
    odom_obs: Dict[Tuple[int, int, int], Tuple[np.ndarray, float]] = {}
    if odom_sigma is not None and n_epochs > 1:
        for r in range(1, n_receivers):
            for t in range(1, n_epochs):
                true_delta = true_pos[r, t] - true_pos[r, t - 1]
                noisy_delta = true_delta + rng.normal(0.0, odom_sigma, size=3)
                odom_obs[(r, t - 1, t)] = (noisy_delta, odom_sigma)

    # Optional cooperative baseline between rovers (for multi-rover example)
    baseline_obs: Dict[Tuple[int, int, int], Tuple[np.ndarray, float]] = {}
    if baseline_sigma is not None and n_receivers >= 3:
        for t in range(n_epochs):
            true_rel = true_pos[2, t] - true_pos[1, t]
            noisy_rel = true_rel + rng.normal(0.0, baseline_sigma, size=3)
            baseline_obs[(1, 2, t)] = (noisy_rel, baseline_sigma)

    return GnssScenario(
        n_receivers=n_receivers,
        n_satellites=n_satellites,
        n_epochs=n_epochs,
        dt_sec=dt_sec,
        frequencies=freqs,
        ref_ecef=ref_ecef,
        r_enu_ecef=r_enu_ecef,
        true_positions=true_pos,
        true_clocks_m=true_clocks_m,
        true_sat_pos=true_sat_pos,
        coarse_sat_clk_m=coarse_sat_clk_m,
        coarse_atm_m=coarse_atm_m,
        true_delta_u_m=true_delta_u_m,
        true_phi_r=true_phi_r,
        true_phi_s=true_phi_s,
        code_obs=code_obs,
        phase_obs=phase_obs,
        obs_amb_edge=obs_amb_edge,
        amb_edges=amb_edges,
        sigma_code=sigma_code,
        sigma_phase=sigma_phase,
        odom_obs=odom_obs,
        baseline_obs=baseline_obs,
        slips=list(slips),
        dropouts=list(dropouts),
    )


# --------------------------------------------------------------------------- #
# Step 1: Coarse SPP Bootstrap using PR #2983 batched PseudorangeFactor
# --------------------------------------------------------------------------- #
def bootstrap_coarse_spp(scenario: GnssScenario) -> np.ndarray:
    """Compute coarse rover positions using the batched PseudorangeFactor."""
    coarse_pos = scenario.true_positions.copy()
    for r in range(1, scenario.n_receivers):
        for t in range(scenario.n_epochs):
            graph = gtsam.NonlinearFactorGraph()
            pos_key = X(0)
            clk_key = B(0)
            pf = gtsam.PseudorangeFactor(pos_key, clk_key)
            for s in range(scenario.n_satellites):
                if (r, s, t, 0) not in scenario.code_obs:
                    continue
                # Subtract known coarse atmosphere so residual is range + c*(dt_u - dt_s)
                pr_corr = scenario.code_obs[(r, s, t, 0)] - scenario.coarse_atm_m[s, t]
                sat_clk_sec = scenario.coarse_sat_clk_m[s, t] / SPEED_OF_LIGHT
                pf.add(
                    gtsam.gnss.Pseudorange(gtsam.Point3(*scenario.true_sat_pos[s, t]), sat_clk_sec),
                    pr_corr,
                    scenario.sigma_code,
                )
            graph.add(pf)
            init = gtsam.Values()
            # Seed near base station (~100-300m away)
            init.insert(pos_key, gtsam.Point3(*scenario.ref_ecef))
            init.insert(clk_key, 0.0)
            res = gtsam.LevenbergMarquardtOptimizer(graph, init).optimize()
            coarse_pos[r, t] = np.asarray(res.atPoint3(pos_key), dtype=float)
    return coarse_pos


# --------------------------------------------------------------------------- #
# Step 2: Bipartite Cycle/Cut Basis (delegates directly to C++ gtsam)
# --------------------------------------------------------------------------- #
def _to_cpp_ambiguity_edges(amb_edges: Sequence[AmbiguityEdge]) -> List[gtsam.AmbiguityEdge]:
    """Convert Python AmbiguityEdge descriptors to C++ gtsam.AmbiguityEdge list."""
    freqs = sorted(set(e.freq for e in amb_edges))
    freq_to_idx = {f: i for i, f in enumerate(freqs)}
    return [
        gtsam.AmbiguityEdge(e.receiver, e.satellite, freq_to_idx[e.freq], e.key)
        for e in amb_edges
    ]


def build_cycle_and_cut_matrices(
    amb_edges: Sequence[AmbiguityEdge],
    n_receivers: int = 0,
    n_satellites: int = 0,
) -> Tuple[np.ndarray, np.ndarray, List[int], List[int]]:
    """Build exact integer cycle basis D and cut-space matrix B via C++ gtsam.AmbiguityGraph."""
    amb_graph = gtsam.AmbiguityGraph(_to_cpp_ambiguity_edges(amb_edges))
    D = np.round(np.asarray(amb_graph.cycleBasis(), dtype=float)).astype(int)
    B = np.round(np.asarray(amb_graph.cutBasis(), dtype=float)).astype(int)
    tree_indices = sorted(int(i) for i in amb_graph.treeEdgeIndices())
    tree_set = set(tree_indices)
    chord_indices = [i for i in range(len(amb_edges)) if i not in tree_set]
    return D, B, tree_indices, chord_indices


def single_difference_ambiguities(
    scenario: GnssScenario,
) -> Tuple[List[AmbiguityEdge], Dict[Tuple[int, int, int, int], int]]:
    """Build rover-minus-base tracking arcs from pairs of raw ambiguity edges.

    A single-difference ambiguity is constant only while both receivers keep
    lock on the same signal. A slip or reacquisition at either receiver creates
    a new raw edge and hence a new single-difference edge. The first matched
    segment of each rover arc retains its key. Further segments use fresh keys.

    The clock-eliminated example assumes at least one arc per rover and
    frequency connects successive tracking intervals. It cannot handle a
    complete loss of lock. The offset across the outage is unobservable
    and the float solve may be singular.
    """
    edges: List[AmbiguityEdge] = []
    obs_amb_edge: Dict[Tuple[int, int, int, int], int] = {}
    pair_indices: Dict[Tuple[int, int], int] = {}
    arc_counts: Dict[Tuple[int, int, int], int] = {}
    used_rover_arcs = set()
    next_key_index = max(
        (gtsam.Symbol(e.key).index() for e in scenario.amb_edges), default=-1
    ) + 1

    # Keep frequency, receiver, satellite and arc order deterministic.
    for obs in sorted(scenario.obs_amb_edge, key=lambda k: (k[3], k[0], k[1], k[2])):
        r, s, t, f = obs
        base_obs = (0, s, t, f)
        if (r == 0 or obs not in scenario.phase_obs or
                base_obs not in scenario.phase_obs or
                base_obs not in scenario.obs_amb_edge):
            continue
        pair = (scenario.obs_amb_edge[obs], scenario.obs_amb_edge[base_obs])
        if pair not in pair_indices:
            rover, base = (scenario.amb_edges[i] for i in pair)
            key = rover.key
            if pair[0] in used_rover_arcs:
                key = N(next_key_index)
                next_key_index += 1
            used_rover_arcs.add(pair[0])
            track = (r, s, f)
            slip_id = arc_counts.get(track, 0)
            arc_counts[track] = slip_id + 1
            pair_indices[pair] = len(edges)
            edges.append(AmbiguityEdge(
                index=len(edges), receiver=r, satellite=s, freq=rover.freq,
                slip_id=slip_id, key=key,
                true_integer=rover.true_integer - base.true_integer,
                true_float=rover.true_float - base.true_float,
            ))
        obs_amb_edge[obs] = pair_indices[pair]

    return edges, obs_amb_edge


# --------------------------------------------------------------------------- #
# Step 4: clock-projected double difference Factor Graph + Hybrid Solver
# --------------------------------------------------------------------------- #
@dataclass
class HybridGnssResult:
    """Complete result of the hybrid differential GNSS solver."""
    gauge: str
    coarse_positions: np.ndarray        # (R, T, 3) ECEF from batched PseudorangeFactor
    float_positions: np.ndarray         # (R, T, 3) ECEF from the float solution
    float_pos_covs: np.ndarray          # (R, T, 3, 3) ECEF float covariances
    # Cycle-space & LLL decorrelation
    D_cycle: np.ndarray                 # (n, m) integer cycle basis
    B_cut: np.ndarray                   # (m-n, m) cut-space incidence matrix
    Z_lll: np.ndarray                   # (n, n) unimodular LLL matrix
    M_combined: np.ndarray              # (n, m) = Z_lll @ D_cycle
    N_tilde_hat: np.ndarray             # (m,) float single-difference ambiguities
    Q_N_tilde: np.ndarray               # (m, m) float covariance of N_tilde
    N_dd_hat: np.ndarray                # (n,) float cycle-space ambiguities
    Q_dd: np.ndarray                    # (n, n) cycle-space covariance (before LLL)
    z_hat: np.ndarray                   # (n,) decorrelated float ambiguities
    Q_z: np.ndarray                     # (n, n) decorrelated covariance (after LLL)
    # K-best discrete integer modes
    z_candidates: np.ndarray            # (K, n) integer LLL candidates
    dd_candidates: np.ndarray           # (K, n) integer cycle-space candidates
    energies: np.ndarray                # (K,) quadratic energies
    weights: np.ndarray                 # (K,) normalized Bayesian mixture weights
    # Conditional continuous posterior per mode h = 0..K-1
    mode_positions: np.ndarray          # (K, R, T, 3) ECEF conditional mean per mode
    cond_pos_covs: np.ndarray           # (R, T, 3, 3) shared conditional covariance Sigma_{x|N}
    map_positions: np.ndarray           # (R, T, 3) mode 0 (MAP)
    bie_positions: np.ndarray           # (R, T, 3) Bayesian mixture mean (BIE)
    # Ground-truth diagnostics
    true_dd_integers: np.ndarray        # (n,) exact true integer cycle values
    map_matches_truth: bool
    # C++ gtsam.Lattice timing diagnostics [microseconds]
    reduction_time_us: float = 0.0
    search_time_us: float = 0.0
    # Native GTSAM HybridGaussianFactorGraph for the final rover pose
    hybrid_graph: Optional[gtsam.HybridGaussianFactorGraph] = None


def solve_gnss_hybrid(
    scenario: GnssScenario,
    gauge: str = "cut_space",
    k_best: int = 25,
    build_gtsam_hybrid: bool = True,
    reduction: gtsam.LatticeReduction = gtsam.LatticeReduction.LLL,
) -> HybridGnssResult:
    """Solve a differential GNSS factor graph with hybrid K-best integer modes.

    Args:
        scenario: Simulated (or real) multi-receiver, multi-epoch GNSS scenario.
        gauge: Either ``"cut_space"`` (unit-weight vertex-sum priors orthogonal to cycles)
            or ``"spanning_tree"`` (pinning spanning-tree edges to 0).
        k_best: Number of top integer hypotheses to retain in the Gaussian mixture.
        build_gtsam_hybrid: If True, also build a native ``gtsam.HybridGaussianFactorGraph``
            over the single K-valued discrete mode key H(0) and final rover pose.
    """
    R = scenario.n_receivers
    S = scenario.n_satellites
    T = scenario.n_epochs
    F = len(scenario.frequencies)

    # 1. Coarse bootstrap with the batched PseudorangeFactor
    coarse_pos = bootstrap_coarse_spp(scenario)

    # 2. Build cycle basis D and cut-space matrix B on the single-differenced
    # ambiguity graph: each rover's SD ambiguity ΔN_{r,s} = N_{r,s} - N_{0,s}
    # is modeled as a parallel edge (receiver=r, satellite=0, freq=f), so
    # AmbiguityGraph's cycle space yields all (R-1)*(S-1) DD cycles per
    # frequency, plus one per additional arc while another arc stays
    # continuous. A complete restart would require an independent gauge.
    freq_to_idx = {f: idx for idx, f in enumerate(scenario.frequencies)}
    sd_edges, sd_obs_amb_edge = single_difference_ambiguities(scenario)
    m = len(sd_edges)
    sd_cpp_edges = [
        gtsam.AmbiguityEdge(e.receiver, 0, freq_to_idx[e.freq], e.key)
        for e in sd_edges
    ]
    amb_graph = gtsam.AmbiguityGraph(sd_cpp_edges)
    D_cycle = np.round(np.asarray(amb_graph.cycleBasis(), dtype=float)).astype(int)
    B_cut = np.round(np.asarray(amb_graph.cutBasis(), dtype=float)).astype(int)
    n_cycles = D_cycle.shape[0]

    # Key indexing helpers
    def x_key(r: int, t: int) -> int:
        # Base station (r == 0) shares a single known position node X(0)
        return X(0) if r == 0 else X(r * T + t)

    # clock-projected double difference factors eliminate satellite biases and the differential
    # clock separately at each epoch.
    graph = gtsam.NonlinearFactorGraph()
    init = gtsam.Values()

    # Known surveyed static base station position (no dummy base node needed!)
    base_pos = gtsam.Point3(*scenario.true_positions[0, 0])

    # Rover position nodes seeded from coarse SPP
    for r in range(1, R):
        for t in range(T):
            init.insert(x_key(r, t), gtsam.Point3(*coarse_pos[r, t]))

    # Base noise is independent across satellites, giving each rover's
    # single differences variance 2*sigma^2. Separate rover batches omit the
    # cross-factor covariance from reusing the same base observation.
    sig_code_sd = float(np.sqrt(2.0) * scenario.sigma_code)
    sig_phase_sd = float(np.sqrt(2.0) * scenario.sigma_phase)
    for r in range(1, R):
        for t in range(T):
            for f_idx in range(F):
                code_factor = gtsam.DoubleDifferencePseudorangeFactor(x_key(r, t), gtsam.ClockElimination.Projection)
                phase_factor = gtsam.DoubleDifferenceCarrierPhaseFactor(x_key(r, t), gtsam.ClockElimination.Projection)
                for s in range(S):
                    k_rov = (r, s, t, f_idx)
                    k_base = (0, s, t, f_idx)
                    sat_pos = gtsam.Point3(*scenario.true_sat_pos[s, t])
                    if k_rov in scenario.code_obs and k_base in scenario.code_obs:
                        pr_rov = float(scenario.code_obs[k_rov])
                        pr_base = float(scenario.code_obs[k_base])
                        code_factor.add(
                            gtsam.gnss.DifferencedPseudorange(base_pos, sat_pos, sat_pos),
                            pr_rov - pr_base, sig_code_sd,
                        )
                    if k_rov in sd_obs_amb_edge:
                        cp_rov = float(scenario.phase_obs[k_rov])
                        cp_base = float(scenario.phase_obs[k_base])
                        edge = sd_edges[sd_obs_amb_edge[k_rov]]
                        phase_factor.add(
                            edge.key,
                            gtsam.gnss.DifferencedCarrierPhase(
                                LAMBDA_BY_FREQ[edge.freq], base_pos, sat_pos, sat_pos
                            ),
                            cp_rov - cp_base, sig_phase_sd,
                        )
                if code_factor.dim() >= 2:
                    graph.add(code_factor)
                if phase_factor.dim() >= 2:
                    graph.add(phase_factor)

    # Rover single-differenced ambiguity variables initialized to 0.0
    for edge in sd_edges:
        init.insert(edge.key, 0.0)

    # Ambiguity gauge fix (either spanning_tree or unit-weight orthogonal cut_space)
    if gauge == "spanning_tree":
        # Pin one reference edge per (receiver, frequency) group (exact spanning forest)
        seen_rf = set()
        for edge in sd_edges:
            rf = (edge.receiver, edge.freq)
            if rf not in seen_rf:
                seen_rf.add(rf)
                graph.add(gtsam.PriorFactorDouble(
                    edge.key, 0.0, gtsam.noiseModel.Isotropic.Sigma(1, 1.0)
                ))
    elif gauge == "cut_space":
        graph.push_back(amb_graph.cutSpaceFactors(1.0))
    else:
        raise ValueError(f"Unknown gauge mode: {gauge}")

    # Optional rover odometry factors
    for (r, t_prev, t_curr), (delta_xyz, sig_o) in scenario.odom_obs.items():
        graph.add(gtsam.BetweenFactorPoint3(
            x_key(r, t_prev),
            x_key(r, t_curr),
            gtsam.Point3(*delta_xyz),
            gtsam.noiseModel.Isotropic.Sigma(3, sig_o),
        ))

    # Optional inter-rover baseline factors
    for (r1, r2, t), (delta_xyz, sig_b) in scenario.baseline_obs.items():
        graph.add(gtsam.BetweenFactorPoint3(
            x_key(r1, t),
            x_key(r2, t),
            gtsam.Point3(*delta_xyz),
            gtsam.noiseModel.Isotropic.Sigma(3, sig_b),
        ))

    # 4. Optimize float nonlinear graph (LM followed by 2 Gauss-Newton polish steps)
    lm_params = gtsam.LevenbergMarquardtParams()
    lm_params.setRelativeErrorTol(1e-14)
    lm_params.setAbsoluteErrorTol(1e-14)
    float_vals = gtsam.LevenbergMarquardtOptimizer(graph, init, lm_params).optimize()
    gn_params = gtsam.GaussNewtonParams()
    gn_params.setRelativeErrorTol(1e-14)
    gn_params.setAbsoluteErrorTol(1e-14)
    float_vals = gtsam.GaussNewtonOptimizer(graph, float_vals, gn_params).optimize()

    # 5. Pure-C++ hybrid ambiguity resolution (Marginals + Cycle Basis + Lattice + Mixture)
    rover_x_keys = gtsam.KeyVector()
    for r in range(1, R):
        for t in range(T):
            rover_x_keys.append(x_key(r, t))

    t0 = time.perf_counter()
    map_res = amb_graph.resolve(
        graph, float_vals, rover_x_keys, False, reduction
    )
    hyb_res = amb_graph.resolveHybrid(
        graph, float_vals, rover_x_keys, k_best, reduction
    )
    t1 = time.perf_counter()

    # Extract float & mixture quantities from C++ results
    marginals = gtsam.Marginals(graph, float_vals)
    float_positions = np.zeros((R, T, 3))
    float_positions[0, :, :] = scenario.true_positions[0, 0]
    float_pos_covs = np.zeros((R, T, 3, 3))
    cond_pos_covs = np.zeros((R, T, 3, 3))

    Sigma_x_given_z = np.asarray(map_res.targetCovariance, dtype=float)
    dd_candidates = np.round(
        np.asarray(hyb_res.integerCandidates, dtype=float)
    ).astype(int)
    K = dd_candidates.shape[0]

    disc_marg = hyb_res.posterior.discreteMarginal()
    weights = np.zeros(K, dtype=float)
    mode_positions = np.zeros((K, R, T, 3))
    mode_positions[:, 0, :, :] = scenario.true_positions[0, 0]
    for mode_idx in range(K):
        dv = gtsam.DiscreteValues()
        dv[hyb_res.modeKey[0]] = mode_idx
        weights[mode_idx] = float(disc_marg.evaluate(dv))
        mode_vals = hyb_res.posterior.optimize(dv)
        for r in range(1, R):
            for t in range(T):
                mode_positions[mode_idx, r, t, :] = np.asarray(
                    mode_vals.at(x_key(r, t)), dtype=float
                )

    ptr = 0
    for r in range(1, R):
        for t in range(T):
            k = x_key(r, t)
            float_positions[r, t] = np.asarray(float_vals.atPoint3(k), dtype=float)
            float_pos_covs[r, t] = np.asarray(marginals.marginalCovariance(k), dtype=float)
            cond_pos_covs[r, t] = Sigma_x_given_z[ptr:ptr + 3, ptr:ptr + 3]
            ptr += 3

    N_tilde_hat = np.array([float(float_vals.atDouble(e.key)) for e in sd_edges], dtype=float)
    amb_keys_vec = gtsam.KeyVector([e.key for e in sd_edges])
    jm_amb = marginals.jointMarginalCovariance(amb_keys_vec)
    Q_N_tilde = np.zeros((m, m), dtype=float)
    for a in range(m):
        for b in range(m):
            Q_N_tilde[a, b] = float(jm_amb.at(sd_edges[a].key, sd_edges[b].key)[0, 0])
    N_dd_hat = D_cycle @ N_tilde_hat
    Q_dd = D_cycle @ Q_N_tilde @ D_cycle.T
    Q_dd = 0.5 * (Q_dd + Q_dd.T)

    # Time reduction vs search separately for benchmark reporting
    t_b0 = time.perf_counter()
    lat_bench = gtsam.Lattice.FromCovariance(Q_dd, reduction)
    t_b1 = time.perf_counter()
    _ = lat_bench.kClosestIntegers(N_dd_hat, k_best)
    t_b2 = time.perf_counter()
    reduction_time_us = (t_b1 - t_b0) * 1e6
    search_time_us = (t_b2 - t_b1) * 1e6

    W_agrell = np.round(np.asarray(lat_bench.unimodularTransform(), dtype=float)).astype(int)
    Z_lll = np.round(np.linalg.inv(W_agrell.astype(float)).T).astype(int)
    Q_z = 0.5 * (Z_lll @ Q_dd @ Z_lll.T + (Z_lll @ Q_dd @ Z_lll.T).T)
    M_combined = Z_lll @ D_cycle
    z_hat = M_combined @ N_tilde_hat

    z_candidates = (Z_lll @ dd_candidates.T).T
    energies = 0.5 * np.asarray(hyb_res.squaredDistances, dtype=float)

    map_positions = mode_positions[0].copy()
    bie_positions = np.zeros((R, T, 3))
    bie_positions[0, :, :] = scenario.true_positions[0, 0]
    bie_flat = np.asarray(hyb_res.bieState(), dtype=float)
    ptr = 0
    for r in range(1, R):
        for t in range(T):
            bie_positions[r, t] = bie_flat[ptr:ptr + 3]
            ptr += 3

    # True integer cycle values for ground-truth verification
    # Each rover SD ambiguity has true integer ΔN_{r,s} = N_{r,s} - N_{0,s}.
    true_sd_ints = np.array([e.true_integer for e in sd_edges], dtype=int)
    true_dd_integers = D_cycle @ true_sd_ints
    map_matches_truth = bool(np.array_equal(dd_candidates[0], true_dd_integers))

    # 9. Native GTSAM HybridGaussianFactorGraph over single K-valued discrete mode key H(0)
    hybrid_graph = None
    if build_gtsam_hybrid:
        hybrid_graph = build_gtsam_hybrid_posterior(
            mode_positions[:, 1, -1, :],
            cond_pos_covs[1, -1],
            weights,
            pose_key=x_key(1, T - 1),
        )

    return HybridGnssResult(
        gauge=gauge,
        coarse_positions=coarse_pos,
        float_positions=float_positions,
        float_pos_covs=float_pos_covs,
        D_cycle=D_cycle,
        B_cut=B_cut,
        Z_lll=Z_lll,
        M_combined=M_combined,
        N_tilde_hat=N_tilde_hat,
        Q_N_tilde=Q_N_tilde,
        N_dd_hat=N_dd_hat,
        Q_dd=Q_dd,
        z_hat=z_hat,
        Q_z=Q_z,
        z_candidates=z_candidates,
        dd_candidates=dd_candidates,
        energies=energies,
        weights=weights,
        mode_positions=mode_positions,
        cond_pos_covs=cond_pos_covs,
        map_positions=map_positions,
        bie_positions=bie_positions,
        true_dd_integers=true_dd_integers,
        map_matches_truth=map_matches_truth,
        reduction_time_us=reduction_time_us,
        search_time_us=search_time_us,
        hybrid_graph=hybrid_graph,
    )


def build_gtsam_hybrid_posterior(
    mode_means: np.ndarray,
    cond_cov: np.ndarray,
    weights: np.ndarray,
    pose_key: int,
) -> gtsam.HybridGaussianFactorGraph:
    """Construct a native GTSAM HybridGaussianFactorGraph for the K-mode Gaussian mixture.

    Uses a single K-valued DiscreteKey H(0) selecting among the K LLL-decoded
    integer modes, with shared conditional covariance Sigma_{x|N}.
    """
    K = len(weights)
    mode_dk = (H(0), K)
    hfg = gtsam.HybridGaussianFactorGraph()

    # Discrete prior over mode h in {0, ..., K-1}
    # GTSAM DiscreteDistribution accepts a '/'-separated table string or list of probs
    spec = "/".join(f"{max(float(w), 1e-300):.12e}" for w in weights)
    hfg.add(gtsam.DiscreteDistribution(mode_dk, spec))

    # Gaussian mixture factor p(x | h) with shared precision Sigma_{x|N}^{-1} = R_info^T R_info
    cov_sym = 0.5 * (cond_cov + cond_cov.T) + 1e-12 * np.eye(3)
    R_info = np.linalg.cholesky(np.linalg.inv(cov_sym)).T
    unit_noise = gtsam.noiseModel.Unit.Create(3)
    components = []
    for h_idx in range(K):
        # Whitened JacobianFactor: R_info * x = R_info * mean_h
        jf = gtsam.JacobianFactor(pose_key, R_info, R_info @ mode_means[h_idx], unit_noise)
        components.append(jf)
    hfg.add(gtsam.HybridGaussianFactor(mode_dk, components))
    return hfg


# --------------------------------------------------------------------------- #
# Reference Classical Double-Differencing Float Solver (for equivalence test)
# --------------------------------------------------------------------------- #
def solve_classical_dd_float(scenario: GnssScenario, pivot_sat: int = 0) -> Tuple[np.ndarray, np.ndarray]:
    """Solve single-epoch, 2-receiver classical DD with exact correlated D Sigma D^T.

    Used to check the float solution from the clock-projected double difference factors.
    """
    assert scenario.n_receivers == 2 and scenario.n_epochs == 1 and len(scenario.frequencies) == 1
    S = scenario.n_satellites
    lam = LAMBDA_BY_FREQ[scenario.frequencies[0]]
    non_pivots = [s for s in range(S) if s != pivot_sat]
    n_dd = S - 1

    # Differencing matrix D_sat: (S-1, S) subtracting pivot_sat
    D_sat = np.zeros((n_dd, S))
    for i, s in enumerate(non_pivots):
        D_sat[i, s] = 1.0
        D_sat[i, pivot_sat] = -1.0

    # Exact correlated DD covariances: 2 receivers -> 2 * sigma^2 * D_sat @ D_sat^T
    cov_dd_code = 2.0 * (scenario.sigma_code ** 2) * (D_sat @ D_sat.T)
    cov_dd_phase = 2.0 * (scenario.sigma_phase ** 2) * (D_sat @ D_sat.T)
    W_code = np.linalg.inv(cov_dd_code)
    W_phase = np.linalg.inv(cov_dd_phase)

    x_base = scenario.true_positions[0, 0]
    sat_pos = scenario.true_sat_pos[:, 0, :]

    # Observed DD code and phase vectors
    sd_code = np.array([
        scenario.code_obs[(1, s, 0, 0)] - scenario.code_obs[(0, s, 0, 0)] for s in range(S)
    ])
    sd_phase = np.array([
        scenario.phase_obs[(1, s, 0, 0)] - scenario.phase_obs[(0, s, 0, 0)] for s in range(S)
    ])
    dd_code_obs = D_sat @ sd_code
    dd_phase_obs = D_sat @ sd_phase

    # Gauss-Newton on [x_A (3), dd_N (S-1)]
    x_est = scenario.ref_ecef.copy()
    dd_N = np.zeros(n_dd)
    omega_e = 7.2921151467e-5
    for _ in range(10):
        ranges_A = (
            np.linalg.norm(sat_pos - x_est[None, :], axis=1)
            + omega_e * (sat_pos[:, 0] * x_est[1] - sat_pos[:, 1] * x_est[0]) / 299792458.0
        )
        ranges_B = (
            np.linalg.norm(sat_pos - x_base[None, :], axis=1)
            + omega_e * (sat_pos[:, 0] * x_base[1] - sat_pos[:, 1] * x_base[0]) / 299792458.0
        )
        los_A = (x_est[None, :] - sat_pos) / np.linalg.norm(sat_pos - x_est[None, :], axis=1)[:, None]  # (S, 3)
        los_A[:, 0] -= omega_e * sat_pos[:, 1] / 299792458.0
        los_A[:, 1] += omega_e * sat_pos[:, 0] / 299792458.0

        dd_geom = D_sat @ (ranges_A - ranges_B)
        H_x = D_sat @ los_A  # (n_dd, 3)

        r_code = dd_geom - dd_code_obs
        r_phase = dd_geom + lam * dd_N - dd_phase_obs

        # Normal equations
        H_full = np.block([
            [H_x, np.zeros((n_dd, n_dd))],
            [H_x, lam * np.eye(n_dd)],
        ])
        W_full = np.block([
            [W_code, np.zeros((n_dd, n_dd))],
            [np.zeros((n_dd, n_dd)), W_phase],
        ])
        r_full = np.concatenate([r_code, r_phase])
        step = -np.linalg.solve(H_full.T @ W_full @ H_full, H_full.T @ W_full @ r_full)
        x_est += step[:3]
        dd_N += step[3:]
        if np.linalg.norm(step) < 1e-12:
            break

    return x_est, dd_N


# --------------------------------------------------------------------------- #
# 2D ENU Mixture Density Helper (for Plotly visualizations)
# --------------------------------------------------------------------------- #
def evaluate_2d_enu_mixture(
    mode_means_ecef: np.ndarray,
    cond_cov_ecef: np.ndarray,
    weights: np.ndarray,
    ref_ecef: np.ndarray,
    r_enu_ecef: np.ndarray,
    grid_n: int = 120,
    pad_m: Optional[float] = None,
) -> Dict[str, np.ndarray]:
    """Evaluate 2D East-North Gaussian mixture density on a regular grid for Plotly."""
    means_enu = ecef_to_enu(mode_means_ecef, ref_ecef, r_enu_ecef)[:, :2]
    cov_enu = (r_enu_ecef @ cond_cov_ecef @ r_enu_ecef.T)[:2, :2]
    cov_enu = 0.5 * (cov_enu + cov_enu.T)
    inv_cov = np.linalg.inv(cov_enu)
    det_cov = float(np.linalg.det(cov_enu))
    norm_const = 1.0 / (2.0 * np.pi * np.sqrt(max(det_cov, 1e-30)))

    sig_e = np.sqrt(cov_enu[0, 0])
    sig_n = np.sqrt(cov_enu[1, 1])
    # Focus grid on significant modes (weights >= 1e-4) or top 12 modes
    sig_mask = weights >= max(1e-4, weights[0] * 1e-4)
    if np.sum(sig_mask) < 3:
        sig_mask = np.arange(len(weights)) < min(len(weights), 8)
    active_means = means_enu[sig_mask]

    if pad_m is None:
        pad_e = max(4.5 * sig_e, 0.04)
        pad_n = max(4.5 * sig_n, 0.04)
    else:
        pad_e = pad_n = pad_m

    e_min, e_max = float(np.min(active_means[:, 0]) - pad_e), float(np.max(active_means[:, 0]) + pad_e)
    n_min, n_max = float(np.min(active_means[:, 1]) - pad_n), float(np.max(active_means[:, 1]) + pad_n)

    e_grid = np.linspace(e_min, e_max, grid_n)
    n_grid = np.linspace(n_min, n_max, grid_n)
    EE, NN = np.meshgrid(e_grid, n_grid)
    density = np.zeros_like(EE)

    for h_idx, w in enumerate(weights):
        if w < 1e-9:
            continue
        de = EE - means_enu[h_idx, 0]
        dn = NN - means_enu[h_idx, 1]
        quad = inv_cov[0, 0] * de * de + 2.0 * inv_cov[0, 1] * de * dn + inv_cov[1, 1] * dn * dn
        density += w * norm_const * np.exp(-0.5 * quad)

    return {
        "e_grid": e_grid,
        "n_grid": n_grid,
        "density": density,
        "means_enu": means_enu,
        "cov_enu": cov_enu,
    }
