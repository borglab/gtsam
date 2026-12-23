"""Compare robust weighting schemes for clock-eliminated GNSS factors on seeded trials.

A static rover on a short baseline tracks GPS L1 code and phase. In the slip cases one
satellite slips by whole cycles without being flagged. In the outlier case one satellite,
drawn anew at every epoch, has bad code and phase. The seed sets the site (and so the
satellite geometry), the slip epoch, the outliers and the noise. All methods see the same
observations and differ only in how the receiver clock is removed and where the loss acts:

  gaussian  DoubleDifference*, no robust loss
  block     DoubleDifference*, one weight per factor (ReweightScheme.Block, the default)
  scalar    DoubleDifference*, ReweightScheme.Scalar
  explicit  ReceiverDifference*, one weight per satellite, one free clock per factor

An accepted fix is wrong if its integers match neither the ambiguities before the slip
nor those after it. Position errors are three-dimensional. A slip exactly halfway leaves
a per-satellite Huber objective flat along that ambiguity, so the epoch is random unless
--slip-epoch fixes it.

Eliminating the clock under the same per-satellite loss makes scalar and explicit agree,
unless a redescending loss leads them to different minima. The last line reports how often
they do.

Usage:
  python robust_clock_elimination_trials.py --trials 200 --loss Huber
"""
import argparse
import time
from collections import defaultdict

import gtsam
import numpy as np
from gtsam import gnss
from gtsam.symbol_shorthand import B, C, N, X

SPEED_OF_LIGHT = 299792458.0
BAND = gtsam.GnssBand.L1
WAVELENGTH = gtsam.GnssConstellation.wavelength(BAND)
BASE, ROVER = 0, 1
METHODS = ("gaussian", "block", "scalar", "explicit")
CASES = ("clean", "slip on reference", "slip on another", "outlier per epoch")


def select_site(args, seed):
    """Draw sites until enough satellites stay above the mask, spread over azimuth."""
    rng = np.random.default_rng(seed)
    gps = gtsam.GnssConstellation(seed, 0.0)
    gps.addGps()
    times = args.dt * np.arange(args.epochs)
    for _ in range(10000):
        lat, lon = rng.uniform(-60, 60), rng.uniform(-180, 180)
        frame = gtsam.Pose3(gnss.enuRotationFromEcef(lat, lon).inverse(),
                            gnss.ecefFromLla(lat, lon, 100.0))
        visible = [i for i in range(gps.size())
                   if min(gps.elevation(frame, i, t) for t in times) > np.deg2rad(args.mask)]
        if len(visible) >= args.satellites:
            return gps, frame, rng.permutation(visible)[:args.satellites]
    raise ValueError(f"No site sees {args.satellites} satellites above {args.mask} degrees")


def simulate(args, seed, slip=None):
    """Simulate one static rover, with an optional unflagged slip on one satellite."""
    params = gtsam.GnssSimulationParams()
    params.sigmaCode, params.sigmaPhase = args.sigma_code, args.sigma_phase
    params.minElevation = np.deg2rad(args.mask)
    gps, frame, ids = select_site(args, seed)
    runner = gtsam.GnssScenarioRunner(gps, frame, args.epochs, args.dt, params)
    for s in ids:
        runner.addSatellite(int(s), BAND)
    start = gtsam.Pose3(gtsam.Rot3(), np.array(args.baseline))
    runner.addAntenna(gtsam.ConstantTwistScenario(np.zeros(3), np.zeros(3), start), np.zeros(3))
    ids = [runner.satelliteId(i) for i in range(runner.satelliteCount())]
    if slip is not None:
        margin = args.epochs // 6
        epoch = args.slip_epoch or int(
            np.random.default_rng([seed, 1]).integers(margin, args.epochs - margin))
        runner.addSlip(ROVER, ids[slip], epoch, BAND, args.cycles)
    return runner.simulate(seed), ids


def estimator(loss, scalar):
    """Create an M-estimator with GTSAM's default tuning for that loss."""
    mest = gtsam.noiseModel.mEstimator
    constant = {"Huber": 1.345, "Cauchy": 2.3849}[loss]
    scheme = mest.Base.ReweightScheme.Scalar if scalar else mest.Base.ReweightScheme.Block
    return getattr(mest, loss).Create(constant, scheme)


def draw_outliers(args, seed):
    """Per epoch, give one random satellite an error of --outlier sigmas in code and phase."""
    rng = np.random.default_rng([seed, 2])
    errors = np.zeros((args.epochs, args.satellites))
    errors[np.arange(args.epochs), rng.integers(args.satellites, size=args.epochs)] = (
        args.outlier * rng.choice([-1, 1], args.epochs))
    return errors


def build(args, data, ids, errors, method):
    """Build one code and one phase factor per epoch, and a start several meters off."""
    graph, start = gtsam.NonlinearFactorGraph(), gtsam.Values()
    base = data.receiver(BASE, 0).position
    truth = data.receiver(ROVER, 0).position
    guess = truth + np.array([2.0, -1.5, 1.0])
    start.insert(X(0), gtsam.Point3(*guess))
    code_sigma, phase_sigma = np.sqrt(2) * args.sigma_code, np.sqrt(2) * args.sigma_phase
    robust = None if method == "gaussian" else estimator(args.loss, method != "block")
    for k in range(args.epochs):
        if method == "explicit":
            code = gtsam.ReceiverDifferencePseudorangeFactor(X(0), B(k), robust)
            phase = gtsam.ReceiverDifferenceCarrierPhaseFactor(X(0), C(k), robust)
        else:
            mode = getattr(gtsam.ClockElimination, args.elimination)
            code = gtsam.DoubleDifferencePseudorangeFactor(X(0), mode, robust)
            phase = gtsam.DoubleDifferenceCarrierPhaseFactor(X(0), mode, robust)
        for i, s in enumerate(ids):
            satellite = data.satellite(s, k).position
            rover, reference = (data.observation(r, s, k, BAND) for r in (ROVER, BASE))
            code_model = gnss.DifferencedPseudorange(base, satellite, satellite)
            phase_model = gnss.DifferencedCarrierPhase(WAVELENGTH, base, satellite, satellite)
            z_code = rover.code - reference.code + errors[k, i] * code_sigma
            z_phase = rover.phase - reference.phase + errors[k, i] * phase_sigma
            code.add(code_model, z_code, code_sigma)
            phase.add(N(i), phase_model, z_phase, phase_sigma)
            if k == 0:
                start.insert(N(i), (z_phase - z_code) / WAVELENGTH)
        if method == "explicit":  # The clock is a graph variable, in seconds.
            for factor, key in ((code, B(k)), (phase, C(k))):
                start.insert(key, 0.0)
                clocks = -factor.unwhitenedError(start) / SPEED_OF_LIGHT
                start.update(key, float(np.median(clocks)))
        graph.add(code)
        graph.add(phase)
    return graph, start, truth


def run_trial(args, seed, case, method):
    """Solve one trial and classify its full and partial ambiguity fixes."""
    # The first satellite added is the double-difference reference.
    slip = {"slip on reference": 0, "slip on another": args.satellites - 1}.get(case)
    data, ids = simulate(args, seed, slip)
    errors = np.zeros((args.epochs, args.satellites))
    if case == "outlier per epoch":
        errors = draw_outliers(args, seed)
    graph, start, truth = build(args, data, ids, errors, method)
    # Single differences share one edge, so their cycles are the double-difference integers.
    edges = [gtsam.AmbiguityEdge(1, 0, 0, N(i)) for i in range(len(ids))]
    ambiguities = gtsam.AmbiguityGraph(edges)
    graph.push_back(ambiguities.cutSpaceFactors(1.0))

    params = gtsam.LevenbergMarquardtParams()
    params.setMaxIterations(200)
    params.setRelativeErrorTol(1e-12)
    params.setAbsoluteErrorTol(1e-12)
    tic = time.perf_counter()
    estimate = gtsam.LevenbergMarquardtOptimizer(graph, start, params).optimize()
    seconds = time.perf_counter() - tic

    def single_difference(epoch):
        rover, base = (np.array([data.truth(r, s, epoch, BAND).ambiguity() for s in ids])
                       for r in (ROVER, BASE))
        return rover - base

    basis = np.asarray(ambiguities.cycleBasis())
    before = np.round(basis @ single_difference(0))
    after = np.round(basis @ single_difference(args.epochs - 1))

    full = ambiguities.resolve(graph, estimate, [X(0)], True, gtsam.LatticeReduction.MLAMBDA)
    partial = ambiguities.resolvePartial(graph, estimate, [X(0)])
    full_fixed = full.secondSquaredDistance >= args.ratio * full.squaredDistance
    full_right = any(np.allclose(full.integerCycles, u) for u in (before, after))
    partial_right = partial.fixed and any(
        np.allclose(partial.fixedZ, np.asarray(partial.zTransform) @ u) for u in (before, after))
    error = lambda x: float(np.linalg.norm(np.asarray(x) - truth))
    return dict(
        x=np.asarray(estimate.atPoint3(X(0))), cost=graph.error(estimate), seconds=seconds,
        float_error=error(estimate.atPoint3(X(0))),
        full=bool(full_fixed), full_wrong=bool(full_fixed and not full_right),
        full_error=error(full.targetState),
        partial=bool(partial.fixed), partial_wrong=bool(partial.fixed and not partial_right),
        partial_error=error(partial.targetState), fixed=partial.numFixed, total=partial.numTotal)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--trials", type=int, default=100)
    parser.add_argument("--first-seed", type=int, default=0)
    parser.add_argument("--epochs", type=int, default=60)
    parser.add_argument("--dt", type=float, default=5.0, help="seconds between epochs")
    parser.add_argument("--satellites", type=int, default=9)
    parser.add_argument("--mask", type=float, default=10.0, help="elevation mask, degrees")
    parser.add_argument("--slip-epoch", type=int, help="default: drawn for each seed")
    parser.add_argument("--cycles", type=int, default=1)
    parser.add_argument("--outlier", type=float, default=20.0, help="size in sigmas")
    parser.add_argument("--sigma-code", type=float, default=0.3, help="undifferenced, meters")
    parser.add_argument("--sigma-phase", type=float, default=0.003, help="undifferenced, meters")
    parser.add_argument("--baseline", type=float, nargs=3, default=(1500.0, -800.0, 30.0))
    parser.add_argument("--loss", choices=("Huber", "Cauchy"), default="Huber")
    parser.add_argument("--elimination", choices=("DoubleDifference", "Projection"),
                        default="DoubleDifference")
    parser.add_argument("--ratio", type=float, default=3.0)
    parser.add_argument("--methods", nargs="+", choices=METHODS, default=METHODS)
    parser.add_argument("--cases", nargs="+", choices=CASES, default=CASES)
    parser.add_argument("--save", help="write every trial to this .npz file")
    args = parser.parse_args()

    results = defaultdict(list)
    for case in args.cases:
        for seed in range(args.first_seed, args.first_seed + args.trials):
            for method in args.methods:
                results[case, method].append(run_trial(args, seed, case, method))

    print(f"{args.trials} trials per case, loss {args.loss}, {args.elimination}, "
          f"ratio {args.ratio}")
    print("case               method     full wrong partial wrong >0.3 m  float RMS "
          "fix median  fix max    solve")
    for (case, method), rows in results.items():
        column = lambda name: np.array([r[name] for r in rows])
        fixes = column("partial_error")[column("partial")]
        print(f"{case:18s} {method:9s} {column('full').sum():5d} {column('full_wrong').sum():5d} "
              f"{column('partial').sum():7d} {column('partial_wrong').sum():5d} "
              f"{(fixes > 0.3).sum():6d} "
              f"{np.sqrt(np.mean(column('float_error') ** 2)):8.3f} m "
              f"{np.median(fixes) if len(fixes) else np.nan:8.3f} m "
              f"{max(fixes, default=np.nan):6.2f} m "
              f"{1e3 * column('seconds').mean():5.1f} ms")
    if {"scalar", "explicit"} <= set(args.methods):
        gap = np.array([np.linalg.norm(a["x"] - b["x"]) for case in args.cases
                        for a, b in zip(results[case, "scalar"], results[case, "explicit"])])
        print(f"scalar and explicit: float positions within 1 mm in {(gap < 1e-3).sum()} of "
              f"{len(gap)} trials, at most {gap.max():.2g} m apart")
    if args.save:
        np.savez(args.save, **{f"{case}|{method}|{name}": np.array([r[name] for r in rows])
                               for (case, method), rows in results.items()
                               for name in rows[0]})


if __name__ == "__main__":
    main()
