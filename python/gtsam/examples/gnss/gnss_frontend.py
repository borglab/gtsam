"""GNSS front-end helpers for the RTK / PPP-RTK GTSAM examples.

Hides the GNSS plumbing (RINEX / QZSS-CLAS decoding, satellite states,
observation extraction) and the LAMBDA covariance bridge, so the example
notebook can focus on building the GTSAM factor graph -- the counterpart of
``gnss_utils.py`` for these examples.

The raw-measurement front-end is installed with::

    pip install git+https://github.com/inuex35/cssrlib-numba.git@gtsam-gnss-frontend
"""
import os
from copy import deepcopy
from binascii import unhexlify
from types import SimpleNamespace

import numpy as np
import gtsam

try:
    import cssrlib.rinex as rn
    import cssrlib.gnss as gn
    from cssrlib.gnss import (rCST, rSigRnx, uTYP, sat2prn, uGNSS,
                              ecef2pos as llaFromEcef, Nav, time2gpst, time2doy,
                              epoch2time)
    from cssrlib.gnss import geodist as _geodist
    from cssrlib.rtk import rtkpos
except ImportError:
    rn = gn = None  # Pure-GTSAM helpers (e.g. _resolve_grouped_sd_lattice) still work.


def _P3(v):
    return gtsam.Point3(float(v[0]), float(v[1]), float(v[2]))


# --------------------------------------------------------------------------- #
# RTK (double difference): rover + base, data bundled with the cssrlib package
# --------------------------------------------------------------------------- #
def load_rtk(n_epochs=60):
    """Load the bundled rover/base RINEX and return per-epoch DD measurements.

    Returns a namespace with: ``frames`` (list of cssrlib DD bundles),
    ``ref_of`` (reference satellite per constellation), ``rb`` (base ECEF),
    ``x0`` (rover seed), ``xyz_ref``/``pos_ref`` (surveyed marker), ``nf``,
    ``syss`` and ``engine`` (the rtkpos instance, used by
    :func:`resolve_integer_ambiguities`).
    """
    bdir = os.path.join(os.path.dirname(gn.__file__), "data") + os.sep
    syss = (uGNSS.GPS, uGNSS.GAL)
    xyz_ref = np.array([-3962108.673, 3381309.574, 3668678.638])

    sigs = [rSigRnx("GC1C"), rSigRnx("GC2W"), rSigRnx("GL1C"), rSigRnx("GL2W"),
            rSigRnx("GS1C"), rSigRnx("GS2W"),
            rSigRnx("EC1C"), rSigRnx("EC5Q"), rSigRnx("EL1C"), rSigRnx("EL5Q"),
            rSigRnx("ES1C"), rSigRnx("ES5Q")]
    sigsb = [rSigRnx("GC1C"), rSigRnx("GC2W"), rSigRnx("GL1C"), rSigRnx("GL2W"),
             rSigRnx("GS1C"), rSigRnx("GS2W"),
             rSigRnx("EC1X"), rSigRnx("EC5X"), rSigRnx("EL1X"), rSigRnx("EL5X"),
             rSigRnx("ES1X"), rSigRnx("ES5X")]

    dec = rn.rnxdec(); dec.setSignals(sigs)
    nav = Nav(); dec.decode_nav(bdir + "SEPT078M.21P", nav)
    decb = rn.rnxdec(); decb.setSignals(sigsb)
    decb.decode_obsh(bdir + "3034078M1.21O"); dec.decode_obsh(bdir + "SEPT078M1.21O")
    nav.rb = [-3959400.631, 3385704.533, 3667523.111]
    rtk = rtkpos(nav, dec.pos)
    nav.x[0:3] = np.array(dec.pos)            # seed so qcedit computes elevations

    frames = []
    sync = rn.sync_obs_hold(dec, decb, maxage=nav.maxtdiff)
    for ne, (obs, obsb, dt) in enumerate(sync):
        if ne >= n_epochs:
            break
        if obsb is None:
            continue
        dd = rtk.prepare_double_difference_measurements(obs, obsb, pos_pred=dec.pos)
        if dd is not None:
            frames.append((obs, obsb, dd))

    # reference satellite per constellation = max cumulative elevation
    el_cum = {}
    for (_, _, dd) in frames:
        for k, s in enumerate(dd.sat):
            if dd.el[k] > 0:
                el_cum[int(s)] = el_cum.get(int(s), 0.0) + dd.el[k]
    ref_of = {}
    for s, e in el_cum.items():
        sys = sat2prn(s)[0]
        if sys in syss and (sys not in ref_of or e > el_cum[ref_of[sys]]):
            ref_of[sys] = s

    return SimpleNamespace(
        frames=frames, ref_of=ref_of, rb=np.array(nav.rb), x0=np.array(dec.pos),
        xyz_ref=xyz_ref, pos_ref=llaFromEcef(xyz_ref), nf=nav.nf, syss=syss,
        engine=rtk)


def dd_observations(frame, data):
    """Yield ready-to-use double differences for one epoch.

    For batched pseudoranges, group by (ref, f). Each pr_ref or pr_target
    tuple gives rover and base readings followed by satellite positions.
    Construct DifferencedPseudorange with the base position and satellite
    positions at base and rover times, then pass that model, the rover minus
    base reading and sigma to an empty DoubleDifferencePseudorangeFactor via
    ``add(model, measured, sigma)``.
    Carrier-phase observations follow the same pattern with
    ``DifferencedCarrierPhase`` and
    ``DoubleDifferenceCarrierPhaseFactor.add(ambKey, model, measured, sigma)``.
    """
    obs, obsb, dd = frame
    by_sys = {}
    for k, s in enumerate(dd.sat):
        by_sys.setdefault(sat2prn(int(s))[0], []).append(k)
    for sys, ks in by_sys.items():
        ref = data.ref_of.get(sys)
        ridx = next((k for k in ks if int(dd.sat[k]) == ref), None)
        if ridx is None:
            continue
        for f in range(data.nf):
            lam = obs.sig[sys][uTYP.L][f].wavelength()
            pr_rr, pr_br = obs.P[dd.iu[ridx], f], obsb.P[dd.ir[ridx], f]
            cp_rr = obs.L[dd.iu[ridx], f] * lam
            cp_br = obsb.L[dd.ir[ridx], f] * lam
            if 0.0 in (pr_rr, pr_br, cp_rr, cp_br):
                continue
            rs_ref = _P3(dd.rs[dd.iu[ridx], :3])
            rsb_ref = _P3(dd.rsb[dd.ir[ridx], :3])
            pr_ref = (pr_rr, pr_br, rs_ref, rsb_ref)
            w_ref = 1.0 / max(np.sin(dd.el[ridx]), 0.1)
            sd_ref = ((cp_rr - cp_br) - (pr_rr - pr_br)) / lam
            for k in ks:
                if k == ridx:
                    continue
                tgt = int(dd.sat[k])
                pr_tr, pr_tb = obs.P[dd.iu[k], f], obsb.P[dd.ir[k], f]
                cp_tr = obs.L[dd.iu[k], f] * lam
                cp_tb = obsb.L[dd.ir[k], f] * lam
                if 0.0 in (pr_tr, pr_tb, cp_tr, cp_tb):
                    continue
                rs_j, rsb_j = _P3(dd.rs[dd.iu[k], :3]), _P3(dd.rsb[dd.ir[k], :3])
                w_target = 1.0 / max(np.sin(dd.el[k]), 0.1)
                geom = (rs_ref, rs_j, rsb_ref, rsb_j, _P3(data.rb))
                yield SimpleNamespace(
                    ref=ref, tgt=tgt, f=f, lam=lam, w=max(w_ref, w_target),
                    w_ref=w_ref, w_target=w_target,
                    sd_ref=sd_ref, sd_tgt=((cp_tr - cp_tb) - (pr_tr - pr_tb)) / lam,
                    pr_ref=pr_ref, pr_target=(pr_tr, pr_tb, rs_j, rsb_j),
                    pr_args=(pr_rr, pr_br, pr_tr, pr_tb, *geom),
                    cp_args=(cp_rr, cp_br, cp_tr, cp_tb, *geom))


# --------------------------------------------------------------------------- #
# PPP-RTK (undifferenced): single receiver + QZSS CLAS (downloaded data)
# --------------------------------------------------------------------------- #
def load_ppp(datadir, n_epochs=120, min_epoch=20):
    """Decode QZSS CLAS and return per-epoch undifferenced PPP measurements.

    Returns a namespace with ``frames`` (cssrlib PPP bundles), ``x0`` (a seed
    ~7 m off truth), ``xyz_ref``/``pos_ref``, ``nf``, ``syss``, ``ztd_sig`` and
    ``engine`` (the ppprtkpos instance).
    """
    from cssrlib.cssrlib import cssr
    from cssrlib.peph import atxdec, searchpcv
    from cssrlib.ppprtk import ppprtkpos
    from cssrlib.rinex import rnxdec

    syss = (uGNSS.GPS, uGNSS.GAL, uGNSS.QZS)
    xyz_ref = np.array([-3962108.7007, 3381309.5532, 3668678.6648])
    ep = [2025, 8, 21, 7, 0, 0]
    time = epoch2time(ep)
    doy = int(time2doy(time))
    let = chr(ord("a") + ep[3])
    bdir = f"{datadir}/doy{ep[0]:04d}-{doy:03d}/"

    sigs = [rSigRnx("GC1C"), rSigRnx("GC2W"), rSigRnx("EC1C"), rSigRnx("EC5Q"),
            rSigRnx("JC1C"), rSigRnx("JC2L"),
            rSigRnx("GL1C"), rSigRnx("GL2W"), rSigRnx("EL1C"), rSigRnx("EL5Q"),
            rSigRnx("JL1C"), rSigRnx("JL2L"),
            rSigRnx("GS1C"), rSigRnx("GS2W"), rSigRnx("ES1C"), rSigRnx("ES5Q"),
            rSigRnx("JS1C"), rSigRnx("JS2L")]
    nav = Nav(); nav = rnxdec().decode_nav(bdir + f"{doy:03d}{let}_rnx.nav", nav)
    atx = atxdec(); atx.readpcv(f"{datadir}/antex/igs20.atx")
    rnx = rnxdec(); rnx.setSignals(sigs)
    cs = cssr(); cs.monlevel = 0; cs.week = time2gpst(time)[0]
    cs.read_griddef(f"{datadir}/clas_grid.def")
    assert rnx.decode_obsh(bdir + f"{doy:03d}{let}_rnx.obs") >= 0
    rnx.autoSubstituteSignals()
    ppp = ppprtkpos(nav, rnx.pos)
    nav.rcv_ant = searchpcv(atx.pcvr, rnx.ant, rnx.ts); nav.sat_ant = atx.pcvs
    cs.find_grid_index(llaFromEcef(rnx.pos))

    v = np.genfromtxt(bdir + f"{doy:03d}{let}_qzsl6.txt",
                      dtype=[("wn", "int"), ("tow", "int"), ("prn", "int"),
                             ("type", "int"), ("len", "int"), ("nav", "S500")])
    frames = []
    obs = rnx.decode_obs()
    while time > obs.t and obs.t.time != 0:
        obs = rnx.decode_obs()
    for k in range(n_epochs):
        week, tow = time2gpst(obs.t)
        vi = v[(v["tow"] == tow) & (v["type"] == 0) & (v["prn"] == 199)]
        if len(vi) > 0:
            cs.decode_l6msg(unhexlify(vi["nav"][0]), 0)
            if cs.fcnt == 5:
                cs.decode_cssr(bytes(cs.buff), 0)
        if k == 0:
            nav.t = deepcopy(obs.t); t0 = deepcopy(obs.t)
            t0.time = t0.time // 30 * 30; cs.time = obs.t; nav.time_p = t0
        if cs.chk_stat():
            ppm = ppp.prepare_ppp_measurements(obs, cs=cs, pos_pred=rnx.pos)
            if ppm is not None and k >= min_epoch:
                frames.append(ppm)
        obs = rnx.decode_obs()
        if obs.t.time == 0:
            break

    ztd_sigs = [fr.ztd_sig for fr in frames if np.isfinite(fr.ztd_sig)]
    return SimpleNamespace(
        frames=frames, x0=xyz_ref + np.array([5.0, -4.0, 3.0]), xyz_ref=xyz_ref,
        pos_ref=llaFromEcef(xyz_ref), nf=nav.nf, syss=syss,
        ztd_sig=float(np.median(ztd_sigs)) if ztd_sigs else 0.1, engine=ppp)


def undiff_observations(frame, data):
    """Yield ready-to-use undifferenced observations for one PPP epoch.

    Each item carries the satellite/clock/iono bookkeeping plus ``pr_args``
    ``(measured, sat_pos, wet_map, iono_coeff, sat_clock)`` and ``cp_args``
    ``(measured, sat_pos, wet_map, iono_coeff, wavelength, sat_clock)`` for
    populating ``UndifferencedPseudorangeFactor`` and
    ``UndifferencedCarrierPhaseFactor`` via ``add(...)``.
    Only satellites with both frequencies present (so the slant iono is
    observable) are returned.
    """
    fr = frame
    rr = fr.pos_pred
    nf = data.nf
    for i, s in enumerate(fr.sat):
        s = int(s); sys = sat2prn(s)[0]
        if sys not in data.syss or fr.el[i] <= 0:
            continue
        if not np.all(np.isfinite(fr.rs[i])) or np.linalg.norm(fr.rs[i]) < 1e6:
            continue
        if not (fr.y[i, 0] != 0 and fr.y[i, 1] != 0
                and fr.y[i, nf] != 0 and fr.y[i, nf + 1] != 0):
            continue
        geom, _ = _geodist(fr.rs[i], rr)
        s_el = 1.0 / max(np.sin(fr.el[i]), 0.1)
        sat_pos = _P3(fr.rs[i])
        for f in range(nf):
            lam, mu = fr.lam[i, f], fr.mu[i, f]
            if lam <= 0 or mu <= 0 or fr.y[i, f] == 0 or fr.y[i, nf + f] == 0:
                continue
            m_phase = fr.y[i, f] + geom
            m_code = fr.y[i, nf + f] + geom
            iono_sig = min(fr.iono_sig[i] if np.isfinite(fr.iono_sig[i])
                           else 0.05, 0.01)
            yield SimpleNamespace(
                sat=s, sys=sys, f=f, lam=lam, s_el=s_el, iono_sig=iono_sig,
                clock_init=float(m_code - geom) / rCST.CLIGHT,  # [s]
                amb_init=float((m_phase - geom - (m_code - geom)) / lam),
                pr_args=(m_code, sat_pos, fr.mapfw[i], mu, 0.0),
                cp_args=(m_phase, sat_pos, fr.mapfw[i], mu, lam, 0.0))


# --------------------------------------------------------------------------- #
# Doppler (range rate): single receiver, same open-sky RINEX as the PPP example
# --------------------------------------------------------------------------- #
def load_doppler(observation_path, navigation_path=None, reference_ecef=None,
                 n_epochs=120, elmask_deg=15.0):
    """Load RINEX files and return per-epoch Doppler measurements.

    ``observation_path`` and ``navigation_path`` can point to any static-receiver
    RINEX observation and broadcast-navigation files. For compatibility with
    this example, omitting ``navigation_path`` treats ``observation_path`` as
    the cssrlib-data root and selects the open-sky day 233 files automatically.
    ``reference_ecef`` defaults to the RINEX header position for custom files.

    Returns a namespace with ``frames`` (list of per-epoch namespaces holding
    the observation time and the per-satellite records), ``xyz_ref``/``pos_ref``
    (the surveyed static marker, so the true velocity is zero) and ``syss``.
    """
    from cssrlib.ephemeris import satposs
    from cssrlib.gnss import geodist, satazel
    from cssrlib.rinex import rnxdec

    syss = (uGNSS.GPS, uGNSS.GAL, uGNSS.QZS)
    elmask = np.deg2rad(elmask_deg)
    if navigation_path is None:
        bdir = f"{observation_path}/doy2025-233/"
        observation_path = bdir + "233h_rnx.obs"
        navigation_path = bdir + "233h_rnx.nav"
        if reference_ecef is None:
            reference_ecef = [-3962108.7007, 3381309.5532, 3668678.6648]

    sigs = [rSigRnx(f"{c}{t}1{a}") for c, a in (("G", "C"), ("E", "C"), ("J", "C"))
            for t in "CLDS"]
    nav = rnxdec().decode_nav(str(navigation_path), Nav())
    rnx = rnxdec()
    rnx.setSignals(sigs)
    assert rnx.decode_obsh(str(observation_path)) >= 0
    rnx.autoSubstituteSignals()
    xyz_ref = np.asarray(rnx.pos if reference_ecef is None else reference_ecef,
                         dtype=float)
    pos_ref = llaFromEcef(xyz_ref)

    frames = []
    for _ in range(n_epochs):
        obs = rnx.decode_obs()
        if obs.t.time == 0:
            break
        rs, vs, dts, svh, _ = satposs(obs, nav)
        sats = {}
        for i, s in enumerate(obs.sat):
            s = int(s)
            sys = sat2prn(s)[0]
            if sys not in syss or svh[i] != 0:
                continue
            if obs.D[i, 0] == 0.0 or obs.P[i, 0] == 0.0:
                continue
            if not np.all(np.isfinite(rs[i])) or np.linalg.norm(rs[i]) < 1e6:
                continue
            _, e = geodist(rs[i], xyz_ref)
            _, el = satazel(pos_ref, e)
            if el < elmask:
                continue
            sats[s] = SimpleNamespace(
                sat=s, sys=sys, doppler=obs.D[i, 0], el=el, los=e,
                lam=obs.sig[sys][uTYP.L][0].wavelength(),
                sat_pos=rs[i].copy(), sat_vel=vs[i].copy(), sat_clk=dts[i])
        frames.append(SimpleNamespace(t=obs.t, sats=sats))

    return SimpleNamespace(frames=frames, xyz_ref=xyz_ref, pos_ref=pos_ref,
                           syss=syss)


def doppler_observations(previous, current, data):
    """Yield ready-to-use Doppler observations for one pair of epochs.

    Only satellites seen at both epochs are returned, because the receiver
    clock drift is modelled as the difference of the two clock-bias states and
    the satellite clock drift is differenced from the same pair::

        factor = DopplerFactor(vel, biasPrev, biasCurr, dt)
        for o in doppler_observations(previous, current, data):
            hz, wavelength, position, velocity, receiver = o.meas_args
            factor.add(
                gtsam.gnss.RangeRate(position, velocity, receiver, o.sat_drift),
                -wavelength * hz, sigma * o.w)
    """
    from cssrlib.gnss import timediff

    dt = timediff(current.t, previous.t)
    for s, o in current.sats.items():
        if s not in previous.sats:
            continue
        sat_drift = (o.sat_clk - previous.sats[s].sat_clk) / dt
        yield SimpleNamespace(
            sat=s, sys=o.sys, el=o.el, los=o.los, lam=o.lam, dt=dt,
            sat_drift=sat_drift,
            w=1.0 / max(np.sin(o.el), 0.1),
            meas_args=(o.doppler, o.lam, o.sat_pos, o.sat_vel, data.xyz_ref),
            epoch_args=(dt, sat_drift))


def save_doppler_data(data, path):
    """Save factor-ready Doppler arrays for use without cssrlib."""
    from cssrlib.gnss import timediff

    records, offsets = [], [0]
    epoch_dt = [0.0]
    for previous, current in zip(data.frames[:-1], data.frames[1:]):
        records.extend(doppler_observations(previous, current, data))
        offsets.append(len(records))
        epoch_dt.append(timediff(current.t, previous.t))

    enu_R_ecef = gtsam.gnss.enuRotationFromEcef(*np.rad2deg(data.pos_ref[:2]))
    np.savez_compressed(
        path,
        receiver_ecef=data.xyz_ref,
        # Keep the original archive key for existing Doppler data readers.
        ecef_R_enu=enu_R_ecef.matrix(),
        epoch_dt=np.asarray(epoch_dt),
        epoch_offsets=np.asarray(offsets, dtype=np.int32),
        satellite=np.asarray([o.sat for o in records], dtype=np.int16),
        doppler=np.asarray([o.meas_args[0] for o in records]),
        elevation=np.asarray([o.el for o in records]),
        wavelength=np.asarray([o.lam for o in records]),
        satellite_position=np.asarray([o.meas_args[2] for o in records]),
        satellite_velocity=np.asarray([o.meas_args[3] for o in records]),
        satellite_clock_drift=np.asarray([o.sat_drift for o in records]),
    )


# --------------------------------------------------------------------------- #
# Integer ambiguity resolution (native C++ gtsam.Lattice) on a GTSAM float
# --------------------------------------------------------------------------- #
def _resolve_grouped_sd_lattice(x_float, n_float, p_xn, q_n, group_ids,
                                elevations, ratio_thresh=None):
    """Resolve grouped between-satellite differences using C++ gtsam.Lattice.

    Forms between-satellite differences within each ``(constellation, f)``
    group (double differences for RTK between-receiver ambiguities; grouped
    single differences for undifferenced PPP ambiguities) and solves the
    integer least-squares problem natively via ``gtsam.Lattice``.

    By default (``ratio_thresh=None``), uses the fast single-candidate MAP
    search (``closestInteger``) and returns the MAP fix directly (dropping
    the lowest-elevation ambiguity only if the difference covariance is
    singular). When ``ratio_thresh`` is set (e.g. ``3.0``), runs
    ``kClosestIntegers(u_hat, 2)`` and requires ``d2[1] > d2[0]`` and
    ``d2[1] >= ratio_thresh * d2[0]``, falling back via Partial Ambiguity
    Resolution (dropping the lowest-elevation ambiguity) until accepted or
    fewer than 3 differences remain.

    Returns ``(n_diff, x_fixed)`` where ``n_diff`` is the number of resolved
    grouped between-satellite differences and ``x_fixed`` is the conditional
    target estimate (or ``(0, None)`` if no subset succeeds).
    """
    active = list(range(len(n_float)))
    while len(active) >= 4:
        # Group active indices by (constellation, freq)
        by_group = {}
        for idx in active:
            by_group.setdefault(group_ids[idx], []).append(idx)

        diff_rows = []
        for g_idxs in by_group.values():
            if len(g_idxs) < 2:
                continue
            # Use highest-elevation satellite in the group as difference ref
            ref = max(g_idxs, key=lambda i: elevations[i])
            for i in g_idxs:
                if i == ref:
                    continue
                row = np.zeros(len(n_float))
                row[i] = 1.0
                row[ref] = -1.0
                diff_rows.append(row)

        if len(diff_rows) < 3:
            return 0, None

        D = np.vstack(diff_rows)
        u_hat = D @ n_float
        Q_diff = D @ q_n @ D.T
        Q_diff = 0.5 * (Q_diff + Q_diff.T)

        try:
            lat = gtsam.Lattice.FromCovariance(Q_diff, gtsam.LatticeReduction.LLL)
            if ratio_thresh is None:
                best = lat.closestInteger(u_hat)
                u_fixed = np.asarray(best.coordinates, dtype=float)
                accepted = True
            else:
                kres = lat.kClosestIntegers(u_hat, 2)
                d2 = np.asarray(kres.squaredDistances, dtype=float)
                accepted = (len(d2) == 1) or (
                    d2[1] > d2[0] and d2[1] >= ratio_thresh * d2[0]
                )
                u_fixed = np.asarray(kres.coordinates[0], dtype=float)
        except (ValueError, RuntimeError):
            # Singular / ill-conditioned subset: drop lowest-elevation ambiguity and retry
            drop = min(active, key=lambda i: elevations[i])
            active.remove(drop)
            continue

        if accepted:
            p_xu = p_xn @ D.T
            x_fixed = x_float + p_xu @ np.linalg.solve(Q_diff, u_fixed - u_hat)
            return len(diff_rows), x_fixed

        # Partial Ambiguity Resolution: drop lowest-elevation ambiguity
        drop = min(active, key=lambda i: elevations[i])
        active.remove(drop)

    return 0, None


def ambiguity_signals(res, amb_key, sats, el, seen_am, nf, syss, elmaskar_deg=15.0):
    """Yield eligible (key, constellation and frequency group, elevation) triples."""
    el_min = np.deg2rad(elmaskar_deg)
    for sat, elevation in zip(sats, el):
        system = sat2prn(int(sat))[0]
        if system not in syss or not np.isfinite(elevation) or elevation < el_min:
            continue
        for f in range(nf):
            key = amb_key(int(sat), f)
            if key in seen_am and res.exists(key):
                yield key, (system, f), float(elevation)


def resolve_integer_ambiguities(engine, isam, res, x_key, amb_key, sats, el,
                                seen_am, nf, syss,
                                conv_sigma=None, elmaskar_deg=15.0,
                                ratio_thresh=None):
    """Fix integer ambiguities natively in GTSAM via `gtsam.Lattice` (no external LAMBDA).

    Extracts the float ambiguities and joint covariance from ISAM2, forms
    per-constellation/per-frequency between-satellite differences, and solves
    the integer least-squares problem with C++ `gtsam.Lattice` (LLL reduction +
    Schnorr-Euchner search). Returns the MAP fix by default
    (``ratio_thresh=None``); pass a numeric ``ratio_thresh`` (e.g. ``3.0``) to
    enable opt-in ratio validation with elevation-based Partial Ambiguity
    Resolution fallback.
    ``engine`` is kept in the signature for API compatibility and is not called.

    Returns ``(n_diff, fixed_xyz)`` -- number of fixed grouped between-satellite
    differences and the fixed ECEF position, or ``(0, None)`` if AR was skipped
    or rejected under an explicit ``ratio_thresh``.
    """
    del engine  # No external LAMBDA solver needed; solved natively via gtsam.Lattice.
    x_float = np.array(res.atPoint3(x_key), dtype=float)
    signals = list(ambiguity_signals(res, amb_key, sats, el, seen_am, nf, syss, elmaskar_deg))
    if len(signals) < 4:
        return 0, None

    p_pos = isam.marginalCovariance(x_key)
    if conv_sigma is not None and np.sqrt(np.trace(p_pos)) > conv_sigma:
        return 0, None

    m = len(signals)
    keys, group_ids, elevations = zip(*signals)
    n_float = np.array([res.atDouble(key) for key in keys], dtype=float)
    kv = gtsam.KeyVector(list(keys))
    jm = isam.jointMarginalCovariance(kv)
    q_n = np.zeros((m, m), dtype=float)
    p_xn = np.zeros((3, m), dtype=float)
    for a, key in enumerate(keys):
        q_n[a, a] = jm.at(key, key)[0, 0]
        p_xn[:, a] = isam.jointMarginalCovariance(
            gtsam.KeyVector([x_key, key])
        ).at(x_key, key)[:, 0]
        for b in range(a + 1, m):
            c = jm.at(key, keys[b])[0, 0]
            q_n[a, b] = c
            q_n[b, a] = c

    if not (np.all(np.isfinite(q_n)) and np.all(np.isfinite(p_xn))):
        return 0, None

    return _resolve_grouped_sd_lattice(
        x_float, n_float, p_xn, q_n, group_ids, elevations,
        ratio_thresh=ratio_thresh,
    )


def enu_error(pos_ref, xyz_ref, xyz):
    """2D and 3D error [m] of an ECEF estimate against the surveyed marker."""
    enu_R_ecef = gtsam.gnss.enuRotationFromEcef(*np.rad2deg(pos_ref[:2]))
    enu = gtsam.gnss.enuFromEcef(xyz, xyz_ref, enu_R_ecef)
    return float(np.hypot(enu[0], enu[1])), float(np.linalg.norm(enu))
