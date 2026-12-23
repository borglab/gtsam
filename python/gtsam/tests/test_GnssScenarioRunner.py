"""Regression tests for the shared GNSS simulation interface."""

import unittest

import gtsam
import numpy as np


class TestGnssScenarioRunner(unittest.TestCase):
    def setUp(self):
        self.frame = gtsam.Pose3(gtsam.Rot3(), np.array([0.0, 0.0, 6356752.0]))
        self.gps = gtsam.GnssConstellation(42, 0.0)
        self.gps.addGps()
        self.params = gtsam.GnssSimulationParams()

    def test_atlanta_frame(self):
        """The Atlanta preset uses the same frame as a custom ENU trajectory."""
        gnss = gtsam.gnss
        origin = gnss.ecefFromLla(33.7756, -84.3963, 290.0)
        rotation = gnss.enuRotationFromEcef(33.7756, -84.3963)
        runner = gtsam.GnssScenarioRunner.Atlanta(3, 10.0, 42, self.params)
        self.assertEqual(runner.satelliteCount(), 7)
        data = runner.simulate(42)
        self.assertTrue(data.hasObservation(1, runner.satelliteId(0), 2, gtsam.GnssBand.L1))
        np.testing.assert_allclose(runner.enuFrame().translation(), origin)
        rover = data.receiver(1, 0).position
        local = gnss.enuFromEcef(rover, origin, rotation)
        np.testing.assert_allclose(local, [120, -42.5, 4], rtol=0, atol=1e-8)
        np.testing.assert_allclose(gnss.ecefFromEnu(local, origin, rotation),
                                   rover, rtol=0, atol=1e-8)
        np.testing.assert_allclose(gnss.ecefFromLla(0, 0), [6378137, 0, 0])

    def test_trajectory(self):
        """Trajectory rows and single points use the same ENU convention."""
        gnss = gtsam.gnss
        origin = gnss.ecefFromLla(0, 0)
        rotation = gnss.enuRotationFromEcef(0, 0)
        local = np.array([[0., 0., 0.], [1., 2., 3.]])
        ecef = gnss.ecefFromEnu(local, origin, rotation)
        np.testing.assert_allclose(ecef, [origin, [6378140, 1, 2]])
        np.testing.assert_allclose(gnss.enuFromEcef(ecef, origin, rotation), local)
        with self.assertRaises(ValueError):
            gnss.ecefFromEnu(local.T, origin, rotation)

    def rig(self, epochs):
        """Sample both antenna trajectories before the motion leaves scope."""
        runner = gtsam.GnssScenarioRunner(
            self.gps, self.frame, epochs, 0.2, self.params
        )
        runner.addSatellite(1)
        motion = gtsam.ConstantTwistScenario(np.array([0.0, 0.0, 0.1]), np.ones(3))
        for y in (-0.5334, 0.5334):
            runner.addAntenna(motion, np.array([0.0, y, 0.0]))
        return runner

    def test_chebyshev_antenna_velocity(self):
        """GNSS range rates use both translation and the rotating lever arm."""
        # Rotation makes the log coordinates nonquadratic even for x(t) = t².
        samples = {
            t: gtsam.NavState(
                gtsam.Rot3.Rz(t),
                np.array([t**2, 0.0, 0.0]),
                np.array([2 * t, 0.0, 0.0]),
            )
            for t in gtsam.Chebyshev2.Points(13, 0.0, 1.0)
        }
        motion = gtsam.ChebyshevScenario(samples)
        runner = gtsam.GnssScenarioRunner(self.gps, self.frame, 6, 0.2, self.params)
        runner.addSatellite(1)
        receiver = runner.addAntenna(motion, np.array([0.0, 1.0, 0.0]))
        data = runner.simulate(9)
        for k in range(6):
            t = k * 0.2
            np.testing.assert_allclose(
                data.receiver(receiver, k).velocity,
                [2 * t - np.cos(t), -np.sin(t), 0.0],
                rtol=0,
                atol=1e-12,
            )

    def test_rig_and_events(self):
        runner = self.rig(301)
        runner.addSlip(2, 1, 90, 7)
        for r in (1, 2):
            runner.addDropout(r, 1, 125, 144)
        data = runner.simulate(9)
        del runner
        for k in range(301):
            a, b = data.receiver(1, k), data.receiver(2, k)
            self.assertAlmostEqual(np.linalg.norm(a.position - b.position), 1.0668)
            for f in (gtsam.GnssBand.L1, gtsam.GnssBand.L2, gtsam.GnssBand.L5):
                self.assertTrue(data.hasObservation(0, 1, k, f))
                self.assertEqual(data.hasObservation(1, 1, k, f), not 125 <= k < 145)
        with self.assertRaises(IndexError):
            data.observation(2, 1, 144, gtsam.GnssBand.L1)
        for f in (gtsam.GnssBand.L1, gtsam.GnssBand.L2, gtsam.GnssBand.L5):
            before, after = (data.truth(2, 1, k, f) for k in (89, 90))
            self.assertEqual(after.integerAmbiguity - before.integerAmbiguity, 7)
            self.assertAlmostEqual(after.ambiguity() - before.ambiguity(), 7)
            self.assertEqual(data.truth(2, 1, 145, f).arc, 2)
            self.assertEqual(data.truth(1, 1, 145, f).arc, 1)
            self.assertEqual(data.truth(0, 1, 145, f).arc, 0)

    def test_mixed_constellation(self):
        """Configure both systems and exercise each signal through the wrapper."""
        constellation = gtsam.GnssConstellation(42, 1.4e9)
        constellation.addGps(0.3, np.zeros(6))
        constellation.addGalileo(0.4, 0.1)
        self.assertEqual(constellation.size(), 48)
        self.assertEqual(constellation.system(24), gtsam.GnssSystem.Galileo)
        np.testing.assert_array_equal(
            constellation.satellite(25, 100).position,
            constellation.satelliteAt(25, 1.4e9 + 100).position,
        )
        runner = gtsam.GnssScenarioRunner(
            constellation, self.frame, 5, 1.0, self.params
        )
        runner.addSatellite(1)
        runner.addSatellite(25)
        runner.addDropout(0, 25, 1, 2, gtsam.GnssBand.E5a)
        data = runner.simulate(7)
        for sat in (1, 25):
            for index in range(constellation.bandCount(sat)):
                band = constellation.band(sat, index)
                self.assertTrue(data.hasObservation(0, sat, 0, band))
                self.assertTrue(np.isfinite(data.observation(0, sat, 0, band).phase))
        self.assertFalse(data.hasObservation(0, 25, 1, gtsam.GnssBand.E5a))
        self.assertTrue(data.hasObservation(0, 25, 1, gtsam.GnssBand.E1))
        self.assertEqual(constellation.frequency(gtsam.GnssBand.E5a), 1176.45e6)
        self.assertEqual(self.params.sigmaInterSystemBias, 2.0)
        self.assertEqual(data.truth(0, 1, 0, gtsam.GnssBand.L1).interSystemBias, 0.0)
        bias = data.truth(0, 25, 0, gtsam.GnssBand.E1).interSystemBias
        self.assertNotEqual(bias, 0.0)
        self.assertEqual(data.truth(0, 25, 4, gtsam.GnssBand.E5a).interSystemBias, bias)

    def test_receiver_code_bias(self):
        """The wrapped bias is fixed for each receiver and affects only code."""
        self.assertEqual(self.params.sigmaReceiverCodeBias, 1.0)
        data = self.rig(3).simulate(9)
        self.params.sigmaReceiverCodeBias = 0.0
        reference = self.rig(3).simulate(9)
        for band in (gtsam.GnssBand.L1, gtsam.GnssBand.L2):
            bias = data.truth(1, 1, 0, band).receiverCodeBias
            if band == gtsam.GnssBand.L1:
                self.assertEqual(bias, 0.0)
            else:
                self.assertNotEqual(bias, 0.0)
            for k in range(3):
                obs, ref = (d.observation(1, 1, k, band) for d in (data, reference))
                self.assertEqual(data.truth(1, 1, k, band).receiverCodeBias, bias)
                self.assertAlmostEqual(obs.code - ref.code, bias, delta=1e-8)
                self.assertEqual(obs.phase, ref.phase)
                self.assertEqual(obs.rangeRate, ref.rangeRate)

    def test_ionosphere_random_walk(self):
        """The wrapped walk is gradual, and zero freezes the initial delay."""
        self.assertEqual(self.params.ionosphereRandomWalk, 0.01)
        data = self.rig(121).simulate(9)
        self.params.ionosphereRandomWalk = 0.0
        frozen = self.rig(121).simulate(9)
        band = gtsam.GnssBand.L1
        delays = np.array([data.truth(0, 1, k, band).ionosphere for k in range(121)])
        reference = [frozen.truth(0, 1, k, band).ionosphere for k in range(121)]
        np.testing.assert_array_equal(reference, np.full(121, delays[0]))
        rms = np.sqrt(np.mean(np.diff(delays) ** 2))
        self.assertAlmostEqual(rms, 0.01 * np.sqrt(0.2), delta=0.0015)

    def test_noise_and_common_reference(self):
        """Differencing two independent rover codes against one base gives correlation 1/2."""
        self.params.elevationWeighting = True
        self.params.receiverClockStep = 2e-9
        noisy = self.rig(3000).simulate(9)
        self.params.sigmaCode = self.params.sigmaRate = self.params.sigmaPhase = 0
        exact = self.rig(3000).simulate(9)
        errors = []
        for k in range(3000):
            residuals = []
            for r in range(3):
                obs, ref = (d.observation(r, 1, k, gtsam.GnssBand.L1) for d in (noisy, exact))
                residuals.append((obs.code - ref.code) / obs.scale)
            errors.append(residuals)
        e = np.array(errors)
        sd = e[:, 1:] - e[:, :1]
        np.testing.assert_allclose(e.std(axis=0), 0.6, atol=0.03)
        self.assertAlmostEqual(np.corrcoef(sd.T)[0, 1], 0.5, delta=0.04)
        self.assertAlmostEqual(
            np.diff([noisy.receiver(1, k).clockBias for k in range(3000)]).std(),
            2e-9,
            delta=1e-10,
        )

    def test_prefix_and_factor(self):
        """Repeated reads and longer simulations preserve the same sample."""
        short = self.rig(2).simulate(17)
        long = self.rig(30).simulate(17)
        sample = short.observation(1, 1, 1, gtsam.GnssBand.L1)
        self.assertEqual(sample.code, long.observation(1, 1, 1, gtsam.GnssBand.L1).code)
        sample.phase = 0
        self.assertNotEqual(short.observation(1, 1, 1, gtsam.GnssBand.L1).phase, 0)
        sat = self.gps.satellite(1, 0.2)
        np.testing.assert_array_equal(short.satellite(1, 1).velocity, sat.velocity)
        key = gtsam.symbol("x", 2**40 + 17)
        factor = gtsam.PseudorangeFactor(key, 0)
        factor.add(
            gtsam.gnss.Pseudorange(sat.position, sat.clockBias), sample.code, 0.6
        )
        values = gtsam.Values()
        rx = short.receiver(1, 1)
        values.insert(key, rx.position)
        values.insert(0, rx.clockBias)
        self.assertTrue(np.isfinite(factor.error(values)))


if __name__ == "__main__":
    unittest.main()
