import unittest
from importlib.util import find_spec
from unittest.mock import patch

import numpy as np

import gtsam

if find_spec("matplotlib") is None:
    raise unittest.SkipTest("matplotlib is required for plotting tests")

from matplotlib import pyplot as plt
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.patches import Ellipse
from mpl_toolkits.mplot3d import proj3d
from mpl_toolkits.mplot3d.art3d import PathPatch3D

from gtsam.utils import plot


class TestPlot(unittest.TestCase):
    def make_figure(self, projection=None):
        figure = plt.figure()
        self.addCleanup(plt.close, figure)
        axes = figure.add_subplot(projection=projection)
        return figure, axes

    def make_problem(self, poses):
        values = gtsam.Values()
        graph = gtsam.NonlinearFactorGraph()
        for key, pose in enumerate(poses):
            values.insert(key, pose)
            if isinstance(pose, gtsam.Pose2):
                noise = gtsam.noiseModel.Diagonal.Sigmas(np.array([0.2, 0.4, 0.1]))
                graph.add(gtsam.PriorFactorPose2(key, pose, noise))
            else:
                noise = gtsam.noiseModel.Isotropic.Sigma(6, 0.2)
                graph.add(gtsam.PriorFactorPose3(key, pose, noise))
        return values, gtsam.Marginals(graph, values)

    def test_covariance_ellipse_on_2d_axes(self):
        figure, axes = self.make_figure()
        plot.plot_covariance_ellipse_2d(
            axes, np.array([2.0, -1.0]), np.array([[0.4, 0.1], [0.1, 0.2]])
        )
        self.assertEqual(len(axes.patches), 1)
        self.assertIsInstance(axes.patches[0], Ellipse)
        FigureCanvasAgg(figure).draw()

    def test_covariance_ellipse_of_singular_covariance(self):
        """Roundoff in a singular covariance does not hide the ellipse."""
        _, axes = self.make_figure()
        for angle in np.linspace(0.1, 3.0, 30):
            direction = np.array([np.cos(angle), np.sin(angle)])
            plot.plot_covariance_ellipse_2d(
                axes, np.zeros(2), 0.1 * np.outer(direction, direction)
            )
        for ellipse in axes.patches:
            self.assertTrue(np.isfinite([ellipse.width, ellipse.height]).all())

    def test_covariance_ellipse_of_invalid_covariance(self):
        """A clearly negative eigenvalue is not mistaken for roundoff."""
        _, axes = self.make_figure()
        for negative in (-1.0, -1e-9):
            with self.assertWarns(RuntimeWarning):
                plot.plot_covariance_ellipse_2d(
                    axes, np.zeros(2), np.diag([negative, 4.0])
                )
            self.assertTrue(np.isnan(axes.patches[-1].width))

    def test_covariance_ellipse_on_3d_axes(self):
        figure, axes = self.make_figure(projection="3d")
        plot.plot_covariance_ellipse_2d(
            axes, np.array([2.0, -1.0]), np.array([[0.4, 0.1], [0.1, 0.2]])
        )
        FigureCanvasAgg(figure).draw()
        self.assertEqual(len(axes.patches), 1)
        self.assertIsInstance(axes.patches[0], PathPatch3D)

    def test_3d_ellipse_preserves_2d_geometry(self):
        _, axes_2d = self.make_figure()
        figure_3d, axes_3d = self.make_figure(projection="3d")
        origin = np.array([2.0, -1.0])
        covariance = np.array([[0.4, 0.1], [0.1, 0.2]])
        plot.plot_covariance_ellipse_2d(axes_2d, origin, covariance)
        plot.plot_covariance_ellipse_2d(axes_3d, origin, covariance)
        patch_2d = axes_2d.patches[0]
        vertices = patch_2d.get_patch_transform().transform(patch_2d.get_path().vertices)
        projected_x, projected_y, _ = proj3d.proj_transform(
            vertices[:, 0], vertices[:, 1], np.zeros(len(vertices)), axes_3d.get_proj()
        )
        FigureCanvasAgg(figure_3d).draw()
        np.testing.assert_allclose(
            axes_3d.patches[0].get_path().vertices,
            np.column_stack([projected_x, projected_y]),
        )

    def test_point2_covariance_on_3d_axes(self):
        figure, axes = self.make_figure(projection="3d")
        plot.plot_point2_on_axes(axes, np.array([2.0, -1.0]), "k", np.eye(2))
        FigureCanvasAgg(figure).draw()
        self.assertIsInstance(axes.patches[0], PathPatch3D)

    def test_pose2_trajectory_with_marginals(self):
        values, marginals = self.make_problem(
            [gtsam.Pose2(1.0, 2.0, 0.4), gtsam.Pose2(2.0, 3.0, -0.6)]
        )
        figure = plt.figure()
        self.addCleanup(plt.close, figure)
        plot.plot_trajectory(figure.number, values, marginals=marginals)
        FigureCanvasAgg(figure).draw()
        self.assertEqual(len(figure.axes[0].patches), 2)

    def test_incremental_trajectory(self):
        """The default time interval returns, and marginals are drawn."""
        poses = [gtsam.Pose3(), gtsam.Pose3(gtsam.Rot3(), np.array([1.0, 2.0, 3.0]))]
        values, marginals = self.make_problem(poses)
        figure, axes = self.make_figure("3d")
        with patch.object(plt, "pause") as pause:
            plot.plot_incremental_trajectory(figure.number, values, marginals=marginals)
        # matplotlib waits forever for a pause of 0
        self.assertGreater(pause.call_args.args[0], 0)
        self.assertEqual(len(axes.collections), len(poses))

    def test_mixed_trajectory_with_marginals(self):
        values, marginals = self.make_problem(
            [gtsam.Pose2(1.0, 2.0, 0.4), gtsam.Pose3()]
        )
        figure, axes = self.make_figure(projection="3d")
        plot.plot_trajectory(figure.number, values, marginals=marginals)
        FigureCanvasAgg(figure).draw()
        self.assertEqual(len(axes.patches), 1)
        self.assertEqual(len(axes.collections), 1)

    def test_pose2_trajectory_without_marginals(self):
        values, _ = self.make_problem([gtsam.Pose2(1.0, 2.0, 0.4)])
        figure, axes = self.make_figure(projection="3d")
        plot.plot_trajectory(figure.number, values)
        FigureCanvasAgg(figure).draw()
        self.assertEqual(len(axes.patches), 0)

    def test_pose3_trajectory_with_marginals(self):
        values, marginals = self.make_problem([gtsam.Pose3()])
        figure, axes = self.make_figure(projection="3d")
        plot.plot_trajectory(figure.number, values, marginals=marginals)
        FigureCanvasAgg(figure).draw()
        self.assertEqual(len(axes.collections), 1)


if __name__ == "__main__":
    unittest.main()
