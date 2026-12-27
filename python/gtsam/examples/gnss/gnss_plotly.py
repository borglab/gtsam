"""Interactive constellation and satellite sky plots for GNSS notebooks."""

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots


def constellation_view(constellation, times=None):
    """Return a 3D ECEF constellation plot with a slider over elapsed seconds.

    The default time grid covers one day at one-hour intervals. Each closed
    curve represents an orbital plane at the selected epoch. The colored
    markers are the satellite states returned by GnssConstellation.
    """
    times = np.asarray(
        np.arange(25) * 3600.0 if times is None else times, dtype=float
    )
    if times.ndim != 1 or not times.size or not np.all(np.isfinite(times)):
        raise ValueError("times must be a nonempty, finite vector")
    if not constellation.size():
        raise ValueError("The constellation must contain satellites")

    # Group satellites by system and orbital plane using the simulator's IDs.
    systems = {}
    for satellite_id in range(constellation.size()):
        system = constellation.system(satellite_id).name
        plane = constellation.plane(satellite_id)
        systems.setdefault(system, {}).setdefault(plane, []).append(satellite_id)

    colors = {"GPS": "#315AA5", "Galileo": "#C24923"}
    circle = np.linspace(0, 2 * np.pi, 73)
    cos_circle, sin_circle = np.cos(circle), np.sin(circle)

    def snapshot(t):
        positions = np.array(
            [
                constellation.satellite(s, t).position
                for s in range(constellation.size())
            ]
        ) / 1000
        coordinates = dict(x=[], y=[], z=[])
        for planes in systems.values():
            rings, markers = [], []
            for ids in planes.values():
                p, q = positions[ids[:2]]
                # Two satellites define the instantaneous circular orbital plane.
                normal = np.cross(p, q)
                tangent = np.cross(normal / np.linalg.norm(normal), p)
                ring = cos_circle[:, None] * p + sin_circle[:, None] * tangent
                rings.append(ring)
                markers.extend(positions[ids])
            for axis, key in enumerate(("x", "y", "z")):
                # None separates different planes in a single Scatter3d trace.
                rings_axis = []
                for ring in rings:
                    rings_axis.extend(ring[:, axis].round(1).tolist() + [None])
                coordinates[key].extend(
                    [rings_axis, np.asarray(markers)[:, axis].round(1).tolist()]
                )
        return coordinates

    # Show a spherical Earth at the same scale as the satellite orbits.
    radius = 6371.0  # km
    longitude, latitude = np.meshgrid(
        np.linspace(0, 2 * np.pi, 49), np.linspace(-np.pi / 2, np.pi / 2, 25)
    )
    fig = go.Figure(
        go.Surface(
            x=(radius * np.cos(latitude) * np.cos(longitude)).round(1).tolist(),
            y=(radius * np.cos(latitude) * np.sin(longitude)).round(1).tolist(),
            z=(radius * np.sin(latitude)).round(1).tolist(),
            surfacecolor=np.zeros_like(latitude).tolist(),
            colorscale=[[0, "#9EBED5"], [1, "#9EBED5"]],
            showscale=False,
            hoverinfo="skip",
            name="Earth",
            lighting=dict(ambient=0.65, diffuse=0.85, specular=0.15),
        )
    )
    fig.add_scatter3d(
        x=(radius * cos_circle).round(1).tolist(),
        y=(radius * sin_circle).round(1).tolist(),
        z=np.zeros_like(circle).tolist(),
        mode="lines",
        line=dict(color="#476780", width=3),
        name="Equator",
        hoverinfo="skip",
        showlegend=False,
    )

    initial = snapshot(times[0])
    for index, (system, planes) in enumerate(systems.items()):
        color = colors[system]
        ring_index, marker_index = 2 * index, 2 * index + 1
        fig.add_scatter3d(
            **{axis: values[ring_index] for axis, values in initial.items()},
            mode="lines",
            line=dict(color=color, width=3),
            opacity=0.55,
            legendgroup=system,
            showlegend=False,
            hoverinfo="skip",
        )
        labels = [
            f"{system} ID {s} · plane {plane}"
            for plane, ids in planes.items()
            for s in ids
        ]
        fig.add_scatter3d(
            **{axis: values[marker_index] for axis, values in initial.items()},
            mode="markers",
            marker=dict(size=5, color=color, line=dict(color="white", width=0.5)),
            name=f"{system} ({len(labels)})",
            legendgroup=system,
            text=labels,
            hovertemplate="%{text}<br>X %{x:,.0f} km<br>Y %{y:,.0f} km"
            "<br>Z %{z:,.0f} km<extra></extra>",
        )

    # Update only the orbital planes and satellites. Earth and the camera stay fixed.
    trace_indices = list(range(2, len(fig.data)))
    steps = [
        dict(
            method="restyle",
            args=[snapshot(t), trace_indices],
            label=f"{t / 3600:.5g}",
        )
        for t in times
    ]
    limit = 1.08 * max(
        np.linalg.norm(constellation.satellite(s, times[0]).position) / 1000
        for s in range(constellation.size())
    )
    axis_style = dict(
        range=[-limit, limit], nticks=5, showbackground=False, gridcolor="#E2EAF1"
    )
    fig.update_layout(
        template="plotly_white",
        height=650,
        margin=dict(l=0, r=0, t=42, b=88),
        legend=dict(orientation="h", x=0.5, xanchor="center", y=1.02),
        scene=dict(
            xaxis=dict(title="ECEF X (km)", **axis_style),
            yaxis=dict(title="ECEF Y (km)", **axis_style),
            zaxis=dict(title="ECEF Z (km)", **axis_style),
            aspectmode="cube",
            domain=dict(y=[0.04, 1]),
            camera=dict(eye=dict(x=1.42, y=1.55, z=1.03)),
            uirevision="constellation",
        ),
        sliders=[
            dict(
                active=0,
                steps=steps,
                currentvalue=dict(prefix="Elapsed time: ", suffix=" h"),
                x=0.045,
                len=0.91,
                pad=dict(t=18),
                ticklen=4,
                font=dict(size=11),
            )
        ],
    )
    return fig


def sky_view(constellation, frame, times, groups):
    """Return a polar sky plot and elevation angles for grouped satellites.

    Each group is a (label, color, satellite IDs) tuple. Times are elapsed
    seconds from the constellation reference epoch.
    """
    times = np.asarray(times, dtype=float)
    if times.ndim != 1 or not times.size or not np.all(np.isfinite(times)):
        raise ValueError("times must be a nonempty, finite vector")
    fig = make_subplots(
        rows=1,
        cols=2,
        specs=[[{"type": "polar"}, {"type": "xy"}]],
        horizontal_spacing=0.16,
        subplot_titles=["Sky at the start", "Elevation over time"],
    )
    for label, color, members in groups:
        if not len(members):
            continue
        points = np.array(
            [
                frame.transformTo(constellation.satellite(s, times[0]).position)
                for s in members
            ]
        )
        azimuth = np.rad2deg(np.arctan2(points[:, 0], points[:, 1])) % 360
        elevation = np.array(
            [
                [np.rad2deg(constellation.elevation(frame, s, t)) for t in times]
                for s in members
            ]
        )
        fig.add_scatterpolar(
            r=(90 - elevation[:, 0]).round(3).tolist(),
            theta=azimuth.round(2).tolist(),
            text=[str(i) for i in members],
            mode="markers+text",
            textposition="middle center",
            textfont=dict(color="white", size=9),
            name=label,
            marker=dict(size=17, color=color),
            legendgroup=label,
            customdata=elevation[:, 0].round(2).tolist(),
            hovertemplate="ID %{text}<br>Azimuth %{theta:.1f}°<br>"
            "Elevation %{customdata:.1f}°<extra></extra>",
            row=1,
            col=1,
        )
        for satellite_id, el in zip(members, elevation):
            fig.add_scatter(
                x=times.tolist(),
                y=el.round(5).tolist(),
                mode="lines",
                line=dict(color=color, width=1.8),
                legendgroup=label,
                showlegend=False,
                name=f"ID {satellite_id}",
                hovertemplate="%{x:.1f} s · %{y:.3f}°<extra>%{fullData.name}</extra>",
                row=1,
                col=2,
            )
    fig.update_polars(
        bgcolor="white",
        radialaxis=dict(
            range=[0, 90],
            tickvals=[30, 60],
            ticktext=["60°", "30°"],
            angle=90,
            showline=False,
            gridcolor="#C7D5E1",
        ),
        angularaxis=dict(
            rotation=90,
            direction="clockwise",
            tickvals=[0, 90, 180, 270],
            ticktext=["N", "E", "S", "W"],
            gridcolor="#E2EAF1",
            linecolor="#C7D5E1",
        ),
    )
    fig.update_xaxes(title_text="Time (s)", row=1, col=2)
    fig.update_yaxes(title_text="Elevation (°)", row=1, col=2)
    return fig
