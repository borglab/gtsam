---
title: GNSS Examples
---

# GNSS Examples

The [GNSS scenario runner](../../../../gtsam/gnss/doc/GnssScenarioRunner.ipynb) generates observations from moving [GPS](https://gssc.esa.int/navipedia/index.php/GPS_Space_Segment) and [Galileo](https://gssc.esa.int/navipedia/index.php/Galileo_Space_Segment) satellites. The [GNSS scenario example](GnssScenarioExample.ipynb) follows two antennas through a turn and a tracking outage. The [hybrid ambiguity](GnssHybridAmbiguityExample.ipynb) and [ambiguity tracking](GnssAmbiguityTrackingExample.ipynb) examples use it to simulate measurements along known trajectories.

The [dual-antenna GNSS example](DualAntennaGnssExample.ipynb) combines [carrier phase](https://gssc.esa.int/navipedia/index.php/GNSS_Basic_Observables), inertial measurements, and vehicle motion constraints to estimate position and [heading](https://gssc.esa.int/navipedia/index.php/Attitude_Determination) through a GNSS outage.

The [three-rover example](MultiRoverGnssExample.ipynb) uses [iSAM2](../../../../gtsam/nonlinear/doc/ISAM2.ipynb) to compare absolute positioning and relative accuracy without a base station. It measures how a third moving receiver, multiple constellations, and dual-frequency observations affect [integer ambiguity resolution](https://gssc.esa.int/navipedia/index.php/Carrier_Phase_Ambiguity_Fixing). At 5 Hz GNSS, it also compares these configurations with and without independent [IMU](https://gssc.esa.int/navipedia/index.php/Receiver_Operations) measurements on each rover.

The [receiver bias example](GnssBiasExample.ipynb) estimates the offset between Galileo and GPS and the code bias of each GLONASS frequency channel. Satellites that share a bias share one correction key, both for a single receiver and for a rover near a known base.

The [Iridium example](IridiumDopplerExample.ipynb) locates a static receiver from the recorded Doppler shifts of communication satellites in low Earth orbit. The [signals of opportunity example](SignalsOfOpportunityExample.ipynb) uses simulated satellites whose clocks wander, and whose orbits are only as good as two-line elements.

The roadmap connects twelve raw-GNSS examples, the GPSFactor example, the factor and simulation guides, and the live CORS showcase. The factor-graph sketches come from the [GNSS tables](../../../../gtsam/gnss/gnss.md) and the receiver bias example, and the simulation cards show plots from the corresponding notebooks. Select Simulation to highlight the synthetic experiments, hover any node to trace connected paths, or click &#x2922; to enlarge its graph or plot. You can also open the <a href="/gnss-walkthrough/index.html">roadmap full screen</a>.

```{iframe} /gnss-walkthrough/index.html
:width: 100%
:class: gnss-walkthrough-frame col-screen-inset-right
:title: Interactive GNSS factor-graph roadmap
```
