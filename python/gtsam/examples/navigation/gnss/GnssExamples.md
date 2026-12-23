---
title: GNSS Examples
---

# GNSS Examples

The [GNSS scenario runner](../../../../../gtsam/navigation/doc/gnss/GnssScenarioRunner.ipynb) generates observations from moving [GPS](https://gssc.esa.int/navipedia/index.php/GPS_Space_Segment) and [Galileo](https://gssc.esa.int/navipedia/index.php/Galileo_Space_Segment) satellites. The [GNSS scenario example](GnssScenarioExample.ipynb) follows two antennas through a turn and a tracking outage. The [hybrid ambiguity](GnssHybridAmbiguityExample.ipynb) and [ambiguity tracking](GnssAmbiguityTrackingExample.ipynb) examples use it to simulate measurements along known trajectories.

The roadmap connects nine raw-GNSS examples, the GPSFactor example, the factor and simulation guides, and the live CORS showcase. The factor-graph sketches come from the [Navigation GNSS tables](../../../../../gtsam/navigation/navigation.md#gnss), and the simulator card shows the antenna trajectories from the scenario example. Select Simulation to highlight the synthetic experiments, hover any node to trace connected paths, or click &#x2922; to enlarge its graph or plot. You can also open the <a href="/gnss-walkthrough/index.html">roadmap full screen</a>.

```{iframe} https://borglab.github.io/gtsam/gnss-walkthrough/index.html
:width: 100%
:class: gnss-walkthrough-frame col-screen-inset-right
:title: Interactive GNSS factor-graph roadmap
```
