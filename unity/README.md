# Unity project

3D view of Monza, plus the LiDAR and cameras. The physics stays in ROS 2 (`f1_dynamics`); Unity places the car at the pose received on `/odom`.

- Version: Unity **6000.3.31f1**. Open the `unity/F1Twin` folder from Unity Hub. The ROS-TCP-Connector package is declared in `Packages/manifest.json`.
- The scene builds itself when you press Play: there is no scene file to open.

| Script | Role |
|---|---|
| `TwinBootstrap.cs` | Builds the scene, connects to ROS, follows the car |
| `F1CarBuilder.cs` | Generic single-seater made of primitives |
| `OsmBuilder.cs`, `TrackDecor.cs` | Buildings, trees, roads, barriers, stands |
| `SensorSuite.cs` | LiDAR 32 x 1024, RGB camera, ground-truth segmentation |

To run it with ROS 2, see [Getting started](../docs/GETTING_STARTED.md).
