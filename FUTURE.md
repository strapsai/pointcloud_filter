# FUTURE.md — pointcloud_filter

> ROS2 C++ node that applies configurable outlier removal and ground-reflection filtering to `sensor_msgs/PointCloud2` from SuperOdometry/LiDAR pipelines, publishing filtered and removed-point clouds.
> Last updated: 2026-03-05

## Purpose
Post-processes LiDAR point clouds to remove noise artifacts: floating isolated points (statistical/radius outlier removal) and ghost reflections from shiny indoor floors (reflection filter). Designed to clean SuperOdometry registered scan output before it reaches downstream perception nodes. Maintained by Anthony Brogni.

## Nodes

| Node Name | File | Purpose |
|-----------|------|---------|
| `outlier_filter_node` | `src/outlier_filter_node.cpp` | Subscribes to raw PointCloud2, applies selected filter, publishes filtered + removed clouds |

## Design Pattern

**Select-at-startup filter strategy:**
- `filter_type` parameter selects the algorithm at construction time (no runtime switching)
- PCL filter objects (`sor_`, `ror_`) are pre-configured and reused per callback for performance
- Every 25 clouds, logs stats (removal rate, processing time)

**Filter types:**

| Type | Algorithm | Use Case |
|------|-----------|---------|
| `none` | Passthrough | Testing/comparison only |
| `statistical` | PCL `StatisticalOutlierRemoval` | Remove points in sparse regions (distant edges) |
| `radius` | PCL `RadiusOutlierRemoval` | Remove isolated floating artifacts |
| `cascaded` | ROR → SOR | Most aggressive; ~2× slower |
| `reflection` | Custom 2D grid local ground estimation | Indoor reflective floors (glass, polished concrete) |

**Reflection filter algorithm:**
1. Build 2D XY grid (cell_size = `reflection_grid_resolution`)
2. Per-cell: compute 10th percentile of Z values as ground estimate
3. Per-point: find nearby cells within `reflection_search_radius`, take median ground Z
4. Remove if `point.z < local_ground_Z - reflection_below_ground_threshold`

Works for non-flat terrain because ground is estimated locally.

## ROS Interfaces

### Subscribers
| Topic | Type | Notes |
|-------|------|-------|
| `input_topic` (param) | `sensor_msgs/PointCloud2` | Default: `/superodometry/velodyne_cloud_registered` |

### Publishers
| Topic | Type | Notes |
|-------|------|-------|
| `output_topic` (param) | `sensor_msgs/PointCloud2` | Filtered cloud; default: `/superodometry/velodyne_cloud_outlier_filtered` |
| `removed_points_topic` (param) | `sensor_msgs/PointCloud2` | Removed points for debugging; default: `/superodometry/velodyne_cloud_removed_outliers` |

### Parameters

| Param | Default | Description |
|-------|---------|-------------|
| `input_topic` | `/superodometry/velodyne_cloud_registered` | Input cloud topic |
| `output_topic` | `/superodometry/velodyne_cloud_outlier_filtered` | Filtered output topic |
| `removed_points_topic` | `/superodometry/velodyne_cloud_removed_outliers` | Removed-points debug topic |
| `filter_type` | `reflection` | Filter mode: `none`, `statistical`, `radius`, `cascaded`, `reflection` |
| `sor_mean_k` | `50` | SOR: number of neighbors to analyze |
| `sor_stddev_mul` | `2.0` | SOR: std dev multiplier threshold |
| `ror_radius` | `0.5` m | ROR: search radius |
| `ror_min_neighbors` | `2` | ROR: minimum neighbors within radius |
| `reflection_grid_resolution` | `0.15` m | Reflection: XY grid cell size |
| `reflection_min_points_for_ground` | `3` | Reflection: min points per cell for ground estimate |
| `reflection_below_ground_threshold` | `0.08` m | Reflection: depth below ground to trigger removal |
| `reflection_search_radius` | `0.3` m | Reflection: radius for nearby cell search |

## Launch Files

```bash
# Standard outlier filter
ros2 launch pointcloud_filter outlier_filter.launch.py

# Triage (casualty/indoor) outlier filter
ros2 launch pointcloud_filter triage_outlier_filter.launch.py
```

Both launch files load a YAML config file.

## Config Files

**`config/outlier_filter.yaml`** — Default config: `filter_type=radius`, ROR radius=0.5m, min_neighbors=2.

**`config/triage_outlier_filter.yaml`** — Triage-specific config (likely tighter thresholds for indoor use).

Note: reflection filter params in `outlier_filter.yaml` are placed outside the node namespace block (`/**:`) due to a YAML indentation issue — they will NOT be loaded by ROS2 parameter file parsing unless the indentation is fixed.

## Key Dependencies

| Dependency | Usage |
|------------|-------|
| `pcl_conversions` | `pcl::fromROSMsg` / `pcl::toROSMsg` |
| `pcl::StatisticalOutlierRemoval` | SOR filter |
| `pcl::RadiusOutlierRemoval` | ROR filter |
| `libpcl-all-dev` | PCL library |

## Build Notes
Standard `ament_cmake`:
```bash
colcon build --packages-select pointcloud_filter
```

## Known Issues

| Severity | Description |
|----------|-------------|
| High | In `config/outlier_filter.yaml`, reflection filter params (`reflection_grid_resolution`, etc.) are at the root level, NOT nested inside `/**:` — they will NOT be loaded by `ros2 launch ... params_file:=...`. They must be moved inside the `/**:` block. |
| Medium | Reflection filter uses `std::map<pair<int,int>, vector<float>>` per callback — allocates memory every message. For high-rate LiDAR (10–20 Hz), this may cause GC pressure. Could use a flat unordered_map. |
| Low | `cascaded` mode publishes `cloud_removed_stage1 + cloud_removed_stage2` — this is a PCL concatenation which may include duplicates if any points appear in both |
| Info | Node name `outlier_filter_node` is hardcoded in source (not a parameter); remapping via launch args is needed |
