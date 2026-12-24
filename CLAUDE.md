# CLAUDE.md

## What this is

Colmap-PCD (Bai, Fu, Gao, "Colmap-PCD: An Open-source Tool for Fine Image-to-point cloud Registration", ICRA 2024):
a fork of COLMAP 3.8 that registers images to an existing LiDAR map. The map stays fixed; triangulated points are tied
to LiDAR planes during bundle adjustment, so camera poses come out in the map frame and in metres. C++, Ceres, PCL, Qt.

## Layout (what differs from COLMAP)

- `src/lidar/` - PLY loading and axis change (`ply.cc`), projection of the map into an image (`pcd_projection.cc`),
  kd-tree, `LidarPoint` (plane, type Proj / Icp / IcpGround).
- `src/sfm/incremental_mapper.cc` - `RegisterInitialImagePairByDepthProj` (start pose, depth from the map),
  `AdjustLocalBundle` (1st association), `AdjustGlobalBundleByLidar` (batch adjustment in a sphere, 2nd association).
- `src/optim/bundle_adjustment.cc`, `src/base/cost_functions.h` - point-to-plane residual.
- `src/controllers/incremental_mapper.*`, `src/util/option_manager.cc` - the `Mapper.*` options below.
- `src/ui/main_window.cc` - writes `pose.ply` (GUI button only; the command line writes the usual COLMAP model).

## Build / run (upstream)

`cmake .. && make && make install`, then `colmap gui`, or without a display:

```bash
colmap feature_extractor --database_path d.db --image_path 25_images --ImageReader.single_camera 1 \
  --ImageReader.camera_model OPENCV --ImageReader.camera_params <fx,fy,cx,cy,k1,k2,p1,p2>
colmap exhaustive_matcher --database_path d.db
colmap mapper --database_path d.db --image_path 25_images --output_path out \
  --Mapper.lidar_pointcloud_path pointcloud_with_norm.ply       # colmap mapper -h | grep -i lidar
```

- The camera model must be OPENCV: the projection code reads 8 parameters.
- `Mapper.init_image_id1` (1) is the initial image; `Mapper.init_image_{x,y,z,roll,pitch,yaw}` its start pose, metres and
  degrees, in map axes (x-front, y-left, z-up). Inside, the code uses camera axes (x-right, y-down, z-front).
- `--Mapper.if_add_lidar_constraint 0 --Mapper.if_add_lidar_corresponding 0` gives plain COLMAP.
- `docker/Dockerfile` is the original COLMAP file; it clones colmap/colmap, not this repository.

## Docker (replication)

- `docker/Dockerfile.demo` - Ubuntu 22.04, Ceres 2.1.0 from source, this repository without CUDA (upstream default).
- `docker/demo/fetch_data.sh <data> [full]` - the authors' Smith Hall data (180 MB; `full` adds 1.9 GB).
- `docker/demo/run_demo.sh` - features, matches, Colmap-PCD, plain COLMAP, evaluation; settings in its header.
- `docker/demo/select_pairs.py` - pair choice for the 450 images (exhaustive CPU matching would take about a day).
- `docker/demo/whole_map_ba/` - the GUI's "Bundle adjustment" as a command (`colmap bundle_adjuster` rejects the map path).
- `docker/demo/move_map.py` - the same data in a moved map frame, a test of nonzero start poses.
- `docker/demo/evaluate.py` - comparison with Table I, with the LiDAR map and with plain COLMAP; writes `pose.ply`.

```bash
docker build -f docker/Dockerfile.demo -t colmap-pcd-demo .
bash docker/demo/fetch_data.sh <data>
docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out colmap-pcd-demo
```
