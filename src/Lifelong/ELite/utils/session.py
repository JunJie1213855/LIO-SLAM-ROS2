import open3d as o3d
import numpy as np
import os
import copy
from typing import List, Union
from dataclasses import dataclass
from tqdm import tqdm


@dataclass
class Scan:
    pose: np.ndarray
    path: str
    @property
    def pcd(self) -> o3d.geometry.PointCloud:
        cloud = o3d.io.read_point_cloud(self.path, remove_nan_points=True,
                                        remove_infinite_points=True)
        if cloud.is_empty():
            raise ValueError(f"Cannot read finite points from {self.path}")
        return cloud.transform(self.pose)


class PointCloud:
    def __init__(self, cloud: o3d.geometry.PointCloud):
        self.cloud = cloud

    def downsample(self, voxel_size: float = 0.2) -> 'PointCloud':
        self.cloud = self.cloud.voxel_down_sample(voxel_size)
        return self

    def colorize(self, color: List[float] = [1, 0, 0]) -> 'PointCloud':
        self.cloud.paint_uniform_color(color)
        return self

    def height_filter(self, height: float = 0.5) -> 'PointCloud':
        points = np.asarray(self.cloud.points)
        mask = points[:, 2] > height
        self.cloud = self.cloud.select_by_index(np.where(mask)[0])
        return self

    def visualize(self) -> 'PointCloud':
        mesh = o3d.geometry.TriangleMesh.create_coordinate_frame(size=20, origin=[0, 0, 0])
        o3d.visualization.draw_geometries([self.cloud, mesh])
        return self

    def save(self, path: str) -> 'PointCloud':
        z_values = np.asarray(self.cloud.points)[:, 2]
        intensity = (z_values - np.min(z_values)) / (np.max(z_values) - np.min(z_values) + 1e-8)
        self.cloud.colors = o3d.utility.Vector3dVector(np.c_[intensity, intensity, intensity])
        o3d.io.write_point_cloud(path, self.cloud)
        return self

    def get(self) -> o3d.geometry.PointCloud:
        return copy.deepcopy(self.cloud)


class Session:
    def __init__(self, scans_dir: str, pose_file: str):
        self.scans_dir = scans_dir
        self.pose_file = pose_file
        self.scans = self._load_scans(scans_dir, pose_file)

    def _load_scans(self, scans_dir: str, pose_file: str) -> List[Scan]:
        poses = self._load_poses(pose_file)
        scan_files = sorted([f for f in os.listdir(scans_dir) if f.endswith('.pcd')])

        if len(poses) != len(scan_files):
            raise ValueError("Mismatch between number of poses and scan files.")

        scans = []
        for i, pose in enumerate(poses):
            path = os.path.join(scans_dir, f'{i:06d}.pcd')
            if not os.path.exists(path):
                raise FileNotFoundError(f"Missing scan file: {path}")
            scans.append(Scan(pose, path))
        return scans

    def _load_poses(self, pose_file: str) -> List[np.ndarray]:
        poses = []
        with open(pose_file, 'r') as f:
            for line in f:
                vals = list(map(float, line.strip().split()))
                if len(vals) != 12:
                    raise ValueError(f"Invalid pose line: {line.strip()}")
                pose = np.array(vals).reshape(3, 4)
                pose = np.vstack([pose, [0, 0, 0, 1]])
                poses.append(pose)
        return poses

    def __len__(self):
        return len(self.scans)

    def __getitem__(self, idx: Union[int, slice]) -> PointCloud:
        if isinstance(idx, int):
            scan = self.scans[idx]
            return PointCloud(scan.pcd)
        elif isinstance(idx, slice):
            combined = o3d.geometry.PointCloud()
            for i in range(*idx.indices(len(self))):
                combined += self.scans[i].pcd
            return PointCloud(combined)
        else:
            raise TypeError("Index must be int or slice")
    
    def __repr__(self):
        return f"Session with {len(self.scans)} scans."

    def get_pose(self, idx: int) -> np.ndarray:
        return self.scans[idx].pose

    def aggregate_map(self, voxel_size: float) -> o3d.geometry.PointCloud:
        """Accumulate fixed-grid voxel centroids without caching all raw scans."""
        if not np.isfinite(voxel_size) or voxel_size <= 0:
            raise ValueError("session_voxel_size must be positive and finite")
        keys = np.empty((0, 3), dtype=np.int64)
        sums = np.empty((0, 3), dtype=np.float64)
        counts = np.empty(0, dtype=np.int64)
        pending = []
        for index, scan in enumerate(tqdm(self.scans, desc="Aggregating session map", ncols=100)):
            cloud = scan.pcd
            pending.append(np.asarray(cloud.points).copy())
            if len(pending) < 8 and index + 1 < len(self.scans):
                continue
            points = np.vstack(pending)
            pending.clear()
            batch_keys, inverse = np.unique(np.floor(points / voxel_size).astype(np.int64),
                                             axis=0, return_inverse=True)
            batch_counts = np.bincount(inverse)
            batch_sums = np.column_stack([
                np.bincount(inverse, weights=points[:, axis]) for axis in range(3)])
            keys, inverse = np.unique(np.vstack((keys, batch_keys)), axis=0, return_inverse=True)
            counts = np.bincount(inverse, weights=np.concatenate((counts, batch_counts))).astype(np.int64)
            sums = np.column_stack([
                np.bincount(inverse, weights=np.concatenate((sums[:, axis], batch_sums[:, axis])))
                for axis in range(3)])
        result = o3d.geometry.PointCloud()
        if len(counts):
            result.points = o3d.utility.Vector3dVector(sums / counts[:, None])
        return result

    def update_pose(self, idx: int, pose: np.ndarray):
        self.scans[idx].pose = pose

    def save_pose(self, pose_file: str):
        with open(pose_file, 'w') as f:
            for scan in self.scans:
                line = ' '.join(map(str, scan.pose[:3].reshape(-1)))
                f.write(line + '\n')

    def save_pointcloud(self, idx: int, path: str, voxel_size: float = 0.1):
        pc = self[idx].downsample(voxel_size).get()
        z_values = np.asarray(pc.points)[:, 2]
        intensity = (z_values - np.min(z_values)) / (np.max(z_values) - np.min(z_values) + 1e-8)
        pc.colors = o3d.utility.Vector3dVector(np.c_[intensity, intensity, intensity])
        o3d.io.write_point_cloud(path, pc)
