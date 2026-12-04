import os
import yaml
import numpy as np
import open3d as o3d
from tqdm import trange
from scipy.spatial import KDTree

from utils.session import Session
from utils.session_map import SessionMap
from utils.logger import logger


class MapRemover:
    def __init__(
        self, 
        config_path: str
    ):
        # Load parameters
        with open(config_path, 'r') as f:
            self.params = yaml.safe_load(f)

        p_settings = self.params["settings"]        
        os.makedirs(p_settings["output_dir"], exist_ok=True)
        
        self.std_dev_o = 0.025
        self.std_dev_f = 0.025
        self.alpha = 0.5
        self.beta = 0.1

        self.session_loader : Session = None
        self.session_map : SessionMap = None


    def load(self, new_session : Session = None):
        p_settings = self.params["settings"]

        if new_session is None:
            self.session_loader = Session(p_settings["scans_dir"], p_settings["poses_file"])
        else:
            self.session_loader = new_session
        
        logger.info(f"Loaded new session")


    def run(self):
        p_settings = self.params["settings"]
        p_dor = self.params["dynamic_object_removal"]

        # 1) Aggregate scans to create session map
        voxel_size = p_dor.get("session_voxel_size", 0.01)
        logger.info(f"Aggregating {len(self.session_loader)} scans with {voxel_size} m voxels")
        session_map = self.session_loader.aggregate_map(voxel_size)
        if session_map.is_empty():
            raise ValueError("Cannot initialize an empty session map")
        logger.info(f"Initialized session map: {len(session_map.points)} points")

        # 2) Select anchor points for local ephemerality update
        anchor_points = session_map.voxel_down_sample(p_dor["anchor_voxel_size"])
        if p_dor["num_k"] < 1 or len(anchor_points.points) < p_dor["num_k"]:
            raise ValueError("num_k must be positive and no greater than the anchor point count")
        anchor_eph_l = np.ones(len(anchor_points.points)) * 0.5 # initial value
        anchor_kdtree = KDTree(np.asarray(anchor_points.points))
        neighbor_ranks = np.arange(1, p_dor["num_k"] + 1)

        logger.info(f"Updating anchor local ephemerality")
        for i in trange(0, len(self.session_loader), p_dor["stride"], desc="Updating \u03B5_l", ncols=100):

            logger.debug(f"Processing scan {i + 1}/{len(self.session_loader)}")
            scan = np.asarray(self.session_loader[i].get().points)
            pose = self.session_loader.get_pose(i)[:3, 3]
            
            # occupied space update
            dists, inds = anchor_kdtree.query(scan, k=neighbor_ranks)
            for j in range(len(dists)):
                dist = dists[j]
                eph_l_prev = anchor_eph_l[inds[j]]
                update_rate = np.minimum(self.alpha * (1 - np.exp(-1 * dist**2 / self.std_dev_o)) + self.beta, self.alpha) # Eq. 5 
                eph_l_new = eph_l_prev * update_rate / (
                    eph_l_prev * update_rate + (1 - eph_l_prev) * (1 - update_rate)
                )
                anchor_eph_l[inds[j]] = eph_l_new

            # free space update
            shifted_scan = scan - pose # local coordinates
            sample_ratios = np.linspace(p_dor["min_ratio"], p_dor["max_ratio"], p_dor["num_samples"])
            free_space_samples = pose + shifted_scan[:, np.newaxis, :] * sample_ratios.T[np.newaxis, :, np.newaxis]
            free_space_samples = free_space_samples.reshape(-1, 3)
            free_space_samples_o3d = o3d.geometry.PointCloud()
            free_space_samples_o3d.points = o3d.utility.Vector3dVector(free_space_samples)
            free_space_samples_o3d = free_space_samples_o3d.voxel_down_sample(voxel_size=0.1)
            free_space_samples = np.asarray(free_space_samples_o3d.points)
            dists, inds = anchor_kdtree.query(free_space_samples, k=neighbor_ranks)
            for j in range(len(dists)):
                dist = dists[j]
                eph_l_prev = anchor_eph_l[inds[j]]
                update_rate = np.maximum(self.alpha * (1 + np.exp(-1 * dist**2 / self.std_dev_f)) - self.beta, self.alpha) # Eq. 5
                eph_l_new = eph_l_prev * update_rate / (
                    eph_l_prev * update_rate + (1 - eph_l_prev) * (1 - update_rate)
                )
                anchor_eph_l[inds[j]] = eph_l_new

        # 3) Propagate anchor local ephemerality to session map
        eph_l = np.empty(len(session_map.points))
        map_points = np.asarray(session_map.points)
        for start in trange(0, len(map_points), 65536, desc="Propagating local ephemerality", ncols=100):
            stop = min(start + 65536, len(map_points))
            distances, indices = anchor_kdtree.query(map_points[start:stop], k=p_dor["num_k"])
            distances = np.asarray(distances).reshape(stop - start, p_dor["num_k"])
            indices = np.asarray(indices).reshape(stop - start, p_dor["num_k"])
            weights = 1 / np.maximum(distances, 1e-6)**2
            weights /= np.sum(weights, axis=1, keepdims=True)
            eph_l[start:stop] = np.sum(weights * anchor_eph_l[indices], axis=1)
        eph_l = np.clip(eph_l, 0, 1) # redundant, but for safety

        # 4) Remove dynamic objects to create cleaned session map
        static_points = session_map.select_by_index(np.where(eph_l <= p_dor["dynamic_threshold"])[0])
        if static_points.is_empty():
            raise ValueError("ELite kept no static points. Check the input scans, poses and dynamic_threshold.")
        static_eph_l = eph_l[eph_l <= p_dor["dynamic_threshold"]]
        static_points.paint_uniform_color([0.5, 0.5, 0.5])
        dynamic_points = session_map.select_by_index(np.where(eph_l > p_dor["dynamic_threshold"])[0])
        dynamic_points.paint_uniform_color([1, 0, 0])
                  
        if p_dor["save_static_dynamic_map"]:
            o3d.io.write_point_cloud(os.path.join(p_settings["output_dir"], "static_points.pcd"), static_points)  
            if not dynamic_points.is_empty():
                o3d.io.write_point_cloud(os.path.join(p_settings["output_dir"], "dynamic_points.pcd"), dynamic_points)
        if p_dor["viz_static_dynamic_map"]:
            total_points = static_points + dynamic_points
            o3d.visualization.draw_geometries([total_points])

        cleaned_session_map = SessionMap(
            np.asarray(static_points.points), static_eph_l
        )
        self.session_map = cleaned_session_map

        if p_dor["save_cleaned_session_map"]:
            cleaned_session_map.save(p_settings["output_dir"], is_global=False) 
        if p_dor["viz_cleaned_session_map"]:
            cleaned_session_map.visualize()

        return cleaned_session_map


    def get(self):
        return self.session_map
        

# Example usage
if __name__ == "__main__":
    config = "../config/sample.yaml"
    remover = MapRemover(config)
    # Load session using the config file or from an alingment module
    remover.load()
    # Run the dynamic object removal
    remover.run()
    # Get the cleaned session map
    cleaned_session_map = remover.get()
