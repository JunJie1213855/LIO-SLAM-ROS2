import numpy as np
import pytest

from elitepp import session as io


def test_rpgo_poses_take_priority_and_transform_scan(tmp_path):
    poses = np.eye(4)[None]
    poses[0, 0, 3] = 10
    io.save_poses(tmp_path / "optimized_poses.txt", poses)
    io.save_poses(tmp_path / "poses.txt", np.eye(4)[None])
    (tmp_path / "Scans").mkdir()
    io.save_pcd(tmp_path / "Scans" / "000000.pcd", [[1, 2, 3]])

    path = io.find_pose_file(tmp_path)
    assert path.name == "optimized_poses.txt"
    scans = io.load_scans(tmp_path, io.load_poses(path))
    np.testing.assert_allclose(scans[0], [[11, 2, 3]])


def test_legacy_pose_file(tmp_path):
    (tmp_path / "poses.txt").touch()
    assert io.find_pose_file(tmp_path).name == "poses.txt"


def test_missing_pose_file(tmp_path):
    with pytest.raises(FileNotFoundError, match="optimized_poses.txt or poses.txt"):
        io.find_pose_file(tmp_path)
