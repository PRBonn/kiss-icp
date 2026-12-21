import numpy as np
import pytest

from kiss_icp.pipeline import OdometryPipeline


class ScanDataset:
    sequence_id = "test"

    def __init__(self, num_frames):
        self.gt_poses = np.repeat(np.eye(4)[None], num_frames, axis=0)
        self.points = np.random.default_rng(0).uniform(-10.0, 10.0, (300, 3))
        self.requested_indices = []

    def __len__(self):
        return len(self.gt_poses)

    def __getitem__(self, index):
        self.requested_indices.append(index)
        return self.points.copy(), np.array([])


class TimestampedDataset(ScanDataset):
    def __init__(self, timestamps):
        super().__init__(len(timestamps))
        self.timestamps = timestamps

    def get_frames_timestamps(self):
        return self.timestamps


@pytest.mark.parametrize("jump, n_scans", [(0, -1), (0, 3), (2, -1), (2, 3), (5, 4)])
@pytest.mark.parametrize("timestamp_dtype", [float, str])
def test_exported_timestamps_match_processed_frames(
    tmp_path, monkeypatch, jump, n_scans, timestamp_dtype
):
    monkeypatch.setenv("KISS_ICP_REGISTRATION", '{"max_num_threads": 1}')
    timestamps = (100.0 + np.arange(6) * 0.125).astype(timestamp_dtype)
    dataset = TimestampedDataset(timestamps)
    pipeline = OdometryPipeline(dataset, jump=jump, n_scans=n_scans)
    pipeline._run_pipeline()
    pipeline.results_dir = tmp_path
    pipeline._write_result_poses()
    pipeline._write_gt_poses()

    expected_timestamps = timestamps[jump : jump + len(pipeline.poses)].astype(float)
    assert dataset.requested_indices == list(range(jump, jump + len(pipeline.poses)))
    assert np.isfinite(pipeline.poses).all()
    for suffix in ("poses", "gt"):
        exported = np.loadtxt(tmp_path / f"test_{suffix}_tum.txt", ndmin=2)
        np.testing.assert_array_equal(exported[:, 0], expected_timestamps)


@pytest.mark.parametrize("jump, n_scans", [(0, -1), (2, 3), (5, 4)])
def test_fallback_timestamps_remain_relative(monkeypatch, jump, n_scans):
    monkeypatch.setenv("KISS_ICP_REGISTRATION", '{"max_num_threads": 1}')
    pipeline = OdometryPipeline(ScanDataset(6), jump=jump, n_scans=n_scans)
    np.testing.assert_array_equal(
        pipeline._get_frames_timestamps(), np.arange(len(pipeline.poses), dtype=float)
    )
