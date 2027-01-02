# SuperLIO run diagnosis

> **Historical record**: this diagnosis concerns exports produced by the former SuperLIO
> frontend, which has been removed from the repository; the current frontend is WEG-LIO.

The supplied log shows a clean exit, but no successful cross-session alignment. Original `pose_correct/multi_graph.txt` reports two disconnected session components, no accepted loop constraints, and the original debug log has 88 searches with a best score of zero and no candidate reaching the four-triangle geometric-verification gate.

A reproduction using the same inputs and `config_multi_mapping.yaml` writes isolated results to `/tmp/lamm-superlio-diagnose` rather than replacing the user's previous outputs. Added diagnostics found:

- 57 accumulated descriptor frames: 26 from session 0, 31 from session 1.
- Extracted corners: minimum 0, median 5, maximum 15.
- Triangle descriptors: minimum 0, median 9, maximum 378; 10 descriptor frames have zero triangles.
- All 31 cross-session searches have zero candidates reaching four matched triangles; maximum candidate match count is zero (the candidate voting stage requires more than one vote).
- Failure occurs before plane/ICP verification. Lowering the final ICP threshold alone cannot produce missing candidates.

`merge_plane_list size` counts detected/merged projection planes, not accepted loop closures. Empty KDTree warnings come from feature-less corner clouds, not a failure to read the original PCDs. The exported scans are sparse (median 904 and 830 points), and the existing generic configuration is not a tuned Unitree configuration. Exact failure contributions from projection, binary similarity and triangle-side tolerances require further parameter experiments; sparse input is not by itself proof of an unavoidable limitation.

The current run does not establish a successful merge. It is also expected that most same-session searches fail: the launch's minimum self-loop separation is 50 accumulated frames, whereas each input has only 26 or 31 accumulated frames.

## Correctness fixes

1. For each unconnected component, the original code constrained the session's first scan to `pose_vec[session_id]` instead of `pose_vec[first_scan_of_session]`. This incorrectly shifts a session even when no loop was found. The actual old output changed session 1 positions by up to about 2.829 m. The corrected code preserves them within approximately 8.2e-8 m (text output precision).
2. `keyframe_id * sub_frame_num` is invalid across session boundaries when a session length is not a multiple of the accumulation size (261 % 10 = 1). Explicit per-descriptor scan-index lists now identify the correct anchor and constraint scans, using zero-based iteration rather than extending one scan past a group.
3. Empty or fewer-than-three corner sets return no triangle descriptors without constructing an empty KDTree. Nearest-neighbor triangle generation uses the actual returned neighbor count.
4. Logs now report corners, triangles, candidate match counts, descriptor anchor scan IDs, and an explicit warning when session graphs remain disconnected.

The regression fixture uses three scans per session with groups of two, and checks both preservation of independent session poses and the second session's descriptor anchor scan index (3, not 2). Before the prior fix, the independent-session regression reproduced an erroneous change from (10, 3, 0) to (0.25, 0, 0).

These changes repair correctness and observability; they do not assert successful registration of these real recordings. Do not interpret old corrected-pose files as evidence that an alignment succeeded. Further work should evaluate feature extraction and coarse-matching settings, or use denser clouds, while retaining geometric validation.
