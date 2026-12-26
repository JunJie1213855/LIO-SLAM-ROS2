"""Rerun renderer/recording export for view_global_map.py (no independent CLI)."""
import json
import socket
import time
import uuid
import numpy as np


def show_map(cloud, channels, args, poses, dynamic_cloud=None):
    try:
        import rerun as rr
        import rerun.blueprint as rrb
    except ImportError as exc:
        raise RuntimeError('Install Rerun: python3 -m pip install rerun-sdk') from exc
    started = time.monotonic()
    points = np.asarray(cloud.points, dtype=np.float32)
    colors = np.empty((len(points),4), dtype=np.uint8)
    colors[:,:3] = np.rint(np.asarray(cloud.colors)*255).astype(np.uint8)
    colors[:,3] = round(args.alpha*255)
    dynamic_points = None
    dynamic_colors = None
    if dynamic_cloud is not None and not dynamic_cloud.is_empty():
        dynamic_points = np.asarray(dynamic_cloud.points, dtype=np.float32)
        dynamic_colors = np.empty((len(dynamic_points), 4), dtype=np.uint8)
        dynamic_colors[:, :3] = np.rint(np.asarray(dynamic_cloud.colors) * 255).astype(np.uint8)
        dynamic_colors[:, 3] = round(args.alpha * 255)
    lower, upper = points.min(axis=0), points.max(axis=0)
    if dynamic_points is not None:
        lower = np.minimum(lower, dynamic_points.min(axis=0))
        upper = np.maximum(upper, dynamic_points.max(axis=0))
    if poses:
        lower = np.minimum(lower, poses.positions.min(axis=0)); upper = np.maximum(upper, poses.positions.max(axis=0))
    center = (lower+upper)*.5
    distance = max(5.,float(np.linalg.norm(upper-lower))*1.05)
    view = rrb.Spatial3DView(name='Global map | '+args.pcd.name, origin='world', contents='world/**',
                            background=[0,0,0], line_grid=False,
                            eye_controls=rrb.EyeControls3D(position=center+distance*np.array([0,-.6,.8]),
                                                          look_target=center, eye_up=[0,0,1]))
    blueprint = rrb.Blueprint(view, rrb.SelectionPanel(expanded=True),
                              rrb.TimePanel(expanded=False), auto_views=False)
    rr.init('view_global_map_comparison', recording_id=uuid.uuid4(), strict=True)
    recording = rr.get_global_data_recording()
    if args.rerun_save:
        output = args.rerun_save.expanduser().absolute()
        if output.exists(): raise ValueError('Choose a new --rerun-save path')
        output.parent.mkdir(parents=True, exist_ok=True)
        recording.save(output, default_blueprint=blueprint)
    else:
        # Give each comparison its own viewer instead of attaching to another SLAM run.
        with socket.socket() as sock:
            sock.bind(('127.0.0.1',0)); port = sock.getsockname()[1]
        rr.spawn(port=port, memory_limit='50%', hide_welcome_screen=True)
        rr.send_blueprint(blueprint)
    rr.log('world', rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    rr.log('world/map', rr.Points3D(points, colors=colors, radii=rr.Radius.ui_points(args.point_size*.5)), static=True)
    if dynamic_points is not None:
        rr.log('world/dynamic', rr.Points3D(dynamic_points, colors=dynamic_colors,
                                           radii=rr.Radius.ui_points(args.point_size*.5)), static=True)
    if poses:
        positions = np.asarray(poses.positions, dtype=np.float32)
        rr.log('world/poses', rr.Ellipsoids3D(centers=positions,
               half_sizes=[args.pose_radius]*3, colors=[26,217,166], fill_mode='Solid'), static=True)
        if len(positions)>1:
            rr.log('world/trajectory', rr.LineStrips3D(positions, colors=[255,166,26],
                                                       radii=rr.Radius.ui_points(.75)), static=True)
        ids = np.arange(0,len(positions),args.label_step)
        rr.log('world/pose_numbers', rr.Points3D(positions[ids]+[0,0,args.pose_radius*1.5],
               radii=rr.Radius.ui_points(.1), colors=[255,255,255],
               labels=[str(i) for i in ids], show_labels=True), static=True)
    recording.flush(timeout_sec=60)
    recording.disconnect()
    print(json.dumps({'viewer':'rerun', 'backend_prepare_seconds':round(time.monotonic()-started,3),
                      'recording':str(output) if args.rerun_save else None}), flush=True)
