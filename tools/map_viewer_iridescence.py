"""Iridescence renderer for view_global_map.py (no independent CLI)."""
import json
import time
import numpy as np


def show_map(cloud, channels, args, poses):
    try:
        from pyridescence import glk, guik, imgui
    except ImportError as exc:
        raise RuntimeError('Install Iridescence: python3 -m pip install pyridescence') from exc
    if __package__:
        from .map_viewer_gui import pose_spheres
        from .view_global_map import set_cloud_colors
    else:
        from map_viewer_gui import pose_spheres
        from view_global_map import set_cloud_colors

    started = time.monotonic()
    viewer = guik.LightViewer.instance([1440, 900], title='Iridescence | ' + args.pcd.name)
    viewer.set_clear_color([0., 0., 0., 1.])
    viewer.set_draw_xy_grid(False)
    viewer.disable_partial_rendering()
    viewer.shader_setting().set_point_scale_screenspace().set_point_size(args.point_size)
    points = np.asarray(cloud.points, dtype=np.float32)
    rgba = np.empty((len(points), 4), dtype=np.float32)
    rgba[:, :3] = np.asarray(cloud.colors); rgba[:, 3] = args.alpha
    buffer = glk.PointCloudBuffer(points)
    buffer.add_color(rgba)
    material = guik.VertexColor()
    material.set_alpha(args.alpha)
    material.set_point_scale(0.)
    material.add('point_size_offset', args.point_size)
    class ScreenPoints(glk.Drawable):
        def __init__(self):
            super().__init__()
        def draw(self, shader):
            # Explicit integers avoid enum/uniform mismatches in some wheels.
            shader.set_uniform('point_scale_mode', 0)
            shader.set_uniform('point_shape_mode', 0)
            buffer.draw(shader)
    map_drawable = ScreenPoints()
    viewer.update_drawable('map', map_drawable, material)
    positions = np.asarray(poses.positions, dtype=np.float32) if poses else np.empty((0,3), np.float32)
    if len(positions):
        mesh = pose_spheres(positions, args.pose_radius)
        sphere_buffer = glk.Mesh(np.asarray(mesh.vertices, dtype=np.float32),
                                 np.asarray(mesh.triangles, dtype=np.int32),
                                 normals=np.asarray(mesh.vertex_normals, dtype=np.float32))
        sphere_material = guik.FlatColor(.1, .85, .65, 1.)
        viewer.update_drawable('poses', sphere_buffer, sphere_material)
        if len(positions) > 1:
            path_buffer = glk.ThinLines(positions, line_strip=True, line_width=1.5)
            viewer.update_drawable('trajectory', path_buffer, guik.FlatColor(1., .65, .1, 1.))
    labels = guik.HoveredDrawings(viewer)
    label_draw = labels.create_callback()
    state = dict(cloud=True, poses=True, trajectory=True, numbers=True,
                 size=args.point_size, alpha=args.alpha, step=args.label_step)
    def make_labels():
        labels.clear()
        for i in range(0, len(positions), state['step']):
            labels.add_text(positions[i]+[0,0,args.pose_radius*1.5], str(i))
    make_labels()
    viewer.register_ui_callback('pose_numbers', lambda: label_draw() if state['numbers'] and state['poses'] else None)
    viewer.register_drawable_filter('visibility', lambda name: state.get(name if name != 'map' else 'cloud', True))
    lower, upper = points.min(axis=0), points.max(axis=0)
    if len(positions):
        lower = np.minimum(lower, positions.min(axis=0)); upper = np.maximum(upper, positions.max(axis=0))
    center = (lower+upper)*.5
    distance = max(5., float(np.linalg.norm(upper-lower))*1.05)
    viewer.use_perspective_projection_control(60., .1, max(1000., distance*10))
    def reset(top=False):
        if top: viewer.use_topdown_camera_control(distance)
        else: viewer.use_orbit_camera_control(distance)
        viewer.lookat(center)
    reset()
    modes = list(channels)
    mode = modes.index(args.color_by)
    def panel():
        nonlocal mode
        imgui.set_next_window_pos([10, 10], imgui.Cond_FirstUseEver)
        imgui.set_next_window_size([370, 0], imgui.Cond_FirstUseEver)
        visible, _ = imgui.begin('Map & trajectory')
        if visible:
            imgui.text(f'Cloud: {len(points):,} points')
            imgui.text(f'Poses: {len(positions):,} (IDs start at 0)')
            changed, state['size'] = imgui.slider_float('Point size (px)', state['size'], .5, 10.)
            if changed:
                material.add('point_size_offset', state['size'])
                viewer.update_drawable('map', map_drawable, material)
            changed, state['alpha'] = imgui.slider_float('Opacity (alpha)', state['alpha'], 0., 1.)
            if changed:
                rgba[:,3] = state['alpha']; buffer.add_color(rgba)
                material.set_alpha(state['alpha']); viewer.update_drawable('map', map_drawable, material)
            changed, mode = imgui.combo('Color', mode, modes)
            if changed:
                set_cloud_colors(cloud, channels, modes[mode])
                rgba[:,:3] = np.asarray(cloud.colors); buffer.add_color(rgba)
            for key, name in [('cloud','Point cloud'), ('poses','Pose spheres'),
                              ('trajectory','Trajectory'), ('numbers','Pose numbers')]:
                _, state[key] = imgui.checkbox(name, state[key])
            changed, step = imgui.input_int('Number every N', state['step'])
            if changed:
                state['step'] = max(1, step); make_labels()
            if imgui.button('Reset'): reset()
            imgui.same_line()
            if imgui.button('Top'): reset(True)
            imgui.same_line()
            if imgui.button('Close'): viewer.close()
        imgui.end()
    viewer.register_ui_callback('map_controls', panel)
    print(json.dumps({'viewer':'iridescence', 'backend_prepare_seconds':round(time.monotonic()-started,3)}), flush=True)
    try:
        while viewer.spin_once():
            pass
    finally:
        # Destroy GPU resources while their OpenGL context still exists.
        viewer.register_ui_callback('map_controls', None)
        viewer.register_ui_callback('pose_numbers', None)
        viewer.clear_drawable_filters(); viewer.clear_drawables(); viewer.close()
