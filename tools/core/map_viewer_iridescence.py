"""Iridescence rendering for saved maps and offline RPGO previews."""
import json
from queue import Empty, Full
import time
import numpy as np


def screen_points(glk, buffer):
    class ScreenPoints(glk.Drawable):
        def __init__(self):
            super().__init__()

        def draw(self, shader):
            # Explicit integers avoid enum/uniform mismatches in some wheels.
            shader.set_uniform('point_scale_mode', 0)
            shader.set_uniform('point_shape_mode', 0)
            buffer.draw(shader)

    return ScreenPoints()


def show_map(cloud, channels, args, poses, dynamic_cloud=None):
    try:
        from pyridescence import glk, guik, imgui
    except ImportError as exc:
        raise RuntimeError('Install Iridescence: python3 -m pip install pyridescence') from exc
    from .global_map import set_cloud_colors
    from .map_viewer_gui import pose_spheres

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
    map_drawable = screen_points(glk, buffer)
    viewer.update_drawable('map', map_drawable, material)
    dynamic_points = None
    dynamic_buffer = None
    dynamic_drawable = None
    dynamic_material = None
    dynamic_rgba = None
    if dynamic_cloud is not None and not dynamic_cloud.is_empty():
        dynamic_points = np.asarray(dynamic_cloud.points, dtype=np.float32)
        dynamic_rgba = np.empty((len(dynamic_points), 4), dtype=np.float32)
        colors = np.asarray(dynamic_cloud.colors)
        dynamic_rgba[:, :3] = colors if len(colors) == len(dynamic_points) else [1., .15, .15]
        dynamic_rgba[:, 3] = args.alpha
        dynamic_buffer = glk.PointCloudBuffer(dynamic_points)
        dynamic_buffer.add_color(dynamic_rgba)
        dynamic_material = guik.VertexColor()
        dynamic_material.set_alpha(args.alpha)
        dynamic_material.set_point_scale(0.)
        dynamic_material.add('point_size_offset', args.point_size)
        dynamic_drawable = screen_points(glk, dynamic_buffer)
        viewer.update_drawable('dynamic', dynamic_drawable, dynamic_material)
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
            viewer.update_drawable('trajectory', path_buffer, guik.FlatColor(.22, .75, .48, 1.))
    labels = guik.HoveredDrawings(viewer)
    label_draw = labels.create_callback()
    state = dict(cloud=True, dynamic=True, poses=True, trajectory=True, numbers=True,
                 size=args.point_size, alpha=args.alpha, step=args.label_step)
    def make_labels():
        labels.clear()
        for i in range(0, len(positions), state['step']):
            labels.add_text(positions[i]+[0,0,args.pose_radius*1.5], str(i))
    make_labels()
    viewer.register_ui_callback('pose_numbers', lambda: label_draw() if state['numbers'] and state['poses'] else None)
    viewer.register_drawable_filter('visibility', lambda name: state.get(name if name != 'map' else 'cloud', True))
    lower, upper = points.min(axis=0), points.max(axis=0)
    if dynamic_points is not None and len(dynamic_points):
        lower = np.minimum(lower, dynamic_points.min(axis=0))
        upper = np.maximum(upper, dynamic_points.max(axis=0))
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
            if dynamic_points is not None:
                imgui.text(f'Dynamic: {len(dynamic_points):,} points (red)')
            imgui.text(f'Poses: {len(positions):,} (IDs start at 0)')
            changed, state['size'] = imgui.slider_float('Point size (px)', state['size'], .5, 10.)
            if changed:
                material.add('point_size_offset', state['size'])
                viewer.update_drawable('map', map_drawable, material)
                if dynamic_material is not None:
                    dynamic_material.add('point_size_offset', state['size'])
                    viewer.update_drawable('dynamic', dynamic_drawable, dynamic_material)
            changed, state['alpha'] = imgui.slider_float('Opacity (alpha)', state['alpha'], 0., 1.)
            if changed:
                rgba[:,3] = state['alpha']; buffer.add_color(rgba)
                material.set_alpha(state['alpha']); viewer.update_drawable('map', map_drawable, material)
                if dynamic_buffer is not None:
                    dynamic_rgba[:,3] = state['alpha']; dynamic_buffer.add_color(dynamic_rgba)
                    dynamic_material.set_alpha(state['alpha'])
                    viewer.update_drawable('dynamic', dynamic_drawable, dynamic_material)
            changed, mode = imgui.combo('Color', mode, modes)
            if changed:
                set_cloud_colors(cloud, channels, modes[mode])
                rgba[:,:3] = np.asarray(cloud.colors); buffer.add_color(rgba)
            visibility = [('cloud', 'Static points' if dynamic_points is not None else 'Point cloud')]
            if dynamic_points is not None:
                visibility.append(('dynamic', 'Dynamic points (red)'))
            visibility += [('poses', 'Pose spheres'),
                           ('trajectory', 'Trajectory'), ('numbers', 'Pose numbers')]
            for key, name in visibility:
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
    status = {'viewer':'iridescence', 'backend_prepare_seconds':round(time.monotonic()-started,3)}
    if dynamic_points is not None:
        status['dynamic_points'] = len(dynamic_points)
    print(json.dumps(status), flush=True)
    try:
        while viewer.spin_once():
            pass
    finally:
        # Destroy GPU resources while their OpenGL context still exists.
        viewer.register_ui_callback('map_controls', None)
        viewer.register_ui_callback('pose_numbers', None)
        viewer.clear_drawable_filters(); viewer.clear_drawables(); viewer.close()


def render_rpgo_view(requests, frames, closing):
    """Render into a hidden OpenGL framebuffer for the main RPGO window."""
    from pyridescence import glk, guik
    from .global_map import read_pose_matrices, scalar_colors
    from .map_viewer_gui import pose_spheres
    from .rpgo_gui_core import load_session_cloud, read_loop_edges

    viewer = guik.LightViewer.instance([640, 480], background=True)
    viewer.disable_vsync()
    viewer.set_clear_color([.025, .028, .032, 1.])
    viewer.set_draw_xy_grid(False)
    viewer.disable_partial_rendering()
    frames.cancel_join_thread()
    camera = [np.eye(4, dtype=np.float32), np.eye(4, dtype=np.float32)]
    visible = {}
    drawables = {}
    previous_scene = previous_style = previous_size = None
    buffer = None
    channels = {}
    material = guik.VertexColor()
    material.set_point_scale(0.)
    viewer.register_drawable_filter('rpgo_visibility', lambda name: visible.get(name, True))

    def update(name, drawable, settings):
        class CameraDrawable(glk.Drawable):
            def __init__(self):
                super().__init__()

            def draw(self, shader):
                shader.set_uniform('view_matrix', camera[0])
                shader.set_uniform('projection_matrix', camera[1])
                drawable.draw(shader)

        wrapped = CameraDrawable()
        viewer.update_drawable(name, wrapped, settings)
        drawables[name] = wrapped

    def spheres(name, xyz, radius, color):
        viewer.remove_drawable(name)
        drawables.pop(name, None)
        if len(xyz):
            mesh = pose_spheres(xyz, radius)
            drawable = glk.Mesh(np.asarray(mesh.vertices, dtype=np.float32),
                                np.asarray(mesh.triangles, dtype=np.int32),
                                normals=np.asarray(mesh.vertex_normals, dtype=np.float32))
            update(name, drawable, guik.FlatColor(*color))

    try:
        while not closing.is_set():
            try:
                scene, style, size, view, projection, preview = requests.get(timeout=.1)
            except Empty:
                continue
            color, point_size, radius, alpha, show_map, show_poses, show_path, selected = style
            visible.update(map=show_map and alpha > 0, trajectory=show_path,
                           poses=show_poses, selected=show_poses, loops=show_poses, selected_loops=show_poses)
            scene_changed = scene != previous_scene
            if scene_changed:
                _, session, pose_path, map_path, with_cloud, with_preview = scene
                poses = read_pose_matrices(pose_path)
                positions = np.ascontiguousarray(poses[:, :3, 3], dtype=np.float32)
                edges = read_loop_edges(pose_path.parent / 'posegraph.g2o', len(positions))
                cloud_data = load_session_cloud(session, poses, map_path, closing.is_set) if with_cloud and not with_preview else None
                if closing.is_set():
                    break
                viewer.clear_drawables()
                drawables.clear()
                buffer, channels = None, {}
                if preview is not None:
                    buffer = glk.PointCloudBuffer(np.ascontiguousarray(preview[:, :3]))
                    channels = {'height': preview[:, 2].copy(), 'intensity': preview[:, 3].copy()}
                elif cloud_data is not None:
                    cloud, channels = cloud_data
                    if not cloud.is_empty():
                        buffer = glk.PointCloudBuffer(np.asarray(cloud.points, dtype=np.float32))
                    del cloud, cloud_data
                if len(positions) > 1:
                    update('trajectory', glk.ThinLines(positions, line_strip=True, line_width=1.5),
                           guik.FlatColor(.22, .75, .48, 1.))
                if len(edges):
                    segments = np.ascontiguousarray(positions[edges].reshape(-1, 3))
                    update('loops', glk.ThinLines(segments, line_width=2.), guik.FlatColor(1., .12, .1, 1.))
            if buffer is not None:
                if scene_changed or color != previous_style[0] or alpha != previous_style[3]:
                    rgb, _ = scalar_colors(channels[color if color in channels else 'height'])
                    rgba = np.empty((len(rgb), 4), dtype=np.float32)
                    rgba[:, :3], rgba[:, 3] = rgb, alpha
                    buffer.add_color(rgba)
                    material.set_alpha(alpha)
                if scene_changed or style[:4] != previous_style[:4]:
                    material.add('point_size_offset', point_size)
                    update('map', screen_points(glk, buffer), material)
            if scene_changed or radius != previous_style[2]:
                spheres('poses', positions, radius, (.1, .85, .65, 1.))
            if scene_changed or radius != previous_style[2] or selected != previous_style[-1]:
                spheres('selected', positions[list(selected)], radius * 1.17, (1., .3, .03, 1.))
                highlighted = edges[np.isin(edges, selected).any(axis=1)] if len(edges) and selected else []
                segments = np.ascontiguousarray(positions[highlighted].reshape(-1, 3)) if len(highlighted) else None
                viewer.remove_drawable('selected_loops')
                drawables.pop('selected_loops', None)
                if segments is not None:
                    update('selected_loops', glk.ThinLines(segments, line_width=4.),
                           guik.FlatColor(1., .3, .08, 1.))
            camera[:] = view, projection
            if size != previous_size:
                viewer.resize(size)
                # The hidden window may deliver its framebuffer resize one frame later.
                viewer.spin_once()
                viewer.spin_once()
            if not viewer.spin_once():
                break
            pixels = viewer.color_buffer().read_pixels()
            frame = scene[0], projection @ view, np.ascontiguousarray(pixels[::-1, :, :3])
            while not closing.is_set():
                try:
                    frames.put(frame, timeout=.1)
                except Full:
                    continue
                break
            previous_scene, previous_style, previous_size = scene, style, size
    finally:
        viewer.clear_drawable_filters()
        viewer.clear_drawables()
        drawables.clear()
        viewer.close()
