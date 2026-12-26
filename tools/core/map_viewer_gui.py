"""Open3D GUI for a full-resolution map and map-frame pose track."""
import time
import numpy as np
import open3d as o3d
from open3d.visualization import gui, rendering


def lod_indices(count, budget):
    """Deterministic display subset; original coordinates and colors stay paired."""
    if count < 0 or budget < 1:
        raise ValueError('Require count >= 0 and LOD budget >= 1')
    return np.linspace(0, count-1, min(count, budget), dtype=np.int64)


def visible_label_indices(positions, camera_matrix, width, height, step=1, font_size=16):
    """Keep readable, visible IDs without overflowing the GUI's text buffers."""
    indices = np.arange(0, len(positions), step)
    points = positions[indices]
    clip = np.column_stack([points, np.ones(len(points))]) @ camera_matrix.T
    in_front = clip[:, 3] > 0
    ndc = clip[:, :3] / np.maximum(clip[:, 3:4], 1e-12)
    visible = in_front & (np.abs(ndc) <= 1).all(axis=1)
    indices, ndc = indices[visible], ndc[visible]
    # Prefer nearby poses when several IDs project onto the same screen area.
    order = np.argsort(ndc[:, 2], kind='stable')
    cell_w, cell_h = max(45, font_size*3.5), max(22, font_size*1.6)
    occupied, selected = {}, []
    for item in order:
        x, y = (ndc[item, :2]+1)*[width/2, height/2]
        cell = (int(x/cell_w), int(y/cell_h))
        neighbors = (position for cx in range(cell[0]-1, cell[0]+2)
                     for cy in range(cell[1]-1, cell[1]+2)
                     for position in occupied.get((cx, cy), []))
        if not any(abs(x-px) < cell_w and abs(y-py) < cell_h for px, py in neighbors):
            occupied.setdefault(cell, []).append((x, y))
            selected.append(int(indices[item]))
            if len(selected) == 1000:
                break
    return selected


def pose_spheres(positions, radius):
    """Batch all poses into one mesh, rather than thousands of draw calls."""
    unit = o3d.geometry.TriangleMesh.create_sphere(radius=1.0, resolution=6)
    vertices = np.asarray(unit.vertices)
    triangles = np.asarray(unit.triangles)
    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(
        (positions[:, None, :] + radius * vertices[None, :, :]).reshape(-1, 3))
    mesh.triangles = o3d.utility.Vector3iVector(
        (triangles[None, :, :] + len(vertices) * np.arange(len(positions))[:, None, None]).reshape(-1, 3))
    mesh.vertex_normals = o3d.utility.Vector3dVector(np.tile(vertices, (len(positions), 1)))
    return mesh


class MapWindow:
    def __init__(self, cloud, channels, args, poses, recolor, dynamic_cloud=None):
        self.cloud, self.channels, self.args = cloud, channels, args
        self.dynamic_cloud = dynamic_cloud
        self.poses, self.recolor = poses, recolor
        self.alpha, self.point_size, self.radius = args.alpha, args.point_size, args.pose_radius
        self.labels = []
        self.label_indices = []
        self.label_camera = None
        self.label_viewport = None
        self.last_label_check = 0.
        self.focus_id = None
        self.settings_visible = True
        self.pending_redraws = 3
        self.camera_ready = False
        self.lod_enabled = bool(getattr(args, 'lod', False))
        self.lod_budget = int(getattr(args, 'lod_max_points', 500_000))
        self.lod_idle_seconds = float(getattr(args, 'lod_idle_ms', 300))/1000
        if self.lod_budget < 1 or not np.isfinite(self.lod_idle_seconds) or self.lod_idle_seconds <= 0:
            raise ValueError('LOD budget and idle delay must be positive')
        self.lod_cloud = None
        self.lod_active = False
        self.lod_camera = None
        self.lod_last_motion = self.lod_last_check = 0.
        self.app = gui.Application.instance
        self.window = self.app.create_window('Global map | ' + args.pcd.name, 1440, 900)
        self.scene = gui.SceneWidget()
        self.scene.scene = rendering.Open3DScene(self.window.renderer)
        self.scene.scene.set_background([0, 0, 0, 1])
        self.scene.enable_scene_caching(True)
        self.point_material = rendering.MaterialRecord()
        self.update_point_material(upload=False)
        self._install_geometry()
        self.panel = self.make_panel()
        self.window.add_child(self.scene)
        self.window.add_child(self.panel)
        self.window.set_on_layout(self.layout)
        self.window.set_on_close(self.on_close)
        self.window.set_on_tick_event(self.on_tick)
        self.scene.set_on_key(self.on_key)
        self.refresh_labels()
        self.update_point_material()

    def _install_geometry(self):
        cloud, poses = self.cloud, self.poses
        # Never create the renderer's automatic reduced copy of a large cloud.
        if not cloud.is_empty():
            self.scene.scene.add_geometry('map', cloud, self.point_material, False)
        if self.dynamic_cloud is not None and not self.dynamic_cloud.is_empty():
            self.scene.scene.add_geometry('map_dynamic', self.dynamic_cloud, self.point_material, False)
        self.lod_cloud = None
        self.lod_active = False
        self.lod_camera = None
        if self.lod_enabled:
            self._prepare_lod()
        self.pose_material = rendering.MaterialRecord()
        self.pose_material.shader = 'defaultLit'
        self.pose_material.base_color = [0.05, 1.0, 0.65, 1]
        self.pose_material.base_roughness = 0.7
        bounds = None if cloud.is_empty() else cloud.get_axis_aligned_bounding_box()
        if self.dynamic_cloud is not None and not self.dynamic_cloud.is_empty():
            dynamic_bounds = self.dynamic_cloud.get_axis_aligned_bounding_box()
            if bounds is None:
                bounds = dynamic_bounds
            else:
                bounds = o3d.geometry.AxisAlignedBoundingBox(
                    np.minimum(bounds.min_bound, dynamic_bounds.min_bound),
                    np.maximum(bounds.max_bound, dynamic_bounds.max_bound))
        if poses is not None:
            positions = poses.positions
            bounds = o3d.geometry.AxisAlignedBoundingBox(
                positions.min(axis=0) if bounds is None else np.minimum(bounds.min_bound, positions.min(axis=0)),
                positions.max(axis=0) if bounds is None else np.maximum(bounds.max_bound, positions.max(axis=0)))
            self.scene.scene.add_geometry('poses', pose_spheres(positions, self.radius), self.pose_material, False)
            if len(positions) > 1:
                path = o3d.geometry.LineSet(o3d.utility.Vector3dVector(positions),
                    o3d.utility.Vector2iVector(np.column_stack([np.arange(len(positions)-1), np.arange(1, len(positions))])))
                path.paint_uniform_color(getattr(self, 'path_color', [1, 0.65, 0.05]))
                material = rendering.MaterialRecord()
                material.shader, material.line_width = 'unlitLine', 2.0
                self.scene.scene.add_geometry('path', path, material, False)
        if bounds is None:
            bounds = o3d.geometry.AxisAlignedBoundingBox([-1, -1, -1], [1, 1, 1])
        center = bounds.get_center()
        half = np.maximum(bounds.get_half_extent(), 0.1)
        self.bounds = o3d.geometry.AxisAlignedBoundingBox(center-half, center+half)

    def add_checkbox(self, panel, title):
        checkbox = gui.Checkbox(title)
        panel.add_child(checkbox)
        return checkbox

    def make_display_panel(self):
        em = self.window.theme.font_size
        panel = gui.Vert(0.35*em, gui.Margins(em, em, em, em))
        panel.background_color = gui.Color(0.07, 0.08, 0.10, 0.95)
        panel.add_child(gui.Label('Map & trajectory'))
        static_name = 'Static' if self.dynamic_cloud is not None else 'Cloud'
        self.cloud_count_label = gui.Label(f'{static_name}: {len(self.cloud.points):,} points')
        panel.add_child(self.cloud_count_label)
        self.dynamic_count_label = None
        if self.dynamic_cloud is not None:
            self.dynamic_count_label = gui.Label(f'Dynamic: {len(self.dynamic_cloud.points):,} points')
            panel.add_child(self.dynamic_count_label)
        count = len(self.poses.matrices) if self.poses else 0
        self.pose_count_label = gui.Label(f'Poses: {count:,} (IDs start at 0)')
        panel.add_child(self.pose_count_label)
        panel.add_child(gui.Label('Frame: ' + getattr(self.args, 'frame', 'map')))
        self.point_size_label = gui.Label(f'Point size: {self.point_size:.1f} px')
        panel.add_child(self.point_size_label)
        self.size_slider = gui.Slider(gui.Slider.DOUBLE)
        self.size_slider.set_limits(0.5, max(10, self.point_size))
        self.size_slider.double_value = self.point_size
        self.size_slider.set_on_value_changed(self.set_point_size)
        panel.add_child(self.size_slider)
        self.alpha_label = gui.Label(f'Opacity (alpha): {self.alpha:.2f}')
        panel.add_child(self.alpha_label)
        self.alpha_slider = gui.Slider(gui.Slider.DOUBLE)
        self.alpha_slider.set_limits(0, 1)
        self.alpha_slider.double_value = self.alpha
        self.alpha_slider.set_on_value_changed(self.set_alpha)
        panel.add_child(self.alpha_slider)
        self.cloud_toggle = self.add_checkbox(
            panel, 'Static points' if self.dynamic_cloud is not None else 'Point cloud')
        self.cloud_toggle.checked = True
        self.cloud_toggle.set_on_checked(lambda _: self.update_point_material())
        if self.dynamic_cloud is not None:
            self.dynamic_toggle = self.add_checkbox(panel, 'Dynamic points (red)')
            self.dynamic_toggle.checked = True
            self.dynamic_toggle.set_on_checked(lambda _: self._toggle_dynamic())
        self.lod_toggle = self.add_checkbox(panel, 'Interaction LOD (full when idle)')
        self.lod_toggle.checked = self.lod_enabled
        self.lod_toggle.set_on_checked(self.set_lod_enabled)
        self.lod_status = gui.Label('')
        panel.add_child(self.lod_status)
        self._update_lod_status()
        self.pose_toggle = self.add_checkbox(panel, 'Pose spheres')
        self.pose_toggle.checked = self.pose_toggle.enabled = bool(self.poses)
        self.pose_toggle.set_on_checked(lambda checked: self.show_geometry('poses', checked))
        self.path_toggle = self.add_checkbox(panel, 'Trajectory')
        self.path_toggle.checked = self.path_toggle.enabled = bool(self.poses and len(self.poses.matrices) > 1)
        self.path_toggle.set_on_checked(lambda checked: self.show_geometry('path', checked))
        self.label_toggle = self.add_checkbox(panel, 'Pose numbers')
        self.label_toggle.checked = self.label_toggle.enabled = bool(self.poses)
        self.label_toggle.set_on_checked(lambda _: self.refresh_labels())
        panel.add_child(gui.Label('Numbers declutter as you zoom.'))
        grid = gui.VGrid(2, 0.3*em)
        grid.add_child(gui.Label('Sphere radius (m)'))
        self.radius_edit = gui.NumberEdit(gui.NumberEdit.DOUBLE)
        self.radius_edit.set_limits(0.01, max(10, self.radius))
        self.radius_edit.double_value = self.radius
        self.radius_edit.enabled = bool(self.poses)
        self.radius_edit.set_on_value_changed(self.set_radius)
        grid.add_child(self.radius_edit)
        grid.add_child(gui.Label('Number every N'))
        self.label_edit = gui.NumberEdit(gui.NumberEdit.INT)
        self.label_edit.set_limits(1, max(1, count))
        self.label_edit.int_value = self.args.label_step
        self.label_edit.enabled = bool(self.poses)
        self.label_edit.set_on_value_changed(lambda _: self.refresh_labels())
        grid.add_child(self.label_edit)
        panel.add_child(grid)
        row = gui.Horiz(0.3*em)
        reset = gui.Button('Reset [R]')
        reset.set_on_clicked(self.reset_view)
        top = gui.Button('Top [T]')
        top.set_on_clicked(lambda: self.reset_view(True))
        row.add_child(reset); row.add_child(top)
        panel.add_child(row)
        row = gui.Horiz(0.3*em)
        self.color_buttons = {}
        for title, mode in [('Intensity [I]', 'intensity'), ('Height [H]', 'height')]:
            button = gui.Button(title)
            button.enabled = mode in self.channels and not self.cloud.is_empty()
            button.set_on_clicked(lambda mode=mode: self.set_color(mode))
            self.color_buttons[mode] = button
            row.add_child(button)
        panel.add_child(row)
        row = gui.Horiz(0.3*em)
        self.focus_edit = gui.NumberEdit(gui.NumberEdit.INT)
        self.focus_edit.set_limits(0, max(0, count-1))
        self.focus_edit.int_value = 0
        self.focus_edit.enabled = bool(self.poses)
        row.add_child(self.focus_edit)
        self.focus_button = gui.Button('Focus pose ID')
        self.focus_button.enabled = bool(self.poses)
        self.focus_button.set_on_clicked(lambda: self.focus_pose(self.focus_edit.int_value))
        row.add_child(self.focus_button)
        panel.add_child(row)
        self.no_poses_label = gui.Label('No poses found. Use --poses FILE.')
        self.no_poses_label.visible = not bool(self.poses)
        panel.add_child(self.no_poses_label)
        return panel

    def make_panel(self):
        self.settings_body = self.make_display_panel()
        outer = gui.Vert(0)
        outer.background_color = self.settings_body.background_color
        self.settings_toggle = gui.Button('Hide settings [-]')
        self.settings_toggle.set_on_clicked(self.toggle_settings)
        outer.add_child(self.settings_toggle)
        outer.add_child(self.settings_body)
        return outer

    def replace_data(self, cloud, channels, poses, reset=True):
        had_poses = self.poses is not None
        for label in self.labels:
            self.scene.remove_3d_label(label)
        self.labels.clear()
        self.scene.scene.clear_geometry()
        self.cloud, self.channels, self.poses = cloud, channels, poses
        self.focus_id = None
        self.label_camera = None
        self._install_geometry()
        count = len(poses.matrices) if poses else 0
        if not had_poses and poses:
            self.pose_toggle.checked = self.label_toggle.checked = self.path_toggle.checked = True
        for mode, button in self.color_buttons.items():
            button.enabled = mode in channels and not cloud.is_empty()
        self.cloud_count_label.text = f'Cloud: {len(cloud.points):,} points'
        self._update_lod_status()
        self.pose_count_label.text = f'Poses: {count:,} (IDs start at 0)'
        for control in [self.pose_toggle, self.label_toggle, self.radius_edit,
                        self.label_edit, self.focus_edit, self.focus_button]:
            control.enabled = bool(count)
        self.path_toggle.enabled = count > 1
        self.no_poses_label.visible = not bool(count)
        self.focus_edit.set_limits(0, max(0, count-1))
        self.focus_edit.int_value = min(self.focus_edit.int_value, max(0, count-1))
        self.label_edit.set_limits(1, max(1, count))
        self.label_edit.int_value = min(self.label_edit.int_value, max(1, count))
        self.scene.scene.show_geometry('poses', self.pose_toggle.checked) if poses else None
        if self.scene.scene.has_geometry('path'):
            self.scene.scene.show_geometry('path', self.path_toggle.checked)
        if reset:
            self.reset_view()
        self.refresh_labels()
        self.update_point_material()
        self.window.set_needs_layout()
        self.redraw()

    def toggle_settings(self):
        self.settings_visible = not self.settings_visible
        self.settings_body.visible = self.settings_visible
        self.settings_toggle.text = 'Hide settings [-]' if self.settings_visible else 'Show settings [+]'
        self.window.set_needs_layout()
        self.redraw()

    def layout(self, context):
        rect = self.window.content_rect
        self.scene.frame = rect
        width = min(int((23 if self.settings_visible else 13)*self.window.theme.font_size), max(220, rect.width//2))
        height = self.panel.calc_preferred_size(context, gui.Widget.Constraints()).height
        self.panel.frame = gui.Rect(rect.x+10, rect.y+10, width, min(height, rect.height-20))
        if not self.camera_ready:
            self.reset_view()
            self.camera_ready = True
            self.refresh_labels()

    def redraw(self):
        self.pending_redraws = 2
        self.scene.force_redraw()
        self.window.post_redraw()

    def on_close(self):
        # Release renderer-owned geometry before the native window/context goes
        # away, including when a screenshot closes the last application window.
        for label in self.labels:
            self.scene.remove_3d_label(label)
        self.labels.clear()
        self.scene.scene.clear_geometry()
        return True

    def update_point_material(self, upload=True):
        # Use a native transparent material: alpha must reveal geometry behind
        # the cloud, not merely dim its vertex colors against the background.
        self.point_material.shader = 'defaultUnlit' if self.alpha >= 1 else 'defaultLitTransparency'
        self.point_material.base_color = [1, 1, 1, self.alpha]
        self.point_material.has_alpha = self.alpha < 1
        self.point_material.point_size = self.point_size*self.window.scaling
        if upload and self.scene.scene.has_geometry('map'):
            self.scene.scene.modify_geometry_material('map', self.point_material)
            if self.scene.scene.has_geometry('map_lod'):
                self.scene.scene.modify_geometry_material('map_lod', self.point_material)
            if self.scene.scene.has_geometry('map_dynamic'):
                self.scene.scene.modify_geometry_material('map_dynamic', self.point_material)
            self._show_map_level()
            self.redraw()

    def _prepare_lod(self):
        if self.lod_cloud is not None or len(self.cloud.points) <= self.lod_budget:
            return
        self.lod_cloud = self.cloud.select_by_index(lod_indices(len(self.cloud.points), self.lod_budget))
        self.scene.scene.add_geometry('map_lod', self.lod_cloud, self.point_material, False)
        self.scene.scene.show_geometry('map_lod', False)

    def _show_map_level(self):
        visible = self.cloud_toggle.checked and self.alpha > 0
        for name, active in [('map', not self.lod_active), ('map_lod', self.lod_active)]:
            if self.scene.scene.has_geometry(name):
                self.scene.scene.show_geometry(name, visible and active)
        if self.scene.scene.has_geometry('map_dynamic'):
            dynamic_visible = self.dynamic_toggle.checked and self.alpha > 0
            self.scene.scene.show_geometry('map_dynamic', dynamic_visible)

    def _toggle_dynamic(self):
        self._show_map_level()
        self.redraw()

    def _update_lod_status(self):
        if not hasattr(self, 'lod_status'):
            return
        total = len(self.cloud.points)
        self.lod_status.text = (f'LOD: interactive {len(self.lod_cloud.points):,} / {total:,}' if self.lod_active else
                               f'LOD: full {total:,} points')

    def set_lod_enabled(self, enabled):
        self.lod_enabled = bool(enabled)
        self.lod_toggle.checked = self.lod_enabled
        self.lod_camera = None
        if enabled:
            self._prepare_lod()
        else:
            self._set_lod_active(False)
        self._update_lod_status()
        self.redraw()

    def _set_lod_active(self, active):
        if active == self.lod_active:
            return False
        self.lod_active = active
        self._show_map_level()
        if active:
            for label in self.labels:
                self.scene.remove_3d_label(label)
            self.labels.clear()
        else:
            self.refresh_labels()
        self._update_lod_status()
        self.redraw()
        return True

    def set_point_size(self, value):
        self.point_size = float(value)
        self.point_size_label.text = f'Point size: {value:.1f} px'
        self.update_point_material()

    def set_alpha(self, value):
        self.alpha = float(value)
        self.alpha_label.text = f'Opacity (alpha): {value:.2f}'
        self.update_point_material()

    def show_geometry(self, name, visible):
        if self.scene.scene.has_geometry(name):
            self.scene.scene.show_geometry(name, visible)
        self.redraw()

    def label_candidates(self):
        return None

    def refresh_labels(self):
        if not self.camera_ready or self.lod_active:
            return
        camera = self.scene.scene.camera
        matrix = np.asarray(camera.get_projection_matrix()) @ np.asarray(camera.get_view_matrix())
        indices = []
        if self.poses is not None and self.label_toggle.checked:
            step = max(1, self.label_edit.int_value)
            positions = self.poses.positions + [0, 0, 1.5*self.radius]
            candidates = self.label_candidates()
            visible = positions if candidates is None else positions[candidates]
            indices = visible_label_indices(visible, matrix, self.scene.frame.width,
                                           self.scene.frame.height, step, self.window.theme.font_size)
            if candidates is not None:
                indices = [int(candidates[index]) for index in indices]
            if candidates is None and self.focus_id is not None and self.focus_id not in indices:
                indices.append(self.focus_id)
        self.label_camera = matrix.copy()
        self.label_viewport = (self.scene.frame.width, self.scene.frame.height)
        for label in self.labels:
            self.scene.remove_3d_label(label)
        self.labels.clear()
        self.label_indices = indices
        if self.poses is not None:
            for index in indices:
                position = self.poses.positions[index] + [0, 0, 1.5*self.radius]
                label = self.scene.add_3d_label(position.astype(np.float32), str(index))
                label.color = gui.Color(1, 1, 1)
                label.scale = 0.85
                self.labels.append(label)
        self.redraw()

    def on_tick(self):
        now = time.monotonic()
        if self.camera_ready and self.lod_enabled and now-self.lod_last_check > .03:
            self.lod_last_check = now
            camera = self.scene.scene.camera
            matrix = np.asarray(camera.get_projection_matrix()) @ np.asarray(camera.get_view_matrix())
            moved = self.lod_camera is not None and not np.allclose(matrix, self.lod_camera, rtol=0, atol=1e-6)
            self.lod_camera = matrix.copy()
            if moved:
                self.lod_last_motion = now
                if self.lod_cloud is not None:
                    self._set_lod_active(True)
            elif self.lod_active and now-self.lod_last_motion >= self.lod_idle_seconds:
                self._set_lod_active(False)
                return True
        if self.lod_active:
            if self.pending_redraws:
                self.pending_redraws -= 1
                return True
            return False
        if self.camera_ready and time.monotonic()-self.last_label_check > 0.15:
            self.last_label_check = time.monotonic()
            camera = self.scene.scene.camera
            matrix = np.asarray(camera.get_projection_matrix()) @ np.asarray(camera.get_view_matrix())
            if (self.label_camera is None or self.label_viewport != (self.scene.frame.width, self.scene.frame.height)
                    or not np.allclose(matrix, self.label_camera, rtol=0, atol=1e-6)):
                self.refresh_labels()
                return True
        if self.pending_redraws:
            self.pending_redraws -= 1
            return True
        return False

    def set_radius(self, value):
        self.radius = float(value)
        if self.poses:
            self.scene.scene.remove_geometry('poses')
            self.scene.scene.add_geometry('poses', pose_spheres(self.poses.positions, self.radius), self.pose_material, False)
            self.scene.scene.show_geometry('poses', self.pose_toggle.checked)
            self.refresh_labels()

    def reset_view(self, top=False):
        self.focus_id = None
        center = self.bounds.get_center()
        self.scene.setup_camera(60, self.bounds, center)
        distance = max(5., float(np.linalg.norm(self.bounds.get_extent()))*1.05)
        direction, up = ([0, 0, 1], [0, 1, 0]) if top else ([0, -0.6, 0.8], [0, 0, 1])
        self.scene.look_at(center, center+distance*np.asarray(direction), up)
        self.redraw()

    def focus_pose(self, index):
        self.focus_id = index
        center = self.poses.positions[index]
        self.scene.look_at(center, center+[0, -12, 16], [0, 0, 1])
        self.refresh_labels()
        self.redraw()

    def set_color(self, mode):
        if mode not in self.channels or self.cloud.is_empty():
            return
        self.args.color_by = mode
        self.recolor(self.cloud, self.channels, mode)
        self.scene.scene.remove_geometry('map')
        if not self.cloud.is_empty():
            self.scene.scene.add_geometry('map', self.cloud, self.point_material, False)
        active = self.lod_active
        if self.scene.scene.has_geometry('map_lod'):
            self.scene.scene.remove_geometry('map_lod')
        self.lod_cloud = None
        if self.lod_enabled:
            self._prepare_lod()
        self.lod_active = active and self.lod_cloud is not None
        self._update_lod_status()
        self.update_point_material()

    def on_key(self, event):
        if event.type != gui.KeyEvent.Type.DOWN:
            return gui.Widget.EventCallbackResult.IGNORED
        actions = {gui.KeyName.R: self.reset_view,
                   gui.KeyName.T: lambda: self.reset_view(True),
                   gui.KeyName.I: lambda: self.set_color('intensity'),
                   gui.KeyName.H: lambda: self.set_color('height'),
                   gui.KeyName.S: self.toggle_settings,
                   gui.KeyName.Q: lambda: self.app.post_to_main_thread(self.window, self.window.close)}
        if event.key in actions:
            actions[event.key]()
            return gui.Widget.EventCallbackResult.HANDLED
        return gui.Widget.EventCallbackResult.IGNORED


def show_map(cloud, channels, args, poses, recolor, dynamic_cloud=None):
    app = gui.Application.instance
    app.initialize()
    view = MapWindow(cloud, channels, args, poses, recolor, dynamic_cloud)
    if args.screenshot is not None:
        ticks = 0

        def capture():
            nonlocal ticks
            view.on_tick()
            ticks += 1
            if ticks == 5:
                args.screenshot.parent.mkdir(parents=True, exist_ok=True)
                result = app.render_to_image(view.scene.scene, 1440, 900)
                if not o3d.io.write_image(str(args.screenshot), result):
                    raise RuntimeError('Cannot write screenshot')
                print('Saved screenshot:', args.screenshot, flush=True)
                app.post_to_main_thread(view.window, view.window.close)
            return False

        view.window.set_on_tick_event(capture)
    print('Open3D GUI ready: top-left point size/alpha controls; R reset; T top; '
          'I intensity; H height; Q close.', flush=True)
    app.run()
