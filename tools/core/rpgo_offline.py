#!/usr/bin/env python3
"""Interactive frontend for cached-Session RPGO correction."""
import argparse
from contextlib import nullcontext
import copy
import json
from importlib.util import find_spec
import multiprocessing as mp
import os
from pathlib import Path
import queue
import re
import shutil
import shlex
import signal
import subprocess
import threading
import time
from types import SimpleNamespace
import numpy as np
import open3d as o3d
from open3d.visualization import gui, rendering
import yaml

from .global_map import PoseTrack, desktop_environment, read_pose_matrices, set_cloud_colors
from .map_viewer_gui import MapWindow, pose_spheres
from .rpgo_gui_core import (ROOT, apply_selection, capabilities, find_binary, find_previous_result,
                           inspect_session, load_offline_binding, load_profiles, load_session_cloud, lock_result,
                           prepare_job, projected_indices, publish_result, read_loop_edges, SessionPreview)
from . import rpgo_gui_i18n
from .rpgo_gui_i18n import Translator, configure_font
from .rpgo_gui_log import LoopLog, wrap_log

STATUS_COLORS = {'success': (.38, .86, .59), 'info': (.58, .77, .98),
                 'warning': (.96, .70, .36), 'error': (1., .44, .43)}

# section, YAML group, key, label, type, lower bound / choices, upper bound
PARAMETERS = [
    ('Registration', 'registration', 'registration_algorithm', 'Algorithm', 'choice', ['gicp', 'gicp_st', 'vgicp'], None),
    ('Registration', 'descriptor', 'descriptor', 'Descriptor', 'choice', ['solid', 'sc'], None),
    ('Registration', 'backend', 'enable_pcm', 'Enable PCM', 'bool', None, None),
    ('Registration', 'registration', 'coarse_registration_method', 'Coarse registration', 'choice',
     ['none', 'kiss_matcher'], None),
    ('Registration', 'registration', 'registration_target_window', 'History window', 'choice', ['auto', 'past'], None),
    ('Registration', 'registration', 'registration_num_threads', 'CPU threads', 'int', 1, 64),
    ('Registration', 'registration', 'registration_voxel_size_m', 'Input voxel (m)', 'float', .01, 10),
    ('Registration', 'registration', 'registration_soft_budget_ms', 'Query budget (ms)', 'float', 1, 600000),
    ('Registration', 'registration', 'registration_top_k', 'Top K candidates', 'int', 1, 10),
    ('Quality / GICP', 'registration', 'quality_min_source_overlap', 'Submap overlap >', 'float', .001, .999),
    ('Quality / GICP', 'registration', 'quality_min_current_frame_overlap', 'Current overlap >', 'float', .001, .999),
    ('Quality / GICP', 'registration', 'quality_max_inlier_mse_m2', 'Inlier MSE < (m2)', 'float', .000001, 100),
    ('Quality / GICP', 'registration', 'quality_nn_radius_m', 'Quality NN radius (m)', 'float', .01, 20),
    ('Quality / GICP', 'registration', 'quality_max_refinement_translation_m', 'Fine correction (m)', 'float', .01, 1000),
    ('Quality / GICP', 'registration', 'quality_max_refinement_rotation_deg', 'Fine rotation (deg)', 'float', .01, 180),
    ('Quality / GICP', 'registration', 'quality_min_inlier_count', 'Minimum inliers', 'int', 3, 100000),
    ('Quality / GICP', 'registration', 'quality_min_information_ratio', 'Min. information ratio', 'float', .000001, 1),
    ('Quality / GICP', 'registration', 'gicp_max_correspondence_distance_m', 'GICP NN distance (m)', 'float', .01, 100),
    ('Quality / GICP', 'registration', 'gicp_max_iterations', 'GICP iterations', 'int', 1, 200),
    ('Quality / GICP', 'registration', 'gicp_correspondence_randomness', 'Covariance neighbors', 'int', 4, 100),
    ('Submaps', 'registration', 'registration_submap_max_keyframes', 'Maximum frames', 'int', 1, 20),
    ('Submaps', 'registration', 'registration_submap_max_travel_distance_m', 'Maximum travel (m)', 'float', .01, 1000),
    ('Submaps', 'registration', 'registration_max_source_points', 'Source point cap', 'int', 100, 100000),
    ('Submaps', 'registration', 'registration_max_target_points', 'Target point cap', 'int', 100, 200000),
    ('Retrieval / PCM', 'backend', 'loop_candidate_radius_m', 'Optimized pose radius (m)', 'float', .1, 10000),
    ('Retrieval / PCM', 'backend', 'loop_min_interval', 'Loop cooldown (frames)', 'int', 0, 10000),
    ('Retrieval / PCM', 'backend', 'pcm_lc_threshold', 'PCM loop threshold', 'float', .001, 10000),
    ('Retrieval / PCM', 'backend', 'pcm_odom_threshold', 'PCM odom (-1 off)', 'float', -1, 10000),
    ('Retrieval / PCM', 'descriptor', 'solid_min_similarity', 'SOLiD similarity >=', 'float', 0, 1),
    ('Retrieval / PCM', 'descriptor', 'solid_candidate_count', 'SOLiD shortlist', 'int', 1, 100),
    ('Retrieval / PCM', 'descriptor', 'sc_distance_threshold', 'SC distance <', 'float', .001, 2),
    ('Retrieval / PCM', 'descriptor', 'sc_candidate_count', 'SC shortlist', 'int', 1, 100),
    ('KISS-Matcher', 'registration', 'kiss_matcher_voxel_size_m', 'KISS voxel (m)', 'float', .005, 10),
    ('KISS-Matcher', 'registration', 'kiss_matcher_max_correspondences', 'Correspondence cap', 'int', 3, 10000),
    ('Coarse quality', 'registration', 'coarse_residual_threshold_m', 'Coarse radius (m)', 'float', .001, 100),
    ('Coarse quality', 'registration', 'coarse_min_inliers', 'Coarse min. inliers', 'int', 3, 5000),
    ('Coarse quality', 'registration', 'coarse_min_inlier_ratio', 'Coarse inlier ratio', 'float', .001, 1),
    ('Coarse quality', 'registration', 'coarse_max_inlier_rmse_m', 'Coarse RMSE (m)', 'float', .001, 100),
]


class OfflineRPGOWindow(MapWindow):
    def __init__(self, config_root, binary=None, session=None, output_root=None, language='zh',
                 lod=False, lod_max_points=500_000, lod_idle_ms=300., viewer='open3d'):
        self.path_color = [.22, .75, .48]
        self.loop_edges = None
        self.translator = Translator(language)
        self.config_root = Path(config_root).resolve()
        self.profiles = load_profiles(self.config_root)
        self.binary = find_binary(binary) if binary is not None else None
        self.binding = self.resident = self.preview = None
        self.corrected_poses = self.preview_data = None
        self.backend_error = 'Build the latest rpgo_session_recheck first.'
        if binary is None:
            try:
                self.binding = load_offline_binding()
                self.capabilities = json.loads(self.binding.capabilities())
            except (ImportError, OSError) as exc:
                self.capabilities = {}
                self.backend_error = str(exc)
        else:
            self.capabilities = capabilities(self.binary)
        self.messages = queue.Queue()
        self.session_info = None
        self.original_pose_path = self.original_map_path = self.view_map_path = None
        self.selected = set()
        self.undo_stack = []
        self.closed = self.loading = self.running = False
        self.load_token = 0
        self.load_cancel = threading.Event()
        self.job_cancel = threading.Event()
        self.threads = []
        self.process = None
        self.iris_process = None
        self.iris_frame = None
        self.iris_last = None
        self.iris_last_render = 0.
        self.iris_scene_revision = 0
        self.viewer_backend = 'open3d'
        self.latest_result = self.last_run = None
        self.drag_start = None
        self.drag_mode = None
        self.fields = {}
        self.run_controls = []
        self.loop_log = LoopLog()
        self.log_dirty = True
        self.default_output = Path(output_root or ROOT / 'test_results/rpgo_gui_runs')
        args = SimpleNamespace(pcd=Path('Offline RPGO'), alpha=1., point_size=1., pose_radius=.5,
                               label_step=1, frame='map', color_by='intensity', screenshot=None,
                               lod=lod, lod_max_points=lod_max_points, lod_idle_ms=lod_idle_ms)
        super().__init__(o3d.geometry.PointCloud(), {'height': np.empty(0)}, args, None, set_cloud_colors)
        self.window.title = 'Offline RPGO | Session correction'
        self.scene.scene.set_background([.025, .028, .032, 1])
        self.window.add_child(self.scroll)
        self.window.add_child(self.log_panel)
        self.window.add_child(self.log_rows)
        self.window.add_child(self.header)
        self.window.add_child(self.camera_toolbar)
        self.scene.set_on_mouse(self.on_mouse)
        self.selected_material = rendering.MaterialRecord()
        self.selected_material.shader = 'defaultUnlit'
        self.selected_material.base_color = [1., .25, .02, 1.]
        # Screen-space borders stay visible independently of scene depth and
        # do not upload/re-render the full point cloud on each drag event.
        self.rectangle_widgets = []
        for _ in range(4):
            border = gui.ImageWidget()
            border.background_color = gui.Color(0, 0, 0, 0)
            border.set_on_mouse(self.on_mouse)
            border.visible = False
            self.window.add_child(border)
            self.rectangle_widgets.append(border)
        self.set_viewer(viewer)
        self.update_run_controls()
        self.apply_language()
        if session:
            self.load_session(session)

    def make_panel(self):
        em = self.window.theme.font_size
        panel = gui.Vert(.3*em, gui.Margins(em*.5, em*.5, em*.5, em*.5))
        panel.background_color = gui.Color(.118, .118, .118, .98)
        language_row = gui.Horiz(.3*em)
        language_row.add_child(gui.Label('语言 / Language'))
        self.language_choice = gui.Combobox()
        self.language_choice.add_item('中文'); self.language_choice.add_item('English')
        self.language_choice.selected_index = 0 if self.translator.language == 'zh' else 1
        self.language_choice.set_on_selection_changed(lambda _, index: self.set_language('zh' if index == 0 else 'en'))
        language_row.add_child(self.language_choice)
        panel.add_child(language_row)
        backend_row = gui.Horiz(.3*em)
        backend_row.add_child(gui.Label('Renderer'))
        self.viewer_choice = gui.Combobox()
        self.viewer_choice.add_item('Open3D')
        self.viewer_choice.add_item('Iridescence')
        self.viewer_choice.set_on_selection_changed(
            lambda _, index: self.set_viewer(('open3d', 'iridescence')[index]))
        backend_row.add_child(self.viewer_choice)
        panel.add_child(backend_row)
        self.settings_toggle = gui.Button('Hide settings [-]')
        self.settings_toggle.set_on_clicked(self.toggle_settings)
        panel.add_child(self.settings_toggle)
        self.settings_body = gui.Vert(.3*em)
        row = gui.Horiz(.2*em)
        self.session_edit = gui.TextEdit()
        self.session_edit.placeholder_text = 'Session directory'
        row.add_child(self.session_edit)
        load = gui.Button('Load')
        load.set_on_clicked(lambda: self.load_session(self.session_edit.text_value))
        browse = gui.Button('Browse')
        browse.set_on_clicked(self.choose_session)
        row.add_child(load); row.add_child(browse)
        self.settings_body.add_child(row)
        self.run_controls.extend([load, browse, self.session_edit])
        self.header = gui.Horiz(em, gui.Margins(10, 5, 10, 5))
        self.header.background_color = panel.background_color
        self.header.add_child(gui.Label('Offline RPGO'))
        self.session_badge = gui.Label('No Session')
        self.header.add_child(self.session_badge)
        self.selection_label = gui.Label('Selected: 0 query poses')
        self.header.add_child(self.selection_label)
        self.header.add_stretch()
        self.frame_progress = gui.Label('')
        self.header.add_child(self.frame_progress)
        self.camera_toolbar = gui.Horiz(4, gui.Margins(4, 4, 4, 4))
        self.camera_toolbar.background_color = panel.background_color
        for title, view in [('Top view', 'top'), ('Orbit view', 'orbit'), ('Reset view', 'reset')]:
            button = gui.Button(title)
            button.set_on_clicked(lambda view=view: self.camera_view(view))
            self.camera_toolbar.add_child(button)
        self.mode = gui.Combobox()
        for name in ['Navigate', 'Box Add', 'Box Remove', 'Box Replace']:
            self.mode.add_item(name)
        self.settings_body.add_child(self.mode)
        self.settings_body.add_child(gui.Label('Drag left to box-select; Shift+drag adds.'))
        row = gui.Horiz(.2*em)
        self.run_button = gui.Button('Run selected')
        self.run_button.set_on_clicked(self.start_run)
        self.cancel_button = gui.Button('Cancel')
        self.cancel_button.set_on_clicked(self.cancel_work)
        row.add_child(self.run_button); row.add_child(self.cancel_button)
        self.open_button = gui.Button('Result folder')
        self.open_button.set_on_clicked(self.open_result)
        row.add_child(self.open_button)
        self.settings_body.add_child(row)
        self.progress_label = gui.Label('')
        self.settings_body.add_child(self.progress_label)
        self.progress = gui.ProgressBar()
        self.progress.value = 0
        self.settings_body.add_child(self.progress)
        self.command_button = gui.Button('Reproduction command')
        self.command_button.set_on_clicked(self.show_command)
        self.settings_body.add_child(self.command_button)
        self.status_label = gui.Label('Choose a Session to begin.')
        self.settings_body.add_child(self.status_label)
        panel.add_child(self.settings_body)
        self.scroll = gui.ScrollableVert(.3*em, gui.Margins(em*.5, em*.5, em*.5, em*.5))
        self.scroll.background_color = panel.background_color
        section = self.section('Selection', True)
        section.add_child(gui.Label('Selected IDs are queries. History stays global.'))
        section.add_child(gui.Label('Orange spheres = selected. Top [T] helps.'))
        row = gui.Horiz(.2*em)
        for label, callback in [('Clear', lambda: self.change_selection(set(), 'Replace')),
                                ('Undo', self.undo_selection), ('All', self.select_all)]:
            button = gui.Button(label); button.set_on_clicked(callback); row.add_child(button)
            self.run_controls.append(button)
        section.add_child(row)
        grid = gui.VGrid(2, .2*em)
        self.id_begin = gui.NumberEdit(gui.NumberEdit.INT)
        self.id_end = gui.NumberEdit(gui.NumberEdit.INT)
        for label, edit in [('From ID', self.id_begin), ('To ID', self.id_end)]:
            edit.set_limits(0, 0); grid.add_child(gui.Label(label)); grid.add_child(edit)
            self.run_controls.append(edit)
        section.add_child(grid)
        self.filter_ids = self.add_checkbox(section, 'Box selection only within ID range')
        add = gui.Button('Add ID range')
        add.set_on_clicked(self.add_range)
        section.add_child(add); self.run_controls.append(add)
        self.id_preview = gui.Label('IDs: none')
        section.add_child(self.id_preview)
        sections = {}
        for section_name, group, key, title, kind, low, high in PARAMETERS:
            if section_name not in sections:
                sections[section_name] = self.section(section_name, section_name == 'Registration')
                sections[section_name].add_child(gui.VGrid(2, .2*em))
            grid = sections[section_name].get_children()[0]
            value = self.profiles[group].get(key)
            if value is None:
                defaults = {'coarse_registration_method': 'none', 'coarse_min_inlier_ratio': .05,
                            'enable_pcm': self.profiles['backend'].get('graph_solver', 'kimera_pcm') == 'kimera_pcm',
                            'kiss_matcher_voxel_size_m': .5,
                            'kiss_matcher_max_correspondences': 1000}
                value = defaults.get(key, low if kind in ('int', 'float') else False)
            widget = self.parameter_widget(group, key, kind, value, low, high)
            grid.add_child(gui.Label(title)); grid.add_child(widget)
            self.fields[(group, key)] = (widget, kind)
            self.run_controls.append(widget)
        self.fields[('registration', 'coarse_registration_method')][0].set_on_selection_changed(
            lambda *_: self.update_coarse_controls())
        self.fields[('backend', 'enable_pcm')][0].set_on_checked(lambda _: self.update_pcm_controls())
        io = self.section('Input / output', False)
        io.add_child(gui.Label('Sensor-to-body adapter YAML:'))
        self.adapter_edit = gui.TextEdit()
        self.adapter_edit.text_value = str(self.config_root / 'adapter/se3_lio_nclt.yaml')
        io.add_child(self.adapter_edit)
        button = gui.Button('Choose adapter YAML')
        button.set_on_clicked(lambda: self.file_dialog(False, 'Choose adapter', self.adapter_edit.text_value,
                                                      lambda p: setattr(self.adapter_edit, 'text_value', p)))
        io.add_child(button)
        self.run_controls.extend([self.adapter_edit, button])
        io.add_child(gui.Label('Output root (per-round logs):'))
        self.output_edit = gui.TextEdit(); self.output_edit.text_value = str(self.default_output)
        io.add_child(self.output_edit)
        button = gui.Button('Choose output root')
        button.set_on_clicked(lambda: self.file_dialog(True, 'Choose output root', self.output_edit.text_value,
                                                      lambda p: setattr(self.output_edit, 'text_value', p)))
        io.add_child(button); self.run_controls.extend([button, self.output_edit])
        self.load_cloud = self.add_checkbox(io, 'Show point cloud'); self.load_cloud.checked = True
        self.load_cloud.set_on_checked(lambda _: self.load_view(('Original', 'Corrected')[self.view_mode.selected_index]))
        self.run_controls.append(self.load_cloud)
        self.full_map = self.add_checkbox(io, 'Load full map for comparison')
        self.full_map.checked = False
        self.full_map.set_on_checked(lambda _: self.load_view(('Original', 'Corrected')[self.view_mode.selected_index]))
        self.run_controls.append(self.full_map)
        self.save_map = self.add_checkbox(io, 'Export full corrected map'); self.save_map.checked = False
        self.run_controls.append(self.save_map)
        self.auto_result = self.add_checkbox(io, 'Show corrected result when complete'); self.auto_result.checked = True
        row = gui.Horiz(.3*em); row.add_child(gui.Label('Export voxel (m; 0 = all)'))
        self.map_voxel = gui.NumberEdit(gui.NumberEdit.DOUBLE)
        self.map_voxel.set_limits(0, 10); self.map_voxel.double_value = .2
        row.add_child(self.map_voxel); io.add_child(row); self.run_controls.append(self.map_voxel)
        display = self.section('View / comparison', False)
        self.view_mode = gui.Combobox()
        self.view_mode.add_item('Original'); self.view_mode.add_item('Corrected')
        self.view_mode.set_on_selection_changed(lambda _, index: self.load_view(('Original', 'Corrected')[index]))
        display.add_child(self.view_mode)
        display.add_child(self.make_display_panel())
        self.selected_labels = self.add_checkbox(display, 'Label selected poses only')
        self.selected_labels.set_on_checked(lambda _: self.refresh_labels())
        self.log_panel = gui.Vert(.3*em, gui.Margins(em*.5, em*.5, em*.5, em*.5))
        self.log_panel.background_color = panel.background_color
        self.log_panel.add_child(gui.Label('Diagnostics'))
        cards = gui.Horiz(.6*em)
        self.kpis = []
        for title in ('New loops', 'Active loops', 'Rejected candidates'):
            card = gui.Vert(3, gui.Margins(6, 5, 6, 5))
            card.background_color = gui.Color(.17, .17, .17, 1)
            value = gui.Label('—')
            value.font_id = rpgo_gui_i18n.KPI_FONT_ID
            card.add_child(value)
            card.add_child(gui.Label(title))
            cards.add_child(card)
            self.kpis.append(value)
        self.log_panel.add_child(cards)
        self.diagnostics_label = gui.Label('')
        self.log_panel.add_child(self.diagnostics_label)
        self.log_toggle = gui.Button('Show details [+]')
        self.log_toggle.set_on_clicked(self.toggle_log)
        self.log_panel.add_child(self.log_toggle)
        self.log_rows = gui.ScrollableVert(.45*em, gui.Margins(8, 6, 8, 6))
        self.log_rows.background_color = panel.background_color
        self.log_rows.visible = False
        self.details_label = gui.Label('')
        self.log_rows.add_child(self.details_label)
        self.log_labels = []
        for _ in range(50):
            label = gui.Label('')
            label.visible = False
            self.log_rows.add_child(label)
            self.log_labels.append(label)
        return panel

    def section(self, title, opened):
        section = gui.CollapsableVert(title, .2*self.window.theme.font_size,
                                     gui.Margins(4, 4, 4, 4))
        section.set_is_open(opened)
        self.scroll.add_child(section)
        return section

    def add_checkbox(self, panel, title):
        # Open3D checkbox captions cannot be changed after construction.
        row = gui.Horiz(.2*self.window.theme.font_size)
        checkbox = gui.Checkbox('')
        row.add_child(checkbox); row.add_child(gui.Label(title))
        panel.add_child(row)
        return checkbox

    def set_language(self, language):
        self.translator.language = language
        self.log_dirty = True
        self.apply_language()
        self.redraw()

    def apply_language(self):
        source_status = self.translator.bindings.get(self.status_label, ('', ''))
        status = source_status[0] if self.status_label.text == source_status[1] else self.status_label.text
        self.status_label.text_color = gui.Color(*STATUS_COLORS['error' if status.startswith('Error: ') else 'info'])
        if self.running:
            badge = 'Checking Session'
        elif self.latest_result is not None:
            badge = 'Correction complete'
        elif self.session_info is not None:
            badge = f'Session loaded · {len(self.poses.positions):,} frames' if self.poses is not None else 'Session loaded'
        else:
            badge = 'No Session'
        if self.translator.bindings.get(self.session_badge, (None,))[0] != badge:
            self.session_badge.text = badge
        self.session_badge.text_color = gui.Color(*STATUS_COLORS['success' if self.latest_result and not self.running else 'info'])
        changed = self.translator.apply([self.panel, self.scroll, self.log_panel, self.header, self.camera_toolbar],
                                        skip=(*self.kpis, self.diagnostics_label))
        if self.log_dirty:
            self.render_log()
            changed = True
        for combo, names in [(self.mode, ('Navigate', 'Box Add', 'Box Remove', 'Box Replace')),
                             (self.view_mode, ('Original', 'Corrected'))]:
            selected = combo.selected_index
            for index, name in enumerate(names):
                value = self.translator.text(name)
                if combo.get_item(index) != value:
                    combo.change_item(index, value); changed = True
            combo.selected_index = selected
        self.session_edit.placeholder_text = self.translator.text('Session directory')
        if changed:
            self.window.set_needs_layout()
            self.window.post_redraw()
        return changed

    def toggle_log(self):
        self.log_rows.visible = not self.log_rows.visible
        self.log_toggle.text = 'Hide details [-]' if self.log_rows.visible else 'Show details [+]'
        self.window.set_needs_layout()
        self.redraw()

    def render_log(self):
        language = self.translator.language
        self.diagnostics_label.text = wrap_log(self.loop_log.brief_summary(language), width=40)
        self.details_label.text = wrap_log(self.loop_log.query_summary(language), width=42)
        values = (self.loop_log.final_new, self.loop_log.final_total, self.loop_log.rejected)
        for widget, value, status in zip(self.kpis, values, ('success', 'success', 'warning')):
            widget.text = f'{value:,}' if value is not None else '—'
            widget.text_color = gui.Color(*STATUS_COLORS[status])
        entries = list(reversed(self.loop_log.entries))
        for index, label in enumerate(self.log_labels):
            label.visible = index < len(entries)
            if label.visible:
                entry = entries[index]
                label.text = wrap_log(entry.text(language), width=42)
                label.tooltip = entry.raw
                label.text_color = gui.Color(*STATUS_COLORS[entry.severity])
        self.log_dirty = False

    def camera_view(self, view):
        if view == 'reset':
            self.reset_view()
        else:
            center = self.poses.positions[self.focus_id] if self.focus_id is not None else self.bounds.get_center()
            camera = self.scene.scene.camera
            eye = np.linalg.inv(camera.get_view_matrix())[:3, 3]
            distance = max(float(np.linalg.norm(eye - center)), 1.0)
            direction, up = ([0., 0., 1.], [0., 1., 0.]) if view == 'top' else ([0., -.6, .8], [0., 0., 1.])
            self.scene.look_at(center, center + distance*np.asarray(direction), up)
        self.refresh_labels()

    def show_command(self):
        job = json.loads((self.last_run / 'job.json').read_text())
        command = job['command']
        command[0] = 'rpgo_session_recheck'
        command[command.index('--output') + 1] = str(self.last_run / 'reproduced')
        command = [arg for arg in command if arg != '--incremental-output']
        dialog = gui.Dialog(self.translator.text('Reproduction command'))
        body = gui.Vert(8, gui.Margins(12, 12, 12, 12))
        body.add_child(gui.Label(self.translator.text('Select the command and copy with Ctrl+C.')))
        edit = gui.TextEdit()
        edit.text_value = shlex.join(['ros2', 'run', 'rpgo', *command])
        body.add_child(edit)
        close = gui.Button(self.translator.text('Close'))
        close.set_on_clicked(self.window.close_dialog)
        body.add_child(close)
        dialog.add_child(body)
        self.window.show_dialog(dialog)

    def parameter_widget(self, group, key, kind, value, low, high):
        if kind == 'bool':
            widget = gui.Checkbox('')
            widget.checked = bool(value)
        elif kind == 'choice':
            widget = gui.Combobox()
            choices = list(low)
            if key == 'coarse_registration_method':
                choices = [method for method in choices if method == 'none' or self.capabilities.get(method)]
            for choice in choices:
                widget.add_item(choice)
            widget.selected_text = str(value) if value in choices else choices[0]
        else:
            widget = gui.NumberEdit(gui.NumberEdit.INT if kind == 'int' else gui.NumberEdit.DOUBLE)
            widget.set_limits(low, high)
            if kind == 'int':
                widget.int_value = int(value)
            else:
                widget.decimal_precision = 6
                widget.double_value = float(value)
        widget.tooltip = key
        return widget

    def layout(self, context):
        rect = self.window.content_rect
        self.scene.frame = rect
        em = self.window.theme.font_size
        self.header.frame = gui.Rect(rect.x+10, rect.y+8, max(1, rect.width-20), int(em*2))
        top = self.header.frame.get_bottom()+8
        width = min(int((25 if self.settings_visible else 13)*em), max(220, rect.width//3))
        height = self.panel.calc_preferred_size(context, gui.Widget.Constraints()).height
        self.panel.frame = gui.Rect(rect.x+10, top, width, height)
        self.scroll.frame = gui.Rect(rect.x+10, top+height, width, max(30, rect.get_bottom()-top-height-10))
        log_width = min(int(27*em), max(220, rect.width//3))
        log_top = self.log_panel.calc_preferred_size(context, gui.Widget.Constraints()).height
        log_x = rect.get_right()-log_width-10
        self.log_panel.frame = gui.Rect(log_x, top, log_width, log_top)
        self.log_rows.frame = gui.Rect(log_x, top+log_top+4, log_width,
                                       max(30, int(rect.height*.65)-log_top))
        toolbar_width = min(int(22*em), max(110, log_x - self.panel.frame.get_right()-16))
        center = (self.panel.frame.get_right()+log_x)//2
        self.camera_toolbar.frame = gui.Rect(center-toolbar_width//2, rect.get_bottom()-int(2.6*em),
                                            toolbar_width, int(2*em))
        if not self.camera_ready:
            self.reset_view(); self.camera_ready = True; self.refresh_labels()

    def toggle_settings(self):
        super().toggle_settings()
        self.scroll.visible = self.settings_visible

    def file_dialog(self, directory, title, path, callback):
        dialog = gui.FileDialog(gui.FileDialog.OPEN_DIR if directory else gui.FileDialog.OPEN, self.translator.text(title), self.window.theme)
        p = Path(path).expanduser()
        dialog.set_path(str(p if p.is_dir() else p.parent))
        if not directory:
            dialog.add_filter('.yaml .yml', self.translator.text('YAML files'))
        dialog.set_on_cancel(self.window.close_dialog)
        def done(value):
            self.window.close_dialog(); callback(value)
        dialog.set_on_done(done)
        self.window.show_dialog(dialog)

    def choose_session(self):
        self.file_dialog(True, 'Choose Session directory',
                         self.session_edit.text_value or str(ROOT / 'maps'), self.load_session)

    def error(self, text):
        self.status_label.text = ('Error: ' + str(text))[:140]
        self.status_label.text_color = gui.Color(*STATUS_COLORS['error'])
        dialog = gui.Dialog(self.translator.text('Offline RPGO'))
        body = gui.Vert(8, gui.Margins(12, 12, 12, 12))
        for line in str(text).splitlines()[:12]:
            body.add_child(gui.Label(self.translator.text(line[:100])))
        ok = gui.Button(self.translator.text('OK')); ok.set_on_clicked(self.window.close_dialog)
        body.add_child(ok); dialog.add_child(body); self.window.show_dialog(dialog)
        self.redraw()

    def launch_thread(self, target):
        thread = threading.Thread(target=target, daemon=True)
        self.threads.append(thread); thread.start()

    def load_session(self, path):
        if self.running:
            return
        self.clear_rectangle()
        self.load_cancel.set(); self.load_cancel = threading.Event()
        self.load_token += 1; token = self.load_token; cancel = self.load_cancel
        show_cloud = self.load_cloud.checked
        full_map = self.full_map.checked
        color = self.args.color_by
        self.loading = True; self.progress.value = 0
        self.status_label.text = 'Loading Session and point cloud...'
        self.update_run_controls()
        def work():
            try:
                info = inspect_session(path)
                preview = SessionPreview(info.path)
                view = self.read_view_data(info, info.poses, info.map_path, show_cloud,
                                           None if full_map else preview, color, cancel, token)
                if view is not None and not cancel.is_set():
                    self.messages.put(('session', token, info, preview, view))
            except Exception as exc:
                self.messages.put(('load_error', token, str(exc)))
        self.launch_thread(work)

    def read_view_data(self, info, poses, map_path, show_cloud, preview, color, cancel, token):
        if not show_cloud:
            data = o3d.geometry.PointCloud(), {'height': np.empty(0)}, poses
            return data, None
        preview_data = None
        if preview is not None:
            preview_data = preview.build(poses, cancel.is_set, lambda count, total:
                self.messages.put(('load_status', token, f'Building comparison preview: {count}/{total}')))
            if preview_data is None or cancel.is_set():
                return None
            cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(preview_data[:, :3]))
            channels = {'height': preview_data[:, 2], 'intensity': preview_data[:, 3]}
        else:
            data = load_session_cloud(
                info.path, poses, map_path, cancel.is_set,
                lambda count, total: self.messages.put(('load_status', token, f'Building full map: {count}/{total}')),
            )
            if data is None or cancel.is_set():
                return None
            cloud, channels = data
        set_cloud_colors(cloud, channels, color if color in channels else 'height')
        return (cloud, channels, poses), preview_data

    def load_view(self, name):
        if self.running or self.session_info is None:
            return
        if name == 'Corrected' and self.latest_result is None:
            return
        self.clear_rectangle()
        self.load_cancel.set(); self.load_cancel = threading.Event()
        self.load_token += 1; token = self.load_token; cancel = self.load_cancel
        info = self.session_info
        result = self.latest_result if name == 'Corrected' else None
        pose_path = result / 'optimized_poses.txt' if result else self.original_pose_path
        map_path = result / 'optimized_map.pcd' if result else self.original_map_path
        show_cloud = self.load_cloud.checked
        preview = None if self.full_map.checked else self.preview
        cached_poses = self.corrected_poses
        color = self.args.color_by
        self.loading = True; self.update_run_controls(); self.status_label.text = 'Loading ' + name + '...'
        def work():
            try:
                poses = (cached_poses if cached_poses is not None else read_pose_matrices(pose_path)) if result else info.poses
                if len(poses) != len(info.poses):
                    raise ValueError('Result pose count differs from the source Session.')
                view = self.read_view_data(info, poses, map_path, show_cloud, preview, color, cancel, token)
                if view is not None and not cancel.is_set():
                    data, preview_data = view
                    self.messages.put(('view', token, data, name, pose_path, map_path, preview_data))
            except Exception as exc:
                self.messages.put(('load_error', token, str(exc)))
        self.launch_thread(work)

    def update_run_controls(self):
        busy = self.running or self.loading
        for widget in self.run_controls:
            widget.enabled = not busy
        self.update_pcm_controls()
        self.run_button.enabled = not busy and bool(self.selected) and bool(self.capabilities)
        self.cancel_button.enabled = busy
        self.open_button.enabled = self.latest_result is not None or self.last_run is not None
        self.command_button.enabled = self.last_run is not None and not self.running
        self.mode.enabled = not busy and self.session_info is not None
        self.view_mode.enabled = not busy and self.latest_result is not None
        self.update_coarse_controls()
        if not self.capabilities and not busy:
            self.status_label.text = self.backend_error
        self.redraw()

    def update_coarse_controls(self):
        selector = self.fields[('registration', 'coarse_registration_method')][0]
        selector.enabled = not (self.running or self.loading) and selector.number_of_items > 1
        method = selector.selected_text
        active = {'KISS-Matcher': method == 'kiss_matcher',
                  'Coarse quality': method != 'none'}
        for section, group, key, *_ in PARAMETERS:
            if section in active:
                self.fields[(group, key)][0].enabled = selector.enabled and active[section]

    def change_selection(self, picked, mode):
        if self.running or self.loading or self.poses is None:
            return
        new = apply_selection(self.selected, picked, mode, len(self.poses.matrices))
        if new != self.selected:
            self.undo_stack.append(set(self.selected)); self.undo_stack = self.undo_stack[-20:]
            self.selected = new
        self.draw_selection(); self.update_run_controls()

    def draw_selection(self):
        if self.scene.scene.has_geometry('selected_poses'):
            self.scene.scene.remove_geometry('selected_poses')
        if self.poses and self.selected:
            ids = np.array(sorted(self.selected), dtype=int)
            self.scene.scene.add_geometry('selected_poses', pose_spheres(self.poses.positions[ids], self.radius*1.17), self.selected_material, False)
            self.scene.scene.show_geometry('selected_poses', self.pose_toggle.checked)
        if self.viewer_backend == 'open3d':
            renderer = self.scene.scene
            if renderer.has_geometry('selected_loops'):
                renderer.remove_geometry('selected_loops')
            if self.poses is not None and self.selected:
                graph = self.poses.path.parent / 'posegraph.g2o'
                version = (graph, graph.stat().st_mtime_ns if graph.is_file() else None, len(self.poses.positions))
                if self.loop_edges is None or self.loop_edges[0] != version:
                    edges = read_loop_edges(graph, len(self.poses.positions)) if version[1] is not None else np.empty((0, 2), dtype=int)
                    self.loop_edges = (version, edges)
                edges = self.loop_edges[1]
                if len(edges):
                    chosen = edges[np.isin(edges, list(self.selected)).any(axis=1)]
                    if len(chosen):
                        lines = o3d.geometry.LineSet(o3d.utility.Vector3dVector(self.poses.positions),
                                                    o3d.utility.Vector2iVector(chosen))
                        lines.paint_uniform_color([1., .30, .08])
                        material = rendering.MaterialRecord()
                        material.shader, material.line_width = 'unlitLine', 4.
                        renderer.add_geometry('selected_loops', lines, material, False)
                        renderer.show_geometry('selected_loops', self.pose_toggle.checked)
        self.selection_label.text = f'Selected: {len(self.selected):,} query poses'
        ids = sorted(self.selected)
        self.id_preview.text = 'IDs: ' + (', '.join(map(str, ids[:10])) + (' ...' if len(ids)>10 else '') if ids else 'none')
        self.refresh_labels()
        self.redraw()

    def label_candidates(self):
        if hasattr(self, 'selected_labels') and self.selected_labels.checked:
            return np.array(sorted(self.selected), dtype=int)
        return None

    def set_viewer(self, backend):
        if backend == self.viewer_backend:
            return
        if backend == 'iridescence':
            if find_spec('pyridescence') is None:
                self.viewer_choice.selected_index = 0
                self.error('Iridescence requires pyridescence.')
                return
            from .map_viewer_iridescence import render_rpgo_view
            context = mp.get_context('spawn')
            requests, frames = context.Queue(maxsize=1), context.Queue(maxsize=1)
            requests.cancel_join_thread()
            closing = context.Event()
            process = context.Process(target=render_rpgo_view, args=(requests, frames, closing), daemon=True)
            try:
                process.start()
            except (OSError, RuntimeError) as exc:
                requests.close()
                frames.close()
                self.viewer_choice.selected_index = 0
                self.error(str(exc))
                return
            self.iris_process = process, requests, frames, closing
        else:
            self.stop_iridescence()
        self.viewer_backend = backend
        self.viewer_choice.selected_index = int(backend == 'iridescence')
        self.scene.scene.set_background([0, 0, 0, 1])
        self.window.title = 'Offline RPGO | ' + self.viewer_choice.selected_text
        self.update_viewer_geometry()
        self.redraw()

    def update_viewer_geometry(self):
        visible = self.viewer_backend == 'open3d'
        choices = {
            'map': (visible and self.cloud_toggle.checked and self.alpha > 0 and not self.lod_active),
            'map_lod': (visible and self.cloud_toggle.checked and self.alpha > 0 and self.lod_active),
            'path': visible and self.path_toggle.checked,
            'poses': visible and self.pose_toggle.checked,
            'selected_poses': visible and self.pose_toggle.checked,
            'selected_loops': visible and self.pose_toggle.checked,
        }
        scene = self.scene.scene
        for name, show in choices.items():
            if scene.has_geometry(name) and scene.geometry_is_visible(name) != show:
                scene.show_geometry(name, show)

    def poll_iridescence(self):
        process, requests, frames, _ = self.iris_process
        if not process.is_alive():
            self.set_viewer('open3d')
            self.error('Iridescence renderer stopped. See the terminal for details.')
            return False
        self.update_viewer_geometry()
        if self.poses is None or not self.camera_ready:
            return False

        session = self.session_info.path
        pose_path = self.poses.path
        scene = (self.iris_scene_revision, session, pose_path, self.view_map_path,
                 not self.cloud.is_empty(), self.preview_data is not None)
        draw = False
        try:
            scene_id, matrix, image = frames.get_nowait()
        except queue.Empty:
            pass
        else:
            if scene_id == self.iris_scene_revision:
                self.iris_frame = matrix
                self.scene.scene.set_background([0, 0, 0, 1], o3d.geometry.Image(image))
                self.scene.force_redraw()
                draw = True
        width, height = self.scene.frame.width, self.scene.frame.height
        now = time.monotonic()
        if min(width, height) < 2 or now - self.iris_last_render < .04:
            return draw
        camera = self.scene.scene.camera
        view, projection = camera.get_view_matrix(), camera.get_projection_matrix()
        scale = min(1., 1600 / width, 1000 / height)
        size = (max(2, round(width * scale)), max(2, round(height * scale)))
        style = (self.args.color_by, float(self.point_size) * scale, self.radius, self.alpha,
                 self.cloud_toggle.checked, self.pose_toggle.checked, self.path_toggle.checked,
                 tuple(sorted(self.selected)))
        signature = scene, style, size, view.tobytes(), projection.tobytes()
        if signature != self.iris_last:
            try:
                new_scene = self.iris_last is None or scene != self.iris_last[0]
                payload = self.preview_data if new_scene else None
                requests.put_nowait((scene, style, size, view, projection, payload))
            except queue.Full:
                pass
            else:
                self.iris_last = signature
                self.iris_last_render = now
        return draw

    def stop_iridescence(self):
        if self.iris_process is None:
            return
        process, requests, frames, closing = self.iris_process
        closing.set()
        process.join(timeout=.25)
        if process.is_alive():
            process.terminate()
            process.join(timeout=.5)
        requests.close()
        frames.close()
        self.iris_process = self.iris_frame = self.iris_last = None

    def undo_selection(self):
        if self.undo_stack and not (self.running or self.loading):
            self.selected = self.undo_stack.pop(); self.draw_selection(); self.update_run_controls()

    def select_all(self):
        if self.poses:
            self.change_selection(range(len(self.poses.matrices)), 'Replace')

    def add_range(self):
        if self.id_begin.int_value > self.id_end.int_value:
            self.error('From ID must not exceed To ID.'); return
        self.change_selection(range(self.id_begin.int_value, self.id_end.int_value+1), 'Add')

    def pick_rectangle(self, rectangle, mode):
        if self.poses is None:
            return
        if self.viewer_backend == 'iridescence':
            if self.iris_frame is None:
                return
            matrix = self.iris_frame
        else:
            camera = self.scene.scene.camera
            matrix = np.asarray(camera.get_projection_matrix()) @ np.asarray(camera.get_view_matrix())
        ids = projected_indices(self.poses.positions, matrix, self.scene.frame.width, self.scene.frame.height, rectangle)
        if self.filter_ids.checked:
            ids = ids[(ids >= self.id_begin.int_value) & (ids <= self.id_end.int_value)]
        self.change_selection(ids, mode)

    def draw_rectangle(self, end):
        x0, y0 = self.drag_start; x1, y1 = end
        left, right = sorted([int(x0), int(x1)]); top, bottom = sorted([int(y0), int(y1)])
        left, right = max(0, left), min(self.scene.frame.width, right)
        top, bottom = max(0, top), min(self.scene.frame.height, bottom)
        x, y = self.scene.frame.x, self.scene.frame.y
        frames = [(x+left,y+top,max(1,right-left),3),
                  (x+left,y+bottom-3,max(1,right-left),3),
                  (x+left,y+top,3,max(1,bottom-top)),
                  (x+right-3,y+top,3,max(1,bottom-top))]
        for widget, frame in zip(self.rectangle_widgets, frames):
            image = np.full((max(1, frame[3]), max(1, frame[2]), 3), [255, 204, 13], dtype=np.uint8)
            widget.update_image(o3d.geometry.Image(image))
            widget.frame = gui.Rect(*frame)
            widget.visible = right-left >= 1 and bottom-top >= 1
        self.pending_redraws = 2
        self.window.post_redraw()

    def clear_rectangle(self):
        self.drag_start = None
        for widget in self.rectangle_widgets:
            widget.visible = False
        self.window.post_redraw()

    def on_mouse(self, event):
        ignored, handled = gui.Widget.EventCallbackResult.IGNORED, gui.Widget.EventCallbackResult.CONSUMED
        if self.running or self.loading or self.poses is None:
            return ignored
        x, y = event.x-self.scene.frame.x, event.y-self.scene.frame.y
        if event.type == gui.MouseEvent.Type.BUTTON_DOWN and event.is_button_down(gui.MouseButton.LEFT):
            mode = ('Navigate', 'Box Add', 'Box Remove', 'Box Replace')[self.mode.selected_index]
            if event.is_modifier_down(gui.KeyModifier.SHIFT):
                mode = 'Box Remove' if event.is_modifier_down(gui.KeyModifier.CTRL) else 'Box Add'
            if mode != 'Navigate':
                self.drag_start = (x, y); self.drag_mode = mode.split()[-1]
                self.draw_rectangle((x,y)); return handled
        if self.drag_start is not None:
            if event.type == gui.MouseEvent.Type.DRAG:
                self.draw_rectangle((x,y)); return handled
            if event.type == gui.MouseEvent.Type.BUTTON_UP:
                start = self.drag_start
                self.clear_rectangle()
                self.pick_rectangle((*start, x, y), self.drag_mode)
                self.redraw(); return handled
            return handled
        return ignored

    def update_pcm_controls(self):
        enabled = self.fields[('backend', 'enable_pcm')][0].checked and not (self.running or self.loading)
        for key in ('pcm_lc_threshold', 'pcm_odom_threshold'):
            self.fields[('backend', key)][0].enabled = enabled

    def collect_profiles(self):
        profiles = copy.deepcopy(self.profiles)
        for (group, key), (widget, kind) in self.fields.items():
            if kind == 'choice': value = widget.selected_text
            elif kind == 'bool': value = widget.checked
            elif kind == 'int': value = int(widget.int_value)
            else: value = float(widget.double_value)
            profiles[group][key] = value
        profiles['backend']['graph_solver'] = 'kimera_pcm' if profiles['backend']['enable_pcm'] else 'isam2'
        profiles['adapter'] = yaml.safe_load(Path(self.adapter_edit.text_value).expanduser().read_text())['loop_backend_node']['ros__parameters']
        return profiles

    def set_job_progress(self, stage, percent=None):
        self.job_stage = stage
        if percent is not None:
            self.progress.value = percent / 100
        value = round(self.progress.value * 100)
        self.progress_label.text = f'{stage} · {value}%'

    def start_run(self):
        if self.running or self.loading:
            return
        try:
            if self.session_info is None or not self.capabilities:
                raise ValueError(self.backend_error)
            previous = self.latest_result
            source = self.session_info.path
            output_root = self.output_edit.text_value
            if previous is None:
                previous = (source if (source / 'summary.yaml').is_file() else
                            find_previous_result(source, output_root))
            run, command = prepare_job(self.session_info, self.selected, self.collect_profiles(),
                                       output_root, self.binary or "_rpgo_offline.OfflineSession.run",
                                       self.save_map.checked, self.map_voxel.double_value,
                                       previous_result=previous)
            result = previous or run / 'result'
            staged = Path(command[command.index('--output') + 1])
            if result == source and self.original_pose_path.parent == source:
                snapshot = run / 'original'
                snapshot.mkdir()
                for name in ('optimized_poses.txt', 'posegraph.g2o'):
                    shutil.copyfile(source / name, snapshot / name)
                self.original_pose_path = snapshot / 'optimized_poses.txt'
                self.original_map_path = self.view_map_path = None
                self.poses = PoseTrack(self.original_pose_path, self.poses.matrices)
                self.iris_scene_revision += 1
        except Exception as exc:
            self.error(str(exc)); return
        self.last_run = run; self.job_cancel = threading.Event(); cancel = self.job_cancel
        self.running = True
        self.set_job_progress('Preparing graph', 0)
        self.status_label.text = 'Restoring graph and checking selected queries...'
        self.job_query_count = len(self.selected)
        self.frame_progress.text = f'Checked 0 / {self.job_query_count} frames'
        self.loop_log = LoopLog()
        self.loop_log.append('Input Session: ' + command[command.index('--session') + 1])
        self.loop_log.append('Result directory: ' + str(result))
        self.log_dirty = True
        self.update_run_controls()
        resident = self.resident
        def work():
            process = None
            published = committed = False
            corrected_poses = None
            try:
                env = os.environ.copy(); env['OMP_NUM_THREADS'] = '2'
                with (lock_result(result) if previous is not None else nullcontext()):
                    returncode = -1
                    with (run/'backend.log').open('w') as log:
                        def on_log(line):
                            log.write(line + '\n')
                            log.flush()
                            self.messages.put(('log', line.strip()))

                        if not cancel.is_set() and resident is not None:
                            options = {key: command[command.index(key) + 1] for key in
                                       ('--session', '--output', '--config-root', '--query-ids', '--map-voxel')}
                            poses = resident.run(options, '--save-map' in command,
                                                 '--incremental-output' in command, on_log, cancel.is_set)
                            corrected_poses = np.broadcast_to(np.eye(4), (len(poses), 4, 4)).copy()
                            corrected_poses[:, :3, :] = poses
                            returncode = 0
                        elif not cancel.is_set():
                            process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                                       text=True, start_new_session=True, env=env)
                            self.process = process
                            if cancel.is_set() and process.poll() is None:
                                os.killpg(process.pid, signal.SIGINT)
                            for line in process.stdout:
                                on_log(line.rstrip('\n'))
                            returncode = process.wait()
                    cancelled = cancel.is_set()
                    if returncode == 0 and not cancelled:
                        publish_result(staged, result)
                        published = True
                        if resident is not None:
                            resident.commit(str(result))
                            committed = True
                done = ('job_done', run, result, returncode, cancelled, corrected_poses)
            except Exception as exc:
                done = (('job_done', run, result, -1, True, None) if cancel.is_set() and not published
                        else ('job_error', str(exc)))
            finally:
                if resident is not None and not committed:
                    resident.discard()
                if process and process.poll() is None:
                    os.killpg(process.pid, signal.SIGTERM); process.wait()
                self.process = None
                if (staged != result or not published) and staged.is_dir():
                    try:
                        shutil.rmtree(staged)
                    except OSError as exc:
                        self.messages.put(('log', f'Temporary output cleanup failed: {exc}'))
            self.messages.put(done)
        self.launch_thread(work)

    def cancel_work(self):
        if self.running:
            self.job_cancel.set(); process = self.process
            if process and process.poll() is None:
                try: os.killpg(process.pid, signal.SIGINT)
                except ProcessLookupError: pass
            self.status_label.text = 'Cancelling correction...'
        elif self.loading:
            self.load_cancel.set(); self.load_token += 1; self.loading = False
            self.status_label.text = 'Map loading cancelled.'; self.update_run_controls()
        self.redraw()

    def open_result(self):
        result = self.latest_result or self.last_run
        if result:
            subprocess.Popen(['xdg-open', str(result)], stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL)

    def on_tick(self):
        redraw = super().on_tick()
        if self.iris_process is not None:
            redraw = self.poll_iridescence() or redraw
        for _ in range(150):
            try: message = self.messages.get_nowait()
            except queue.Empty: break
            kind = message[0]; redraw = True
            if kind in ('session', 'view', 'load_error', 'load_status') and message[1] != self.load_token:
                continue
            if kind == 'session':
                _, _, info, self.preview, (data, self.preview_data) = message
                self.loading = False; self.session_info = info; self.latest_result = self.last_run = None
                self.resident = self.binding.OfflineSession() if self.binding else None
                self.corrected_poses = None
                self.original_pose_path = info.path / 'optimized_poses.txt'
                self.original_map_path = self.view_map_path = info.map_path
                self.selected.clear(); self.undo_stack.clear(); self.session_edit.text_value = str(info.path)
                self.frame_progress.text = ''
                self.progress_label.text = ''
                self.loop_log = LoopLog(); self.log_dirty = True
                self.fields[('descriptor','descriptor')][0].clear_items()
                for descriptor in info.descriptors: self.fields[('descriptor','descriptor')][0].add_item(descriptor)
                default = info.manifest.get('loop_descriptor', info.descriptors[0])
                self.fields[('descriptor','descriptor')][0].selected_text = default if default in info.descriptors else info.descriptors[0]
                self.id_begin.set_limits(0, len(info.poses)-1); self.id_end.set_limits(0, len(info.poses)-1)
                self.id_begin.int_value = 0; self.id_end.int_value = len(info.poses)-1
                cloud, channels, poses = data
                self.replace_data(cloud, channels, PoseTrack(self.original_pose_path, poses), reset=True)
                self.iris_frame = None
                self.iris_scene_revision += 1
                self.update_viewer_geometry()
                self.draw_selection(); self.view_mode.selected_index = 0
                self.status_label.text = f'Loaded {len(poses):,} poses, {len(cloud.points):,} points.'
                self.progress.value = 1; self.update_run_controls()
            elif kind == 'view':
                _, _, (cloud, channels, poses), _, path, self.view_map_path, self.preview_data = message
                self.loading = False
                self.replace_data(cloud, channels, PoseTrack(path, poses), reset=False)
                self.iris_frame = None
                self.iris_scene_revision += 1
                self.update_viewer_geometry()
                self.draw_selection(); self.status_label.text = message[3] + (' (preview)' if self.preview_data is not None else '') + f': {len(cloud.points):,} points'
                self.progress.value = 1; self.update_run_controls()
            elif kind == 'load_error':
                self.loading = False; self.update_run_controls(); self.error(message[2])
            elif kind == 'load_status': self.status_label.text = message[2]
            elif kind == 'log':
                line = message[1]
                progress = re.search(r'^Progress (\d+)/(\d+) query=(\d+)', line)
                if progress:
                    self.frame_progress.text = f'Checked {sum(self.loop_log.query_outcomes.values())} / {progress[2]} frames'
                    self.set_job_progress('1 / 2 Registration', max(5, round(self.progress.value * 100)))
                    self.status_label.text = f'Query {progress[3]} ({progress[1]}/{progress[2]})'
                    continue
                stage = {
                    'Stage registration': ('1 / 2 Registration', None),
                    'Stage optimization': ('2 / 2 Graph optimization', None),
                    'Stage finalizing': ('Finalizing graph result', 85),
                }.get(line)
                if stage:
                    self.set_job_progress(*stage)
                    continue
                self.loop_log.append(line); self.log_dirty = True
                if line.startswith('QueryStatus '):
                    checked = sum(self.loop_log.query_outcomes.values())
                    self.frame_progress.text = f'Checked {checked} / {self.job_query_count} frames'
                    self.progress.value = .05 + .80 * min(1, checked / self.job_query_count)
                    self.set_job_progress(self.job_stage)
                if line.startswith('Restored loops'):
                    self.status_label.text = line
                elif line.startswith('Exporting'):
                    self.status_label.text = 'Exporting full corrected map...'
                    self.set_job_progress('Exporting map', 90)
                elif line == 'Saving reusable Session':
                    self.status_label.text = 'Saving reusable Session...'
                    self.set_job_progress('Saving result', 97)
            elif kind == 'job_done':
                self.running = False; _, run, result, code, cancelled, poses = message
                self.update_run_controls()
                if cancelled:
                    self.status_label.text = 'Correction cancelled. Previous result retained.'
                    self.set_job_progress('Cancelled')
                elif code != 0:
                    self.set_job_progress('Failed')
                    self.error('Backend failed. See ' + str(run/'backend.log'))
                else:
                    if ((result/'recheck.incomplete').exists() or (result/'session.incomplete').exists()
                            or not (result/'summary.yaml').is_file()):
                        self.set_job_progress('Failed')
                        self.error('Backend did not finalize its result.'); continue
                    report = yaml.safe_load((result/'summary.yaml').read_text())
                    self.loop_log.finalize(report); self.log_dirty = True
                    count = report['query_count']
                    self.frame_progress.text = f'Checked {count} / {count} frames'
                    self.latest_result = result; self.corrected_poses = poses
                    self.set_job_progress('Complete', 100)
                    self.status_label.text = 'Correction completed.'
                    self.update_run_controls()
                    if self.auto_result.checked:
                        self.view_mode.selected_index = 1; self.load_view('Corrected')
            elif kind == 'job_error':
                self.running = False; self.update_run_controls(); self.set_job_progress('Failed'); self.error(message[1])
        localized = self.apply_language()
        return redraw or localized or self.loading or self.running

    def set_radius(self, value):
        super().set_radius(value)
        if hasattr(self, 'selected_material'): self.draw_selection()

    def show_geometry(self, name, visible):
        super().show_geometry(name, visible)
        if name == 'poses' and self.scene.scene.has_geometry('selected_poses'):
            super().show_geometry('selected_poses', visible)

    def on_key(self, event):
        if event.type == gui.KeyEvent.Type.DOWN:
            if event.key == gui.KeyName.B:
                self.mode.selected_index = 1; return gui.Widget.EventCallbackResult.HANDLED
            if event.key == gui.KeyName.ESCAPE:
                self.mode.selected_index = 0; self.clear_rectangle()
                self.redraw(); return gui.Widget.EventCallbackResult.HANDLED
        return super().on_key(event)

    def on_close(self):
        self.stop_iridescence()
        self.closed = True; self.load_cancel.set(); self.job_cancel.set()
        if self.process and self.process.poll() is None:
            try: os.killpg(self.process.pid, signal.SIGINT)
            except ProcessLookupError: pass
        return super().on_close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path)
    parser.add_argument('--viewer', choices=['open3d', 'iridescence'], default='open3d',
                        help='Initial 3D renderer; switch in the main window at any time')
    parser.add_argument('--config-root', type=Path, default=ROOT/'src/RPGO/config')
    parser.add_argument('--binary', type=Path, help='Use this CLI binary instead of the resident Python backend')
    parser.add_argument('--output-root', type=Path)
    parser.add_argument('--language', choices=['zh', 'en'], default='zh', help='Initial UI language (switchable in the window)')
    parser.add_argument('--lod', action='store_true', help='Interaction LOD; full cloud restored when idle')
    parser.add_argument('--lod-max-points', type=int, default=500_000)
    parser.add_argument('--lod-idle-ms', type=float, default=300.)
    args = parser.parse_args()
    if args.lod_max_points < 1 or not np.isfinite(args.lod_idle_ms) or args.lod_idle_ms <= 0:
        parser.error('LOD point budget and idle delay must be positive')
    desktop_environment()
    app = gui.Application.instance; app.initialize()
    configure_font(app)
    view = OfflineRPGOWindow(args.config_root, args.binary, args.session, args.output_root, args.language,
                             args.lod, args.lod_max_points, args.lod_idle_ms, args.viewer)
    print('Offline RPGO GUI ready. Box selection, exact query IDs, background correction.', flush=True)
    try:
        app.run()
    finally:
        view.stop_iridescence()
    for thread in view.threads:
        thread.join(timeout=2)


