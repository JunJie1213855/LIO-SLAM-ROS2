"""Shared Open3D window for viewing saved map layers."""

from dataclasses import dataclass

import numpy as np
import open3d as o3d
from open3d.visualization import gui, rendering

from pcd_io import pcd_points


@dataclass(frozen=True)
class DisplayLayer:
    name: str
    color: tuple
    geometries: tuple
    status: str
    visible: bool = True
    point_size: float = 3.0


def load_cloud(path, voxel):
    count = pcd_points(path)
    if count == 0:
        return None
    cloud = o3d.io.read_point_cloud(str(path), remove_nan_points=True, remove_infinite_points=True)
    if cloud.is_empty():
        raise ValueError(f'Cannot load finite points from {path} ({count} in PCD header)')
    return cloud.voxel_down_sample(voxel) if voxel > 0.0 else cloud


def show_layers(title, layers, details=(), updates=None):
    app = gui.Application.instance
    app.initialize()
    window = app.create_window(title, 1360, 850)
    font_size = window.theme.font_size
    scene = gui.SceneWidget()
    scene.scene = rendering.Open3DScene(window.renderer)
    scene.scene.set_background([0.0, 0.0, 0.0, 1.0])
    panel = gui.Vert(font_size, gui.Margins(font_size, font_size, font_size, font_size))
    panel.background_color = gui.Color(0.12, 0.14, 0.17)
    panel.add_child(gui.Label('Layers'))
    show_defaults = any(layer.visible and layer.geometries for layer in layers)
    controls = []

    def add_geometries(index, geometries, visible):
        layer = layers[index]
        for part, geometry in enumerate(geometries):
            key = f'{index}:{part}'
            material = rendering.MaterialRecord()
            if isinstance(geometry, o3d.geometry.LineSet):
                material.shader = 'unlitLine'
                material.line_width = 1.5 * window.scaling
            else:
                material.shader = 'defaultUnlit'
                material.point_size = layer.point_size * window.scaling
            geometry.paint_uniform_color(layer.color)
            scene.scene.add_geometry(key, geometry, material, False)
            scene.scene.show_geometry(key, visible)

    for index, layer in enumerate(layers):
        visible = layer.visible or not show_defaults
        add_geometries(index, layer.geometries, visible)

        row = gui.Horiz(font_size // 2)
        swatch = gui.Label('---')
        swatch.text_color = gui.Color(*layer.color)
        row.add_child(swatch)
        toggle = gui.Checkbox(f'{layer.name}  /  {layer.status}')
        toggle.enabled = bool(layer.geometries)
        toggle.checked = toggle.enabled and visible
        controls.append(toggle)

        def set_visible(checked, layer_index=index, count=len(layer.geometries)):
            for part in range(count):
                scene.scene.show_geometry(f'{layer_index}:{part}', checked)
            scene.force_redraw()

        toggle.set_on_checked(set_visible)
        row.add_child(toggle)
        panel.add_child(row)

    bounds = scene.scene.bounding_box
    center = bounds.get_center()
    half_extent = np.maximum(bounds.get_half_extent(), 0.1)
    bounds = o3d.geometry.AxisAlignedBoundingBox(center - half_extent, center + half_extent)
    reset = gui.Button('Reset view')
    reset.set_on_clicked(lambda: scene.setup_camera(60.0, bounds, center))
    panel.add_child(reset)
    for line in details:
        panel.add_child(gui.Label(line))
    if updates is not None:
        status = gui.Label('Starting solver')
        panel.add_child(status)

        def refresh():
            result = updates()
            if result is None:
                return False
            message, replacements = result
            for index, geometries in replacements.items():
                for part in range(len(layers[index].geometries)):
                    scene.scene.remove_geometry(f'{index}:{part}')
                add_geometries(index, geometries, controls[index].checked)
            status.text = message
            scene.force_redraw()
            return True

        window.set_on_tick_event(refresh)

    def layout(_context):
        rect = window.content_rect
        panel_width = min(19 * font_size, rect.width // 2)
        scene.frame = gui.Rect(rect.x, rect.y, rect.width - panel_width, rect.height)
        panel.frame = gui.Rect(scene.frame.get_right(), rect.y, panel_width, rect.height)

    window.add_child(scene)
    window.add_child(panel)
    window.set_on_layout(layout)
    scene.setup_camera(60.0, bounds, center)
    app.run()
