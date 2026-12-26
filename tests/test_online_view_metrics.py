"""Headless checks for the config-driven observation metric viewer, without ROS."""
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

script = Path(__file__).resolve().parents[1] / "tools" / "online_view_metrics.py"
spec = importlib.util.spec_from_file_location("online_view_metrics_viewer", script)
viewer = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = viewer
spec.loader.exec_module(viewer)


def config_data():
    return {
        "display": {
            "enabled": True,
            "title": "Test metrics",
            "figure_size": [8, 5],
            "share_x": True,
            "x_label": "time",
        },
        "time": {
            "axis": "header.stamp",
            "scan_id": "scan_id",
            "history": 4,
            "window_s": 0.0,
            "refresh_ms": 50,
        },
        "regions": [
            {
                "id": "counts",
                "enabled": True,
                "title": "Counts",
                "ylabel": "Count",
                "ylim": [0, None],
                "threshold": None,
            },
            {
                "id": "eigen",
                "enabled": True,
                "title": "Eigenvalues",
                "ylabel": "Minimum eigenvalue",
                "ylim": [0, None],
                "threshold": {
                    "value": 20.0,
                    "label": "Threshold",
                    "color": "tab:red",
                    "linestyle": ":",
                },
            },
        ],
        "metrics": [
            {
                "name": "count",
                "enabled": True,
                "region": "counts",
                "topic": "/metrics",
                "type": "pkg/msg/Test",
                "field": "count",
                "label": "Count",
                "color": "tab:blue",
            },
            {
                "name": "input",
                "enabled": True,
                "region": "counts",
                "topic": "/metrics",
                "type": "pkg/msg/Test",
                "field": "input",
                "label": "Input",
                "color": "tab:gray",
                "linestyle": "--",
            },
            {
                "name": "eigen",
                "enabled": True,
                "region": "eigen",
                "topic": "/metrics",
                "type": "pkg/msg/Test",
                "field": "eigen",
                "label": "Eigenvalue",
                "color": "tab:orange",
            },
        ],
    }


def message(scan, iteration, count, eigenvalue, stamp=100.0, input_points=1000):
    stamp_ns = round(stamp * 1e9)
    return SimpleNamespace(
        header=SimpleNamespace(
            stamp=SimpleNamespace(sec=stamp_ns // 1_000_000_000,
                                  nanosec=stamp_ns % 1_000_000_000)),
        scan_id=scan,
        iteration=iteration,
        observation_count=count,
        input_points=input_points,
        min_eigenvalue=eigenvalue,
    )


class ConfigTest(unittest.TestCase):
    def test_parses_regions_metrics_and_visibility(self):
        config = viewer.parse_metrics_config(config_data())
        self.assertTrue(config.display.enabled)
        self.assertEqual(config.time.history, 4)
        self.assertEqual(config.time.window_s, 0.0)
        self.assertEqual(config.time.refresh_ms, 50)
        self.assertEqual([region.id for region in config.regions], ["counts", "eigen"])
        self.assertEqual(config.regions[1].threshold.value, 20.0)
        self.assertEqual(config.metrics[0].topic, "/metrics")
        self.assertEqual(config.metrics[0].message_type, "pkg/msg/Test")
        self.assertEqual(config.metrics[2].field, "eigen")

    def test_enabled_filters_regions_and_metrics(self):
        data = config_data()
        data["metrics"][1]["enabled"] = False
        regions, metrics = viewer.active_configuration(viewer.parse_metrics_config(data))
        self.assertEqual([region.id for region in regions], ["counts", "eigen"])
        self.assertEqual([metric.name for metric in metrics], ["count", "eigen"])

        data = config_data()
        data["regions"][0]["enabled"] = False
        regions, metrics = viewer.active_configuration(viewer.parse_metrics_config(data))
        self.assertEqual([region.id for region in regions], ["eigen"])
        self.assertEqual([metric.name for metric in metrics], ["eigen"])

    def test_unknown_region_is_rejected(self):
        data = config_data()
        data["metrics"][0]["region"] = "missing"
        with self.assertRaises(viewer.ConfigError):
            viewer.parse_metrics_config(data)

    def test_default_config_loads_with_requested_metrics(self):
        config = viewer.load_metrics_config(viewer.DEFAULT_CONFIG)
        regions, metrics = viewer.active_configuration(config)
        self.assertTrue(config.display.enabled)
        self.assertTrue(regions)
        self.assertEqual(config.time.refresh_ms, 100)
        fields = {metric.field for metric in metrics}
        self.assertIn("observation_count", fields)
        self.assertIn("min_eigenvalue", fields)
        self.assertEqual({metric.topic for metric in metrics}, {"/lio/observation/count"})

    def test_topic_and_threshold_overrides(self):
        config = viewer.parse_metrics_config(config_data())
        args = SimpleNamespace(history=80, window=5.0, refresh_ms=250,
                               topic="/other", eigen_threshold=33.0)
        viewer.apply_overrides(config, args)
        self.assertEqual(config.time.history, 80)
        self.assertEqual(config.time.window_s, 5.0)
        self.assertEqual(config.time.refresh_ms, 250)
        self.assertEqual({metric.topic for metric in config.metrics}, {"/other"})
        self.assertEqual(config.regions[1].threshold.value, 33.0)


class MessageExtractionTest(unittest.TestCase):
    def test_nested_stamp_and_metric_fields(self):
        msg = message(3, 2, 42, float("nan"), stamp=10.25)
        self.assertEqual(viewer.timestamp_ns(msg, "header.stamp"), 10_250_000_000)
        self.assertEqual(viewer.optional_int(msg, "scan_id"), 3)
        values = viewer.metric_values(msg, [
            SimpleNamespace(name="count", field="observation_count"),
            SimpleNamespace(name="input", field="input_points"),
            SimpleNamespace(name="eigen", field="min_eigenvalue"),
        ])
        self.assertEqual(values["count"], 42.0)
        self.assertEqual(values["input"], 1000.0)
        self.assertTrue(math.isnan(values["eigen"]))


class MetricHistoryTest(unittest.TestCase):
    def test_sensor_time_keeps_repeated_stamps_and_values(self):
        history = viewer.MetricHistory(10)
        history.append(10_000_000_000, 1, {"a": 100.0, "e": 20.5})
        history.append(10_000_000_000, 1, {"a": 110.0, "e": 21.5})
        samples = history.snapshot(0.0)
        self.assertEqual([sample[3]["a"] for sample in samples], [100.0, 110.0])
        self.assertEqual([sample[3]["e"] for sample in samples], [20.5, 21.5])
        self.assertAlmostEqual(samples[0][0], 0.0)
        self.assertAlmostEqual(samples[1][0], 0.0)

    def test_scan_or_stamp_rollback_restarts_the_time_axis(self):
        history = viewer.MetricHistory(10)
        history.append(100_000_000_000, 5, {"a": 10.0})
        history.append(100_000_000_000, 1, {"a": 20.0})
        samples = history.snapshot(0.0)
        self.assertEqual(len(samples), 1)
        self.assertEqual(samples[0][3]["a"], 20.0)
        self.assertAlmostEqual(samples[0][0], 0.0)
        history.append(99_000_000_000, 2, {"a": 30.0})
        samples = history.snapshot(0.0)
        self.assertEqual(len(samples), 1)
        self.assertEqual(samples[0][3]["a"], 30.0)
        self.assertAlmostEqual(samples[0][0], 0.0)

    def test_sliding_window_uses_sensor_time(self):
        history = viewer.MetricHistory(10)
        history.append(10_000_000_000, 1, {"a": 10.0})
        history.append(10_900_000_000, 2, {"a": 20.0})
        history.append(11_100_000_000, 3, {"a": 30.0})
        self.assertEqual([sample[3]["a"] for sample in history.snapshot(1.0)], [20.0, 30.0])


class MetricsPlotTest(unittest.TestCase):
    def test_regions_topics_and_nan_gaps_are_drawn(self):
        config = viewer.parse_metrics_config(config_data())
        regions, metrics = viewer.active_configuration(config)
        history = viewer.MetricHistory(10)
        histories = {"/metrics": history}
        plot = viewer.MetricsPlot(plt, config, histories, regions, metrics)
        self.assertEqual(len(plot.axes_by_region), 2)
        self.assertIn("count", plot.lines)
        self.assertIn("eigen", plot.lines)
        self.assertIsNotNone(plot.threshold_lines["eigen"])
        self.assertIsNone(plot.threshold_lines["counts"])
        plot.refresh()
        history.append(10_000_000_000, 1, {"count": 0.0, "input": 1000.0, "eigen": math.nan})
        history.append(10_100_000_000, 2, {"count": 600.0, "input": 1000.0, "eigen": 25.0})
        plot.refresh()
        plot.figure.canvas.draw()
        times = list(plot.lines["count"].get_xdata())
        self.assertAlmostEqual(times[0], 0.0)
        self.assertAlmostEqual(times[1], 0.1)
        self.assertEqual(list(plot.lines["count"].get_ydata()), [0.0, 600.0])
        self.assertEqual(list(plot.lines["input"].get_ydata()), [1000.0, 1000.0])
        eigenvalues = list(plot.lines["eigen"].get_ydata())
        self.assertTrue(math.isnan(eigenvalues[0]))
        self.assertAlmostEqual(eigenvalues[1], 25.0)
        self.assertIn("latest sensor stamp", plot.figure._suptitle.get_text())
        self.assertEqual(plot.axes_by_region["counts"].get_ylim()[0], 0.0)
        self.assertEqual(plot.axes_by_region["eigen"].get_ylim()[0], 0.0)
        plt.close(plot.figure)

    def test_threshold_reference_can_be_hidden(self):
        config = viewer.parse_metrics_config(config_data())
        config.regions[1].threshold.value = 0.0
        regions, metrics = viewer.active_configuration(config)
        histories = {"/metrics": viewer.MetricHistory(10)}
        plot = viewer.MetricsPlot(plt, config, histories, regions, metrics)
        self.assertIsNone(plot.threshold_lines["eigen"])
        plt.close(plot.figure)


if __name__ == "__main__":
    unittest.main()
