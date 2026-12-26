#!/usr/bin/env python3
"""Config-driven live plots for SuperLIO observation metrics.

The topic, message type, metric fields, time window, subplot assignment and
visibility switches are loaded from tools/configs/metrics.yaml.
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import importlib
import math
from pathlib import Path
import threading
import time
import yaml


DEFAULT_CONFIG = Path(__file__).resolve().parent / "configs" / "metrics.yaml"


class ConfigError(ValueError):
    """Invalid metric-viewer configuration."""


@dataclass
class ThresholdConfig:
    value: float = 0.0
    label: str = "threshold"
    color: str = "tab:red"
    linestyle: str = ":"


@dataclass
class RegionConfig:
    id: str
    enabled: bool = True
    title: str = ""
    ylabel: str = ""
    ylim: tuple[float | None, float | None] = (None, None)
    threshold: ThresholdConfig | None = None
    grid: bool = True
    legend: bool = True


@dataclass
class MetricConfig:
    name: str
    field: str
    topic: str
    message_type: str
    region: str
    enabled: bool = True
    label: str = ""
    color: str | None = None
    linestyle: str | None = "-"
    marker: str | None = None
    markersize: float = 3.0
    linewidth: float = 1.0
    alpha: float = 1.0


@dataclass
class TimeConfig:
    history: int = 2000
    window_s: float = 30.0
    refresh_ms: int = 100
    axis: str = "header.stamp"
    scan_id: str | None = "scan_id"


@dataclass
class DisplayConfig:
    enabled: bool = True
    title: str = "SuperLIO online metrics"
    figure_size: tuple[float, float] = (11.0, 7.0)
    share_x: bool = True
    x_label: str = "Sensor time since session start (s)"


@dataclass
class ViewerConfig:
    display: DisplayConfig
    time: TimeConfig
    regions: list[RegionConfig]
    metrics: list[MetricConfig]


@dataclass
class TopicGroup:
    topic: str
    message_type: str
    metrics: list[MetricConfig]


def _mapping(value, where):
    if not isinstance(value, dict):
        raise ConfigError(f"{where} must be a mapping")
    return value


def _string(value, where, allow_empty=False):
    if not isinstance(value, str) or (not allow_empty and not value.strip()):
        raise ConfigError(f"{where} must be a {'string' if allow_empty else 'non-empty string'}")
    return value


def _optional_string(value, where):
    if value is None:
        return None
    return _string(value, where)


def _bool(value, where):
    if not isinstance(value, bool):
        raise ConfigError(f"{where} must be true or false")
    return value


def _number(value, where, positive=False, nonnegative=False, maximum=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError(f"{where} must be a finite number")
    result = float(value)
    if not math.isfinite(result):
        raise ConfigError(f"{where} must be a finite number")
    if positive and result <= 0.0:
        raise ConfigError(f"{where} must be positive")
    if nonnegative and result < 0.0:
        raise ConfigError(f"{where} must be non-negative")
    if maximum is not None and result > maximum:
        raise ConfigError(f"{where} must be <= {maximum}")
    return result


def _positive_int(value, where):
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ConfigError(f"{where} must be a positive integer")
    return value


def _parse_ylim(value, where):
    if value is None:
        return (None, None)
    if not isinstance(value, list) or len(value) != 2:
        raise ConfigError(f"{where} must be [min, max] with null for auto")
    lower, upper = value
    return (
        None if lower is None else _number(lower, f"{where}[0]"),
        None if upper is None else _number(upper, f"{where}[1]"),
    )


def _parse_threshold(value, where):
    if value is None:
        return None
    if isinstance(value, dict):
        return ThresholdConfig(
            value=_number(value.get("value"), f"{where}.value", nonnegative=True),
            label=_string(value.get("label", "threshold"), f"{where}.label", allow_empty=True),
            color=_string(value.get("color", "tab:red"), f"{where}.color"),
            linestyle=_string(value.get("linestyle", ":"), f"{where}.linestyle"),
        )
    return ThresholdConfig(value=_number(value, where, nonnegative=True))


def parse_metrics_config(data):
    """Parse a YAML mapping into a ViewerConfig."""
    if not isinstance(data, dict) or not data:
        raise ConfigError("configuration root must be a non-empty mapping")

    display_data = _mapping(data.get("display", {}), "display")
    figure_size = display_data.get("figure_size", [11, 7])
    if not isinstance(figure_size, list) or len(figure_size) != 2:
        raise ConfigError("display.figure_size must contain two numbers")
    display = DisplayConfig(
        enabled=_bool(display_data.get("enabled", True), "display.enabled"),
        title=_string(display_data.get("title", "SuperLIO online metrics"), "display.title",
                       allow_empty=True),
        figure_size=(
            _number(figure_size[0], "display.figure_size[0]", positive=True),
            _number(figure_size[1], "display.figure_size[1]", positive=True),
        ),
        share_x=_bool(display_data.get("share_x", True), "display.share_x"),
        x_label=_string(display_data.get("x_label", "Sensor time since session start (s)"),
                        "display.x_label", allow_empty=True),
    )

    time_data = _mapping(data.get("time", {}), "time")
    scan_id_raw = time_data.get("scan_id", "scan_id")
    viewer_time = TimeConfig(
        history=_positive_int(time_data.get("history", 2000), "time.history"),
        window_s=_number(time_data.get("window_s", 30.0), "time.window_s", nonnegative=True),
        refresh_ms=_positive_int(time_data.get("refresh_ms", 100), "time.refresh_ms"),
        axis=_string(time_data.get("axis", "header.stamp"), "time.axis"),
        scan_id=None if scan_id_raw is None else _string(scan_id_raw, "time.scan_id"),
    )

    raw_regions = data.get("regions")
    if not isinstance(raw_regions, list) or not raw_regions:
        raise ConfigError("regions must be a non-empty list")
    regions = []
    region_ids = set()
    for index, raw_region in enumerate(raw_regions):
        where = f"regions[{index}]"
        raw_region = _mapping(raw_region, where)
        region_id = _string(raw_region.get("id"), f"{where}.id")
        if region_id in region_ids:
            raise ConfigError(f"duplicate region id: {region_id}")
        region_ids.add(region_id)
        regions.append(RegionConfig(
            id=region_id,
            enabled=_bool(raw_region.get("enabled", True), f"{where}.enabled"),
            title=_string(raw_region.get("title", region_id), f"{where}.title", allow_empty=True),
            ylabel=_string(raw_region.get("ylabel", ""), f"{where}.ylabel", allow_empty=True),
            ylim=_parse_ylim(raw_region.get("ylim"), f"{where}.ylim"),
            threshold=_parse_threshold(raw_region.get("threshold"), f"{where}.threshold"),
            grid=_bool(raw_region.get("grid", True), f"{where}.grid"),
            legend=_bool(raw_region.get("legend", True), f"{where}.legend"),
        ))

    raw_metrics = data.get("metrics")
    if not isinstance(raw_metrics, list) or not raw_metrics:
        raise ConfigError("metrics must be a non-empty list")
    metrics = []
    metric_names = set()
    for index, raw_metric in enumerate(raw_metrics):
        where = f"metrics[{index}]"
        raw_metric = _mapping(raw_metric, where)
        name = _string(raw_metric.get("name"), f"{where}.name")
        if name in metric_names:
            raise ConfigError(f"duplicate metric name: {name}")
        metric_names.add(name)
        region = _string(raw_metric.get("region"), f"{where}.region")
        if region not in region_ids:
            raise ConfigError(f"{where}.region references unknown region '{region}'")
        metrics.append(MetricConfig(
            name=name,
            field=_string(raw_metric.get("field"), f"{where}.field"),
            topic=_string(raw_metric.get("topic"), f"{where}.topic"),
            message_type=_string(raw_metric.get("type"), f"{where}.type"),
            region=region,
            enabled=_bool(raw_metric.get("enabled", True), f"{where}.enabled"),
            label=_string(raw_metric.get("label", name), f"{where}.label", allow_empty=True),
            color=_optional_string(raw_metric.get("color"), f"{where}.color"),
            linestyle=_optional_string(raw_metric.get("linestyle", "-"), f"{where}.linestyle"),
            marker=_optional_string(raw_metric.get("marker"), f"{where}.marker"),
            markersize=_number(raw_metric.get("markersize", 3.0), f"{where}.markersize",
                               positive=True),
            linewidth=_number(raw_metric.get("linewidth", 1.0), f"{where}.linewidth",
                              positive=True),
            alpha=_number(raw_metric.get("alpha", 1.0), f"{where}.alpha",
                          nonnegative=True, maximum=1.0),
        ))

    return ViewerConfig(display=display, time=viewer_time, regions=regions, metrics=metrics)


def load_metrics_config(path):
    path = Path(path).expanduser()
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as error:
        raise ConfigError(f"cannot read configuration '{path}': {error}") from error
    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as error:
        raise ConfigError(f"invalid YAML in '{path}': {error}") from error
    return parse_metrics_config(data)


def active_configuration(config):
    regions = [region for region in config.regions if region.enabled]
    region_ids = {region.id for region in regions}
    metrics = [metric for metric in config.metrics
               if metric.enabled and metric.region in region_ids]
    return regions, metrics


def group_metrics(metrics):
    groups = {}
    for metric in metrics:
        if metric.topic in groups:
            if groups[metric.topic].message_type != metric.message_type:
                raise ConfigError(
                    f"topic '{metric.topic}' has conflicting message types")
            groups[metric.topic].metrics.append(metric)
        else:
            groups[metric.topic] = TopicGroup(metric.topic, metric.message_type, [metric])
    return list(groups.values())


def resolve_path(message, path):
    value = message
    for part in path.split("."):
        if not part:
            raise ValueError(f"empty component in field path '{path}'")
        try:
            value = getattr(value, part)
        except AttributeError as error:
            raise AttributeError(f"message has no field path '{path}'") from error
    return value


def timestamp_ns(message, path):
    value = resolve_path(message, path)
    if hasattr(value, "sec") and hasattr(value, "nanosec"):
        return int(value.sec) * 1_000_000_000 + int(value.nanosec)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"time field '{path}' is not a ROS time or numeric timestamp")
    seconds = float(value)
    if not math.isfinite(seconds):
        raise ValueError(f"time field '{path}' is not finite")
    return int(round(seconds * 1e9))


def optional_int(message, path):
    if path is None:
        return None
    try:
        return int(resolve_path(message, path))
    except (AttributeError, TypeError, ValueError):
        return None


def metric_values(message, metrics):
    values = {}
    for metric in metrics:
        value = resolve_path(message, metric.field)
        try:
            values[metric.name] = float(value)
        except (TypeError, ValueError) as error:
            raise ValueError(
                f"metric '{metric.name}' field '{metric.field}' is not numeric") from error
    return values


class MetricHistory:
    """Bounded, thread-safe samples for one topic."""

    def __init__(self, capacity):
        self.samples = deque(maxlen=capacity)
        self.lock = threading.Lock()
        self.session_start_ns = None
        self.last_stamp_ns = None
        self.last_scan_id = None

    def append(self, stamp_ns, scan_id, values):
        with self.lock:
            rollback = self.last_stamp_ns is not None and stamp_ns < self.last_stamp_ns
            if scan_id is not None and self.last_scan_id is not None:
                rollback = rollback or scan_id < self.last_scan_id
            if rollback:
                self.samples.clear()
                self.session_start_ns = None
            if self.session_start_ns is None:
                self.session_start_ns = stamp_ns
            elapsed = (stamp_ns - self.session_start_ns) / 1e9
            self.samples.append((elapsed, stamp_ns, scan_id, dict(values)))
            self.last_stamp_ns = stamp_ns
            self.last_scan_id = scan_id

    def snapshot(self, window_seconds=0.0):
        with self.lock:
            samples = list(self.samples)
        if window_seconds > 0.0 and samples:
            cutoff = samples[-1][0] - window_seconds
            samples = [sample for sample in samples if sample[0] >= cutoff]
        return samples

    def latest(self):
        with self.lock:
            return self.samples[-1] if self.samples else None


def _format_number(value):
    if value is None or (isinstance(value, float) and math.isnan(value)):
        return "n/a"
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    return f"{value:.6g}"


def format_latest(histories, metrics):
    parts = []
    stamps = []
    for metric in metrics:
        latest = histories[metric.topic].latest()
        if latest is None:
            parts.append(f"{metric.name}=n/a")
            continue
        stamps.append(latest[1])
        parts.append(f"{metric.name}={_format_number(latest[3].get(metric.name, math.nan))}")
    if not stamps:
        return "waiting for data"
    return f"stamp={max(stamps) / 1e9:.6f}s | " + " | ".join(parts)


class MetricsPlot:
    def __init__(self, plt, config, histories, regions, metrics):
        self.config = config
        self.histories = histories
        self.regions = regions
        self.metrics = metrics
        self.window_seconds = config.time.window_s
        self.figure, axes = plt.subplots(
            len(regions), 1, sharex=config.display.share_x,
            figsize=config.display.figure_size, constrained_layout=True)
        if len(regions) == 1:
            axes = [axes]
        self.axes_by_region = {}
        self.threshold_lines = {}
        self.lines = {}
        for region, axis in zip(regions, axes):
            self.axes_by_region[region.id] = axis
            axis.set_title(region.title or region.id)
            axis.set_ylabel(region.ylabel)
            axis.grid(region.grid, alpha=0.3)
            self.threshold_lines[region.id] = None
            threshold = region.threshold
            if threshold is not None and threshold.value > 0.0:
                self.threshold_lines[region.id] = axis.axhline(
                    threshold.value, color=threshold.color, linestyle=threshold.linestyle,
                    label=threshold.label)
            for metric in (metric for metric in metrics if metric.region == region.id):
                style = {
                    "label": metric.label or metric.name,
                    "markersize": metric.markersize,
                    "linewidth": metric.linewidth,
                    "alpha": metric.alpha,
                }
                if metric.color is not None:
                    style["color"] = metric.color
                if metric.linestyle is not None:
                    style["linestyle"] = metric.linestyle
                if metric.marker is not None:
                    style["marker"] = metric.marker
                line, = axis.plot([], [], **style)
                self.lines[metric.name] = line
            if region.legend:
                axis.legend(loc="upper left")
        self.figure.suptitle(config.display.title)
        if config.display.share_x:
            axes[-1].set_xlabel(config.display.x_label)
        else:
            for axis in axes:
                axis.set_xlabel(config.display.x_label)
        if self.figure.canvas.manager is not None:
            self.figure.canvas.manager.set_window_title(config.display.title)

    def _time_bounds(self, series):
        nonempty = [times for times in series if times]
        if not nonempty:
            return None
        latest = max(times[-1] for times in nonempty)
        if self.window_seconds > 0.0:
            left = max(0.0, latest - self.window_seconds)
        else:
            left = min(times[0] for times in nonempty)
        return left, latest + 0.5

    def _ylim(self, region, values):
        lower_config, upper_config = region.ylim
        finite = [value for value in values if math.isfinite(value)]
        threshold_values = []
        if region.threshold is not None and region.threshold.value > 0.0:
            threshold_values.append(region.threshold.value)
        samples = finite + threshold_values
        if not samples:
            if lower_config is None and upper_config is None:
                return None
            lower = lower_config if lower_config is not None else 0.0
            upper = upper_config if upper_config is not None else 1.0
            if upper <= lower:
                upper = lower + 1.0
            return lower, upper
        data_lower = min(samples)
        data_upper = max(samples)
        if data_upper <= data_lower:
            data_upper = data_lower + 1.0
        span = data_upper - data_lower
        lower = lower_config if lower_config is not None else data_lower - 0.05 * span
        upper = upper_config if upper_config is not None else data_upper + 0.15 * span
        if upper <= lower:
            upper = lower + 1.0
        return lower, upper

    def refresh(self):
        topics = {metric.topic for metric in self.metrics}
        snapshots = {
            topic: self.histories[topic].snapshot(self.window_seconds)
            for topic in topics
        }
        times_by_metric = {}
        values_by_metric = {}
        latest_stamp_ns = None
        for metric in self.metrics:
            samples = snapshots[metric.topic]
            times = [sample[0] for sample in samples]
            values = [sample[3].get(metric.name, math.nan) for sample in samples]
            self.lines[metric.name].set_data(times, values)
            times_by_metric[metric.name] = times
            values_by_metric[metric.name] = values
            if samples:
                stamp_ns = samples[-1][1]
                latest_stamp_ns = stamp_ns if latest_stamp_ns is None else max(latest_stamp_ns, stamp_ns)

        if not times_by_metric or not any(times_by_metric.values()):
            return

        if self.config.display.share_x:
            bounds = self._time_bounds(list(times_by_metric.values()))
            if bounds is not None:
                for axis in self.axes_by_region.values():
                    axis.set_xlim(*bounds)
        else:
            for region in self.regions:
                bounds = self._time_bounds([
                    times_by_metric[metric.name] for metric in self.metrics
                    if metric.region == region.id
                ])
                if bounds is not None:
                    self.axes_by_region[region.id].set_xlim(*bounds)

        for region in self.regions:
            values = []
            for metric in self.metrics:
                if metric.region == region.id:
                    values.extend(values_by_metric[metric.name])
            limits = self._ylim(region, values)
            if limits is not None:
                self.axes_by_region[region.id].set_ylim(*limits)

        if latest_stamp_ns is not None:
            self.figure.suptitle(
                f"{self.config.display.title} | latest sensor stamp {latest_stamp_ns / 1e9:.6f} s")
        self.figure.canvas.draw_idle()


def positive_int(value):
    result = int(value)
    if result <= 0:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return result


def nonnegative_float(value):
    result = float(value)
    if not math.isfinite(result) or result < 0.0:
        raise argparse.ArgumentTypeError("must be a finite non-negative number")
    return result


def load_message_type(specification):
    parts = [part for part in specification.replace("/", ".").split(".") if part]
    if len(parts) >= 3 and parts[1] == "msg":
        package, message = parts[0], parts[-1]
    elif len(parts) == 2:
        package, message = parts
    else:
        raise ConfigError(
            f"invalid message type '{specification}'; expected pkg/msg/Message")
    try:
        module = importlib.import_module(f"{package}.msg")
        return getattr(module, message)
    except (ImportError, AttributeError) as error:
        raise SystemExit(
            f"Cannot import message type '{specification}'. Build and source the "
            "workspace first: source install/setup.bash") from error


def apply_overrides(config, args):
    if args.history is not None:
        config.time.history = args.history
    if args.window is not None:
        config.time.window_s = args.window
    if args.refresh_ms is not None:
        config.time.refresh_ms = args.refresh_ms
    if args.topic is not None:
        types = {metric.message_type for metric in config.metrics if metric.enabled}
        if len(types) != 1:
            raise ConfigError("--topic can only override a single-config message type")
        for metric in config.metrics:
            metric.topic = args.topic
    if args.eigen_threshold is not None:
        for region in config.regions:
            if region.threshold is not None:
                region.threshold.value = args.eigen_threshold


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG,
                        help="metric configuration YAML (default: %(default)s)")
    parser.add_argument("--topic", default=None,
                        help="override the topic for a single-message-type config")
    parser.add_argument("--history", type=positive_int, default=None,
                        help="override time.history")
    parser.add_argument("--window", type=nonnegative_float, default=None,
                        help="override time.window_s; 0 shows all retained samples")
    parser.add_argument("--refresh-ms", type=positive_int, default=None,
                        help="override time.refresh_ms")
    parser.add_argument("--eigen-threshold", type=nonnegative_float, default=None,
                        help="override every configured region threshold; 0 hides threshold lines")
    # Keep ROS arguments out of argparse while retaining remaps, domain setup and sim time.
    from rclpy.utilities import remove_ros_args
    import sys
    arguments = sys.argv if argv is None else [sys.argv[0], *argv]
    args = parser.parse_args(remove_ros_args(args=arguments)[1:])

    try:
        config = load_metrics_config(args.config)
        apply_overrides(config, args)
        regions, metrics = active_configuration(config)
        if not regions:
            raise ConfigError("no display regions are enabled")
        if not metrics:
            raise ConfigError("no metrics are enabled in enabled display regions")
        groups = group_metrics(metrics)
    except ConfigError as error:
        parser.error(str(error))

    if config.display.enabled:
        import matplotlib
        import matplotlib.pyplot as plt
        try:
            from matplotlib.backends.registry import backend_registry, BackendFilter
            interactive_backends = backend_registry.list_builtin(BackendFilter.INTERACTIVE)
        except ImportError:  # Ubuntu 22.04's matplotlib predates the backend registry.
            from matplotlib import rcsetup
            interactive_backends = rcsetup.interactive_bk
        if matplotlib.get_backend().lower() not in {b.lower() for b in interactive_backends}:
            parser.error(
                "An interactive matplotlib backend/display is required (for example TkAgg or QtAgg), "
                "or set display.enabled: false for terminal output.")

    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    rclpy.init(args=arguments)
    node = rclpy.create_node("superlio_online_view_metrics")
    qos = QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT)
    histories = {}
    subscriptions = []
    message_classes = {}
    for group in groups:
        if group.message_type not in message_classes:
            message_classes[group.message_type] = load_message_type(group.message_type)
        message_class = message_classes[group.message_type]
        sample = message_class()
        try:
            timestamp_ns(sample, config.time.axis)
            metric_values(sample, group.metrics)
        except Exception as error:
            raise SystemExit(
                f"Invalid field mapping for topic '{group.topic}': {error}") from error
        history = MetricHistory(config.time.history)
        histories[group.topic] = history
        reported_error = [False]

        def callback(msg, group=group, history=history, reported_error=reported_error):
            try:
                history.append(
                    timestamp_ns(msg, config.time.axis),
                    optional_int(msg, config.time.scan_id),
                    metric_values(msg, group.metrics))
            except Exception as error:
                if not reported_error[0]:
                    node.get_logger().error(f"Cannot read {group.topic}: {error}")
                    reported_error[0] = True

        subscriptions.append(
            node.create_subscription(message_class, group.topic, callback, qos))

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    node.get_logger().info(
        f"Loaded {args.config}; topics={[group.topic for group in groups]}; "
        f"metrics={[metric.name for metric in metrics]}; "
        f"window={config.time.window_s}s; history={config.time.history}")

    if not config.display.enabled:
        last_print = 0.0
        interval = config.time.refresh_ms / 1000.0
        try:
            while rclpy.ok():
                executor.spin_once(timeout_sec=min(interval, 0.1))
                now = time.monotonic()
                if now - last_print >= interval:
                    print(format_latest(histories, metrics), flush=True)
                    last_print = now
        except KeyboardInterrupt:
            pass
        finally:
            executor.shutdown()
            for subscription in subscriptions:
                node.destroy_subscription(subscription)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        return

    def spin():
        try:
            executor.spin()
        except (ExternalShutdownException, KeyboardInterrupt):
            pass

    worker = threading.Thread(target=spin, name="online-view-metrics-ros", daemon=True)
    timer = None
    try:
        plot = MetricsPlot(plt, config, histories, regions, metrics)

        def refresh():
            if not rclpy.ok():
                plt.close(plot.figure)
                return False
            plot.refresh()
            return True

        timer = plot.figure.canvas.new_timer(interval=config.time.refresh_ms)
        timer.add_callback(refresh)
        timer.start()
        worker.start()
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        if timer is not None:
            timer.stop()
        executor.shutdown()
        if worker.is_alive():
            worker.join(timeout=2)
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        plt.close("all")


if __name__ == "__main__":
    main()
