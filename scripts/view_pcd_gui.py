#!/usr/bin/env python3
"""Interactive, standalone PCD viewer with a draggable Z-height crop range."""

from __future__ import annotations

import argparse
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import numpy as np


class PcdError(ValueError):
    pass


@dataclass
class PcdCloud:
    path: Path
    header_lines: list[bytes]
    fields: list[str]
    sizes: list[int]
    types: list[str]
    counts: list[int]
    dtype: np.dtype
    records: np.ndarray
    points: np.ndarray
    valid: np.ndarray

    @classmethod
    def load(cls, path: Path) -> "PcdCloud":
        raw = path.read_bytes()
        lines: list[bytes] = []
        values: dict[str, list[str]] = {}
        offset = 0
        data_mode: Optional[str] = None
        while offset < len(raw):
            end = raw.find(b"\n", offset)
            if end < 0:
                end = len(raw)
                line = raw[offset:end]
                offset = end
            else:
                line = raw[offset:end + 1]
                offset = end + 1
            lines.append(line)
            stripped = line.decode("ascii", errors="replace").strip()
            if not stripped or stripped.startswith("#"):
                continue
            parts = stripped.split()
            key = parts[0].upper()
            if key == "DATA":
                if len(parts) != 2:
                    raise PcdError("PCD header has an invalid DATA line")
                data_mode = parts[1].lower()
                break
            values[key] = parts[1:]

        if data_mode is None:
            raise PcdError("PCD header is missing DATA")
        try:
            fields = values["FIELDS"]
            sizes = [int(value) for value in values["SIZE"]]
            types = [value.upper() for value in values["TYPE"]]
            counts = [int(value) for value in values.get("COUNT", ["1"] * len(fields))]
            width = int(values.get("WIDTH", ["0"])[0])
            height = int(values.get("HEIGHT", ["1"])[0])
            point_count = int(values.get("POINTS", [str(width * height)])[0])
        except (KeyError, ValueError, IndexError) as error:
            raise PcdError(f"PCD header is incomplete or invalid: {error}") from error
        if not fields or not (len(fields) == len(sizes) == len(types) == len(counts)):
            raise PcdError("PCD FIELDS, SIZE, TYPE, and COUNT lengths do not match")
        if point_count <= 0:
            raise PcdError("PCD contains no points")
        if any(size <= 0 or count <= 0 for size, count in zip(sizes, counts)):
            raise PcdError("PCD SIZE and COUNT values must be positive")

        base_dtypes: list[np.dtype] = []
        names: set[str] = set()
        dtype_items = []
        for name, size, kind, count in zip(fields, sizes, types, counts):
            if name in names:
                raise PcdError(f"duplicate PCD field: {name}")
            names.add(name)
            dtype_code = {"F": "f", "I": "i", "U": "u"}.get(kind)
            if dtype_code is None or size not in (1, 2, 4, 8):
                raise PcdError(f"unsupported PCD field type: {name} {kind}{size}")
            base = np.dtype(f"<{dtype_code}{size}")
            base_dtypes.append(base)
            dtype_items.append((name, base) if count == 1 else (name, base, (count,)))
        dtype = np.dtype(dtype_items, align=False)
        payload = raw[offset:]
        if data_mode == "ascii":
            try:
                flat = np.fromstring(payload.decode("ascii"), sep=" ")
            except UnicodeDecodeError as error:
                raise PcdError("ASCII PCD data is not valid ASCII") from error
            columns_per_point = sum(counts)
            expected = point_count * columns_per_point
            if flat.size != expected:
                raise PcdError(f"PCD declares {point_count} points but has {flat.size} values")
            rows = flat.reshape(point_count, columns_per_point)
            records = np.empty(point_count, dtype=dtype)
            column = 0
            for name, count in zip(fields, counts):
                values_for_field = rows[:, column:column + count]
                records[name] = values_for_field[:, 0] if count == 1 else values_for_field
                column += count
        elif data_mode == "binary":
            expected_bytes = point_count * dtype.itemsize
            if len(payload) < expected_bytes:
                raise PcdError(f"binary PCD is truncated ({len(payload)} < {expected_bytes} bytes)")
            records = np.frombuffer(payload[:expected_bytes], dtype=dtype, count=point_count).copy()
        elif data_mode == "binary_compressed":
            if len(payload) < 8:
                raise PcdError("compressed PCD is truncated before its size header")
            compressed_size, uncompressed_size = struct.unpack_from("<II", payload)
            expected_bytes = point_count * dtype.itemsize
            if uncompressed_size != expected_bytes or len(payload) < 8 + compressed_size:
                raise PcdError("compressed PCD size header does not match its point layout")
            planar = _lzf_decompress(payload[8:8 + compressed_size], uncompressed_size)
            records = np.empty(point_count, dtype=dtype)
            cursor = 0
            for name, size, base, count in zip(fields, sizes, base_dtypes, counts):
                byte_count = point_count * size * count
                field_values = np.frombuffer(planar[cursor:cursor + byte_count], dtype=base)
                field_values = field_values.reshape(point_count, count)
                records[name] = field_values[:, 0] if count == 1 else field_values
                cursor += byte_count
        else:
            raise PcdError(f"unsupported PCD DATA mode: {data_mode}")

        for axis in ("x", "y", "z"):
            if axis not in names or counts[fields.index(axis)] != 1:
                raise PcdError("PCD must contain scalar x, y, and z fields")
        points = np.column_stack((records["x"], records["y"], records["z"])).astype(
            np.float64, copy=False
        )
        valid = np.isfinite(points).all(axis=1)
        if not valid.any():
            raise PcdError("PCD has no points with finite x, y, and z coordinates")
        return cls(path, lines, fields, sizes, types, counts, dtype, records, points, valid)

    def write_crop(self, path: Path, z_min: float, z_max: float) -> int:
        keep = self.valid & (self.points[:, 2] >= z_min) & (self.points[:, 2] <= z_max)
        selected = self.records[keep]
        if selected.size == 0:
            raise PcdError("the selected height range contains no points")
        replacements = {
            "WIDTH": f"WIDTH {selected.size}\n".encode(),
            "HEIGHT": b"HEIGHT 1\n",
            "POINTS": f"POINTS {selected.size}\n".encode(),
            "DATA": b"DATA binary\n",
        }
        output_header: list[bytes] = []
        present: set[str] = set()
        for line in self.header_lines:
            stripped = line.decode("ascii", errors="replace").strip()
            parts = stripped.split()
            key = parts[0].upper() if parts else ""
            if key in replacements:
                output_header.append(replacements[key])
                present.add(key)
            else:
                output_header.append(line if line.endswith(b"\n") else line + b"\n")
        for key in ("WIDTH", "HEIGHT", "POINTS"):
            if key not in present:
                output_header.insert(0, replacements[key])
        if "DATA" not in present:
            output_header.append(replacements["DATA"])
        with path.open("wb") as output:
            output.write(b"".join(output_header))
            output.write(selected.tobytes(order="C"))
        return int(selected.size)


def _lzf_decompress(source: bytes, expected_size: int) -> bytes:
    output = bytearray()
    cursor = 0
    while cursor < len(source):
        control = source[cursor]
        cursor += 1
        if control < 32:
            length = control + 1
            end = cursor + length
            if end > len(source):
                raise PcdError("invalid LZF literal run")
            output.extend(source[cursor:end])
            cursor = end
        else:
            length = control >> 5
            reference = len(output) - ((control & 0x1F) << 8) - 1
            if length == 7:
                if cursor >= len(source):
                    raise PcdError("truncated LZF back reference")
                length += source[cursor]
                cursor += 1
            if cursor >= len(source):
                raise PcdError("truncated LZF back reference")
            reference -= source[cursor]
            cursor += 1
            length += 2
            if reference < 0:
                raise PcdError("invalid LZF back reference")
            for _ in range(length):
                if reference >= len(output):
                    raise PcdError("invalid LZF copy range")
                output.append(output[reference])
                reference += 1
        if len(output) > expected_size:
            raise PcdError("LZF data expands past the declared size")
    if len(output) != expected_size:
        raise PcdError(f"LZF data expands to {len(output)} bytes, expected {expected_size}")
    return bytes(output)


def _resolve_path(value: str) -> Path:
    path = Path(value).expanduser()
    if path.is_dir():
        path = path / "optimized_map.pcd"
    path = path.resolve()
    if not path.is_file():
        raise PcdError(f"PCD file does not exist: {path}")
    return path


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Open an interactive PCD viewer with a draggable coordinate-height crop."
    )
    parser.add_argument("pcd", help="PCD file, or a directory containing optimized_map.pcd")
    parser.add_argument("--z-min", type=float, help="initial lower Z crop bound")
    parser.add_argument("--z-max", type=float, help="initial upper Z crop bound")
    parser.add_argument(
        "--max-display-points", type=int, default=120000,
        help="maximum number of rendered points (all selected points remain available to export; default: 120000)",
    )
    return parser.parse_args()


def main() -> int:
    args = _parse_args()
    if args.max_display_points < 1000:
        print("--max-display-points must be at least 1000", file=sys.stderr)
        return 2
    for name in ("z_min", "z_max"):
        value = getattr(args, name)
        if value is not None and not np.isfinite(value):
            print(f"--{name.replace('_', '-')} must be a finite number", file=sys.stderr)
            return 2
    try:
        path = _resolve_path(args.pcd)
        cloud = PcdCloud.load(path)
    except (OSError, PcdError) as error:
        print(f"view_pcd: {error}", file=sys.stderr)
        return 1

    try:
        from PyQt5 import QtCore, QtWidgets
        from matplotlib import cm
        from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg, NavigationToolbar2QT
        from matplotlib.figure import Figure
    except ImportError as error:
        print(
            "PCD viewer needs Python packages numpy, matplotlib, and PyQt5. "
            "Install them with: sudo apt install python3-numpy python3-matplotlib python3-pyqt5",
            file=sys.stderr,
        )
        print(f"Import error: {error}", file=sys.stderr)
        return 1

    class PcdViewer(QtWidgets.QMainWindow):
        slider_max = 10000

        def __init__(self) -> None:
            super().__init__()
            self.cloud = cloud
            self.max_display = args.max_display_points
            self.z_min_data = float(np.min(cloud.points[cloud.valid, 2]))
            self.z_max_data = float(np.max(cloud.points[cloud.valid, 2]))
            span = self.z_max_data - self.z_min_data
            self.slider_span = span if span > 0 else max(abs(self.z_min_data) * 1e-6, 1e-6)
            requested_min = self.z_min_data if args.z_min is None else args.z_min
            requested_max = self.z_max_data if args.z_max is None else args.z_max
            self.crop_min = float(np.clip(requested_min, self.z_min_data, self.z_max_data))
            self.crop_max = float(np.clip(requested_max, self.z_min_data, self.z_max_data))
            if self.crop_min > self.crop_max:
                raise PcdError("--z-min must be less than or equal to --z-max")
            self._syncing = False
            self._colors_have_rgb = any(name in cloud.fields for name in ("rgb", "rgba")) or all(
                name in cloud.fields for name in ("r", "g", "b")
            )
            self.setWindowTitle(f"PCD 高度裁切查看器 — {cloud.path.name}")
            self.resize(1440, 900)
            self._build_ui()
            self._update_plot()

        def _build_ui(self) -> None:
            root = QtWidgets.QWidget()
            main_layout = QtWidgets.QHBoxLayout(root)
            self.setCentralWidget(root)

            controls = QtWidgets.QWidget()
            controls.setMinimumWidth(310)
            controls.setMaximumWidth(390)
            control_layout = QtWidgets.QVBoxLayout(controls)
            control_layout.setContentsMargins(8, 8, 8, 8)
            heading = QtWidgets.QLabel("按座標高度裁切")
            heading.setStyleSheet("font-size: 20px; font-weight: 600;")
            control_layout.addWidget(heading)
            control_layout.addWidget(QtWidgets.QLabel(str(self.cloud.path)))

            range_group = QtWidgets.QGroupBox("Z 範圍（公尺）")
            range_layout = QtWidgets.QVBoxLayout(range_group)
            self.lower_spin, self.lower_slider = self._make_bound_controls(
                range_layout, "下限", self.crop_min
            )
            self.upper_spin, self.upper_slider = self._make_bound_controls(
                range_layout, "上限", self.crop_max
            )
            control_layout.addWidget(range_group)

            self.count_label = QtWidgets.QLabel()
            self.count_label.setWordWrap(True)
            control_layout.addWidget(self.count_label)
            self.reset_button = QtWidgets.QPushButton("顯示全部高度")
            self.reset_button.clicked.connect(self._reset_range)
            control_layout.addWidget(self.reset_button)
            self.save_button = QtWidgets.QPushButton("另存裁切後的 PCD…")
            self.save_button.clicked.connect(self._save_crop)
            control_layout.addWidget(self.save_button)
            instructions = QtWidgets.QLabel(
                "拖動兩個 Z 滑桿裁切高度範圍。\n"
                "在點雲畫面按住滑鼠左鍵拖動可旋轉；用工具列平移、縮放。\n"
                "匯出會保留原始 PCD 欄位與所選範圍內的全部點。"
            )
            instructions.setWordWrap(True)
            control_layout.addWidget(instructions)
            control_layout.addStretch(1)

            plot_panel = QtWidgets.QWidget()
            plot_layout = QtWidgets.QVBoxLayout(plot_panel)
            self.figure = Figure(figsize=(10, 8), tight_layout=True)
            self.canvas = FigureCanvasQTAgg(self.figure)
            self.axes = self.figure.add_subplot(111, projection="3d")
            self.toolbar = NavigationToolbar2QT(self.canvas, self)
            plot_layout.addWidget(self.toolbar)
            plot_layout.addWidget(self.canvas, 1)
            self._axes_configured = False
            main_layout.addWidget(controls)
            main_layout.addWidget(plot_panel, 1)

        def _make_bound_controls(self, layout: QtWidgets.QVBoxLayout, label: str, value: float):
            row = QtWidgets.QHBoxLayout()
            row.addWidget(QtWidgets.QLabel(label))
            spin = QtWidgets.QDoubleSpinBox()
            spin.setDecimals(5)
            spin.setRange(self.z_min_data, self.z_max_data if self.z_max_data > self.z_min_data else self.z_min_data + self.slider_span)
            spin.setSingleStep(max(self.slider_span / 100.0, 1e-5))
            spin.setKeyboardTracking(False)
            spin.setValue(value)
            row.addWidget(spin)
            layout.addLayout(row)
            slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            slider.setRange(0, self.slider_max)
            slider.setValue(self._z_to_slider(value))
            layout.addWidget(slider)
            spin.valueChanged.connect(lambda new_value, which=label: self._spin_changed(which, new_value))
            slider.valueChanged.connect(lambda new_value, which=label: self._slider_changed(which, new_value))
            return spin, slider

        def _z_to_slider(self, value: float) -> int:
            return int(round((value - self.z_min_data) / self.slider_span * self.slider_max))

        def _slider_to_z(self, value: int) -> float:
            return self.z_min_data + value / self.slider_max * self.slider_span

        def _spin_changed(self, which: str, value: float) -> None:
            if self._syncing:
                return
            if which == "下限":
                self.crop_min = min(value, self.crop_max)
            else:
                self.crop_max = max(value, self.crop_min)
            self._sync_controls()
            self._update_plot()

        def _slider_changed(self, which: str, value: int) -> None:
            if self._syncing:
                return
            z_value = self._slider_to_z(value)
            if which == "下限":
                self.crop_min = min(z_value, self.crop_max)
            else:
                self.crop_max = max(z_value, self.crop_min)
            self._sync_controls()
            self._update_plot()

        def _sync_controls(self) -> None:
            self._syncing = True
            self.lower_spin.setValue(self.crop_min)
            self.upper_spin.setValue(self.crop_max)
            self.lower_slider.setValue(self._z_to_slider(self.crop_min))
            self.upper_slider.setValue(self._z_to_slider(self.crop_max))
            self._syncing = False

        def _reset_range(self) -> None:
            self.crop_min = self.z_min_data
            self.crop_max = self.z_max_data
            self._sync_controls()
            self._update_plot()

        def _point_colors(self, selected_indices: np.ndarray) -> np.ndarray:
            records = self.cloud.records[selected_indices]
            if all(name in self.cloud.fields for name in ("r", "g", "b")):
                rgb = np.column_stack((records["r"], records["g"], records["b"])).astype(np.float64)
                if np.nanmax(rgb) <= 1.0:
                    rgb *= 255.0
                return np.clip(rgb / 255.0, 0.0, 1.0)
            packed_name = "rgb" if "rgb" in self.cloud.fields else "rgba" if "rgba" in self.cloud.fields else None
            if packed_name:
                field_dtype = self.cloud.dtype.fields[packed_name][0]
                packed_field = records[packed_name]
                if field_dtype.kind == "f" and field_dtype.itemsize == 4:
                    packed = packed_field.view("<u4")
                else:
                    packed = packed_field.astype(np.uint32, copy=False)
                rgb = np.column_stack(((packed >> 16) & 255, (packed >> 8) & 255, packed & 255))
                return rgb.astype(np.float64) / 255.0
            z_values = self.cloud.points[selected_indices, 2]
            denominator = self.z_max_data - self.z_min_data
            values = np.zeros_like(z_values) if denominator <= 0 else (z_values - self.z_min_data) / denominator
            return cm.get_cmap("turbo")(values)[:, :3]

        def _update_plot(self) -> None:
            points = self.cloud.points
            keep = self.cloud.valid & (points[:, 2] >= self.crop_min) & (points[:, 2] <= self.crop_max)
            selected = np.flatnonzero(keep)
            if selected.size > self.max_display:
                selected = selected[np.linspace(0, selected.size - 1, self.max_display, dtype=np.int64)]
            if not self._axes_configured:
                self.axes.set_title("PCD 點雲（高度範圍已即時裁切）")
                self.axes.set_xlabel("X (m)")
                self.axes.set_ylabel("Y (m)")
                self.axes.set_zlabel("Z (m)")
                valid_points = points[self.cloud.valid]
                axis_bounds = []
                for axis in range(3):
                    low = float(np.min(valid_points[:, axis]))
                    high = float(np.max(valid_points[:, axis]))
                    if high <= low:
                        padding = max(abs(low) * 1e-6, self.slider_span, 1e-6)
                        low -= padding * 0.5
                        high += padding * 0.5
                    axis_bounds.append((low, high))
                self.axes.set_xlim(*axis_bounds[0])
                self.axes.set_ylim(*axis_bounds[1])
                self.axes.set_zlim(*axis_bounds[2])
                extents = np.ptp(valid_points, axis=0)
                extents[extents <= 0] = self.slider_span
                self.axes.set_box_aspect(extents)
                self._axes_configured = True
            if getattr(self, "scatter", None) is not None:
                self.scatter.remove()
            if selected.size:
                shown = points[selected]
                colors = self._point_colors(selected)
                self.scatter = self.axes.scatter(
                    shown[:, 0], shown[:, 1], shown[:, 2], c=colors, s=0.7, marker=".", depthshade=False
                )
            else:
                self.scatter = None
            self.count_label.setText(
                f"裁切範圍：Z ∈ [{self.crop_min:.5f}, {self.crop_max:.5f}] m\n"
                f"符合點數：{int(keep.sum()):,} / {int(self.cloud.valid.sum()):,}\n"
                f"畫面繪製：{selected.size:,} 點（全量點雲可匯出）"
            )
            self.canvas.draw_idle()

        def _save_crop(self) -> None:
            default_path = self.cloud.path.with_name(f"{self.cloud.path.stem}_z_crop.pcd")
            filename, _ = QtWidgets.QFileDialog.getSaveFileName(
                self, "另存裁切後的 PCD", str(default_path), "PCD 點雲 (*.pcd)"
            )
            if not filename:
                return
            try:
                count = self.cloud.write_crop(Path(filename), self.crop_min, self.crop_max)
            except (OSError, PcdError) as error:
                QtWidgets.QMessageBox.critical(self, "匯出失敗", str(error))
                return
            QtWidgets.QMessageBox.information(self, "匯出完成", f"已輸出 {count:,} 個點：\n{filename}")

    app = QtWidgets.QApplication(sys.argv[:1])
    try:
        window = PcdViewer()
    except PcdError as error:
        print(f"view_pcd: {error}", file=sys.stderr)
        return 2
    window.show()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
