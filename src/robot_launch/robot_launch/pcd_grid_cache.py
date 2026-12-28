"""Immutable, content-versioned global grids generated from a selected PCD."""
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import tempfile

GRID_VERSION = "local_ground_v1"
MANIFEST = "pcd_grid_manifest.json"


def _source_stat(path):
    s = path.stat()
    return s.st_dev, s.st_ino, s.st_size, s.st_mtime_ns, s.st_ctime_ns


def _fingerprint(path):
    before = _source_stat(path)
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1024*1024), b""):
            h.update(block)
    if _source_stat(path) != before:
        raise RuntimeError("PCD changed while reading grid source; retry navigation")
    return h.hexdigest(), before


def _valid_cache(directory, descriptor):
    try:
        return ((directory / "map.yaml").is_file() and
                (directory / "map.pgm").is_file() and
                json.loads((directory / MANIFEST).read_text()) == descriptor)
    except (OSError, ValueError):
        return False


def prepare_pcd_grid(pcd, map_directory, resolution, generate):
    """Return (map.yaml, temporary). Never use/overwrite unversioned legacy maps."""
    source = Path(pcd).resolve(strict=True)
    resolution = float(resolution)
    if not math.isfinite(resolution) or not .05 <= resolution <= 1.0:
        raise ValueError("Invalid generated grid resolution")
    digest, source_stat = _fingerprint(source)
    descriptor = {
        "algorithm": GRID_VERSION, "pcd_sha256": digest,
        "resolution": resolution, "ground_tile_size": 1.0,
        "floor_tolerance": .10, "obstacle_min": .30, "obstacle_max": 2.0,
    }
    version = hashlib.sha256(json.dumps(descriptor, sort_keys=True).encode()).hexdigest()
    root = Path(map_directory) / ".navigation_grid"
    target = root / version
    cache_parent = root
    try:
        root.mkdir(exist_ok=True)
    except OSError:
        cache_parent = None  # Read-only maps can still use a temporary grid.
    if _valid_cache(target, descriptor):
        if _source_stat(source) != source_stat:
            raise RuntimeError("PCD changed before grid reuse; retry navigation")
        return target / "map.yaml", False
    try:
        work = Path(tempfile.mkdtemp(prefix="indoor_pcd_grid_", dir=cache_parent))
    except OSError:
        cache_parent = None
        work = Path(tempfile.mkdtemp(prefix="indoor_pcd_grid_"))
    keep = False
    try:
        generate(source, work, resolution)
        if _source_stat(source) != source_stat:
            raise RuntimeError("PCD changed during grid generation; retry navigation")
        (work / MANIFEST).write_text(json.dumps(descriptor, sort_keys=True) + "\n")
        if not _valid_cache(work, descriptor):
            raise RuntimeError("Generated PCD grid is incomplete")
        if cache_parent is not None:
            # Publish the complete directory at once; never overwrite an
            # existing version. Concurrent launches may build the same hash.
            try:
                if not target.exists():
                    os.rename(work, target)
                    return target / "map.yaml", False
            except OSError:
                pass
            if _valid_cache(target, descriptor):
                return target / "map.yaml", False
        keep = True
        return work / "map.yaml", True
    finally:
        if not keep:
            shutil.rmtree(work, ignore_errors=True)
