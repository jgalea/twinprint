#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.11"
# dependencies = [
#   "opencv-python-headless>=4.9", "numpy>=1.26", "trimesh>=4.4", "pymeshlab>=2023.12",
#   "networkx>=3", "mapbox-earcut>=1.0", "lxml>=5", "pillow>=10", "scipy>=1.11", "scikit-image>=0.22", "shapely>=2", "manifold3d>=2.4",
# ]
# ///
"""twinprint: scan an object or a place from video or photos, view it in 3D, print a copy.

  twinprint scan  VIDEO|PHOTOS ... -o OUT     object model with Apple Object Capture (any camera, indoors too)
  twinprint map   VIDEO ... -o OUT            area map + 3D model with OpenDroneMap (drone footage with GPS)
  twinprint print OUT --size 120              watertight, flat-based STL + 3MF at a real size
  twinprint view  OUT                         open the 3D viewer
  twinprint info  VIDEO ...                   what a drone flight covered, from its GPS
"""

import argparse
import bisect
import functools
import http.server
import json
import math
import os
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import urllib.parse
import webbrowser
from pathlib import Path

HERE = Path(__file__).resolve().parent
ODM_IMAGE = "opendronemap/odm:latest"
VIDEO_EXT = {".mp4", ".mov", ".m4v", ".mkv"}
PHOTO_EXT = {".jpg", ".jpeg", ".heic", ".png", ".tif", ".tiff"}
BED_MM = (256.0, 256.0, 256.0)
MODEL_VIEWER = ("https://ajax.googleapis.com/ajax/libs/model-viewer/4.0.0/model-viewer.min.js",
                "774edda21e1be2a0934e460ca5943af1fe3f88da130a9f98bd6a9d611576cacf")
CACHE = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / "twinprint"

MAP_PROFILES = {
    "fast": ["--feature-quality", "medium", "--pc-quality", "low", "--mesh-octree-depth", "10"],
    "default": ["--feature-quality", "high", "--pc-quality", "medium", "--mesh-octree-depth", "11"],
    "high": ["--feature-quality", "ultra", "--pc-quality", "high", "--mesh-octree-depth", "12"],
}


def log(msg):
    print(f"[twinprint] {msg}", flush=True)


def die(msg):
    sys.exit(f"twinprint: {msg}")


# ---------- telemetry (DJI) ----------

def camera_model(clip):
    out = subprocess.run(["exiftool", "-ee", "-s3", "-Model", "-Make", str(clip)], capture_output=True, text=True).stdout
    vals = [v.strip() for v in out.splitlines() if v.strip()]
    return vals[0] if vals else None


def read_embedded(clip):
    out = subprocess.run(
        ["exiftool", "-ee", "-n", "-j", "-G3", "-SampleTime", "-GPSLatitude", "-GPSLongitude",
         "-AbsoluteAltitude", "-RelativeAltitude", "-DroneYaw", str(clip)],
        capture_output=True, text=True).stdout
    try:
        data = json.loads(out)[0]
    except (ValueError, IndexError):
        return []
    docs = {}
    for key, val in data.items():
        m = re.match(r"Doc(\d+):(\w+)", key)
        if m:
            docs.setdefault(int(m.group(1)), {})[m.group(2)] = val
    samples = []
    for _, d in sorted(docs.items()):
        if "GPSLatitude" not in d or "SampleTime" not in d:
            continue
        samples.append({
            "t": float(d["SampleTime"]), "lat": float(d["GPSLatitude"]), "lon": float(d["GPSLongitude"]),
            "alt": float(d.get("AbsoluteAltitude", d.get("RelativeAltitude", 0.0))),
            "yaw": float(d["DroneYaw"]) if "DroneYaw" in d else None,
        })
    return samples


SRT_TIME = re.compile(r"(\d+):(\d+):(\d+)[,.](\d+)\s*-->")


def read_srt(path):
    samples = []
    for block in re.split(r"\n\s*\n", Path(path).read_text(errors="ignore")):
        tm = SRT_TIME.search(block)
        if not tm:
            continue
        h, m, s, ms = tm.groups()
        t = int(h) * 3600 + int(m) * 60 + int(s) + int(ms) / 10 ** len(ms)
        lat = re.search(r"latitude\s*:\s*(-?[\d.]+)", block)
        lon = re.search(r"longitude\s*:\s*(-?[\d.]+)", block)
        alt = re.search(r"abs_alt\s*:\s*(-?[\d.]+)", block) or re.search(r"rel_alt\s*:\s*(-?[\d.]+)", block)
        if lat and lon:
            lat_v, lon_v = float(lat.group(1)), float(lon.group(1))
            alt_v = float(alt.group(1)) if alt else 0.0
        else:
            gps = re.search(r"GPS\s*\(\s*(-?[\d.]+)\s*,\s*(-?[\d.]+)\s*,\s*(-?[\d.]+)", block)
            if not gps:
                continue
            lon_v, lat_v, alt_v = map(float, gps.groups())
        yaw = re.search(r"(?:drone_yaw|yaw)\s*:\s*(-?[\d.]+)", block)
        samples.append({"t": t, "lat": lat_v, "lon": lon_v, "alt": alt_v, "yaw": float(yaw.group(1)) if yaw else None})
    return samples


def telemetry(clip):
    srt = next((p for p in (clip.with_suffix(".SRT"), clip.with_suffix(".srt")) if p.exists()), None)
    samples = read_srt(srt) if srt else read_embedded(clip)
    samples = [s for s in samples if abs(s["lat"]) > 1e-6 or abs(s["lon"]) > 1e-6]
    return samples, ("srt" if srt else "embedded")


def local_xy(samples):
    lat0, r = math.radians(samples[0]["lat"]), 6371000.0
    return [(math.radians(s["lon"] - samples[0]["lon"]) * r * math.cos(lat0),
             math.radians(s["lat"] - samples[0]["lat"]) * r) for s in samples]


def yaw_delta(a, b):
    return 0.0 if a is None or b is None else abs((b - a + 180) % 360 - 180)


def interp(samples, t):
    times = [s["t"] for s in samples]
    i = bisect.bisect_left(times, t)
    if i <= 0:
        return samples[0]
    if i >= len(samples):
        return samples[-1]
    a, b = samples[i - 1], samples[i]
    f = (t - a["t"]) / ((b["t"] - a["t"]) or 1)
    yaw = None
    if a["yaw"] is not None and b["yaw"] is not None:
        yaw = a["yaw"] + ((b["yaw"] - a["yaw"] + 180) % 360 - 180) * f
    return {"t": t, "lat": a["lat"] + (b["lat"] - a["lat"]) * f, "lon": a["lon"] + (b["lon"] - a["lon"]) * f,
            "alt": a["alt"] + (b["alt"] - a["alt"]) * f, "yaw": yaw}


def summarize(clip):
    samples, source = telemetry(clip)
    if len(samples) < 2:
        return None
    xy = local_xy(samples)
    xs, ys = zip(*xy)
    unwrapped, acc = [], 0.0
    for i in range(1, len(samples)):
        a, b = samples[i - 1]["yaw"], samples[i]["yaw"]
        if a is not None and b is not None:
            acc += (b - a + 180) % 360 - 180
        unwrapped.append(acc)
    alts = [s["alt"] for s in samples]
    return {
        "clip": clip.name, "source": source, "samples": len(samples),
        "duration_s": round(samples[-1]["t"] - samples[0]["t"], 1),
        "path_m": round(sum(math.dist(xy[i], xy[i + 1]) for i in range(len(xy) - 1)), 1),
        "extent_m": round(max(max(xs) - min(xs), max(ys) - min(ys)), 1),
        "alt_range_m": round(max(alts) - min(alts), 1),
        "yaw_sweep_deg": round((max(unwrapped) - min(unwrapped)) if unwrapped else 0.0),
    }


# ---------- inputs and frames ----------

def expand_inputs(paths):
    videos, photos = [], []
    for raw in paths:
        p = Path(raw).expanduser().resolve()
        if p.is_dir():
            photos += sorted(f for f in p.iterdir() if f.suffix.lower() in PHOTO_EXT)
            videos += sorted(f for f in p.iterdir() if f.suffix.lower() in VIDEO_EXT)
        elif p.suffix.lower() in VIDEO_EXT:
            videos.append(p)
        elif p.suffix.lower() in PHOTO_EXT:
            photos.append(p)
        else:
            die(f"not a video, photo or folder: {raw}")
    if not videos and not photos:
        die("no videos or photos found in the inputs")
    return videos, photos


def duration(clip):
    out = subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", str(clip)],
                         capture_output=True, text=True).stdout.strip()
    try:
        return float(out)
    except ValueError:
        return 0.0


def sharpness(path):
    import cv2
    img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if img is None:
        return 0.0
    img = cv2.resize(img, (960, max(1, int(960 * img.shape[0] / img.shape[1]))), interpolation=cv2.INTER_AREA)
    return float(cv2.Laplacian(img, cv2.CV_64F).var())


def extract(clip, dest, prefix, step, samples=None, min_move=0.0, min_turn=0.0):
    """Keep the sharpest frame in every `step` seconds; with GPS, also skip frames taken while hovering."""
    import numpy as np
    candidate_fps = max(2.0, min(8.0, 3.0 / step))
    tmp = Path(tempfile.mkdtemp(prefix="twinprint-", dir=dest))
    try:
        subprocess.run(["ffmpeg", "-v", "error", "-hwaccel", "videotoolbox", "-i", str(clip),
                        "-vf", f"fps={candidate_fps}", "-q:v", "2", str(tmp / "c_%06d.jpg")], check=True)
        scored = [((int(p.stem[2:]) - 1) / candidate_fps, p, sharpness(p)) for p in sorted(tmp.glob("c_*.jpg"))]
        clip_median = float(np.median([g[2] for g in scored])) if scored else 0.0
        buckets = {}
        for item in scored:
            buckets.setdefault(int(item[0] // step), []).append(item)
        kept, last = [], None
        for k in sorted(buckets):
            group = buckets[k]
            t, p, s = max(group, key=lambda g: g[2])
            if s < 0.35 * clip_median:
                continue
            pos = interp(samples, samples[0]["t"] + t) if samples else None
            if pos and last:
                a, b = local_xy([last, pos])
                if math.dist(a, b) < min_move and yaw_delta(last["yaw"], pos["yaw"]) < min_turn:
                    continue
            name = f"{prefix}_{len(kept):04d}.jpg"
            shutil.move(str(p), dest / name)
            kept.append((name, t, pos))
            last = pos or last
        return kept, len(scored)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def photo_has_gps(photo):
    out = subprocess.run(["exiftool", "-n", "-s3", "-GPSLatitude", str(photo)], capture_output=True, text=True).stdout
    return bool(out.strip())


def creation_time(clip):
    out = subprocess.run(["exiftool", "-n", "-s3", "-CreateDate", str(clip)], capture_output=True, text=True).stdout.strip()
    try:
        return time.mktime(time.strptime(out, "%Y:%m:%d %H:%M:%S"))
    except ValueError:
        return os.path.getmtime(clip)


def write_gps_exif(images_dir, rows):
    args = []
    for name, t, pos, start, model in rows:
        stamp = start + t
        if model:
            args += [f"-Model={model}", f"-Make={model.split()[0]}"]
        args += [
                 f"-GPSLatitude={abs(pos['lat']):.8f}", f"-GPSLatitudeRef={'N' if pos['lat'] >= 0 else 'S'}",
                 f"-GPSLongitude={abs(pos['lon']):.8f}", f"-GPSLongitudeRef={'E' if pos['lon'] >= 0 else 'W'}",
                 f"-GPSAltitude={abs(pos['alt']):.3f}", f"-GPSAltitudeRef={'0' if pos['alt'] >= 0 else '1'}",
                 f"-DateTimeOriginal={time.strftime('%Y:%m:%d %H:%M:%S', time.localtime(stamp))}",
                 f"-SubSecTimeOriginal={int((stamp % 1) * 1000):03d}",
                 str(images_dir / name), "-execute"]
    argfile = images_dir.parent / "exif.args"
    argfile.write_text("\n".join(args) + "\n")
    subprocess.run(["exiftool", "-@", str(argfile), "-common_args", "-q", "-q", "-overwrite_original"], check=True)
    argfile.unlink()


def gather_frames(videos, photos, images, step, max_frames, use_gps, min_move=0.4, min_turn=3.0):
    """Fill `images` with frames from the videos plus copies of the photos. Returns (clips summary, gps rows)."""
    total = sum(duration(v) for v in videos)
    if total and total / step > max_frames:
        step = total / max_frames
        log(f"spacing frames {step:.2f}s apart to stay under {max_frames}")
    clips, rows = [], []
    for i, clip in enumerate(videos):
        samples = telemetry(clip)[0] if use_gps else []
        if use_gps and len(samples) < 2:
            log(f"{clip.name}: no GPS in this clip, using it without positions")
            samples = []
        log(f"{clip.name}: picking sharp frames")
        kept, n = extract(clip, images, f"v{i:02d}", step, samples or None, min_move, min_turn)
        log(f"  kept {len(kept)} of {n}")
        if samples:
            start, model = creation_time(clip), camera_model(clip)
            rows += [(name, t, pos, start, model) for name, t, pos in kept]
        clips.append({**(summarize(clip) or {"clip": clip.name}), "frames": len(kept)})
    for j, photo in enumerate(photos):
        shutil.copy2(photo, images / f"p{j:04d}{photo.suffix.lower()}")
    if photos:
        clips.append({"clip": f"{len(photos)} photos", "frames": len(photos)})
    return clips, rows


# ---------- engines ----------

def model_viewer_js():
    """The 3D viewer library, fetched once and checked against a pinned hash."""
    import hashlib
    import urllib.request
    path = CACHE / "model-viewer.min.js"
    url, digest = MODEL_VIEWER
    if not path.exists() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
        CACHE.mkdir(parents=True, exist_ok=True)
        log("downloading the 3D viewer library (once)")
        with urllib.request.urlopen(url, timeout=60) as resp:
            data = resp.read()
        if hashlib.sha256(data).hexdigest() != digest:
            die("the downloaded 3D viewer library doesn't match its pinned hash; not using it")
        path.write_bytes(data)
    return path


def objcap_binary():
    cache = CACHE
    binary = cache / "objcap"
    src = HERE / "objcap.swift"
    if not binary.exists() or binary.stat().st_mtime < src.stat().st_mtime:
        cache.mkdir(parents=True, exist_ok=True)
        log("building the Object Capture helper (once)")
        subprocess.run(["swiftc", "-O", "-o", str(binary), str(src)], check=True)
    return binary


def run_objcap(images, out_dir, detail, mask):
    code = objcap_once(images, out_dir, detail, mask, [])
    if code != 0 or not any((out_dir / "obj").glob("*.obj")):
        log("first attempt failed; retrying with unordered frame matching")
        shutil.rmtree(out_dir / "obj", ignore_errors=True)
        (out_dir / "model.usdz").unlink(missing_ok=True)
        code = objcap_once(images, out_dir, detail, mask, ["--unordered"])
    return code


def objcap_once(images, out_dir, detail, mask, extra):
    out_dir.mkdir(parents=True, exist_ok=True)
    cmd = [str(objcap_binary()), str(images), str(out_dir / "model.usdz"), str(out_dir / "obj"), detail, *extra]
    if not mask:
        cmd.append("--no-mask")
    with open(out_dir / "objcap.log", "a") as fh:
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        shown = -10
        for line in proc.stdout:
            if line.startswith("progress "):
                pct = int(line.split()[1])
                if pct >= shown + 10:
                    log(f"  Object Capture {pct}%")
                    shown = pct
            elif "Warning (secondary thread)" not in line:
                fh.write(line)
        return proc.wait()


def obj_to_glb(obj_dir, glb):
    import trimesh
    obj = next(obj_dir.glob("*.obj"), None)
    if not obj:
        return False
    scene = trimesh.load(obj, process=False)
    scene.export(glb)
    return True


def run_odm(out, profile, extra):
    cmd = ["docker", "run", "--rm", "-v", f"{out}:/datasets", ODM_IMAGE, "--project-path", "/datasets", "project",
           "--gltf", "--orthophoto-png", "--auto-boundary", "--use-3dmesh",
           "--max-concurrency", str(os.cpu_count() or 4), *MAP_PROFILES[profile], *extra]
    log("OpenDroneMap: " + " ".join(cmd[cmd.index(ODM_IMAGE) + 1:]))
    with open(out / "odm.log", "w") as fh:
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        stage = None
        for line in proc.stdout:
            fh.write(line)
            m = re.search(r"Running (\w+) stage", line)
            if m and m.group(1) != stage:
                stage = m.group(1)
                log(f"  stage: {stage}")
        return proc.wait()


# ---------- outputs and viewer ----------

OUTPUTS = {
    "model_glb": ["scan/model.glb", "project/odm_texturing/odm_textured_model_geo.glb"],
    "model_usdz": ["scan/model.usdz"],
    "model_obj": ["project/odm_texturing/odm_textured_model_geo.obj"],
    "ortho_png": ["project/odm_orthophoto/odm_orthophoto.png"],
    "ortho_tif": ["project/odm_orthophoto/odm_orthophoto.tif"],
    "pointcloud": ["project/odm_georeferencing/odm_georeferenced_model.laz"],
    "report_pdf": ["project/odm_report/report.pdf"],
}


def collect(out):
    found = {}
    for key, options in OUTPUTS.items():
        for rel in options:
            if (out / rel).exists():
                found[key] = rel
                break
    job_file = out / "job.json"
    pr = json.loads(job_file.read_text()).get("print") if job_file.exists() else None
    for key, field in (("print_stl", "stl"), ("print_3mf", "threemf"), ("print_glb", "preview")):
        if pr and pr.get(field) and (out / pr[field]).exists():
            found[key] = pr[field]
    return found


def load_job(out):
    path = out / "job.json"
    if not path.exists():
        die(f"{out} isn't a twinprint job folder (no job.json)")
    return json.loads(path.read_text())


def save_job(out, job):
    (out / "job.json").write_text(json.dumps(job, indent=2))
    job["outputs"] = collect(out)
    (out / "job.json").write_text(json.dumps(job, indent=2))
    safe = json.dumps(job).replace("<", "\\u003c").replace(">", "\\u003e").replace("&", "\\u0026")
    (out / "index.html").write_text((HERE / "viewer.html").read_text().replace("/*JOB*/null", safe))
    shutil.copy(model_viewer_js(), out / "model-viewer.min.js")


class ViewerHandler(http.server.SimpleHTTPRequestHandler):
    """Serves only the viewer and the job's outputs, and only to a browser that asked for 127.0.0.1."""

    allowed = set()
    hosts = set()

    def log_message(self, *a):
        pass

    def list_directory(self, path):
        self.send_error(404)

    def send_head(self):
        path = urllib.parse.unquote(self.path.split("?", 1)[0].split("#", 1)[0]).lstrip("/") or "index.html"
        if self.headers.get("Host") not in self.hosts or path not in self.allowed:
            self.send_error(404)
            return None
        return super().send_head()


ViewerHandler.extensions_map = {**http.server.SimpleHTTPRequestHandler.extensions_map,
                                ".glb": "model/gltf-binary", ".usdz": "model/vnd.usdz+zip", ".3mf": "model/3mf",
                                ".stl": "model/stl"}


def serve(out, port, outputs):
    ViewerHandler.allowed = {"index.html", "model-viewer.min.js", *outputs}
    srv = http.server.ThreadingHTTPServer(("127.0.0.1", port), functools.partial(ViewerHandler, directory=str(out)))
    bound = srv.server_address[1]
    ViewerHandler.hosts = {f"127.0.0.1:{bound}", f"localhost:{bound}"}
    return srv, f"http://127.0.0.1:{bound}/"


# ---------- print ----------

def parse_scale(text):
    m = re.fullmatch(r"\s*1\s*:\s*([\d.]+)\s*", text or "")
    if not m:
        die(f"--scale looks like 1:200, not {text!r}")
    return 1.0 / float(m.group(1))


def make_printable(src, up, size_mm, scale, base_mm, name, dest, resolution=320):
    import numpy as np
    import pymeshlab
    import trimesh

    ms = pymeshlab.MeshSet()
    ms.load_new_mesh(str(src))
    ms.meshing_remove_duplicate_vertices()
    ms.meshing_remove_unreferenced_vertices()
    ms.meshing_repair_non_manifold_edges()
    ms.meshing_repair_non_manifold_vertices()
    ms.meshing_close_holes(maxholesize=2000, selfintersection=False)
    tmp = dest / f".{name}-repaired.ply"
    ms.save_current_mesh(str(tmp), save_vertex_color=False, save_wedge_texcoord=False, save_textures=False)
    mesh = trimesh.load(tmp, force="mesh", process=True)
    tmp.unlink()
    parts = mesh.split(only_watertight=False)
    if len(parts) > 1:
        mesh = max(parts, key=lambda m: len(m.faces))
        log(f"kept the main piece, dropped {len(parts) - 1} loose fragments")
    method = "repaired"
    if not mesh.is_watertight:
        log("mesh still has gaps; rebuilding it as a solid")
        pitch = float(mesh.extents.max()) / resolution
        mesh = mesh.voxelized(pitch).fill().marching_cubes
        mesh.apply_scale(pitch)
        trimesh.smoothing.filter_taubin(mesh, iterations=10)
        method = "rebuilt"

    if up.startswith("auto"):
        # Rest it on a stable side, preferring the one nearest the scan's own idea of up.
        hint = np.array({"auto": [0, 1, 0], "auto-z": [0, 0, 1]}[up], float)
        # The scan's vertical axis is usually right even when its sign is flipped.
        transforms, probs = trimesh.poses.compute_stable_poses(mesh, n_samples=1)
        likely = [i for i, pr in enumerate(probs) if pr >= 0.05 * max(probs)]
        dots = {i: float((transforms[i][:3, :3] @ hint)[2]) for i in likely}
        upright = [i for i in likely if dots[i] >= 0.95] or [i for i in likely if dots[i] <= -0.95]
        best = max(upright, key=lambda i: probs[i]) if upright else int(np.argmax(probs))
        mesh.apply_transform(transforms[best])
    else:
        axes = {"x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}
        up_vec = np.array(axes[up.lstrip("-+")], float) * (-1 if up.startswith("-") else 1)
        mesh.apply_transform(trimesh.geometry.align_vectors(up_vec, [0, 0, 1]))

    flat = trimesh.bounds.oriented_bounds_2D(mesh.vertices[:, :2])[0]
    square = np.eye(4)
    square[:2, :2], square[:2, 3] = flat[:2, :2], flat[:2, 2]
    mesh.apply_transform(square)
    raw_mm = float(mesh.extents.max()) * 1000.0
    mesh.apply_scale((size_mm / float(mesh.extents.max())) if size_mm else scale * 1000.0)
    mesh.apply_translation(-mesh.bounds[0])
    if base_mm > 0:
        span = float(mesh.extents.max()) * 4
        below = trimesh.creation.box(extents=[span, span, 2 * base_mm])
        below.apply_translation([*mesh.centroid[:2], 0])
        cut = trimesh.boolean.difference([mesh, below], engine="manifold") if mesh.is_watertight else \
            trimesh.intersections.slice_mesh_plane(mesh, plane_normal=[0, 0, 1], plane_origin=[0, 0, base_mm], cap=True)
        if cut is not None and len(cut.faces):
            mesh = cut
    if size_mm and abs(float(mesh.extents.max()) - size_mm) > 0.05:
        mesh.apply_scale(size_mm / float(mesh.extents.max()))
    mesh.apply_translation([-mesh.bounds[:, 0].mean(), -mesh.bounds[:, 1].mean(), -mesh.bounds[0][2]])
    trimesh.repair.fix_normals(mesh)

    stl, threemf, preview = dest / f"{name}.stl", dest / f"{name}.3mf", dest / f"{name}.glb"
    mesh.export(stl)
    mesh.export(threemf)
    shown = mesh.copy()
    shown.visual = trimesh.visual.ColorVisuals(shown, face_colors=[196, 196, 190, 255])
    shown.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))
    shown.export(preview)
    return {
        "stl": stl, "threemf": threemf, "preview": preview, "method": method, "watertight": bool(mesh.is_watertight),
        "size_mm": [round(float(v), 1) for v in mesh.extents], "faces": len(mesh.faces),
        "volume_cm3": round(float(mesh.volume) / 1000.0, 1) if mesh.is_watertight else None,
        "raw_longest_mm": round(raw_mm, 1),
    }


# ---------- commands ----------

def prepare_out(out, resume):
    if (out / "job.json").exists() and not resume:
        die(f"{out} already holds a job; pick a new -o or pass --resume")
    if resume and not (out / "job.json").exists():
        die(f"nothing to resume in {out}")
    out.mkdir(parents=True, exist_ok=True)


def cmd_scan(a):
    out = Path(a.out).expanduser().resolve()
    prepare_out(out, a.resume)
    images = out / "frames"
    job = load_job(out) if a.resume else {"kind": "scan", "title": a.title or Path(a.inputs[0]).stem, "up": "y"}
    if not (a.resume and images.exists() and any(images.iterdir())):
        videos, photos = expand_inputs(a.inputs)
        images.mkdir(parents=True, exist_ok=True)
        job["clips"], _ = gather_frames(videos, photos, images, a.step, a.max_frames, use_gps=False)
        save_job(out, job)
    job["frames"] = len([p for p in images.iterdir() if p.suffix.lower() in PHOTO_EXT])
    if job["frames"] < 20:
        die(f"only {job['frames']} usable frames; record a longer, slower circle around the object")
    job["detail"] = a.detail
    log(f"Object Capture on {job['frames']} frames ({a.detail} detail)")
    started = time.time()
    code = run_objcap(images, out / "scan", a.detail, not a.no_mask)
    job["minutes"] = round((time.time() - started) / 60, 1)
    if code != 0 or not obj_to_glb(out / "scan" / "obj", out / "scan" / "model.glb"):
        save_job(out, job)
        die("Object Capture couldn't build a model. It needs the camera to move around the object: circle it "
            "slowly at two heights, or add frames with a lower --step. Log: " + str(out / "scan" / "objcap.log"))
    save_job(out, job)
    log(f"done in {job['minutes']} min. Next: twinprint print {shlex.quote(str(out))} --size <longest side in mm>")
    if a.size:
        cmd_print(argparse.Namespace(target=str(out), size=a.size, scale=None, up=None, base=1.0, name=None,
                                     send=a.send, no_open=True))
    if not a.no_open:
        cmd_view(argparse.Namespace(out=str(out), port=0, no_open=False))


def cmd_map(a):
    out = Path(a.out).expanduser().resolve()
    prepare_out(out, a.resume)
    images = out / "project" / "images"
    job = load_job(out) if a.resume else {"kind": "map", "title": a.title or Path(a.inputs[0]).stem, "up": "z",
                                          "profile": a.profile}
    if not (a.resume and images.exists() and any(images.iterdir())):
        videos, photos = expand_inputs(a.inputs)
        images.mkdir(parents=True, exist_ok=True)
        job["clips"], rows = gather_frames(videos, photos, images, a.step, a.max_frames, use_gps=True,
                                           min_move=a.min_move, min_turn=a.min_turn)
        if rows:
            write_gps_exif(images, rows)
        job["georeferenced"] = bool(rows) or any(photo_has_gps(ph) for ph in photos[:5])
        save_job(out, job)
    job["frames"] = len([p for p in images.iterdir() if p.suffix.lower() in PHOTO_EXT])
    if job["frames"] < 20:
        die(f"only {job['frames']} usable frames; fly slower or longer, or lower --step")
    if a.frames_only:
        save_job(out, job)
        log(f"{job['frames']} frames ready in {images}")
        return
    started = time.time()
    code = run_odm(out, a.profile, a.odm_args or [])
    job["minutes"] = round((time.time() - started) / 60, 1)
    save_job(out, job)
    if code != 0:
        tail = "".join((out / "odm.log").read_text(errors="ignore").splitlines(True)[-15:])
        die(f"OpenDroneMap failed (exit {code}); last lines of {out / 'odm.log'}:\n{tail}")
    log(f"done in {job['minutes']} min: " + ", ".join(job["outputs"]))
    if not a.no_open:
        cmd_view(argparse.Namespace(out=str(out), port=0, no_open=False))


def cmd_print(a):
    target = Path(a.target).expanduser().resolve()
    if not (a.size or a.scale):
        die("give the real size: --size <longest side in mm>, or --scale 1:N for a georeferenced map")
    if target.is_dir():
        job = load_job(target)
        if job["kind"] == "scan":
            src = next((target / "scan" / "obj").glob("*.obj"), None)
        else:
            src = target / "project" / "odm_texturing" / "odm_textured_model_geo.obj"
        if not src or not src.exists():
            die("this job has no 3D model yet")
        up = a.up or ("z" if job["kind"] == "map" else "auto")
        dest = target / "print"
        name = a.name or re.sub(r"[^A-Za-z0-9-]+", "-", job["title"]).strip("-").lower() or "model"
    else:
        job, src, up, dest = None, target, a.up or "auto", target.parent
        name = a.name or target.stem + "-print"
    if a.scale and not a.size and not (job and job.get("kind") == "map" and job.get("georeferenced")):
        die("--scale needs a model in real metres (a map made from GPS footage); use --size instead")
    dest.mkdir(parents=True, exist_ok=True)
    log(f"making {src.name} printable (up axis {up})")
    r = make_printable(src, up, a.size, parse_scale(a.scale) if a.scale and not a.size else None, a.base, name, dest)
    fits = all(s <= b for s, b in zip(sorted(r["size_mm"]), sorted(BED_MM)))
    log(f"{r['stl'].name} + {r['threemf'].name}: {r['size_mm'][0]} x {r['size_mm'][1]} x {r['size_mm'][2]} mm, "
        f"{'closed' if r['watertight'] else 'NOT closed'} mesh ({r['method']}), {r['faces']} faces"
        + (f", {r['volume_cm3']} cm³" if r["volume_cm3"] else ""))
    if not fits:
        log(f"warning: larger than a {int(BED_MM[0])} mm bed; lower --size or split it in the slicer")
    if job:
        job["print"] = {k: (str(v.relative_to(target)) if isinstance(v, Path) else v) for k, v in r.items()}
        job["print"]["up"] = up
        save_job(target, job)
    if a.send:
        handoff = os.environ.get("TWINPRINT_HANDOFF")
        if handoff:
            parts = shlex.split(handoff)
            cmd = [part.replace("{}", str(r["threemf"])) for part in parts]
            if not any("{}" in part for part in parts):
                cmd.append(str(r["threemf"]))
            log("handing off: " + " ".join(shlex.quote(c) for c in cmd))
            subprocess.run(cmd, check=False)
        else:
            subprocess.run(["open", str(r["threemf"])], check=False)
    return r


def cmd_view(a):
    out = Path(a.out).expanduser().resolve()
    job = load_job(out)
    save_job(out, job)
    srv, url = serve(out, a.port, job["outputs"].values())
    log(f"viewer at {url}  (Ctrl-C to stop)")
    if not a.no_open:
        threading.Timer(0.5, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


def cmd_info(a):
    for c in a.clips:
        s = summarize(Path(c).expanduser())
        if not s:
            print(f"{Path(c).name}: no GPS (fine for `scan`; `map` will run without georeferencing)")
            continue
        kind = "circling" if s["yaw_sweep_deg"] >= 300 and s["extent_m"] < 80 else (
            "hover" if s["path_m"] < 5 else "pass")
        print(f"{s['clip']}: {s['duration_s']}s, path {s['path_m']} m, {s['extent_m']} m across, "
              f"height change {s['alt_range_m']} m, turned {s['yaw_sweep_deg']}°, looks like: {kind}")


def main():
    p = argparse.ArgumentParser(prog="twinprint", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("scan", help="3D model of an object with Apple Object Capture")
    s.add_argument("inputs", nargs="+", help="videos, photos or folders of them")
    s.add_argument("-o", "--out", required=True)
    s.add_argument("--title")
    s.add_argument("--detail", choices=["preview", "reduced", "medium", "full"], default="medium")
    s.add_argument("--step", type=float, default=0.25, help="seconds between kept video frames (default 0.25)")
    s.add_argument("--max-frames", type=int, default=250)
    s.add_argument("--no-mask", action="store_true", help="keep the surroundings, not just the object")
    s.add_argument("--size", type=float, help="also make a print at this longest side in mm")
    s.add_argument("--send", action="store_true", help="with --size, hand the print to $TWINPRINT_HANDOFF")
    s.add_argument("--resume", action="store_true", help="reuse frames already in OUT")
    s.add_argument("--no-open", action="store_true")
    s.set_defaults(fn=cmd_scan)

    m = sub.add_parser("map", help="map + 3D model of an area with OpenDroneMap (needs Docker)")
    m.add_argument("inputs", nargs="+", help="drone videos (GPS read from the file or .SRT), photos or folders")
    m.add_argument("-o", "--out", required=True)
    m.add_argument("--title")
    m.add_argument("--profile", choices=MAP_PROFILES, default="default")
    m.add_argument("--step", type=float, default=0.5, help="seconds between kept video frames (default 0.5)")
    m.add_argument("--max-frames", type=int, default=500)
    m.add_argument("--min-move", type=float, default=0.4, help="metres moved before keeping another frame")
    m.add_argument("--min-turn", type=float, default=3.0, help="degrees turned before keeping another frame")
    m.add_argument("--frames-only", action="store_true")
    m.add_argument("--resume", action="store_true", help="reuse frames already in OUT")
    m.add_argument("--no-open", action="store_true")
    m.add_argument("--odm-args", nargs=argparse.REMAINDER, help="extra OpenDroneMap flags; must come last")
    m.set_defaults(fn=cmd_map)

    r = sub.add_parser("print", help="closed, flat-based STL + 3MF at a real size")
    r.add_argument("target", help="a job folder, or any .obj/.ply/.stl/.glb mesh")
    r.add_argument("--size", type=float, help="longest side of the print in mm")
    r.add_argument("--scale", help="scale for real-size models, e.g. 1:200")
    r.add_argument("--up", choices=["auto", "auto-z", "x", "y", "z", "-x", "-y", "-z"],
                   help="model axis that points up (default: resting on its most stable side)")
    r.add_argument("--base", type=float, default=1.0, help="mm cut off the bottom for a flat base (0 = none)")
    r.add_argument("--name")
    r.add_argument("--send", action="store_true", help="hand the 3MF to $TWINPRINT_HANDOFF, or open it")
    r.set_defaults(fn=cmd_print)

    v = sub.add_parser("view", help="open the 3D viewer for a job")
    v.add_argument("out")
    v.add_argument("--port", type=int, default=0)
    v.add_argument("--no-open", action="store_true", help="serve without opening a browser")
    v.set_defaults(fn=cmd_view)

    i = sub.add_parser("info", help="what a drone flight covered, from its GPS")
    i.add_argument("clips", nargs="+")
    i.set_defaults(fn=cmd_info)

    a = p.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
