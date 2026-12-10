#!/usr/bin/env python3
"""Five-position testbench collection; Python standard library only.

Run ON THE LATTEPANDA (an SSH terminal is fine). The mast server owns the camera;
this tool uses its existing HTTP API and saves PNGs on the LattePanda. It does not
open another video capture or change calibration. Dataset capture temporarily
pauses detection, then restores the previous detection mode after each scene.
"""
import argparse
import datetime
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import struct
import time
import urllib.parse
import urllib.request
import uuid

KINDS = ("marker", "block", "stack3")
POSITIONS = ("near_center", "mid_center", "far_center", "top_left_edge", "bottom_left_edge")
PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"


def write_json(path, data):
    path = Path(path)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n")
    temporary.replace(path)


def fingerprint(data):
    return hashlib.sha256(json.dumps(data, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def calibration_values(status):
    intr = status.get("intrinsics")
    if not intr:
        raise RuntimeError("No intrinsics loaded. Start the server with the original calibration.")
    return {key: intr[key] for key in ("camera_matrix", "dist_coeffs", "image_size")}


def conditions(config, status):
    return {"camera": config["camera"], "aruco": config["aruco"], "table": config["table"],
            "objects": config["objects"], "intrinsics": calibration_values(status)}


def ground_truth(kind, height):
    n = {"marker": 0, "block": 1, "stack3": 3}[kind]
    return {
        "physical_block_count": n,
        "bare_marker_count": 1 if kind == "marker" else 0,
        "block_center_z_mm": [(i + 0.5) * height for i in range(n)],
        "horizontal_top_face_marker_z_mm": [(i + 1) * height for i in range(n)],
        "vertical_side_face_marker_z_mm": [(i + 0.5) * height for i in range(n)],
        "bare_marker_z_mm": 0.0 if kind == "marker" else None,
        "x_y_mm": None, "yaw_deg": None, "visible_faces": None,
        "assumptions": "Marker flat on table, or flat blocks stacked directly from table; no gaps. "
                       "Face heights are geometry, not a claim that every face is visible. "
                       "X/Y and yaw are unmeasured; position names are camera-view labels.",
    }


def observed_optics(device):
    # Read-only and tolerant of controls not exposed by a fixed-focus camera.
    fd = os.open(device, os.O_RDONLY | os.O_NONBLOCK)
    result = {"device": device}
    try:
        for name, offset in (("focus_auto", 12), ("focus_absolute", 10), ("zoom_absolute", 13)):
            data = bytearray(struct.pack("=Ii", 0x009a0900 + offset, 0))
            try:
                fcntl.ioctl(fd, 0xc008561b, data, True)
                result[name] = struct.unpack("=Ii", data)[1]
            except OSError:
                result[name] = None
        return result
    finally:
        os.close(fd)


class API:
    def __init__(self, url):
        parsed = urllib.parse.urlsplit(url)
        if parsed.scheme != "http" or parsed.hostname not in ("127.0.0.1", "localhost", "::1"):
            raise ValueError("Run this tool on the LattePanda, using its localhost server URL")
        self.url = url.rstrip("/")
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def request(self, route, post=False):
        req = urllib.request.Request(self.url + route, data=b"" if post else None,
                                     headers={"Cache-Control": "no-cache"})
        with self.opener.open(req, timeout=15) as response:
            return json.load(response)

    def get(self, route):
        return self.request(route)

    def post(self, route):
        return self.request(route, True)


def assert_camera(status):
    if not status.get("camera", {}).get("opened"):
        raise RuntimeError("Camera is not open; capture was not started")
    if status.get("mode") == "calibrate":
        raise RuntimeError("Finish or cancel calibration before capturing a dataset")
    if status.get("block_stream", {}).get("running"):
        raise RuntimeError("Stop match publishing before dataset capture")


def next_frame(api, previous, timeout=5):
    deadline = time.monotonic() + timeout
    while True:
        status = api.get("/status")
        assert_camera(status)
        frames = status["stats"]["frames"]
        if frames < previous:
            raise RuntimeError("Frame counter went backwards: server may have restarted")
        if frames > previous:
            return status
        if time.monotonic() >= deadline:
            raise RuntimeError("No fresh frame received; scene remains incomplete")
        time.sleep(0.03)


class Dataset:
    def __init__(self, root, api, height, read_optics):
        self.root = Path(root).expanduser().resolve()
        self.api = api
        self.height = height
        self.read_optics = read_optics
        config, status = api.get("/config"), api.get("/status")
        assert_camera(status)
        if config.get("detection", {}).get("draw", True):
            raise RuntimeError("Annotations are enabled. Restart with config/testbench-capture.json first.")
        self.signature = fingerprint(conditions(config, status))
        self.baseline_optics = read_optics()
        if self.baseline_optics.get("focus_auto") != 0:
            print("Optics are observed only; focus was NOT changed. Reported autofocus:", self.baseline_optics.get("focus_auto"), flush=True)
        self.root.mkdir(parents=True, exist_ok=True)
        path = self.root / "session.json"
        if path.exists():
            self.session = json.loads(path.read_text())
            if (self.session["conditions_sha256"] != self.signature or
                    self.session["optics"] != self.baseline_optics or
                    self.session["block_height_mm"] != height):
                raise RuntimeError("Capture settings differ from this existing dataset; use a NEW output folder.")
        else:
            if list(self.root.iterdir()):
                raise RuntimeError("Output folder is not empty and has no session.json; use another folder")
            self.session = dict(schema_version=1, dataset_id=uuid.uuid4().hex,
                                reported_latte_wall_time=datetime.datetime.now().astimezone().isoformat(),
                                optics_policy="observe_only_no_camera_controls_changed",
                                conditions_sha256=self.signature, optics=self.baseline_optics,
                                block_height_mm=height, scene_types=list(KINDS),
                                suggested_positions=list(POSITIONS), cases=[],
                                purpose="Offline comparison of identical full-resolution frames. "
                                        "X/Y and yaw truth are unknown; heights and physical counts are labelled.")
            write_json(self.root / "config.json", config)
            write_json(self.root / "intrinsics.json", status["intrinsics"])
            write_json(self.root / "initial-status.json", status)
            self.save()

    def save(self):
        write_json(self.root / "session.json", self.session)

    def check_conditions(self, status):
        if fingerprint(conditions(self.api.get("/config"), status)) != self.signature:
            raise RuntimeError("Server configuration or calibration changed during capture")
        if self.read_optics() != self.baseline_optics:
            raise RuntimeError("Focus/zoom changed during capture; use a new dataset after checking optics")

    def capture(self, kind, position, count, interval, notes="", plan_scene_id=None):
        if kind not in KINDS or not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", position):
            raise ValueError("Use: marker|block|stack3 POSITION; position accepts letters, digits, _ and -")
        before = self.api.get("/status")
        assert_camera(before)
        self.check_conditions(before)
        number = len(self.session['cases']) + 1
        while True:
            case_id = f"{number:03d}-{kind}-{position}"
            folder = self.root / case_id
            if not folder.exists():
                break
            number += 1
        folder.mkdir()
        case = dict(id=case_id, kind=kind, position_label=position, notes=notes,
                    status="capturing", requested_images=count, images=[], plan_scene_id=plan_scene_id,
                    ground_truth=ground_truth(kind, self.height), initial_status=before,
                    frame_counter_note="Counters bracket snapshot requests; not exact image timestamps. "
                                       "Each request waits for a newer frame than the previous request's upper bound.")
        self.session["cases"].append({"id": case_id, "kind": kind, "position": position,
                                      "status": "capturing", "plan_scene_id": plan_scene_id, "metadata": case_id + "/case.json"})
        entry = self.session["cases"][-1]
        write_json(folder / "case.json", case)
        self.save()
        previous_mode = before["mode"]
        paused = False
        started = time.monotonic()
        hashes = set()
        try:
            # Pausing detection leaves the camera/producer running. draw=false prevents HUD too.
            paused = True
            self.api.post("/stop")
            last = next_frame(self.api, before["stats"]["frames"])
            deadline = time.monotonic()
            for i in range(count):
                time.sleep(max(0, deadline - time.monotonic()))
                low = next_frame(self.api, last["stats"]["frames"])
                if low["mode"] != "idle":
                    raise RuntimeError("Detection mode changed during capture; leave the UI controls alone")
                path = folder / f"frame-{i + 1:03d}.png"
                capture_started = time.monotonic() - started
                self.api.post("/snapshot?" + urllib.parse.urlencode({"path": str(path)}))
                high = self.api.get("/status")
                assert_camera(high)
                if high["mode"] != "idle" or high["stats"]["frames"] < low["stats"]["frames"]:
                    raise RuntimeError("Server mode or frame counter changed unexpectedly")
                data = path.read_bytes()
                if len(data) < 24 or data[:8] != PNG_SIGNATURE:
                    raise RuntimeError("Snapshot is not a valid PNG header")
                width, height = struct.unpack(">II", data[16:24])
                expected = tuple(calibration_values(low)["image_size"])
                if (width, height) != expected or (width, height) != (low["camera"]["width"], low["camera"]["height"]):
                    raise RuntimeError(f"Image size {width}x{height} does not match camera/calibration {expected}")
                digest = hashlib.sha256(data).hexdigest()
                case["images"].append(dict(file=path.name, width=width, height=height, sha256=digest,
                                           identical_pixels_to_earlier_image=digest in hashes,
                                           request_elapsed_s=capture_started,
                                           frame_counter_before=low["stats"]["frames"],
                                           frame_counter_after=high["stats"]["frames"]))
                hashes.add(digest)
                last = high
                write_json(folder / "case.json", case)
                print(f"  {i + 1}/{count} saved", flush=True)
                # Space requests rather than running a catch-up burst after a slow snapshot.
                deadline = max(deadline + interval, time.monotonic())
            self.check_conditions(last)
            case["status"] = "complete"
        except BaseException as exc:
            case["status"] = "incomplete"
            case["error"] = type(exc).__name__ + ": " + str(exc)
            raise
        finally:
            case["duration_s"] = time.monotonic() - started
            write_json(folder / "case.json", case)
            entry["status"] = case["status"]
            self.save()
            if paused:
                try:
                    self.api.post("/start" if previous_mode == "detect" else "/stop")
                except Exception as exc:
                    print("Could not restore detection mode:", exc,
                          "Use the website's Start/Stop control to restore the mode.", flush=True)
        print("Saved scene:", folder)
        print("Complete scenes:", sum(c["status"] == "complete" for c in self.session["cases"]))


def prepare(args):
    project = Path(args.project).expanduser().resolve()
    source = project / args.base_config
    config = json.loads(source.read_text())
    calibration = Path(config["calibration"]["intrinsics_file"])
    if not calibration.is_absolute():
        calibration = project / calibration
    if not calibration.is_file():
        raise RuntimeError("Calibration missing: " + str(calibration))
    config["calibration"]["intrinsics_file"] = str(calibration.resolve())
    config.setdefault("detection", {})["draw"] = False
    if "block_stream" in config:
        config["block_stream"]["enabled"] = False
    target = project / args.target_config
    if target.exists() and json.loads(target.read_text()) != config:
        raise RuntimeError("Target config already exists with different contents; inspect it before replacing")
    write_json(target, config)
    print("Capture config:", target)
    print("Calibration retained:", calibration)
    print("Images will have no detection overlays; UDP block publishing is disabled.")
    print("Existing server and calibration files were not changed.")


def load_plan(path):
    plan = json.loads(Path(path).read_text())
    scenes = plan["scenes"]
    if not scenes or len({s["id"] for s in scenes}) != len(scenes):
        raise ValueError("Plan must contain unique scene IDs")
    for scene in scenes:
        if (scene["kind"] not in KINDS or
                not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", scene["position"]) or
                not isinstance(scene["frames"], int) or not 1 <= scene["frames"] <= 1000):
            raise ValueError("Invalid scene in capture plan")
    return plan


def pending_scenes(plan, session):
    complete = {c.get("plan_scene_id") for c in session["cases"] if c["status"] == "complete"}
    return [s for s in plan["scenes"] if s["id"] not in complete]


def bind_plan(dataset, plan, allow_extension=False):
    path = dataset.root / "plan.json"
    previous = json.loads(path.read_text()) if path.exists() else None
    signature = dataset.session.get("plan_sha256")
    if previous is not None and signature not in (None, fingerprint(previous)):
        raise ValueError("Saved plan signature differs; no dataset changes made")
    if previous is not None and previous != plan:
        if not allow_extension:
            raise ValueError("This dataset already uses a different plan; use --extend-plan for append-only additions")
        # Original scene IDs, order, instructions and all capture parameters stay intact.
        ignored = {"name", "positions", "scenes"}
        settings = lambda p: {k: v for k, v in p.items() if k not in ignored}
        old_scenes, new_scenes = previous["scenes"], plan["scenes"]
        old_positions, new_positions = previous.get("positions", []), plan.get("positions", [])
        if (settings(previous) != settings(plan) or
                len(new_scenes) <= len(old_scenes) or new_scenes[:len(old_scenes)] != old_scenes or
                new_positions[:len(old_positions)] != old_positions or
                len({s["id"] for s in new_scenes}) != len(new_scenes)):
            raise ValueError("An extension may only append scenes/positions; original settings and scenes cannot change")
        history = dataset.root / "plan-history"
        history.mkdir(exist_ok=True)
        backup = history / (fingerprint(previous) + ".json")
        if backup.exists() and json.loads(backup.read_text()) != previous:
            raise ValueError("Previous plan backup differs; no dataset changes made")
        if not backup.exists():
            write_json(backup, previous)
        print("Appended", len(new_scenes) - len(old_scenes), "scenes; previous plan preserved:", backup)
    elif previous is None and signature not in (None, fingerprint(plan)):
        raise ValueError("Saved plan signature differs")
    write_json(path, plan)
    dataset.session["plan_sha256"] = fingerprint(plan)
    dataset.save()


def camera_device(api, override):
    if override:
        return override
    device = str(api.get("/config")["camera"]["device"])
    return "/dev/video" + device if device.isdigit() else device


def interactive(args):
    plan = load_plan(args.plan)
    api = API(args.url)
    device = camera_device(api, args.device)
    dataset = Dataset(args.output, api, plan["block_height_mm"], lambda: observed_optics(device))
    bind_plan(dataset, plan, allow_extension=args.extend_plan)
    print("Dataset:", dataset.root)
    print("Positions refer to the CAMERA IMAGE. Keep camera, optics and four reference markers fixed.")
    print("Keep the scene stationary throughout each capture. Remove unrelated ID 13 markers.")
    print("Commands: next | list | quit. Incomplete attempts are retained and can be retried.")
    while True:
        remaining = pending_scenes(plan, dataset.session)
        if not remaining:
            print("All planned scenes complete:", len(plan["scenes"]))
            break
        scene = remaining[0]
        print("\nNext:", scene["id"], "—", scene["kind"], "—", scene["instruction"])
        try:
            command = input("Arrange scene, then type next (or list/quit): ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            break
        if command in ("quit", "q", "exit"):
            break
        if command == "list":
            pending = {s["id"] for s in remaining}
            for item in plan["scenes"]:
                print("pending" if item["id"] in pending else "complete", item["id"])
            continue
        if command != "next":
            continue
        try:
            print("Remove your hand; capture starts in 2 seconds.", flush=True)
            time.sleep(2)
            dataset.capture(scene["kind"], scene["position"], scene["frames"], args.interval,
                            scene["instruction"], plan_scene_id=scene["id"])
        except KeyboardInterrupt:
            print("Interrupted; partial scene retained.")
            break
        except Exception as exc:
            print("Scene failed:", exc, "— fix the issue, then type next to retry.")
    print("Dataset retained on this LattePanda:", dataset.root)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    p = sub.add_parser("prepare", help="create a separate server config for clean PNG capture")
    p.add_argument("--project", required=True)
    p.add_argument("--base-config", required=True)
    p.add_argument("--target-config", default="config/testbench-capture.json")
    p = sub.add_parser("capture", help="interactive scene capture; writes only to the chosen dataset folder")
    p.add_argument("--url", default="http://127.0.0.1:5000")
    p.add_argument("--output", required=True)
    p.add_argument("--device", help="override device inferred from the live server configuration")
    p.add_argument("--plan", type=Path, default=Path(__file__).parent / "plans/five_positions.json")
    p.add_argument("--extend-plan", action="store_true", help="allow appending new scenes while preserving the original plan and captures")
    p.add_argument("--interval", type=float, default=0.2)
    args = parser.parse_args()
    if args.action == "capture":
        if not math.isfinite(args.interval) or args.interval < 0.05:
            parser.error("interval must be finite and >=0.05 s")
        interactive(args)
    elif args.action == "prepare":
        prepare(args)



if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nStopped.")
    except Exception as exc:
        raise SystemExit("Error: " + str(exc))
