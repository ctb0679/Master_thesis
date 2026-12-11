"""Backends for the Gazebo simulation (sim/README in navbim_setup_log.md F):
the HTN's actions drive the simulated robot (Clearpath A300 or Waveshare UGV02,
detected from the running topics, names in sim/scripts/sim_robots.py) and its
camera feeds the detector.

  RosRobot              one rclpy node: robot pose (TF), navbim + Nav2 driving
                        (sim/scripts/navbim_goto.py), camera, turning on the spot
  RosNavigation         NavigationBackend: navigate -> drive to the room
  GazeboCameraBackend   PerceptionBackend: N camera views in the room -> VisualDetector

Kept apart from backends.py so the planner, the tests and the non-simulated
CLI never import ROS. Needs ROS Jazzy + navbim sourced and the simulation and
navigation running (a terminal opened with sim/sim_shell.sh), and the ROS
Python (/usr/bin/python3).

Room positions: the navbim room centres ("position" of the room nodes in the
navbim JSON), matched to the HTN's spaces by IFC GUID. They are the centres
navbim plans to; the HTN's own centroids are only used for its distance
bookkeeping. A centre can lie on furniture (Printer_room: a table, so navbim's
room planner refuses it as "in lethal cost") or close to a wall; then the
robot drives to the nearest point of the room's navbim map with at least
GOAL_CLEARANCE_M to anything not free (free_goal). The maps are read from the
installed navbim_bringup package (nav_model/IDAC_Model/<floor>/<room>/).

Camera: subscribed RELIABLE, depth 1. A 640x480 rgb8 image is ~0.9 MB, which
Cyclone DDS sends as many UDP fragments; with best effort (sensor_data QoS) one
lost fragment loses the whole image, and on the DGX Spark (212 KB socket
buffer) nearly all were lost: 10 images in 10 s best effort, 301 reliable.
"""

import json
import math
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image

from .backends import NavigationBackend, Observation, PerceptionBackend

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "sim" / "scripts"))
from navbim_goto import NavbimGoTo  # noqa: E402  (sim/scripts is not a package)
from sim_robots import ROBOTS, detect as detect_robot, robot as robot_profile  # noqa: E402

DEFAULT_NAV_MODEL = ROOT / "data" / "IDAC_Model_preplanned.json"
CAMERA_QOS = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
GOAL_CLEARANCE_M = 0.45   # wanted distance from a room goal to the nearest non-free map cell


def default_map_dir():
    """navbim's room maps for the IDAC model (installed navbim_bringup), or None."""
    try:
        from ament_index_python.packages import get_package_share_directory
        d = Path(get_package_share_directory("navbim_bringup")) / "nav_model" / "IDAC_Model"
    except Exception:  # package not found: navbim not sourced
        return None
    return d if d.is_dir() else None


def free_goal(xy, map_yaml, min_clearance=GOAL_CLEARANCE_M):
    """Goal in a room map (map_server yaml + image): `xy` itself if its cell is
    free and at least `min_clearance` from every non-free cell (occupied or
    unknown), else the nearest cell that is; if no cell is, the cell with the
    most clearance. -> ((x, y), clearance_m, moved)"""
    import cv2
    import numpy as np
    import yaml

    meta = yaml.safe_load(Path(map_yaml).read_text())
    img = cv2.imread(str(Path(map_yaml).parent / meta["image"]), cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(Path(map_yaml).parent / meta["image"])
    occ = (255.0 - img) / 255.0 if not meta.get("negate", 0) else img / 255.0
    free = (occ < meta["free_thresh"]).astype(np.uint8)
    res, (ox, oy) = meta["resolution"], meta["origin"][:2]
    h, w = img.shape
    clear = cv2.distanceTransform(free, cv2.DIST_L2, 5) * res     # m to the nearest non-free cell

    c, r = int((xy[0] - ox) / res), h - 1 - int((xy[1] - oy) / res)
    here = clear[r, c] if 0 <= r < h and 0 <= c < w else 0.0
    if here >= min_clearance:
        return tuple(xy), float(here), False
    rows, cols = np.nonzero(clear >= min(min_clearance, clear.max()))
    xs, ys = ox + (cols + 0.5) * res, oy + (h - rows - 0.5) * res
    k = int(np.argmin(np.hypot(xs - xy[0], ys - xy[1])))
    return (float(xs[k]), float(ys[k])), float(clear[rows[k], cols[k]]), True


def navbim_rooms(nav_model_json, map_dir=None):
    """{ifc_guid: {"name", "xy", "goal", "clearance", "polygon"}} for the room
    nodes of a navbim JSON. xy = navbim's room centre; goal = where the robot
    drives to (free_goal of the centre in the room map from `map_dir`, or the
    centre if there is no map; clearance is then None)."""
    nodes = json.loads(Path(nav_model_json).read_text())["nodes"]
    rooms = {}
    for n in nodes:
        if n.get("type") != "room" or not n.get("ifc_guid"):
            continue
        xy = (n["position"]["x"], n["position"]["y"])
        goal, clearance = xy, None
        floors = n.get("floor") or []
        if map_dir is not None and floors:
            map_yaml = Path(map_dir) / floors[0] / n["name"] / f"{n['name']}.yaml"
            if map_yaml.is_file():
                goal, clearance, _ = free_goal(xy, map_yaml)
        rooms[n["ifc_guid"]] = {"name": n["name"], "xy": xy, "goal": goal, "clearance": clearance,
                                "polygon": n["polygon"]["coordinates"][0]}
    return rooms


def _inside(xy, polygon):
    """Point in polygon (ray casting)."""
    x, y = xy
    inside = False
    for (x1, y1), (x2, y2) in zip(polygon, polygon[1:] + polygon[:1]):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class RosRobot:
    """The simulated robot as the backends see it (one rclpy node)."""

    def __init__(self, nav_model=DEFAULT_NAV_MODEL, log=print, controller="FollowPath", map_dir=None,
                 robot=None):
        if not rclpy.ok():
            rclpy.init()
        self.node = Node("htn_sim_robot", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.log = log
        self.robot = robot_profile(robot or self._detect_robot())
        log(f"NOTE: --sim: robot {self.robot['name']} (topics under /{self.robot['namespace']}/)")
        self.nav = NavbimGoTo(self.node, tf_topic=self.robot["tf"], tf_static_topic=self.robot["tf_static"],
                              controller=controller)
        map_dir = map_dir or default_map_dir()
        if map_dir is None:
            log("NOTE: --sim: navbim room maps not found (navbim_bringup not sourced?); "
                "driving to the room centres, also where they are blocked")
        self.rooms = navbim_rooms(nav_model, map_dir)
        for r in self.rooms.values():
            if r["goal"] != r["xy"]:
                log(f"NOTE: --sim: {r['name']}: centre {tuple(round(c, 2) for c in r['xy'])} is blocked or "
                    f"near an obstacle; goal moved to {tuple(round(c, 2) for c in r['goal'])} "
                    f"({r['clearance']:.2f} m clearance)")
        self.cmd_vel = self.node.create_publisher(TwistStamped, self.robot["cmd_vel"], 10)
        self._image = None
        self.node.create_subscription(Image, self.robot["camera"], self._on_image, CAMERA_QOS)
        self._wait_for_tf()

    def _detect_robot(self, timeout=15.0):
        """Name of the simulated robot whose TF topic exists (sim_robots.py)."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            name = detect_robot({t for t, _ in self.node.get_topic_names_and_types()})
            if name:
                return name
            rclpy.spin_once(self.node, timeout_sec=0.2)
        tf_topics = ", ".join(f"/{r['namespace']}/tf" for r in ROBOTS.values())
        raise RuntimeError(f"no simulated robot found after {timeout:.0f} s (none of {tf_topics}): is the "
                           "simulation running, and was this terminal opened with sim/sim_shell.sh "
                           "(same ROS_DOMAIN_ID / RMW as the simulation)?")

    def _wait_for_tf(self, timeout=60.0):
        """Wait until map -> base_link exists (right after the simulation is
        started it takes a while: robot spawn, then odom -> base_link, then
        ground_truth_localization's map -> odom). Errors with the frames seen."""
        end, next_note = time.monotonic() + timeout, time.monotonic() + 5.0
        while time.monotonic() < end:
            if self.nav.tf_buffer.can_transform("map", "base_link", Time()):
                return
            if time.monotonic() > next_note:
                self.log("NOTE: --sim: waiting for the robot pose (TF map -> base_link)...")
                next_note += 10.0
            rclpy.spin_once(self.node, timeout_sec=0.1)
        frames = self.nav.tf_buffer._getFrameStrings()
        have = lambda f: f in frames
        if not frames:
            why = (f"no TF at all on {self.robot['tf']}: is the simulation running, and was this terminal "
                   "opened with sim/sim_shell.sh (same ROS_DOMAIN_ID / RMW as the simulation)?")
        elif not (have("odom") and have("base_link")):
            why = ("no odom -> base_link: the robot's odometry TF is missing (simulation started from a "
                   "terminal that had ~/.bashrc loaded? see navbim_setup_log.md F).")
        else:
            why = ("odom -> base_link exists but no map -> odom: ground_truth_localization.py (started by "
                   "idac_sim.launch.py) is not publishing; see its output in the simulation terminal.")
        raise RuntimeError(f"no robot pose after {timeout:.0f} s: {why} Frames seen: {sorted(frames) or 'none'}")

    def _on_image(self, msg):
        self._image = msg

    # -- where the robot is ---------------------------------------------------------

    def pose(self):
        """(x, y, yaw) in map."""
        p = self.nav.robot_pose().pose
        q = p.orientation
        return p.position.x, p.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))

    def current_room(self):
        """IFC GUID of the navbim room the robot stands in, or None."""
        x, y, _ = self.pose()
        hits = [g for g, r in self.rooms.items() if _inside((x, y), r["polygon"])]
        return hits[0] if hits else None

    # -- moving -------------------------------------------------------------------------

    def drive_to_room(self, guid):
        """navbim plan + Nav2 follow to the room's goal (centre, or the nearest
        free point if the centre is blocked). -> (ok, info)"""
        room = self.rooms.get(guid)
        if room is None:
            return False, {"error": f"space {guid} has no room node in the navbim map"}
        self.log(f"  [sim] driving to {room['name']} {tuple(round(c, 2) for c in room['goal'])} ...")
        try:
            ok, info = self.nav.go_to(*room["goal"])
        except KeyboardInterrupt:
            self.stop()
            raise
        self.log(f"  [sim] {'reached' if ok else 'FAILED to reach'} {room['name']}"
                 + (f": {info.get('path_length_m', 0):.1f} m path, {info.get('time_s', 0):.0f} s, "
                    f"{info.get('error_to_goal_m', float('nan')):.2f} m from the goal" if 'end' in info else "")
                 + (f" ({info['error']})" if info.get("error") else ""))
        return ok, info

    def stop(self):
        self._send(0.0)

    def _send(self, wz):
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.angular.z = wz
        self.cmd_vel.publish(msg)

    def turn_to(self, yaw, tolerance=0.05, timeout=60.0):
        """Turn on the spot to `yaw` (map frame), P-controlled on the TF yaw."""
        end = time.monotonic() + timeout
        try:
            while time.monotonic() < end:
                err = _wrap(yaw - self.pose()[2])
                if abs(err) < tolerance:
                    break
                self._send(max(-0.8, min(0.8, 1.5 * err)) if abs(err) > 0.15 else math.copysign(0.2, err))
                rclpy.spin_once(self.node, timeout_sec=0.05)
        finally:
            self.stop()

    # -- camera -------------------------------------------------------------------------

    def snapshot(self, path, settle_s=0.5, timeout=20.0):
        """Save the first camera image taken after the robot has stood still
        `settle_s` (sim time) as JPEG. -> path or None"""
        import cv2
        import numpy as np

        def stamp(img):
            return img.header.stamp.sec * 10 ** 9 + img.header.stamp.nanosec

        self._image = None                    # drop what arrived while the robot moved
        after = self.node.get_clock().now().nanoseconds + int(settle_s * 1e9)
        end, last = time.monotonic() + timeout, None
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            img, self._image = self._image, None
            if img is None:
                continue
            last = stamp(img)
            channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}.get(img.encoding)
            if last < after or channels is None or len(img.data) != img.step * img.height:
                continue                      # too old, or a format / size this code does not handle
            a = np.frombuffer(bytes(img.data), np.uint8).reshape(img.height, img.step)
            a = a[:, :img.width * channels].reshape(img.height, img.width, channels)[:, :, :3]
            if img.encoding.startswith("rgb"):
                a = a[:, :, ::-1]
            path = Path(path)
            path.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(path), a)
            return path
        self.log(f"  [sim] no usable camera image in {timeout:.0f} s (wanted stamp >= {after / 1e9:.2f} s, "
                 f"last seen {'none' if last is None else f'{last / 1e9:.2f} s'}, "
                 f"sim time now {self.node.get_clock().now().nanoseconds / 1e9:.2f} s)")
        return None

    def close(self):
        self.stop()
        self.node.destroy_node()


class RosNavigation(NavigationBackend):
    """navigate: remembers the space the robot should be in. The drive (navbim
    route to that room's centre) happens once, when the robot has to be there:
    before capture_rgb / manipulate_door, or at the end of the step (finish).
    So the robot drives straight through rooms it only passes, instead of
    stopping at each room centre on the way."""

    def __init__(self, robot):
        self.robot = robot
        self.target = None                    # space the robot should be in, not driven to yet
        self.executed, self.drives = [], []

    def execute(self, action):
        self.executed.append(action)
        if action.action == "navigate":
            self.target = action.args["to_space"]
            return True
        if action.action in ("capture_rgb", "manipulate_door"):
            if not self.finish():
                return False
        if action.action == "manipulate_door":
            # the simulated building has no door leaves (IfcDoor not converted)
            self.robot.log(f"  [sim] door {action.args['door']}: no door leaf in the simulation, already open")
        return True

    def finish(self):
        """Drive to the remembered space, if any. False if the drive failed."""
        if self.target is None:
            return True
        target, self.target = self.target, None
        ok, info = self.robot.drive_to_room(target)
        self.drives.append({"space": target, "ok": ok, **{k: v for k, v in info.items()}})
        return ok


class GazeboCameraBackend(PerceptionBackend):
    """At the searched room: turns on the spot and takes `views` camera images
    (evenly spaced headings, starting with the current one), runs the
    VisualDetector on each, and reports the best view: the most confident
    find, else the most confident miss. Images go to `image_dir`."""

    def __init__(self, robot, detector, views=4, image_dir=None, log=print):
        self.robot, self.detector, self.views, self.log = robot, detector, views, log
        self.image_dir = Path(image_dir) if image_dir else ROOT / "results" / "htn_runs" / "sim_images"
        self.model_calls = 0

    def observe(self, space, label, task_text):
        _, _, yaw0 = self.robot.pose()
        slug = "".join(c if c.isalnum() else "_" for c in label)[:40]
        results = []
        for k in range(self.views):
            if k:
                self.robot.turn_to(_wrap(yaw0 + 2 * math.pi * k / self.views))
            path = self.robot.snapshot(self.image_dir / f"{time.strftime('%H%M%S')}_{slug}_view{k}.jpg")
            if path is None:
                self.log(f"  [sim] view {k}: no camera image")
                continue
            self.model_calls += 1
            r = self.detector.detect(str(path), task_text, label)
            if "error" in r:
                self.log(f"  [sim] view {k}: DETECTION ERROR {r['error']}")
                continue
            try:
                conf = float(r.get("confidence"))
            except (TypeError, ValueError):
                conf = None
            results.append((bool(r.get("found")), conf, str(r.get("description") or ""), k, path))
            self.log(f"  [sim] view {k} ({path.name}): found={results[-1][0]} confidence={conf}")
        if not results:
            return Observation(space, skipped=True, error="no usable camera view")
        found, conf, desc, k, path = max(results, key=lambda r: (r[0], r[1] if r[1] is not None else -1.0))
        return Observation(space, found, conf, f"[view {k}/{self.views}, {path.name}] {desc}")
