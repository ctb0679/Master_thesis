"""Backends for the Gazebo simulation (sim/README in navbim_setup_log.md F):
the HTN's actions drive the simulated A300 and its camera feeds the detector.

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
bookkeeping.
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
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image

from .backends import NavigationBackend, Observation, PerceptionBackend

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "sim" / "scripts"))
from navbim_goto import NavbimGoTo  # noqa: E402  (sim/scripts is not a package)

DEFAULT_NAV_MODEL = ROOT / "data" / "IDAC_Model_preplanned.json"
CMD_VEL = "/a300_00000/cmd_vel"
CAMERA = "/a300_00000/sensors/camera_0/color/image"


def navbim_rooms(nav_model_json):
    """{ifc_guid: {"name", "xy", "polygon"}} for the room nodes of a navbim JSON."""
    nodes = json.loads(Path(nav_model_json).read_text())["nodes"]
    return {n["ifc_guid"]: {"name": n["name"], "xy": (n["position"]["x"], n["position"]["y"]),
                            "polygon": n["polygon"]["coordinates"][0]}
            for n in nodes if n.get("type") == "room" and n.get("ifc_guid")}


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

    def __init__(self, nav_model=DEFAULT_NAV_MODEL, log=print, controller="FollowPath"):
        if not rclpy.ok():
            rclpy.init()
        self.node = Node("htn_sim_robot", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.nav = NavbimGoTo(self.node, controller=controller)
        self.rooms = navbim_rooms(nav_model)
        self.log = log
        self.cmd_vel = self.node.create_publisher(TwistStamped, CMD_VEL, 10)
        self._image = None
        self.node.create_subscription(Image, CAMERA, self._on_image, qos_profile_sensor_data)
        self._wait_for_tf()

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
            why = ("no TF at all on /a300_00000/tf: is the simulation running, and was this terminal "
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
        """navbim plan + Nav2 follow to the room centre. -> (ok, info)"""
        room = self.rooms.get(guid)
        if room is None:
            return False, {"error": f"space {guid} has no room node in the navbim map"}
        self.log(f"  [sim] driving to {room['name']} {tuple(round(c, 2) for c in room['xy'])} ...")
        try:
            ok, info = self.nav.go_to(*room["xy"])
        except KeyboardInterrupt:
            self.stop()
            raise
        self.log(f"  [sim] {'reached' if ok else 'FAILED to reach'} {room['name']}"
                 + (f": {info.get('path_length_m', 0):.1f} m path, {info.get('time_s', 0):.0f} s, "
                    f"{info.get('error_to_goal_m', float('nan')):.2f} m from the centre" if 'end' in info else "")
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
