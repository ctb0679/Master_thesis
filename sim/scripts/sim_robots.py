"""The simulated robots and their ROS names, in one place.

Used by sim/launch/idac_nav.launch.py (robot:=a300|ugv02), sim/scripts/navbim_goto.py
(--robot) and scripts/vlm_reasoning/htn/execution/ros_backends.py (detects the
running robot). The simulations themselves: sim/launch/idac_sim.launch.py
(Clearpath A300) and sim/launch/idac_sim_ugv02.launch.py (Waveshare UGV02).

Both robots publish their TF on /<namespace>/tf(_static), with
map -> odom (ground_truth_localization.py) -> ... -> base_link.
"""
import os

SIM_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

ROBOTS = {
    'a300': {
        'namespace': 'a300_00000',
        'cmd_vel': '/a300_00000/cmd_vel',
        'camera': '/a300_00000/sensors/camera_0/color/image',
        'controller_params': os.path.join(SIM_DIR, 'config', 'controller.yaml'),
        # changes to navbim_params.yaml: (node, parameter path, value)
        'navbim_overrides': [
            # A300 is 0.665 x 0.995 m (data/robot/profiles/a300.json); navbim's 0.2 is a
            # placeholder. 0.3 keeps the 0.885 m doors passable on the 0.1 m grid.
            ('global_costmap', ('robot_radius',), 0.3),
            # must be > the inscribed radius the costmap computes (0.304), else it errors
            ('global_costmap', ('inflation_layer', 'inflation_radius'), 0.55),
            # the saved pre-planned door-to-door paths were planned with radius 0.2,
            # so plan again with the A300 radius instead of reusing them
            ('gpp_bim', ('reuse_paths',), False),
        ],
    },
    'ugv02': {
        'namespace': 'ugv02',
        'cmd_vel': '/ugv02/cmd_vel',
        'camera': '/ugv02/camera/image',
        'controller_params': os.path.join(SIM_DIR, 'config', 'controller_ugv02.yaml'),
        # UGV02 is about 0.25 x 0.23 m (circumscribed radius ~0.17 m): navbim's own
        # robot_radius 0.2 and its pre-planned paths fit it, nothing to change
        'navbim_overrides': [],
    },
}


def robot(name):
    if name not in ROBOTS:
        raise ValueError(f'unknown robot {name!r}; known: {", ".join(ROBOTS)}')
    return dict(ROBOTS[name], name=name,
                tf=f'/{ROBOTS[name]["namespace"]}/tf',
                tf_static=f'/{ROBOTS[name]["namespace"]}/tf_static')


def detect(topic_names):
    """Name of the robot whose TF topic is in `topic_names`, or None.
    Error if more than one robot is running."""
    found = [n for n, r in ROBOTS.items() if f'/{r["namespace"]}/tf' in topic_names]
    if len(found) > 1:
        raise RuntimeError(f'more than one simulated robot is running: {", ".join(found)}')
    return found[0] if found else None
