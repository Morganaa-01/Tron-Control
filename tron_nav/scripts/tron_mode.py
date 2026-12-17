#!/usr/bin/env python3
"""Switches the navigation between "normal" and "tight" (szűk mód) while it runs.

/tron/nav_mode (std_msgs/String, "normal" | "tight", latched) -> dynamic_reconfigure of move_base
(footprint padding, inflation, DWA obstacle weight and turn rate). tron_guard listens to the same
topic for its own limits. The result goes to /tron/nav_mode_state (latched JSON):
{"mode": "tight", "ok": true, "msg": "..."} - TRON Control shows it next to the switch.
Starts in ~mode (default normal) once move_base is up.
"""

import json
import threading

import rospy
from dynamic_reconfigure.client import Client
from std_msgs.msg import String

# nav_modes.py lives next to this script; rosrun does not put this folder on the import path.
import os as _os
import sys as _sys

_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
import nav_modes  # noqa: E402


class ModeSwitch:
    """Applies a navigation mode to move_base and reports the result on /tron/nav_mode_state."""

    def __init__(self):
        """Publish the state topic, listen for mode requests, and apply the start mode in the background.

        The start mode waits up to 120 s because move_base may still be starting; later switches
        from the GUI wait only 8 s per dynamic_reconfigure server.
        """
        self.lock = threading.Lock()
        self.pub = rospy.Publisher('/tron/nav_mode_state', String, queue_size=2, latch=True)
        self.mode = None
        start = rospy.get_param('~mode', 'normal')
        rospy.Subscriber('/tron/nav_mode', String, lambda m: self.apply(m.data.strip()), queue_size=2)
        threading.Thread(target=self.apply, args=(start, 120.0), daemon=True).start()

    def apply(self, mode, wait=8.0):
        """Switch move_base to `mode` and publish the result (ok / failed with the reason).

        The lock keeps two quick switches from interleaving their reconfigure calls. On any failure
        the previously active mode is reported, so the GUI never shows a mode that is not in effect.
        """
        with self.lock:
            try:
                nav_modes.check(mode)
                for server, params in nav_modes.reconfigure_targets(mode):
                    Client(server, timeout=wait).update_configuration(params)
            except Exception as ex:  # unknown mode, move_base not up, ...
                rospy.logwarn('tron_mode: %s', ex)
                self.pub.publish(
                    String(
                        json.dumps(
                            {
                                'mode': self.mode or 'normal',
                                'ok': False,
                                'msg': 'mode %s failed: %s' % (mode, ex),
                            }
                        )
                    )
                )
                return
            self.mode = mode
            rospy.loginfo('tron_mode: %s', mode)
            self.pub.publish(
                String(
                    json.dumps(
                        {
                            'mode': mode,
                            'ok': True,
                            'msg': 'mode %s active, real gap >= %.2f m'
                            % (mode, nav_modes.min_gap_to_real_body(mode)),
                        }
                    )
                )
            )


if __name__ == '__main__':
    rospy.init_node('tron_mode')
    ModeSwitch()
    rospy.spin()
