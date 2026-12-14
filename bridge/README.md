# TRON1 /cmd_vel bridge

`tron_cmd_bridge.py` forwards ROS `/cmd_vel` to the TRON1 motion host
WebSocket (`ws://10.192.1.2:5000`) with safety limits: only `request_twist`
is sent, speeds are clamped (0.2 m/s, 0.5 rad/s by default), a 0.3 s watchdog
sends zero when `/cmd_vel` stops, and zero is sent on start and exit.
`--dry-run` never opens the WebSocket.

Runs on the robot (Python 3.8, standard library + rospy for `ros` mode).
See the docstring in `tron_cmd_bridge.py` for modes (`ros`, `pulse`, `listen`).

Test without hardware: `python3 test_bridge.py`

**Safety:** this is not an emergency stop. Test motion only with a person at
the remote control, ready to e-stop.
