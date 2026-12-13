# Finding drawer and cabinet handles

Handles in the scene are **brass bars on dark-blue cabinet fronts**. Drawer pulls are
horizontal bars; cabinet-door pulls are vertical bars. The detector uses that:
brass colour -> thin elongated blob -> depth -> 3D point in `map`. Horizontal bar = `drawer`,
vertical bar = `door`. Only handles below 0.90 m are kept (the lower cabinets; counter top is ~0.92 m).

Files (put this folder at `cs685_final/cs685_final/Perception/`):

| File | What it is |
|---|---|
| `handle_ground_truth.py` | No ROS. Reads `large_house.xml` and prints where every handle really is, plus a spot for the robot to stand. Use it to check the detector. |
| `handle_geometry.py` | No ROS. The detection logic (colour mask, shape filter, depth -> 3D). |
| `handle_detector.py` | The ROS 2 node. Run it like `grabJam.py`. |
| `test_handle_geometry.py` | Offline tests for the logic (11 pass). |

Needs `numpy` and `opencv` (`python3 -c "import cv2"`). Nothing else new; it does not use `cv_bridge`.

## Steps

**1. See the target list (no simulator needed).**
```bash
cd cs685_final/cs685_final/Perception
python3 handle_ground_truth.py            # lower handles
python3 handle_ground_truth.py --all      # + upper cabinets
python3 handle_ground_truth.py --yaml kitchen_handles.yaml
```
Example row: `drawer_stack_1_main_1  drawer  horizontal  1.20 -0.64 0.15  (1.20, -1.33, +3.14)`
= handle at x=1.20, y=-0.64, z=0.15; stand at (1.20, -1.33) facing yaw 3.14.
(The yaw has the Stretch's right side toward the cabinet, because the arm extends to the right.)
This assumes the MuJoCo world frame equals your `map` frame. If detections later come out
shifted by a constant, pass `--offset DX DY DZ`.

**2. Start the sim as usual, then the detector (new terminal, same environment).**
```bash
python3 handle_detector.py --ros-args -p use_sim_time:=true
```
Check the topic names first: `ros2 topic list | grep -E "camera/(color|depth)"`. The defaults are
`/camera/color/image_raw`, `/camera/depth/image_rect_raw`, `/camera/color/camera_info`
(the same remap your ArUco launch uses). Override with `-p color_topic:=...` etc.

**3. Make the head look at the cabinets.** Drive (or Nav2) to a standing spot from step 1, then:
```bash
ros2 action send_goal /stretch_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
 "{trajectory: {joint_names: [joint_head_pan, joint_head_tilt], points: [{positions: [-1.57, -0.6], time_from_start: {sec: 2}}]}}"
```
Pan -1.57 looks to the robot's right. If you see a wall instead of cabinets, try +1.57.
Tilt -0.6 looks down. For the bottom drawers (z=0.15) try -0.8.

**4. Tune the colour (the one step I could not do for you).**
Open `/handles/debug_image` in `rqt_image_view`. Brass pixels are tinted magenta; found handles get a green
(drawer) or orange (door) box. If the handles are not tinted, or the counter/walls are, adjust live:
```bash
ros2 param set /handle_detector hsv_low  "[10,60,60]"
ros2 param set /handle_detector hsv_high "[38,255,255]"
```
(OpenCV HSV: hue 0-179. Brass is yellow-orange, roughly 15-30.)

**5. Check the answer.**
```bash
ros2 topic echo /handles/json --once
```
Each entry has `kind`, `position` (map), `bar_axis`, `normal` (points out of the cabinet). Compare
positions with the step-1 table; they should agree to a few centimetres. In RViz add
`/handles/markers` (green = drawer, orange = door). A handle is only reported after 5 sightings
(`-p min_hits:=...`). `ros2 service call /handles/reset std_srvs/srv/Trigger` clears everything.

## If it does not work

| Symptom | Likely cause / fix |
|---|---|
| "Waiting for camera_info and depth image" | Wrong topic names; check `ros2 topic list`. |
| `No TF camera -> map` | Localisation/TF not running (same TF your ArUco code needs). |
| Nothing tinted in the debug image | Colour range; step 4. |
| Tinted but no box | Blob too short or large; check depth is valid there, then `-p min_elongation:=2.0` or `-p min_area:=15`. |
| Positions off by a constant | Map vs MuJoCo world offset (step 1 `--offset`), or depth not aligned to colour. |
| Handles found but at the wrong height | Only 0.05-0.90 m is kept; change `-p z_max:=...`. |

## Not verified

I could not run ROS 2 or the simulator here. Verified: the geometry and depth maths and false-positive
rejection on synthetic images (`python3 -m unittest test_handle_geometry`), the image conversion helper,
and the ground-truth extractor against your real `large_house.xml`. Not verified: the node's TF/topic wiring,
and how brass actually looks in your renderer (the HSV range is a starting guess).
