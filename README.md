# UR3e Gesture Lab

A fullscreen browser prototype for controlling a Universal Robots UR3e model with a laptop camera and natural hand gestures.

## Interaction

- Open one hand and move it to position the on-screen force-point cursor.
- Spread or close the thumb and index finger to scale the robot.
- Make a fist over the tool flange to select it, then move the closed fist to guide the arm.
- Show two hands and move them together to rotate the complete robot view.
- Mouse fallback: drag the TCP to guide the arm, drag the background to orbit, and use the wheel to zoom.

The arm uses damped inverse kinematics, coordinated six-joint motion, reach clamping, joint limits, velocity limits, command timeout, and spring-damper smoothing.

## Run locally

Serve the folder from localhost, then open it in a modern desktop browser:

```bash
python3 -m http.server 4173 --bind 127.0.0.1
```

Open `http://127.0.0.1:4173/` and select **Start Camera**. Camera frames remain in the browser and are processed locally by MediaPipe Hands.

## Model attribution

The UR3e mesh assets are derived from the official [Universal Robots ROS 2 Description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description) repository. Their BSD 3-Clause license is included at `assets/models/ur3e/LICENSE-BSD-3-Clause.txt`.

## Notes

This is an interaction prototype, not a controller for physical robot hardware. It does not model motor torque, contact forces, safety-rated collision detection, or real robot protective stops.
