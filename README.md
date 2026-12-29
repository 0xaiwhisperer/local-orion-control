# Orion live-control dashboard

A browser dashboard that simulates Orion in 3D with the real CAD meshes from `orion-v2.urdf` and drives the real lamp in real time through a small bridge on the Pi.

WARNING: Powered joints can pinch fingers. Torque stays off until you press **Torque on**. **Esc**, the **E-STOP** button and gamepad **B** turn torque off on every servo.

## Run it

1. Start the bridge on the Pi. It finds the USB servo adapter, reads joint IDs and limits from `~/orion/hardware/profiles/v2-joints.json`, and serves the dashboard on port 8765.

   ```bash
   python3 ~/orion_bridge/orion_bridge.py
   ```

2. Open `http://orion.local:8765/` from any device on the network (laptop, tablet, phone). The page connects to the bridge automatically.

   To develop on the PC instead, run `node orion_dashboard/serve.js` and open `http://localhost:5181`. The page then connects to `ws://orion.local:8765`.

3. Press **Torque on** to drive the arm. The joints that aren't on the bus yet stay simulated (tinted purple) and come online automatically when the bridge detects them.

To start the bridge at boot, install it as a user service:

```bash
mkdir -p ~/.config/systemd/user && cp ~/orion_bridge/orion-bridge.service ~/.config/systemd/user/
systemctl --user enable --now orion-bridge
sudo loginctl enable-linger orion
```

To test without hardware, pass `--sim` (add `--sim-ids 1,2,3` to choose which fake servos exist).

## Features

- **3D digital twin.** The solid arm shows the measured robot; the cyan ghost shows what you're commanding.
- **Joint control.** Sliders, keyboard (1-5 select, arrow keys jog), and gamepad (sticks and triggers).
- **Puppet mode.** Press **Release**, move Orion by hand, and the simulation follows. Record a take, then play it back with torque on.
- **Orion's motion library.** All 47 motions (`motion/motions/v2`), played with the same through/settle/hold easing as `oriond`, with speed, loop and anchor options.
- **Pose library.** All 26 Orion poses, plus your own saved poses.
- **Keyframe timeline.** Add, edit, play, loop, export and import keyframes.
- **Aim.** Click the desk and look-at IK points the lamp's light there. **Follow cursor** tracks the mouse.
- **Lamp camera view.** A live inset rendered from the camera frame in the URDF.
- **Simulated lamp light.** Brightness, colour temperature (1800–6500 K) and beam angle, with shadows.
- **Telemetry.** Temperature, voltage, load and current for each servo, plus a 10-second target-vs-measured chart and the bridge loop rate and latency.

## Safety model (enforced by the bridge, not the page)

- Targets are clamped to the limits in `v2-joints.json`.
- Every joint is rate-limited to the speed slider value (hard cap 7 rad/s, `--velocity-cap`).
- Enabling torque first sets the goal to the measured position, so the arm doesn't jump.
- If the controlling dashboard disconnects, the arm holds its position. Any connected page can E-STOP.
- Only one dashboard controls the arm at a time.

The bridge opens the serial port exclusively. Stop it before running `oriond`, and stop `oriond` before running the bridge.

## Files

| Path | Purpose |
| --- | --- |
| `pi/orion_bridge.py` | Pi bridge: STS3215 bus, 50 Hz control loop, WebSocket and static server (stdlib + pyserial) |
| `pi/orion-bridge.service` | systemd user unit |
| `web/` | Dashboard (`app.js`, `robot.js` URDF loader, `motion.js` trajectories and IK) |
| `web/robot/` | URDF, meshes, and `library.json` exported from Orion's poses and motions |
| `serve.js` | Local dev server |

## Credits

The Orion robot comes from [mofe64/orion](https://github.com/mofe64/orion). These files are taken or exported from that project, and the rights to them stay with its authors:

- `web/robot/orion-v2.urdf` and `web/robot/meshes/`: the robot description and CAD meshes
- `web/robot/library.json`: the poses and motions
- `web/img/v2-rest-front.png` and `web/img/v2-rest-side.png`: the robot pictures

The fonts (Manrope, Space Mono and Spectral) are used under the SIL Open Font License; the license texts are in `web/fonts/`. The TNKR name and logos belong to TNKR.
