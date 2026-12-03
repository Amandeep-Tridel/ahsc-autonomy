# Mariner — Interactive 60 Hz USV Obstacle Avoidance Browser Simulator

**Mariner** is a zero-dependency HTML5/CSS/JS interactive USV obstacle avoidance simulator included with the AHSC autonomy stack for quick browser demonstrations, COLREGs threat-ring visualization, and interactive waypoint/obstacle testing.

![Mariner Interactive Browser Simulation](../docs/assets/mariner_sim.png)

## Quick Start

```bash
cd sim_web/docs
python3 -m http.server 8080
# Open http://localhost:8080 in any modern browser
```

## Features

- **60 Hz USV Dynamics & PID Steering:** Real-time heading/speed state machine with color-coded velocity trail.
- **Interactive Obstacles:** Add, drag, delete, or place obstacles by exact `(x, y)` coordinates with 4 concentric CPA/detection threat rings.
- **Adaptive Marine Grid & Measurement Tool:** Pan (`Shift+Drag`), zoom (`Scroll`), double-click to center, and measure point-to-point distances on the canvas.
- **Live Telemetry Scope & Event Log:** Real-time speed, heading, position, nearest obstacle, and state-transition log.
- **Simulation Speed Control:** Adjustable `0.5×` to `10×` playback speed with keyboard shortcuts.

## Structure

```text
sim_web/
├── README.md
└── docs/
    ├── index.html   # Layout: toolbar, canvas, telemetry scope & modals
    ├── style.css    # Dark marine UI theme
    └── app.js       # 60 Hz USV dynamics, CPA/obstacle avoidance & renderer
```
