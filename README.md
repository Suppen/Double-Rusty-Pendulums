# Double Pendulum

A terminal double pendulum chaos visualizer, built with [ratatui](https://ratatui.rs/). Vibe-coded in a day, but an
effort has been made to fully understand the code.

Simulates 20 pendulums with nearly identical starting conditions and watches them diverge — a direct visualization of sensitive dependence on initial conditions.

## Controls

| Key     | Action                         |
| ------- | ------------------------------ |
| `space` | Pause / resume                 |
| `tab`   | Toggle overlapping / grid view |
| `r`     | Randomize starting angles      |
| `q`     | Quit                           |

## Views

**Overlapping** — all 20 pendulums drawn on a single canvas, each a different color. Trails start dim and brighten toward the current position.

**Grid** — each pendulum gets its own 5×4 cell so individual trajectories are easy to follow.

## Physics

State: `[θ1, θ2, ω1, ω2]` — angles from the downward vertical and their angular velocities.

Equations of motion derived from the Lagrangian (coupled ODEs for α1, α2), integrated with a 4th-order Runge–Kutta (RK4) solver at a fixed timestep of 1 ms. Physics and rendering run in lockstep at 60 fps. The 20 simulations are stepped in parallel with [rayon](https://github.com/rayon-rs/rayon).

Default parameters: L1 = L2 = 1 m, M1 = M2 = 1 kg, g = 9.81 m/s².

## Running

```sh
cargo run --release
```
