use std::collections::VecDeque;
use std::f64::consts::PI;
use std::io;
use std::time::{Duration, Instant};

use crossterm::event::{self, Event, KeyCode, KeyModifiers};
use ratatui::{
    buffer::Buffer,
    layout::{Constraint, Layout, Rect},
    style::{Color, Style},
    widgets::{
        Block, Paragraph, Widget,
        canvas::{Canvas, Circle, Line},
    },
};
use rayon::prelude::*;

use crate::double_pendulum::{DoublePendulumState, rk4_step};

const PHYSICS_DT: f64 = 1e-3;
const TARGET_FPS: f64 = 60.0;
const TRAIL_LEN: usize = 400;
/// The length of the rods plus some padding
const VIEW_RADIUS: f64 = 2.3;
/// Terminal cells are approx 0.5 times as wide as tall
const CELL_ASPECT: f64 = 0.5;

// Trail base color (RGB) and bob colors per pendulum.
const PALETTE: &[(u8, u8, u8, Color, Color)] = &[
    (0, 128, 255, Color::Yellow, Color::Red),
    (0, 220, 80, Color::LightGreen, Color::Green),
    (220, 0, 220, Color::LightMagenta, Color::Magenta),
    (255, 160, 0, Color::White, Color::Gray),
    (0, 220, 220, Color::Cyan, Color::LightCyan),
    (255, 50, 50, Color::LightRed, Color::Red),
    (255, 220, 0, Color::LightYellow, Color::Yellow),
    (80, 0, 255, Color::LightBlue, Color::Blue),
    (255, 80, 0, Color::LightRed, Color::Yellow),
    (0, 255, 160, Color::LightCyan, Color::LightGreen),
    (255, 0, 160, Color::LightMagenta, Color::LightRed),
    (160, 255, 0, Color::LightGreen, Color::Yellow),
    (0, 160, 255, Color::LightBlue, Color::Cyan),
    (255, 200, 0, Color::Yellow, Color::LightYellow),
    (180, 80, 255, Color::LightMagenta, Color::LightBlue),
    (255, 140, 140, Color::LightRed, Color::White),
    (0, 255, 220, Color::Cyan, Color::White),
    (80, 180, 80, Color::Green, Color::LightGreen),
    (220, 0, 80, Color::Red, Color::Magenta),
    (120, 160, 255, Color::LightBlue, Color::White),
];

// ── Simulation ─────────────────────────────────────────────────────────────────

struct DoublePendulumSimulation {
    state: DoublePendulumState,
    trail: VecDeque<(f64, f64)>,
    color_idx: usize,
}

impl DoublePendulumSimulation {
    fn new(theta1: f64, theta2: f64, color_idx: usize) -> Self {
        Self {
            state: DoublePendulumState::new(theta1, theta2),
            trail: VecDeque::with_capacity(TRAIL_LEN + 1),
            color_idx,
        }
    }

    fn advance(&mut self, steps: usize) {
        for _ in 0..steps {
            self.state = rk4_step(self.state, PHYSICS_DT);
        }
        let (_, _, x2, y2) = self.state.positions();
        self.trail.push_back((x2, y2));
        if self.trail.len() > TRAIL_LEN {
            self.trail.pop_front();
        }
    }
}

fn default_simulations() -> Vec<DoublePendulumSimulation> {
    (0..PALETTE.len())
        .map(|i| DoublePendulumSimulation::new(PI / 2.0 + i as f64 * 1e-5, PI / 2.0, i))
        .collect()
}

fn random_simulations() -> Vec<DoublePendulumSimulation> {
    let base = DoublePendulumState::random();
    (0..PALETTE.len())
        .map(|i| DoublePendulumSimulation::new(base.theta1 + i as f64 * 1e-5, base.theta2, i))
        .collect()
}

// ── Render mode ────────────────────────────────────────────────────────────────

enum RenderMode {
    Grid,
    Overlapping,
}

impl RenderMode {
    fn toggle(&mut self) {
        *self = match self {
            RenderMode::Grid => RenderMode::Overlapping,
            RenderMode::Overlapping => RenderMode::Grid,
        };
    }
}

// ── Widget ─────────────────────────────────────────────────────────────────────

struct DoublePendulumsWidget<'a> {
    simulations: &'a [DoublePendulumSimulation],
}

// Owned snapshot moved into the Canvas paint closure.
struct SimSnapshot {
    trail: Vec<(f64, f64)>,
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    tr: u8,
    tg: u8,
    tb: u8,
    bob1: Color,
    bob2: Color,
}

impl Widget for DoublePendulumsWidget<'_> {
    fn render(self, area: Rect, buf: &mut Buffer) {
        // Get the dimensions of the area minus the borders
        let inner_w = area.width.saturating_sub(2) as f64;
        let inner_h = area.height.saturating_sub(2) as f64;

        // Convert to physical pixel units so we can compare the two axes directly.
        // Cells are ~0.5 wide relative to their height, so scale x accordingly.
        let phys_w = inner_w * CELL_ASPECT;
        let phys_h = inner_h;

        // The smaller physical dimension is the constraint — fit VIEW_RADIUS to it
        // and let the other axis be wider, giving letterbox/pillarbox padding.
        let min_dim = phys_w.min(phys_h);
        let x_half = phys_w * VIEW_RADIUS / min_dim;
        let y_half = phys_h * VIEW_RADIUS / min_dim;

        let snapshots: Vec<SimSnapshot> = self
            .simulations
            .iter()
            .map(|sim| {
                let (x1, y1, x2, y2) = sim.state.positions();
                let &(tr, tg, tb, bob1, bob2) = &PALETTE[sim.color_idx % PALETTE.len()];
                SimSnapshot {
                    trail: sim.trail.iter().copied().collect(),
                    x1,
                    y1,
                    x2,
                    y2,
                    tr,
                    tg,
                    tb,
                    bob1,
                    bob2,
                }
            })
            .collect();

        Canvas::default()
            .block(Block::bordered())
            .x_bounds([-x_half, x_half])
            .y_bounds([-y_half, y_half])
            .paint(move |ctx| {
                for snap in &snapshots {
                    let n = snap.trail.len();
                    for i in 1..n {
                        let (px, py) = snap.trail[i - 1];
                        let (qx, qy) = snap.trail[i];
                        let t = i as f64 / n as f64;
                        ctx.draw(&Line {
                            x1: px,
                            y1: py,
                            x2: qx,
                            y2: qy,
                            color: Color::Rgb(
                                (snap.tr as f64 * t) as u8,
                                (snap.tg as f64 * t) as u8,
                                (snap.tb as f64 * t) as u8,
                            ),
                        });
                    }
                    ctx.draw(&Line {
                        x1: 0.0,
                        y1: 0.0,
                        x2: snap.x1,
                        y2: snap.y1,
                        color: Color::DarkGray,
                    });
                    ctx.draw(&Line {
                        x1: snap.x1,
                        y1: snap.y1,
                        x2: snap.x2,
                        y2: snap.y2,
                        color: Color::DarkGray,
                    });
                    ctx.draw(&Circle {
                        x: snap.x1,
                        y: snap.y1,
                        radius: 0.07,
                        color: snap.bob1,
                    });
                    ctx.draw(&Circle {
                        x: snap.x2,
                        y: snap.y2,
                        radius: 0.07,
                        color: snap.bob2,
                    });
                }
            })
            .render(area, buf);
    }
}

// ── Entry point ────────────────────────────────────────────────────────────────

pub fn run() -> io::Result<()> {
    let mut terminal = ratatui::init();
    let result = event_loop(&mut terminal);
    ratatui::restore();
    result
}

fn event_loop(terminal: &mut ratatui::DefaultTerminal) -> io::Result<()> {
    let mut simulations = default_simulations();
    let mut paused = false;
    let mut mode = RenderMode::Overlapping;

    let frame_dur = Duration::from_secs_f64(1.0 / TARGET_FPS);
    let steps_per_frame = (frame_dur.as_secs_f64() / PHYSICS_DT).ceil() as usize;
    let mut last_frame = Instant::now();

    loop {
        // ── Input ──────────────────────────────────────────────────────────────
        while event::poll(Duration::ZERO)? {
            if let Event::Key(key) = event::read()? {
                match key.code {
                    KeyCode::Char('q') => return Ok(()),
                    KeyCode::Char('c') if key.modifiers.contains(KeyModifiers::CONTROL) => {
                        return Ok(());
                    }
                    KeyCode::Char('r') => simulations = random_simulations(),
                    KeyCode::Char(' ') => paused = !paused,
                    KeyCode::Tab => mode.toggle(),
                    _ => {}
                }
            }
        }

        // ── Timing ─────────────────────────────────────────────────────────────
        if last_frame.elapsed() < frame_dur {
            std::thread::sleep(Duration::from_millis(1));
            continue;
        }
        last_frame = Instant::now();

        // ── Physics ────────────────────────────────────────────────────────────
        if !paused {
            simulations
                .par_iter_mut()
                .for_each(|sim| sim.advance(steps_per_frame));
        }

        // ── Render ─────────────────────────────────────────────────────────────
        terminal.draw(|frame| {
            let [canvas_area, status_area] =
                Layout::vertical([Constraint::Min(0), Constraint::Length(1)]).areas(frame.area());

            match mode {
                RenderMode::Overlapping => {
                    frame.render_widget(
                        DoublePendulumsWidget {
                            simulations: &simulations,
                        },
                        canvas_area,
                    );
                }
                RenderMode::Grid => {
                    // let panels =
                    //     Layout::horizontal(vec![
                    //         Constraint::Ratio(1, simulations.len() as u32);
                    //         simulations.len()
                    //     ])
                    //     .split(canvas_area);
                    let cols =
                        Layout::horizontal(vec![Constraint::Ratio(1, 5); 5]).split(canvas_area);

                    let panels = cols.iter().flat_map(|&col| {
                        Layout::vertical(vec![Constraint::Ratio(1, 4); 4])
                            .split(col)
                            .iter()
                            .copied()
                            .collect::<Vec<_>>()
                    });

                    for (sim, panel) in simulations.iter().zip(panels) {
                        frame.render_widget(
                            DoublePendulumsWidget {
                                simulations: std::slice::from_ref(sim),
                            },
                            panel,
                        );
                    }
                }
            }

            let status = if paused {
                " [PAUSED]  tab: toggle view  r: randomize  space: pause  q: quit"
            } else {
                " tab: toggle view  r: randomize  space: pause  q: quit"
            };
            frame.render_widget(
                Paragraph::new(status).style(Style::default().fg(Color::DarkGray)),
                status_area,
            );
        })?;
    }
}
