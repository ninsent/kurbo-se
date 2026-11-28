// Copyright 2026 the kurbo-se Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Dash edges at corners, measured rather than judged by eye: the outline
//! must change continuously as `dash.offset` moves a dash edge through a
//! corner.
//!
//! Stroked as an independent run, the way kurbo strokes dashes, a dash drew
//! a corner's join whole once it reached past the vertex and not at all
//! while it stopped short of it, and its cap turned to the new direction at
//! once. With an animated offset, joins and caps flashed (user report,
//! 2026-11). On a star tip with round joins and butt dash caps, a dash end
//! moved 0.05 past the vertex added 15 units² at once, where the step
//! itself sweeps 0.4. Each case here moves a dash edge by a hair across
//! the places where the outline jumped, or could jump, and measures how
//! much of a box around the vertex changes.

use kurbo::{BezPath, Cap, Join, PathEl, Point, Rect, Shape, Vec2};
use kurbo_se::{DashStyle, StrokeAlignment, StrokeStyle, stroke_aligned};

const WIDTH: f64 = 8.0;
const HALF: f64 = 0.5 * WIDTH;
/// How far each case moves the dash edge: from `-HAIR` to `+HAIR` around
/// the probed position.
const HAIR: f64 = 1e-3;
/// Most the box may change over that move. A continuous outline changes by
/// about `WIDTH · 2·HAIR` plus a few cells of the grid where an edge crosses
/// a sample point.
const MAX_CHANGE: f64 = 0.5;
/// Samples along each side of the box. A cell is 1/16 unit².
const GRID: usize = 96;

/// The five-pointed star of the report, with its tip angle of 38°.
fn star() -> BezPath {
    let mut p = BezPath::new();
    for i in 0..10 {
        let r = if i % 2 == 0 { 100.0 } else { 40.0 };
        let (s, c) = (core::f64::consts::PI * i as f64 / 5.0 - 0.3).sin_cos();
        let pt = (150.0 + r * c, 150.0 + r * s);
        if i == 0 {
            p.move_to(pt);
        } else {
            p.line_to(pt);
        }
    }
    p.close_path();
    p
}

/// A star vertex: where it is, and its arc length along the contour.
struct Vertex {
    name: &'static str,
    at: Point,
    s: f64,
}

/// One tip and one reflex corner, both away from the contour's start.
fn vertices(star: &BezPath) -> [Vertex; 2] {
    let pts: Vec<Point> = star
        .elements()
        .iter()
        .filter_map(|e| e.end_point())
        .collect();
    let edge = (pts[1] - pts[0]).hypot();
    [
        Vertex {
            name: "tip",
            at: pts[2],
            s: 2.0 * edge,
        },
        Vertex {
            name: "reflex",
            at: pts[3],
            s: 3.0 * edge,
        },
    ]
}

/// The nonzero coverage of `path` sampled over an `n × n` grid on `bbox`,
/// as the area that differs from `other`'s.
fn changed_area(path: &BezPath, other: &BezPath, bbox: Rect, n: usize) -> f64 {
    let near = |p: &BezPath| {
        // Only the dashes reaching into the box can change it, and the
        // winding of a few of them is far cheaper to sample than the star's.
        let mut keep = BezPath::new();
        let mut run: Vec<PathEl> = Vec::new();
        let mut flush = |run: &mut Vec<PathEl>| {
            let sub = BezPath::from_vec(core::mem::take(run));
            if sub.bounding_box().intersect(bbox).area() > 0.0 {
                keep.extend(sub.iter());
            }
        };
        for el in p.elements() {
            if matches!(el, PathEl::MoveTo(_)) && !run.is_empty() {
                flush(&mut run);
            }
            run.push(*el);
        }
        flush(&mut run);
        keep
    };
    let (a, b) = (near(path), near(other));
    let cell = bbox.area() / (n * n) as f64;
    let mut changed = 0;
    for iy in 0..n {
        for ix in 0..n {
            let p = Point::new(
                bbox.x0 + (ix as f64 + 0.5) / n as f64 * bbox.width(),
                bbox.y0 + (iy as f64 + 0.5) / n as f64 * bbox.height(),
            );
            if (a.winding(p) != 0) != (b.winding(p) != 0) {
                changed += 1;
            }
        }
    }
    changed as f64 * cell
}

/// Move a dash edge from `e − HAIR` to `e + HAIR` past `v` (negative `e` is
/// before it) and return how much of a box around `v` and the edge
/// changes. `edge_at` maps an edge position along the contour to the dash
/// style that puts the edge there.
fn jump(v: &Vertex, e: f64, style_at: impl Fn(f64) -> StrokeStyle) -> f64 {
    let star = star();
    // Boxes around the vertex and around the edge, sampled as finely as
    // `GRID` samples `3·WIDTH`, but no finer than 160 samples a side. A
    // continuous move by a hair flips no more than a cell or two even then.
    let around = |p: Point| Rect::from_center_size(p, (3.0 * WIDTH, 3.0 * WIDTH));
    let bbox = around(v.at).union(around(v.at + edge_dir(v, e) * e.abs()));
    let n = (GRID as f64 * bbox.width().max(bbox.height()) / (3.0 * WIDTH)).ceil() as usize;
    let n = n.min(160);
    let before = stroke_aligned(&star, &style_at(v.s + e - HAIR), 1e-3);
    let after = stroke_aligned(&star, &style_at(v.s + e + HAIR), 1e-3);
    changed_area(&before, &after, bbox, n)
}

/// The unit direction from `v` along the contour to an edge `e` past it.
fn edge_dir(v: &Vertex, e: f64) -> Vec2 {
    let pts: Vec<Point> = star()
        .elements()
        .iter()
        .filter_map(|el| el.end_point())
        .collect();
    let k = pts.iter().position(|p| (*p - v.at).hypot() < 1e-9).unwrap();
    let n = pts.len();
    if e >= 0.0 {
        (pts[(k + 1) % n] - v.at).normalize()
    } else {
        (pts[(k + n - 1) % n] - v.at).normalize()
    }
}

/// A corner's window as the crate sets it (see `Pivot` in
/// `src/expand.rs`), before it shares the edges with its neighbours: the
/// pivot `a`, how far the run reaches `before` and `after` the vertex, and
/// how long the cut's end on the path stops at the vertex. With `θ` the
/// turn and `d_i`, `d_o` the distances of the band's inner and outer edges
/// from the path:
///
/// - If `d_i > 0`, the cut turns about the inner corner, `a = d_i·tan(θ/2)`
///   either side of the vertex, and the run reaches `a + max(a/2,
///   d_i·sin θ − a)` either side.
/// - If the inner edge is the path, the cut's end on the path stops at the
///   vertex for `dwell = d_o·tan(θ/2)` while the cut turns, and catches up
///   by `3·dwell`. The run starts `dwell/2` before the vertex.
///
/// Both `a` and `dwell` are at most one and a half widths. A corner whose
/// inner corner lies further out keeps the plain run: `None`.
fn wanted(tip: bool, alignment: StrokeAlignment) -> Option<[f64; 4]> {
    let star = star();
    let [t, r] = vertices(&star);
    let v = if tip { t } else { r };
    let pts: Vec<Point> = star
        .elements()
        .iter()
        .filter_map(|el| el.end_point())
        .collect();
    let k = pts.iter().position(|p| (*p - v.at).hypot() < 1e-9).unwrap();
    let n = pts.len();
    let t_in = v.at - pts[(k + n - 1) % n];
    let t_out = pts[(k + 1) % n] - v.at;
    let turn = t_in.cross(t_out).atan2(t_in.dot(t_out)).abs();
    let tan_half = (0.5 * turn).tan();
    // The fill is on the inside of the turn at a tip and on the outside of
    // it at a reflex corner.
    let (d_in, d_out) = match alignment {
        StrokeAlignment::Center => (HALF, HALF),
        StrokeAlignment::Inside if tip => (WIDTH, 0.0),
        StrokeAlignment::Outside if !tip => (WIDTH, 0.0),
        _ => (0.0, WIDTH),
    };
    let most = 1.5 * WIDTH;
    if d_in > 0.0 {
        let a = d_in * tan_half;
        let reach = a + (0.5 * a).max(d_in * turn.sin() - a);
        (a <= most).then_some([a, reach, reach, 0.0])
    } else {
        let dwell = (d_out * tan_half).min(most);
        Some([0.0, 0.5 * dwell, 3.0 * dwell, dwell])
    }
}

/// Where the motion of a dash edge changes near `v`, for a band with
/// `alignment`: where the cut starts and stops turning, both ends of the
/// run's reach, and half a width outside them, where a square cap starts
/// and stops reaching the window. Tips and reflex corners alternate on the
/// star, and two windows on an edge share it in proportion to what each
/// wants when they do not both fit.
fn breakpoints(v: &Vertex, alignment: StrokeAlignment) -> Vec<f64> {
    let star = star();
    let pts: Vec<Point> = star
        .elements()
        .iter()
        .filter_map(|el| el.end_point())
        .collect();
    let edge = (pts[1] - pts[0]).hypot();
    let tip = v.name == "tip";
    let Some([a, before, after, dwell]) = wanted(tip, alignment) else {
        // The plain run: only the vertex and half a width either side.
        return vec![-HALF, 0.0, HALF];
    };
    let [_, n_before, n_after, _] = wanted(!tip, alignment).unwrap_or([0.0; 4]);
    let share = |mine: f64, other: f64| {
        if mine + other <= edge {
            mine
        } else {
            edge * mine / (mine + other)
        }
    };
    let (room_in, room_out) = (share(before, n_after), share(after, n_before));
    let (before, after, mut points) = if a > 0.0 {
        let reach = after.min(room_in).min(room_out);
        let a = a.min(reach);
        (reach, reach, vec![-reach, -a, 0.0, a, reach])
    } else {
        let scale = (room_out / after).min(1.0);
        let (after, dwell) = (after * scale, dwell * scale);
        let before = before.min(room_in);
        (before, after, vec![-before, 0.0, dwell, after])
    };
    points.extend([-before - HALF, after + HALF]);
    points
}

/// The pattern `30, 20` with its offset chosen so that a dash's end, or its
/// start, lies at arc length `s`.
fn dash_edge_at(s: f64, end: bool, base: &StrokeStyle, cap: Cap) -> StrokeStyle {
    let (dash, gap) = (30.0, 20.0);
    let offset = if end { dash - s } else { -s };
    base.clone()
        .with_dash(DashStyle::new(dash, gap).with_offset(offset).with_cap(cap))
}

/// Every join and dash cap, at a tip and a reflex corner, with the dash's
/// end and with its start crossing. The probed positions are where the
/// motion changes (see [`breakpoints`]): the vertex, where the outline used
/// to jump, where the cut starts and stops turning, both ends of the run's
/// reach, and half a width outside them, where a square cap starts and
/// stops reaching the window.
fn assert_continuous(alignment: StrokeAlignment, vertex: &str) {
    let star = star();
    for v in vertices(&star).into_iter().filter(|v| v.name == vertex) {
        let probes = breakpoints(&v, alignment);
        for join in [Join::Round, Join::Miter, Join::Bevel] {
            for cap in [Cap::Butt, Cap::Round, Cap::Square] {
                let base = StrokeStyle::new(WIDTH)
                    .with_alignment(alignment)
                    .with_join(join);
                for end in [true, false] {
                    for &e in &probes {
                        let changed = jump(&v, e, |s| dash_edge_at(s, end, &base, cap));
                        assert!(
                            changed <= MAX_CHANGE,
                            "{alignment:?} {join:?} join, {cap:?} cap, dash {} at {}{e:+}: \
                             the outline jumped by {changed:.2} units²",
                            if end { "end" } else { "start" },
                            v.name,
                        );
                    }
                }
            }
        }
    }
}

// One test per alignment and corner, so that they run in parallel.

#[test]
fn centered_dash_edges_round_a_tip_continuously() {
    assert_continuous(StrokeAlignment::Center, "tip");
}

#[test]
fn centered_dash_edges_round_a_reflex_corner_continuously() {
    assert_continuous(StrokeAlignment::Center, "reflex");
}

#[test]
fn inside_dash_edges_round_a_tip_continuously() {
    assert_continuous(StrokeAlignment::Inside, "tip");
}

#[test]
fn inside_dash_edges_round_a_reflex_corner_continuously() {
    assert_continuous(StrokeAlignment::Inside, "reflex");
}

#[test]
fn outside_dash_edges_round_a_tip_continuously() {
    assert_continuous(StrokeAlignment::Outside, "tip");
}

#[test]
fn outside_dash_edges_round_a_reflex_corner_continuously() {
    assert_continuous(StrokeAlignment::Outside, "reflex");
}

/// Where a one-sided band lies on the inside of the turn, a square cap on a
/// dash edge just short of the vertex runs along the source edge to it and
/// on past it. The fill mask's Boolean could not tell which side that
/// shared stretch belonged to, and whole dashes came and went as the offset
/// moved: an inside dash at the tip measured 70.7, 5.7, 70.0 and 4.9 units²
/// at offsets 0.25 apart. Here the edges sweep through those corners in
/// steps of 0.25. The pattern moves as a whole, so the box can hold this
/// dash's edge and the neighbouring dash's across the gap, each sweeping
/// `WIDTH · 0.25 = 2` per step.
#[test]
fn one_sided_square_caps_do_not_flicker_at_corners() {
    const STEP: f64 = 0.25;
    let star = star();
    let [tip, reflex] = vertices(&star);
    for (alignment, v) in [
        (StrokeAlignment::Inside, &tip),
        (StrokeAlignment::Outside, &reflex),
    ] {
        let base = StrokeStyle::new(WIDTH).with_alignment(alignment);
        let bbox = Rect::from_center_size(v.at, (3.0 * WIDTH, 3.0 * WIDTH));
        for end in [true, false] {
            let stroke_at = |e: f64| {
                let style = dash_edge_at(v.s + e, end, &base, Cap::Square);
                stroke_aligned(&star, &style, 1e-3)
            };
            let mut prev = stroke_at(-WIDTH);
            for k in 1..=(2.0 * WIDTH / STEP) as usize {
                let e = -WIDTH + k as f64 * STEP;
                let next = stroke_at(e);
                let changed = changed_area(&prev, &next, bbox, GRID);
                assert!(
                    changed <= 5.0,
                    "{alignment:?} square cap, dash {} at {}{e:+}: the outline changed \
                     by {changed:.2} units² in one step",
                    if end { "end" } else { "start" },
                    v.name,
                );
                prev = next;
            }
        }
    }
}

/// A square dot turns with the path through a corner instead of flipping
/// to the new direction at once. Round dots have no direction to turn.
#[test]
fn square_dots_turn_through_corners() {
    let star = star();
    for v in vertices(&star) {
        for alignment in [StrokeAlignment::Center, StrokeAlignment::Outside] {
            let base = StrokeStyle::new(WIDTH).with_alignment(alignment);
            let dot_at = |s: f64| {
                base.clone().with_dash(
                    DashStyle::from_pattern([0.0, 50.0])
                        .with_offset(-s)
                        .with_cap(Cap::Square),
                )
            };
            // The dot swings over a quarter width either side of the vertex.
            for e in [-0.5 * HALF, 0.0, 0.5 * HALF] {
                let changed = jump(&v, e, dot_at);
                assert!(
                    changed <= MAX_CHANGE,
                    "{alignment:?} square dot at {}{e:+}: the outline jumped by {changed:.2} units²",
                    v.name,
                );
            }
        }
    }
}

/// Outside every corner's window, a dash is the independent run it always
/// was: the same elements as stroking its stretch of path solid, with the
/// dash cap on both ends. The window of this right angle reaches
/// `1.5·HALF` either side of the vertex.
#[test]
fn dashes_clear_of_corners_are_unchanged() {
    let mut path = BezPath::new();
    path.move_to((0.0, 0.0));
    path.line_to((100.0, 0.0));
    path.line_to((100.0, 100.0));
    // The one dash runs from 70 to 130, round the corner at 100.
    let mut stretch = BezPath::new();
    stretch.move_to((70.0, 0.0));
    stretch.line_to((100.0, 0.0));
    stretch.line_to((100.0, 30.0));
    for join in [Join::Round, Join::Miter, Join::Bevel] {
        for cap in [Cap::Butt, Cap::Round, Cap::Square] {
            let solid = StrokeStyle::new(WIDTH).with_join(join).with_caps(cap);
            let dashed = StrokeStyle::new(WIDTH).with_join(join).with_dash(
                DashStyle::new(60.0, 1000.0)
                    .with_offset(-70.0)
                    .with_cap(cap),
            );
            let want = stroke_aligned(&stretch, &solid, 1e-3);
            let got = stroke_aligned(&path, &dashed, 1e-3);
            assert_eq!(
                want.elements().len(),
                got.elements().len(),
                "{join:?}/{cap:?}: element count"
            );
            for (w, g) in want.elements().iter().zip(got.elements()) {
                let close = match (w, g) {
                    (PathEl::MoveTo(a), PathEl::MoveTo(b))
                    | (PathEl::LineTo(a), PathEl::LineTo(b)) => (*a - *b).hypot() < 1e-9,
                    (PathEl::CurveTo(a1, a2, a3), PathEl::CurveTo(b1, b2, b3)) => {
                        (*a1 - *b1).hypot() < 1e-9
                            && (*a2 - *b2).hypot() < 1e-9
                            && (*a3 - *b3).hypot() < 1e-9
                    }
                    (PathEl::ClosePath, PathEl::ClosePath) => true,
                    _ => false,
                };
                assert!(close, "{join:?}/{cap:?}: {w:?} became {g:?}");
            }
        }
    }
}

/// A dash ending just past a sharp bevel or round tip used to cut a notch
/// into its own incoming strip. The inner side of the join ran straight
/// from the end of one strip's inner edge to the start of the other's, and
/// that chord, with the vertex, bounds a triangle wound against the strip.
/// Only an outgoing strip long enough to cover the triangle made up for it.
#[test]
fn a_short_tail_past_a_corner_leaves_no_notch() {
    let star = star();
    let [tip, _] = vertices(&star);
    let pts: Vec<Point> = star
        .elements()
        .iter()
        .filter_map(|e| e.end_point())
        .collect();
    let t_in = (pts[2] - pts[1]).normalize();
    let t_out = (pts[3] - pts[2]).normalize();
    // The triangle: the vertex and the two inner strip corners there.
    let into_turn = t_in.cross(t_out).signum();
    let inner = |t: Vec2| into_turn * HALF * Vec2::new(-t.y, t.x);
    let probe = tip.at + (inner(t_in) + inner(t_out)) / 3.0;
    for join in [Join::Bevel, Join::Round] {
        let base = StrokeStyle::new(WIDTH).with_join(join);
        for tail in [0.01, 0.1, 0.5] {
            let out = stroke_aligned(
                &star,
                &dash_edge_at(tip.s + tail, true, &base, Cap::Butt),
                1e-3,
            );
            assert_ne!(
                out.winding(probe),
                0,
                "{join:?}: a tail of {tail} past the tip left {probe:?} unpainted"
            );
        }
    }
}
