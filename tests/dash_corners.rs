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

use kurbo::{BezPath, Cap, Join, ParamCurve, ParamCurveArclen, PathEl, Point, Rect, Shape, Vec2};
use kurbo_se::{DashStyle, StrokeAlignment, StrokeSide, StrokeStyle, stroke_aligned};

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
    star_with(40.0)
}

/// A five-pointed star with its tips 100 from the centre and its reflex
/// corners `r_in` from it. At 20 the tips are 16° needles, sharper than any
/// corner a pivoting cut goes round.
fn star_with(r_in: f64) -> BezPath {
    let mut p = BezPath::new();
    for i in 0..10 {
        let r = if i % 2 == 0 { 100.0 } else { r_in };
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

/// The subpaths of `p` whose boxes reach into `bbox`. Only those can paint
/// it, and the winding of a few dashes is far cheaper to sample than the
/// whole star's.
fn near(p: &BezPath, bbox: Rect) -> BezPath {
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
}

/// The nonzero coverage of `path` sampled over an `n × n` grid on `bbox`,
/// as the area that differs from `other`'s.
fn changed_area(path: &BezPath, other: &BezPath, bbox: Rect, n: usize) -> f64 {
    let (a, b) = (near(path, bbox), near(other, bbox));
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
    jump_on(&star(), v, e, style_at)
}

/// [`jump`] on any of the stars.
fn jump_on(star: &BezPath, v: &Vertex, e: f64, style_at: impl Fn(f64) -> StrokeStyle) -> f64 {
    // Boxes around the vertex and around the edge, sampled as finely as
    // `GRID` samples `3·WIDTH`, but no finer than 160 samples a side. A
    // continuous move by a hair flips no more than a cell or two even then.
    let around = |p: Point| Rect::from_center_size(p, (3.0 * WIDTH, 3.0 * WIDTH));
    let bbox = around(v.at).union(around(v.at + edge_dir(star, v, e) * e.abs()));
    let n = (GRID as f64 * bbox.width().max(bbox.height()) / (3.0 * WIDTH)).ceil() as usize;
    let n = n.min(160);
    let before = stroke_aligned(star, &style_at(v.s + e - HAIR), 1e-3);
    let after = stroke_aligned(star, &style_at(v.s + e + HAIR), 1e-3);
    changed_area(&before, &after, bbox, n)
}

/// The unit direction from `v` along the contour to an edge `e` past it.
fn edge_dir(star: &BezPath, v: &Vertex, e: f64) -> Vec2 {
    let pts: Vec<Point> = star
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
///
/// A square dash cap is the stroke's own extension: such a dash is the
/// stretch half a width longer at each end, butt. On straight segments
/// like these that paints what the square cap does.
#[test]
fn dashes_clear_of_corners_are_unchanged() {
    let mut path = BezPath::new();
    path.move_to((0.0, 0.0));
    path.line_to((100.0, 0.0));
    path.line_to((100.0, 100.0));
    // The one dash runs from 70 to 130, round the corner at 100.
    let stretch = |reach: f64| {
        let mut stretch = BezPath::new();
        stretch.move_to((70.0 - reach, 0.0));
        stretch.line_to((100.0, 0.0));
        stretch.line_to((100.0, 30.0 + reach));
        stretch
    };
    for join in [Join::Round, Join::Miter, Join::Bevel] {
        for cap in [Cap::Butt, Cap::Round, Cap::Square] {
            let (stretch, solid_cap) = if cap == Cap::Square {
                (stretch(HALF), Cap::Butt)
            } else {
                (stretch(0.0), cap)
            };
            let solid = StrokeStyle::new(WIDTH).with_join(join).with_caps(solid_cap);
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

/// How much of `dashed` lies outside `solid`, sampled over an `n × n` grid
/// on `bbox`.
fn area_outside(dashed: &BezPath, solid: &BezPath, bbox: Rect, n: usize) -> f64 {
    let dashed = near(dashed, bbox);
    let cell = bbox.area() / (n * n) as f64;
    let mut outside = 0;
    for iy in 0..n {
        for ix in 0..n {
            let p = Point::new(
                bbox.x0 + (ix as f64 + 0.5) / n as f64 * bbox.width(),
                bbox.y0 + (iy as f64 + 0.5) / n as f64 * bbox.height(),
            );
            if dashed.winding(p) != 0 && solid.winding(p) == 0 {
                outside += 1;
            }
        }
    }
    outside as f64 * cell
}

/// A dash is a stretch of the solid stroke, whatever its cap: near a
/// corner it never reaches outside the stroke that the same style draws
/// solid.
///
/// Round caps did (user report, 2026-12). A round cap on a cut going round
/// a corner was a half ellipse over the whole slanted cut, and its bulge
/// crossed the band's edge: on this star's tip a miter-joined dash put 24
/// units² outside the stroke, and a bevelled one 6.5. A round cap is now
/// the half circle about the band's middle. A centered dash keeps that
/// round end all the way round a corner. A miter then grows out of the
/// round join behind the cap, and the cap stops at a bevel's edge.
#[test]
fn dashes_stay_inside_the_solid_stroke() {
    let star = star();
    for v in vertices(&star) {
        let bbox = Rect::from_center_size(v.at, (4.0 * WIDTH, 4.0 * WIDTH));
        for alignment in [
            StrokeAlignment::Center,
            StrokeAlignment::Inside,
            StrokeAlignment::Outside,
        ] {
            for join in [Join::Miter, Join::Bevel, Join::Round] {
                let base = StrokeStyle::new(WIDTH)
                    .with_alignment(alignment)
                    .with_join(join);
                let solid = stroke_aligned(&star, &base, 1e-3);
                for cap in [Cap::Butt, Cap::Round, Cap::Square] {
                    for end in [true, false] {
                        for e in [-3.0, -1.0, 0.0, 1.0, 3.0, 8.0] {
                            let style = dash_edge_at(v.s + e, end, &base, cap);
                            let dashed = stroke_aligned(&star, &style, 1e-3);
                            let outside = area_outside(&dashed, &solid, bbox, 48);
                            assert!(
                                outside <= 1.0,
                                "{alignment:?} {join:?} join, {cap:?} cap, dash {} at {}{e:+}: \
                                 {outside:.2} units² of the dash lie outside the solid stroke",
                                if end { "end" } else { "start" },
                                v.name,
                            );
                        }
                    }
                }
            }
        }
    }
}

/// The tip of `star` as a dash arrives at it.
struct TipFrame {
    tip: Vertex,
    /// The unit directions the path comes in and goes out along.
    t_in: Vec2,
    t_out: Vec2,
    /// The unit normal of the incoming segment on the outside of the turn.
    outward: Vec2,
    /// `tan(θ/2)` for the turn of `θ` there.
    tan_half: f64,
}

fn tip_frame(star: &BezPath) -> TipFrame {
    let [tip, _] = vertices(star);
    let pts: Vec<Point> = star
        .elements()
        .iter()
        .filter_map(|e| e.end_point())
        .collect();
    let t_in = (pts[2] - pts[1]).normalize();
    let t_out = (pts[3] - pts[2]).normalize();
    let out = (t_in - t_out).normalize();
    let side = Vec2::new(-t_in.y, t_in.x);
    let outward = if side.dot(out) > 0.0 { side } else { -side };
    let tan_half = t_in.cross(t_out).abs() / (1.0 + t_in.dot(t_out));
    TipFrame {
        tip,
        t_in,
        t_out,
        outward,
        tan_half,
    }
}

/// Whether one round-capped dash of length `dash` whose end lies `past`
/// beyond the tip's vertex, on `star` stroked with `base`, paints the
/// point `along` straight on from the vertex, the way the path came in,
/// and `across` towards the outside of the turn.
fn painted_past_tip(
    star: &BezPath,
    base: &StrokeStyle,
    dash: f64,
    past: f64,
    along: f64,
    across: f64,
) -> bool {
    let f = tip_frame(star);
    painted_at(
        star,
        base,
        dash,
        past,
        f.tip.at + along * f.t_in + across * f.outward,
    )
}

/// Whether that dash paints `at`.
fn painted_at(star: &BezPath, base: &StrokeStyle, dash: f64, past: f64, at: Point) -> bool {
    let tip = tip_frame(star).tip;
    let style = base.clone().with_dash(
        DashStyle::new(dash, 400.0)
            .with_offset(dash - (tip.s + past))
            .with_cap(Cap::Round),
    );
    stroke_aligned(star, &style, 1e-3).winding(at) != 0
}

/// Whether a point nine tenths of the way from the tip's vertex to the tip
/// of its miter is painted by that dash. The miter's tip lies `reach`
/// outwards and `reach·tan(θ/2)` straight on, `reach` being how far the
/// band reaches on that side.
fn tip_painted(star: &BezPath, base: &StrokeStyle, reach: f64, dash: f64, past: f64) -> bool {
    let tan_half = tip_frame(star).tan_half;
    painted_past_tip(star, base, dash, past, 0.9 * reach * tan_half, 0.9 * reach)
}

/// On a centered stroke, a dash's round end goes straight on into a miter
/// corner and the miter's far edge cuts it off, until the corner's point
/// is all that is left of the round end. The end runs ahead of its place
/// to get there: the point is whole just as the end reaches the vertex,
/// and stays whole while the dash is on the corner. The dash's start
/// leaves the same way, the other way round.
///
/// Before this the miter grew out of the round join as the dash's edges
/// left the corner behind, so the corner swelled from round to pointed
/// and back with every dash, and then, for a day, the edge pivoted with a
/// half circle on the cut, which at a sharp tip was a spike with a blob on
/// its side (user reports, 2026-12).
#[test]
fn a_round_dash_end_goes_straight_on_into_a_miter() {
    let star = star();
    let base = StrokeStyle::new(WIDTH).with_join(Join::Miter);
    // How far the miter's tip is ahead of the vertex: 11.5 here.
    let a = HALF * tip_frame(&star).tan_half;
    let painted = |past: f64| tip_painted(&star, &base, HALF, 60.0, past);
    // The end starts to run `a` before the vertex, and its cap is about
    // the vertex half-way there. Until then the corner is the round one.
    assert!(!painted(-a - 1.0));
    assert!(!painted(-0.5 * a - 0.5), "the tip came before the cap did");
    // The tip is in as the end gets to the vertex, and stays.
    assert!(painted(-0.5), "the tip was not in when the end arrived");
    assert!(painted(0.5));
    assert!(painted(30.0));
    assert!(painted(59.5), "the tip went before the start edge came");
    // The start has passed the vertex and its cap is still in the corner.
    assert!(painted(60.5), "the tip went as the start edge passed");
    assert!(
        !painted(60.0 + 0.5 * a + 0.5),
        "the cap never left the corner"
    );

    // Half-way in, the cap's center is `a/2` past the vertex. It is the
    // round end the dash has anywhere else: the band's outer edge goes on
    // to beside the center, and the half circle from there.
    let mid = -0.25 * a;
    let at = |along: f64, across: f64| painted_past_tip(&star, &base, 60.0, mid, along, across);
    assert!(at(0.5 * a - 0.5, HALF - 0.3), "the band's edge stops short");
    assert!(
        !at(0.5 * a + 1.5, HALF - 0.2),
        "the end is not round: this is in the miter, beyond the half circle"
    );
    // Straight on from the vertex the miter's far edge is nearer than the
    // half circle, and cuts it off.
    let tan_half = tip_frame(&star).tan_half;
    let sin = 2.0 * tan_half / (1.0 + tan_half * tan_half);
    let far_edge = HALF / sin;
    assert!(
        far_edge < 0.5 * a + HALF,
        "the far edge does not cut this cap"
    );
    assert!(at(far_edge - 0.3, 0.0));
    assert!(!at(far_edge + 0.3, 0.0), "the cap reaches past the miter");
}

/// The same holds at a corner too sharp for a butt edge to pivot through:
/// a round end needs no window to turn in. The tips of this star are 33°
/// wide, sharper than the 37° a pivot needs and blunter than the 29° at
/// which the miter gives way to a bevel.
#[test]
fn a_round_dash_end_goes_into_a_needle() {
    let needle = star_with(36.0);
    let base = StrokeStyle::new(WIDTH).with_join(Join::Miter);
    let a = HALF * tip_frame(&needle).tan_half;
    let painted = |past: f64| tip_painted(&needle, &base, HALF, 80.0, past);
    assert!(!painted(-0.5 * a - 0.5));
    assert!(painted(-0.5), "the tip was not in when the end arrived");
    assert!(painted(0.5));
    assert!(painted(40.0));
    assert!(painted(80.5));
    assert!(!painted(80.0 + 0.5 * a + 0.5));
}

/// A stroke on one side of the path does the same where it lies on the
/// outside of the turn. Its band has a corner of its own, where its middle
/// line turns: `a` past the vertex's place, with the miter's tip `a`
/// further on. So the round end first goes straight on past the vertex,
/// off the path, then into the tip, and comes out along the next
/// segment's line from the band's corner, level with the vertex only
/// later.
///
/// Such an end used to pivot about the vertex with a half circle on the
/// cut, which a sharp tip showed as a spike with a blob beside it, and
/// before that the miter grew out of a round join behind the cut.
#[test]
fn an_outside_round_dash_end_goes_into_a_miter() {
    let star = star();
    let base = StrokeStyle::new(WIDTH)
        .with_join(Join::Miter)
        .with_alignment(StrokeAlignment::Outside);
    let f = tip_frame(&star);
    // The band is `WIDTH` wide, so its middle is `HALF` from the path.
    let a = HALF * f.tan_half;
    let painted = |past: f64| tip_painted(&star, &base, WIDTH, 60.0, past);
    // The end starts to run `2a` before the vertex and is at the band's
    // corner `a/2` before it, with the tip still to come.
    assert!(!painted(-2.0 * a - 1.0));
    assert!(!painted(-4.0), "the tip came before the cap did");
    assert!(painted(-1.0), "the tip was not in when the end arrived");
    assert!(painted(0.5));
    assert!(painted(30.0));
    assert!(painted(59.5), "the tip went before the start edge came");
    assert!(painted(61.0), "the tip went as the start edge passed");
    assert!(!painted(64.0), "the cap never left the corner");

    // On the way in, the end is straight on past the vertex: the usual
    // round end, about a point of the band's middle line.
    let past = -0.7 * a;
    let center = 2.0 * past + 2.0 * a;
    assert!(center > 0.0);
    let at = |along: f64| painted_past_tip(&star, &base, 60.0, past, along, HALF);
    assert!(
        at(center + 0.7 * HALF),
        "the end did not go on past the vertex"
    );
    assert!(!at(center + 1.3 * HALF));

    // On the way out, the miter is whole and the end is a half circle
    // about a point on the next segment's middle line, `2·past` from the
    // band's corner: not yet level with the vertex.
    let past = 0.25 * a;
    let corner = f.tip.at + a * f.t_in + HALF * f.outward;
    let at = |along: f64| painted_at(&star, &base, 60.0, past, corner + along * f.t_out);
    assert!(painted(past));
    assert!(at(2.0 * past + 0.8 * HALF), "the end has not come out");
    assert!(!at(2.0 * past + 1.2 * HALF));
}

/// Where the stroke lies on the inside of the turn, the point a round dash
/// end goes into is the path's own corner, whatever the join. The band's
/// corner, where its middle line turns, is `a` before the vertex on either
/// segment, so the end is there early, goes into the point at its own
/// speed, and comes out along the next segment at half of it.
///
/// Such an end used to pivot about the band's inner corner with a half
/// circle on the cut, or, at a tip this sharp, not at all: the dash was a
/// run of its own there, and jumped.
#[test]
fn an_inside_round_dash_end_goes_into_the_paths_corner() {
    let star = star();
    let f = tip_frame(&star);
    let a = HALF * f.tan_half;
    // The band's corner, and a point of the band a tenth of the way from
    // the path's corner to it.
    let corner = f.tip.at - a * f.t_in - HALF * f.outward;
    let near_tip = f.tip.at + 0.1 * (corner - f.tip.at);
    for join in [Join::Miter, Join::Round, Join::Bevel] {
        let base = StrokeStyle::new(WIDTH)
            .with_join(join)
            .with_alignment(StrokeAlignment::Inside);
        let painted = |past: f64| painted_at(&star, &base, 60.0, past, near_tip);
        assert!(!painted(-a - 1.0), "{join:?}");
        assert!(
            !painted(-4.5),
            "{join:?}: the point came before the cap did"
        );
        assert!(
            painted(-1.5),
            "{join:?}: the point was not in when the end arrived"
        );
        assert!(painted(0.5), "{join:?}");
        assert!(painted(30.0), "{join:?}");
        assert!(
            painted(59.5),
            "{join:?}: the point went before the start edge came"
        );
        assert!(
            painted(61.5),
            "{join:?}: the point went as the start edge passed"
        );
        assert!(!painted(64.5), "{join:?}: the cap never left the corner");

        // Coming out, the end is a half circle about a point `past / 2`
        // along the next segment's middle line from the band's corner.
        // Near the band's corner the other segment's band covers that
        // line, so this looks further along than that reaches.
        let past = 8.0;
        let at = |along: f64| painted_at(&star, &base, 60.0, past, corner + along * f.t_out);
        let sin = 2.0 * f.tan_half / (1.0 + f.tan_half * f.tan_half);
        assert!(0.5 * past + 0.8 * HALF > HALF / sin);
        assert!(
            at(0.5 * past + 0.8 * HALF),
            "{join:?}: the end has not come out"
        );
        assert!(!at(0.5 * past + 1.2 * HALF), "{join:?}");
    }
}

/// A round-capped dash on a centered stroke goes round even a needle-sharp
/// corner without a jump, for every join. It turns no cut there: its round
/// end follows the path, into a miter's point and out again. Butt and
/// square dash caps keep the independent run at such a corner, as before.
#[test]
fn round_capped_dashes_round_a_needle_continuously() {
    // Tips of 16°, which a miter join bevels, and of 33°, which it does
    // not.
    for r_in in [20.0, 36.0] {
        let needle = star_with(r_in);
        for v in vertices(&needle) {
            for join in [Join::Miter, Join::Bevel, Join::Round] {
                let base = StrokeStyle::new(WIDTH).with_join(join);
                for end in [true, false] {
                    for e in [-HALF, -1.0, 0.0, 1.0, HALF, 3.0 * WIDTH] {
                        let changed =
                            jump_on(&needle, &v, e, |s| dash_edge_at(s, end, &base, Cap::Round));
                        assert!(
                            changed <= MAX_CHANGE,
                            "{join:?} join, dash {} at needle {}{e:+} of the {r_in} star: \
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

/// Two cubic arcs that meet in two corners, each turning 58°. The second
/// corner, where the second arc starts, is away from the contour's start.
fn lens() -> BezPath {
    let mut p = BezPath::new();
    p.move_to((50.0, 150.0));
    p.curve_to((100.0, 60.0), (200.0, 60.0), (250.0, 150.0));
    p.curve_to((200.0, 240.0), (100.0, 240.0), (50.0, 150.0));
    p.close_path();
    p
}

/// The lens again, with quadratic arcs, which turn 84° at each corner.
fn quad_lens() -> BezPath {
    let mut p = BezPath::new();
    p.move_to((50.0, 150.0));
    p.quad_to((150.0, 40.0), (250.0, 150.0));
    p.quad_to((150.0, 260.0), (50.0, 150.0));
    p.close_path();
    p
}

/// Move a dash's end, or its start, past the corner where `path`'s second
/// segment starts, through the positions `k · step` for `k` in `steps`,
/// measured from the vertex. Return the most a box about the vertex
/// changes in one step, with the position the edge moved to.
fn worst_step_at_a_curved_corner(
    path: &BezPath,
    base: &StrokeStyle,
    cap: Cap,
    end: bool,
    steps: core::ops::RangeInclusive<i32>,
    step: f64,
) -> (f64, f64) {
    let first = path.segments().next().unwrap();
    let v = Vertex {
        name: "corner",
        at: first.end(),
        s: first.arclen(1e-9),
    };
    // Off the vertex, so that a cut through it never runs along a row,
    // a column or a diagonal of the sample points.
    let bbox = Rect::from_center_size(v.at + Vec2::new(0.07, 0.04), (3.0 * WIDTH, 3.1 * WIDTH));
    let stroke_at = |k: i32| {
        let style = dash_edge_at(v.s + f64::from(k) * step, end, base, cap);
        stroke_aligned(path, &style, 1e-3)
    };
    let mut worst = (0.0, 0.0);
    let mut prev = stroke_at(*steps.start());
    for k in steps.skip(1) {
        let next = stroke_at(k);
        let changed = changed_area(&prev, &next, bbox, 48);
        if changed > worst.0 {
            worst = (changed, f64::from(k) * step);
        }
        prev = next;
    }
    worst
}

/// A dash edge goes round a corner between curves as steadily as one
/// between lines. A step of 0.02 sweeps `WIDTH · 0.02 = 0.16` units², and
/// crosses a few sample points of the grid, each worth a quarter.
///
/// Three things made the outline jump here for a single position of the
/// offset, or a few, and come back (found 2026-12).
///
/// A dash is found on the path by where its pieces lie. For a piece of a
/// curve that asked kurbo for the nearest point, whose distance is measured
/// to quadratics fitted to the curve: 3e-7 out for a point on the lens's
/// cubic, past the resolution the match allows. Such a dash was not found,
/// and kept the plain run for that position: 5 to 11 units² on an inside
/// stroke, 13 with square caps on a centered one.
///
/// A dash edge exactly on the vertex has its cut run from the inner corner
/// straight through the vertex, a joint of the band's outer edge. Each
/// curve at the joint put that crossing a rounding error past its own end,
/// so the cut met nothing and the dash ran on to the end of the corner's
/// window: 27 units² on an inside stroke.
///
/// And kurbo finds where a line crosses a curve in closed form, as a cubic
/// in the curve's parameter. On a short piece of a gentle curve, and on a
/// quadratic raised to a cubic, that cubic's leading terms are rounding
/// noise, and the crossing was lost. The cut met nothing again: 43 units²
/// on the quadratic lens with square caps, for the dash's start between
/// 3.937 and 3.940 past the vertex.
#[test]
fn dash_edges_round_a_curved_corner_continuously() {
    let inside = StrokeStyle::new(WIDTH).with_alignment(StrokeAlignment::Inside);
    let outside = StrokeStyle::new(WIDTH).with_alignment(StrokeAlignment::Outside);
    let centered = StrokeStyle::new(WIDTH);
    let (lens, quad_lens) = (lens(), quad_lens());
    // The dash's end from 4 before the vertex to 1 past it, the vertex
    // itself among the positions.
    let through = (true, -200..=50, 0.02);
    for (name, path, base, cap, (end, steps, step)) in [
        (
            "lens, inside, butt caps",
            &lens,
            &inside,
            Cap::Butt,
            through.clone(),
        ),
        (
            "lens, inside, round caps",
            &lens,
            &inside,
            Cap::Round,
            through.clone(),
        ),
        (
            "lens, outside, butt caps",
            &lens,
            &outside,
            Cap::Butt,
            through.clone(),
        ),
        (
            "lens, centered, butt caps",
            &lens,
            &centered,
            Cap::Butt,
            through.clone(),
        ),
        (
            "lens, centered, square caps",
            &lens,
            &centered,
            Cap::Square,
            through.clone(),
        ),
        (
            "quadratic lens, inside, butt caps",
            &quad_lens,
            &inside,
            Cap::Butt,
            through,
        ),
        (
            "quadratic lens, inside, square caps, the dash's start",
            &quad_lens,
            &inside,
            Cap::Square,
            (false, 3920..=3960, 0.001),
        ),
    ] {
        let (changed, at) = worst_step_at_a_curved_corner(path, base, cap, end, steps, step);
        assert!(
            changed <= 3.0,
            "{name}: the outline jumped by {changed:.2} units² with the dash edge at {at:+.3}"
        );
    }
}

/// The samples of an `n × n` grid on `bbox` that `path` paints under the
/// nonzero rule, row by row: a scanline over the outline, its curves cut
/// into chords.
///
/// kurbo's `winding` solves each curve for the sample's height, and can
/// lose a crossing there. On an outline made of curves it then reads a
/// run of samples as painted that is not, or the other way: enough to
/// swamp a comparison of two whole strokes.
fn painted(path: &BezPath, bbox: Rect, n: usize) -> Vec<bool> {
    const CHORDS: usize = 32;
    let mut edges: Vec<(Point, Point)> = Vec::new();
    for seg in path.segments() {
        let mut from = seg.start();
        for k in 1..=CHORDS {
            let to = seg.eval(k as f64 / CHORDS as f64);
            edges.push((from, to));
            from = to;
        }
    }
    let mut out = vec![false; n * n];
    let mut hits: Vec<(f64, i32)> = Vec::new();
    for iy in 0..n {
        let y = bbox.y0 + (iy as f64 + 0.5) / n as f64 * bbox.height();
        hits.clear();
        for &(a, b) in &edges {
            let dir = if a.y <= y && y < b.y {
                1
            } else if b.y <= y && y < a.y {
                -1
            } else {
                continue;
            };
            hits.push((a.x + (y - a.y) / (b.y - a.y) * (b.x - a.x), dir));
        }
        hits.sort_by(|p, q| p.0.total_cmp(&q.0));
        let (mut winding, mut next) = (0, 0);
        for ix in 0..n {
            let x = bbox.x0 + (ix as f64 + 0.5) / n as f64 * bbox.width();
            while next < hits.len() && hits[next].0 < x {
                winding += hits[next].1;
                next += 1;
            }
            out[iy * n + ix] = winding != 0;
        }
    }
    out
}

/// A square dash cap is the stroke's own extension, on curves as on
/// straight segments: a dash with square caps paints what the butt dash
/// half a width longer at each end paints. Before, it only did near a
/// corner, and was the straight cap elsewhere. On a curve the two differ
/// by a sliver at every dash end, and the outline stepped by it where a
/// dash edge entered or left a corner's window.
#[test]
fn square_dash_caps_are_the_stroke_extended() {
    const GRID: usize = 400;
    for (name, path) in [
        ("star", star()),
        ("lens", lens()),
        ("quadratic lens", quad_lens()),
    ] {
        let bbox = path.bounding_box().inflate(2.0 * WIDTH, 2.0 * WIDTH);
        let cell = bbox.area() / (GRID * GRID) as f64;
        for alignment in [
            StrokeAlignment::Center,
            StrokeAlignment::Inside,
            StrokeAlignment::Outside,
        ] {
            let base = StrokeStyle::new(WIDTH).with_alignment(alignment);
            for offset in [0.0, 7.3] {
                let square = base.clone().with_dash(
                    DashStyle::new(30.0, 20.0)
                        .with_offset(offset)
                        .with_cap(Cap::Square),
                );
                let longer = base.clone().with_dash(
                    DashStyle::new(30.0 + WIDTH, 20.0 - WIDTH).with_offset(offset + HALF),
                );
                let a = painted(&stroke_aligned(&path, &square, 1e-3), bbox, GRID);
                let b = painted(&stroke_aligned(&path, &longer, 1e-3), bbox, GRID);
                let differ = a.iter().zip(&b).filter(|(a, b)| a != b).count() as f64 * cell;
                assert!(
                    differ <= 3.0,
                    "{name}, {alignment:?}, offset {offset}: square caps and the longer butt \
                     dash differ by {differ:.2} units²"
                );
            }
        }
    }
}

/// The area `out` paints under the nonzero rule: the covered length of
/// rows a twentieth of a unit apart, at heights that do not move with the
/// outline. Unlike the sum of the subpaths' areas, it counts a place
/// painted twice once, as a dash and a piece of band beside it are.
///
/// The rows lie at no round height. A dash's end on an upright side lands
/// on round heights as the offset steps, and a row at exactly a vertex's
/// height is counted by the edge on one side of it and missed by the other
/// if the two round differently: the whole row is lost, which reads as a
/// jump of the shape's width times the row's height.
fn painted_area(out: &BezPath) -> f64 {
    const DY: f64 = 0.05;
    /// Where in its band a row lies.
    const PHASE: f64 = 0.371_373_1;
    let bb = out.bounding_box();
    if out.elements().is_empty() || bb.height().is_nan() {
        return 0.0;
    }
    let row0 = (bb.y0 / DY).floor();
    let rows = ((bb.y1 / DY).ceil() - row0) as usize + 1;
    let mut hits: Vec<Vec<(f64, i32)>> = vec![Vec::new(); rows];
    let mut edge = |a: Point, b: Point| {
        if a.y == b.y {
            return;
        }
        let (lo, hi, dir) = if a.y < b.y { (a, b, 1) } else { (b, a, -1) };
        // Row `r` is at height `(r + PHASE)·DY`.
        let mut r = (lo.y / DY - PHASE).ceil();
        while (r + PHASE) * DY < hi.y {
            let y = (r + PHASE) * DY;
            let x = lo.x + (y - lo.y) / (hi.y - lo.y) * (hi.x - lo.x);
            hits[(r - row0) as usize].push((x, dir));
            r += 1.0;
        }
    };
    let (mut first, mut last) = (Point::ZERO, Point::ZERO);
    kurbo::flatten(out.elements().iter().copied(), 0.01, |el| match el {
        PathEl::MoveTo(q) => {
            edge(last, first);
            (first, last) = (q, q);
        }
        PathEl::LineTo(q) => {
            edge(last, q);
            last = q;
        }
        PathEl::ClosePath => {
            edge(last, first);
            last = first;
        }
        _ => {}
    });
    edge(last, first);
    let mut total = 0.0;
    for row in &mut hits {
        row.sort_by(|a, b| a.0.total_cmp(&b.0));
        let (mut winding, mut from) = (0, 0.0);
        for &(x, dir) in row.iter() {
            if winding == 0 {
                from = x;
            }
            winding += dir;
            if winding == 0 {
                total += x - from;
            }
        }
    }
    total * DY
}

/// How many times the area the dashes paint changes by more than `over`
/// units² from one offset to the next, over `steps` offsets across one
/// period of the pattern.
///
/// The paint moves smoothly with the offset: a step of a four hundredth of
/// a period sweeps a unit² or so. A cap or a dash that drops out, or comes
/// back, is several at once. The one honest jump is at the seam of a
/// closed path, where the pattern starts again and a dash comes or goes
/// whole: twice in a period.
fn pops_over(
    path: &BezPath,
    base: &StrokeStyle,
    (on, off): (f64, f64),
    cap: Cap,
    steps: usize,
    over: f64,
) -> usize {
    let area = |offset: f64| {
        let dash = DashStyle::new(on, off).with_offset(offset).with_cap(cap);
        painted_area(&stroke_aligned(path, &base.clone().with_dash(dash), 0.25))
    };
    let period = on + off;
    let areas: Vec<f64> = (0..=steps)
        .map(|k| area(k as f64 * period / steps as f64))
        .collect();
    areas
        .windows(2)
        .filter(|w| (w[1] - w[0]).abs() > over)
        .count()
}

/// [`pops_over`] two units².
fn pops(path: &BezPath, base: &StrokeStyle, on: f64, off: f64, cap: Cap, steps: usize) -> usize {
    pops_over(path, base, (on, off), cap, steps, 2.0)
}

/// Round-capped dashes keep their caps all the way round a ring.
///
/// A round cap ends an ulp away from where its dash's outline started, so
/// the outline closes with a line that long. Where the dash's first edge is
/// the path, that line lies on the fill, and the mask probed for the band's
/// side beside it along a direction that was rounding noise. Half the time
/// it sent the dash to be clipped, which then lost its cap to the chaining
/// of `clipped_dashes_keep_their_caps`: on a ring stroked inside, the
/// paint jumped at more than half of all offsets. Which alignment suffered
/// went by which way the contour runs.
#[test]
fn round_capped_dashes_keep_their_caps_on_a_ring() {
    let mut ring = kurbo::Circle::new((130.0, 130.0), 100.0).to_path(1e-6);
    let hole = kurbo::Circle::new((130.0, 130.0), 45.0).to_path(1e-6);
    ring.extend(hole.reverse_subpaths().iter());
    for (name, path) in [
        ("ring", ring.clone()),
        ("reversed ring", ring.reverse_subpaths()),
    ] {
        for alignment in [StrokeAlignment::Inside, StrokeAlignment::Outside] {
            let base = StrokeStyle::new(4.0).with_alignment(alignment);
            let count = pops(&path, &base, 20.0, 29.0, Cap::Round, 400);
            assert!(
                count <= 4,
                "{name}, {alignment:?}: the paint jumps {count} times over a period"
            );
        }
    }
}

/// A dash that the fill clips keeps all its pieces.
///
/// Near a corner an inside-aligned dash's round cap reaches past the next
/// edge, and the mask cuts it back. The pieces left were chained by taking
/// the first within 16 times the accuracy of where the last ended, 4 units
/// at the usual quarter, and the loop closed as soon as it came that near
/// its start: about the size of the dash itself. Whether the cap was in
/// the loop, or in a loop of its own too small to keep, went by which side
/// of 4 a distance fell. On this rectangle the paint jumped 34 times over
/// a period, by up to 36 units².
#[test]
fn clipped_dashes_keep_their_caps() {
    let rect = Rect::new(40.0, 60.0, 160.0, 130.0).to_path(1e-9);
    let mut blunt_star = BezPath::new();
    for i in 0..16 {
        let r = if i % 2 == 0 { 100.0 } else { 80.0 };
        let a = core::f64::consts::PI * f64::from(i) / 8.0 - 0.3;
        let p = (150.0 + r * a.cos(), 150.0 + r * a.sin());
        if i == 0 {
            blunt_star.move_to(p);
        } else {
            blunt_star.line_to(p);
        }
    }
    blunt_star.close_path();
    for (name, path) in [("rectangle", &rect), ("blunt star", &blunt_star)] {
        let base = StrokeStyle::new(4.0).with_alignment(StrokeAlignment::Inside);
        let count = pops(path, &base, 20.0, 29.0, Cap::Round, 400);
        assert!(
            count <= 4,
            "{name}: the paint jumps {count} times over a period"
        );
    }
}

/// A dash keeps its shape on the way into and out of a sharp tip.
///
/// The band of a dash near a tip of 45° is wider than the tip, and the
/// fill cuts it back. Two things in that cut lost paint for a stretch of
/// offsets. The piece of the fill's boundary running on from the end of
/// the dash's own edge, to where the dash's far edge meets the boundary,
/// was taken for part of that edge whenever it was under a unit long, and
/// left out: 3 or 4 units² gone while the dash end stood within a unit of
/// that point. And a round cap passing within half a unit of the tip was
/// taken for boundary too, then kept or dropped whole by a probe that
/// stepped half a unit sideways, out of the tip: 1.8 units². Each of the
/// five tips showed both once a period. What is left is the path's own
/// start, where one dash becomes two.
#[test]
fn dashes_keep_their_shape_at_a_sharp_tip() {
    let mut sharp = BezPath::new();
    for i in 0..10 {
        let r = if i % 2 == 0 { 100.0 } else { 45.0 };
        let a = core::f64::consts::PI * f64::from(i) / 5.0 - 0.3;
        let p = (150.0 + r * a.cos(), 150.0 + r * a.sin());
        if i == 0 {
            sharp.move_to(p);
        } else {
            sharp.line_to(p);
        }
    }
    sharp.close_path();
    let base = StrokeStyle::new(4.0).with_alignment(StrokeAlignment::Inside);
    let count = pops_over(&sharp, &base, (20.0, 29.0), Cap::Round, 2000, 1.5);
    assert!(count <= 2, "the paint jumps {count} times over a period");
}

/// A dash edge pivots through a corner whose window has the path's whole
/// first segment.
///
/// A window gets no more of a segment than there is. With the segment to
/// itself, its share was worked out as `len · want / want`, which rounds to
/// a hair more than `len` as often as not, and the window then started
/// before the path did. The run that covers the window was looked for
/// there, not found, and the dash kept its square cut: every dash near
/// that corner, or none, by the last bit of the segment's length. On a
/// path that crosses itself, where each piece between crossings starts
/// with such a stub, dashes a width long came and went: 60 units² at a
/// time here.
#[test]
fn dashes_pivot_next_to_a_short_first_segment() {
    // A spread of lengths: about half of them round each way.
    for first in (0..24).map(|k| 6.0 + 0.37 * f64::from(k)) {
        for degrees in [110.0_f64, -110.0] {
            let turn = degrees.to_radians();
            let mut path = BezPath::new();
            path.move_to((40.0, 100.0));
            path.line_to((40.0 + first, 100.0));
            path.line_to((40.0 + first + 60.0 * turn.cos(), 100.0 + 60.0 * turn.sin()));
            for side in [StrokeSide::Left, StrokeSide::Right] {
                let base = StrokeStyle::new(20.0)
                    .with_side(side)
                    .with_join(Join::Bevel);
                let count = pops_over(&path, &base, (10.0, 5.0), Cap::Butt, 360, 20.0);
                assert_eq!(
                    count, 0,
                    "first segment {first}, turn {degrees}°, {side:?}: the paint jumps"
                );
            }
        }
    }
}

/// `path` stroked with one dash that starts `start` along it and is `on`
/// long, before a gap of `gap` to where it starts again. With `cut`, the
/// dash is two that meet there, `cut` from its start.
fn one_dash(
    path: &BezPath,
    base: &StrokeStyle,
    cap: Cap,
    [start, on, gap]: [f64; 3],
    cut: Option<f64>,
) -> BezPath {
    let pattern = match cut {
        Some(cut) => vec![cut, 0.0, on - cut, gap],
        None => vec![on, gap],
    };
    let dash = DashStyle::from_pattern(pattern)
        .with_offset(-start)
        .with_cap(cap);
    let style = base.clone().with_join(Join::Round).with_dash(dash);
    stroke_aligned(path, &style, 0.05)
}

/// The shapes of the report of dashes that lost their stroke, all closed
/// and made of lines: two rectangles, and a star whose tips are sharper
/// than a right angle and whose other corners turn the other way.
fn closed_polygons() -> [(&'static str, BezPath); 3] {
    let mut star = BezPath::new();
    for k in 0..10 {
        let r = if k % 2 == 0 { 80.0 } else { 40.0 };
        let (s, c) = (core::f64::consts::PI * f64::from(k) / 5.0).sin_cos();
        let at = (100.0 + r * s, 100.0 - r * c);
        if k == 0 {
            star.move_to(at);
        } else {
            star.line_to(at);
        }
    }
    star.close_path();
    [
        ("wide", BezPath::from_svg("M20,20H180V120H20Z").unwrap()),
        ("tall", BezPath::from_svg("M120,20h60v90h-60Z").unwrap()),
        ("star", star),
    ]
}

/// A dash that covers most of a closed contour paints more the wider it
/// is, and keeps to its side of the fill.
///
/// Once the stroke is wide, both ends of such a dash go round one corner.
/// The cut at its end was looked for along the whole outer edge of the
/// dash, and found where the dash starts, so nearly all of the dash was cut
/// off: the wide rectangle stroked outside painted 10,700 units² at width
/// 20 and 255 at width 30. What was left could lie in the fill.
#[test]
fn a_long_dash_paints_more_the_wider_it_is() {
    use StrokeAlignment::{Center, Outside};
    let [(_, wide), (_, tall), (_, star)] = closed_polygons();
    // The dash, and what it paints at each width: at least this much. The
    // contours are 520 and 531 long, and the pattern starts over at the
    // path's start, so each of these is one dash with a gap of 40.
    let cases = [
        (
            "wide",
            &wide,
            Outside,
            300.0,
            [
                (20.0, 10_500.0),
                (30.0, 16_000.0),
                (40.0, 23_000.0),
                (100.0, 77_000.0),
            ],
        ),
        (
            "wide",
            &wide,
            Center,
            400.0,
            [
                (20.0, 9_400.0),
                (30.0, 14_000.0),
                (40.0, 18_500.0),
                (60.0, 27_000.0),
            ],
        ),
        (
            "star",
            &star,
            Outside,
            300.0,
            [
                (20.0, 10_500.0),
                (30.0, 16_500.0),
                (50.0, 29_000.0),
                (60.0, 36_500.0),
            ],
        ),
        (
            "star",
            &star,
            Center,
            300.0,
            [
                (6.0, 2_800.0),
                (20.0, 9_200.0),
                (30.0, 13_300.0),
                (40.0, 17_000.0),
            ],
        ),
    ];
    for (name, path, alignment, on, least) in cases {
        for (w, least) in least {
            let style = StrokeStyle::new(w)
                .with_alignment(alignment)
                .with_join(Join::Round)
                .with_dash(DashStyle::new(on, 40.0));
            let area = painted_area(&stroke_aligned(path, &style, 0.05));
            assert!(
                area >= least,
                "{name}/{alignment:?} w={w}: {area:.0} units² painted, not {least}"
            );
        }
    }
    let style = StrokeStyle::new(100.0)
        .with_alignment(Outside)
        .with_join(Join::Round)
        .with_dash(DashStyle::new(290.0, 40.0).with_cap(Cap::Round));
    let out = stroke_aligned(&tall, &style, 0.05);
    assert_eq!(out.winding(Point::new(150.0, 60.0)), 0, "the fill's middle");
}

/// A long dash paints what the same dash cut in two halfway along paints,
/// wherever on the contour its gap is.
///
/// Neither half is long enough for its two ends to come near each other,
/// so neither had the fault of
/// [`a_long_dash_paints_more_the_wider_it_is`]. The halves meet in the
/// middle of a straight side, where both end square.
#[test]
fn a_long_dash_paints_what_its_two_halves_do() {
    const N: usize = 72;
    for (name, path) in &closed_polygons() {
        let sides: Vec<f64> = path.segments().map(|s| s.arclen(1e-9)).collect();
        let len: f64 = sides.iter().sum();
        // The middles of the sides, twice round.
        let mut middles = Vec::new();
        let mut at = 0.0;
        for side in sides.iter().chain(&sides) {
            middles.push(at + 0.5 * side);
            at += side;
        }
        for alignment in [
            StrokeAlignment::Center,
            StrokeAlignment::Inside,
            StrokeAlignment::Outside,
        ] {
            for w in [10.0, 30.0, 45.0, 100.0] {
                let base = StrokeStyle::new(w).with_alignment(alignment);
                let bbox = path.bounding_box().inflate(1.5 * w, 1.5 * w);
                let filled = painted(path, bbox, N);
                for (gap, k) in [6.0, 40.0]
                    .into_iter()
                    .flat_map(|gap| (0..7).map(move |k| (gap, k)))
                {
                    let start = (f64::from(k) + 0.37) / 7.0 * len;
                    let on = len - gap;
                    let half = start + 0.5 * on;
                    let cut = middles
                        .iter()
                        .copied()
                        .min_by(|a, b| (a - half).abs().total_cmp(&(b - half).abs()))
                        .unwrap()
                        - start;
                    for cap in [Cap::Butt, Cap::Round, Cap::Square] {
                        let dash = [start, on, gap];
                        let whole = painted(&one_dash(path, &base, cap, dash, None), bbox, N);
                        let halves = painted(&one_dash(path, &base, cap, dash, Some(cut)), bbox, N);
                        let label =
                            format!("{name}/{alignment:?}/{cap:?} w={w} gap={gap} from {start:.1}");
                        let area = halves.iter().filter(|on| **on).count();
                        let differ = whole.iter().zip(&halves).filter(|(a, b)| a != b).count();
                        assert!(area > 0, "{label}: nothing painted");
                        assert!(
                            differ * 100 <= area,
                            "{label}: {differ} samples differ, of {area}"
                        );
                        // No sample here lies on the path, so each has a side.
                        let strayed = whole
                            .iter()
                            .zip(&filled)
                            .filter(|&(&on, &filled)| {
                                on && match alignment {
                                    StrokeAlignment::Inside => !filled,
                                    StrokeAlignment::Outside => filled,
                                    _ => false,
                                }
                            })
                            .count();
                        assert!(strayed == 0, "{label}: {strayed} samples off its side");
                    }
                }
            }
        }
    }
}
