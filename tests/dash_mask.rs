// Copyright 2026 the kurbo-se Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! One-sided dashes wider than a side of the shape, checked against their
//! set definition:
//!
//! ```text
//! Inside(w)  = { p ∈ F : dist(p, dashes) ≤ w }
//! Outside(w) = { p ∉ F : dist(p, dashes) ≤ w }
//! ```
//!
//! Past a corner whose next side is shorter than the band is wide, the
//! band's inner edge goes back to the corner. At a right angle that takes it
//! along the first side, which is the fill's own edge, so the band follows
//! one stretch of that edge twice. The mask kept both, and joined the ends
//! of the dash straight across the outside of the fill.
//!
//! Where the path crosses itself, a square cap runs on past the crossing,
//! and one side of it lies on the fill's edge there. The mask turned that
//! side down, since the cap is on the wrong side of the edge beside it, and
//! left out the edge as well, though the rest of the band goes over it.
//!
//! At a sharp corner between a side and a curve, the band's inner edge
//! leaves the fill across the side and comes back across it. Between the two
//! the band is not beside that side. The mask kept the side whole, and the
//! dash filled the far side of the curve.

use kurbo::{BezPath, Cap, Join, Line, ParamCurveArclen, Point, Shape, Vec2};
use kurbo_se::{DashStyle, StrokeAlignment, StrokeStyle, stroke_aligned};

const TOL: f64 = 0.05;
/// Samples this close to an edge are left out: approximation error there is
/// expected.
const SLACK: f64 = 0.3;

const ELL: &str = "M20,20H180V70H80V160H20Z";

fn path(svg: &str) -> BezPath {
    BezPath::from_svg(svg).unwrap()
}

/// `path` as lines, so windings and distances are exact.
fn flat(path: &BezPath) -> BezPath {
    let mut out = BezPath::new();
    kurbo::flatten(path.iter(), 0.01, |el| out.push(el));
    out
}

/// One dash of length `on`, starting `start` along the path.
fn one_dash(
    path: &BezPath,
    width: f64,
    alignment: StrokeAlignment,
    cap: Cap,
    on: f64,
    start: f64,
) -> BezPath {
    let length: f64 = path.segments().map(|s| s.arclen(1e-9)).sum();
    let dash = DashStyle::new(on, length + 2.0 - on)
        .with_offset(-start)
        .with_cap(cap);
    let style = StrokeStyle::new(width)
        .with_alignment(alignment)
        .with_join(Join::Round)
        .with_dash(dash);
    let out = stroke_aligned(path, &style, TOL);
    assert!(out.is_finite());
    flat(&out)
}

/// Where `p` lies from `line`: how far along it, from 0 to 1 between its
/// ends, and how far to its right, which is inside for the clockwise paths
/// here.
fn beside(line: Line, p: Point) -> (f64, f64) {
    let dir = line.p1 - line.p0;
    let along = (p - line.p0).dot(dir) / dir.hypot2();
    (along, dir.normalize().cross(p - line.p0))
}

fn distance(line: Line, p: Point) -> f64 {
    let t = beside(line, p).0.clamp(0.0, 1.0);
    (line.p0 + (line.p1 - line.p0) * t - p).hypot()
}

fn lines(path: &BezPath) -> Vec<Line> {
    path.segments()
        .map(|s| Line::new(kurbo::ParamCurve::start(&s), kurbo::ParamCurve::end(&s)))
        .collect()
}

/// Whether `p` is painted by the closed outline `lines`, under the nonzero
/// rule: `Shape::winding` for lines alone, which the sweeps below ask of a
/// few hundred points for each of a few thousand dashes.
fn painted(lines: &[Line], p: Point) -> bool {
    let winding: i32 = lines
        .iter()
        .filter(|l| (l.p0.y <= p.y) != (l.p1.y <= p.y))
        .map(|l| {
            let down = l.p1.y > l.p0.y;
            let left_of = (l.p1 - l.p0).cross(p - l.p0) > 0.0;
            i32::from(left_of == down) * if down { 1 } else { -1 }
        })
        .sum();
    winding != 0
}

/// A grid of points over `path`'s box grown by `margin`, `step` apart.
fn grid(path: &BezPath, margin: f64, step: f64) -> impl Iterator<Item = Point> {
    let bbox = path.bounding_box().inflate(margin, margin);
    let count = |len: f64| (len / step) as usize;
    let (nx, ny) = (count(bbox.width()), count(bbox.height()));
    (0..nx * ny).map(move |i| {
        let cell = Vec2::new((i % nx) as f64 + 0.31, (i / nx) as f64 + 0.17);
        bbox.origin() + cell * step
    })
}

/// The dashes that were reported, stroked inside the L, whose dash turns the
/// reflex corner at (80,70) and the corner at (80,160) with a side of 60
/// after it. What they should cover is worked out here from the dash's own
/// lines: a rectangle on the inside of each, and a disc about each corner
/// between two of them, cut by the fill.
#[test]
fn a_dash_along_the_fills_own_edge_covers_what_it_should() {
    let ell = path(ELL);
    let source = lines(&ell);
    // The start and the end of each dash, and what a square cap adds.
    let butt = [(137.25, 70.0), (80.0, 70.0), (80.0, 160.0), (29.25, 160.0)];
    let square = |w: f64| {
        let y0 = 37.75 - 0.5 * w;
        [
            (180.0, y0),
            (180.0, 70.0),
            (80.0, 70.0),
            (80.0, 135.75 + 0.5 * w),
        ]
    };
    let cases = [
        (Cap::Butt, 252.75, 70.0, butt),
        (Cap::Butt, 252.75, 90.0, butt),
        (Cap::Butt, 252.75, 110.0, butt),
        (Cap::Square, 177.75, 70.0, square(70.0)),
        (Cap::Square, 177.75, 90.0, square(90.0)),
        (Cap::Square, 177.75, 110.0, square(110.0)),
    ];
    for (cap, start, width, dash) in cases {
        let out = one_dash(&ell, width, StrokeAlignment::Inside, cap, 198.0, start);
        let dash: Vec<Line> = dash.windows(2).map(|w| Line::new(w[0], w[1])).collect();
        let (mut outside, mut missing, mut extra, mut covered) = (0, 0, 0, 0);
        for p in grid(&ell, 60.0, 1.0) {
            if source.iter().any(|&l| distance(l, p) < SLACK) {
                continue;
            }
            let painted = out.winding(p) != 0;
            if ell.winding(p) == 0 {
                outside += usize::from(painted);
                continue;
            }
            // How far inside what the dash covers `p` is, or outside it if
            // negative.
            let on_side = dash.iter().map(|&l| {
                let (along, right) = beside(l, p);
                let len = l.length();
                (along * len)
                    .min((1.0 - along) * len)
                    .min(width - right)
                    .min(right)
            });
            // The disc only counts past the end of the one line and before the
            // start of the next. Beyond a butt end there is no paint.
            let at_corner = dash.windows(2).map(|w| {
                let past = (beside(w[0], p).0 - 1.0) * w[0].length();
                let before = -beside(w[1], p).0 * w[1].length();
                (width - (w[1].p0 - p).hypot()).min(past).min(before)
            });
            let depth = on_side.chain(at_corner).fold(f64::MIN, f64::max);
            covered += usize::from(depth > SLACK);
            missing += usize::from(depth > SLACK && !painted);
            extra += usize::from(depth < -SLACK && painted);
        }
        assert!(
            covered > 9000,
            "{cap:?} {width}: only {covered} samples covered"
        );
        assert_eq!(
            (outside, missing, extra),
            (0, 0, 0),
            "{cap:?} caps, {width} wide: units² outside the fill, missing and extra"
        );
    }
}

/// Check that dashes all along `shape` keep to their side of the fill, inside
/// and outside, `on` being their lengths as shares of the path's.
fn check_sides(shape: &BezPath, widths: &[f64], caps: &[Cap], on: &[f64]) {
    const STEP: f64 = 5.0;
    const STARTS: usize = 12;
    let fill = flat(shape);
    let source = lines(&fill);
    let length: f64 = shape.segments().map(|s| s.arclen(1e-9)).sum();
    for alignment in [StrokeAlignment::Inside, StrokeAlignment::Outside] {
        let inside = alignment == StrokeAlignment::Inside;
        // The points where there must be no paint. What escaped lay within
        // the shape's own box.
        let barred: Vec<Point> = grid(shape, 10.0, STEP)
            .filter(|&p| (fill.winding(p) == 0) == inside)
            .filter(|&p| source.iter().all(|&l| distance(l, p) > SLACK))
            .collect();
        assert!(barred.len() > 100);
        for &width in widths {
            for &cap in caps {
                for (on, k) in on.iter().flat_map(|&on| (0..STARTS).map(move |k| (on, k))) {
                    let start = (k as f64 + 0.37) / STARTS as f64 * length;
                    let out = lines(&one_dash(shape, width, alignment, cap, on * length, start));
                    let hits = barred.iter().filter(|&&p| painted(&out, p)).count();
                    assert_eq!(
                        hits, 0,
                        "{alignment:?} {cap:?} {width} wide, {on} of the path from {start:.2}: \
                         samples on the wrong side of the fill, {STEP} apart"
                    );
                }
            }
        }
    }
}

/// [`check_sides`] at widths past the length of a shape's shorter sides.
///
/// The dashes are a quarter of the path at most. Longer ones are for the
/// tests of the bands themselves.
fn check_wide(shape: &BezPath) {
    let caps = [Cap::Butt, Cap::Round, Cap::Square];
    check_sides(shape, &[45.0, 70.0, 110.0], &caps, &[0.15, 0.25]);
}

#[test]
fn wide_dashes_keep_to_their_side_of_an_l() {
    check_wide(&path(ELL));
}

#[test]
fn wide_dashes_keep_to_their_side_of_a_u() {
    check_wide(&path("M20,20H60V120H120V20H180V160H20Z"));
}

#[test]
fn wide_dashes_keep_to_their_side_of_stairs() {
    check_wide(&path("M20,20H60V55H95V90H130V125H165V160H20Z"));
}

/// Corners a little off square, where the two runs along the edge are not
/// quite the same line.
#[test]
fn wide_dashes_keep_to_their_side_of_a_leaning_u() {
    check_wide(&path("M20,20H60L60.01,120H119.99L120,20H180V160H20Z"));
}

/// Square corners with no side along an axis.
#[test]
fn wide_dashes_keep_to_their_side_of_a_turned_l() {
    let turn = kurbo::Affine::rotate_about(0.58, Point::new(100.0, 90.0));
    check_wide(&(turn * path(ELL)));
}

/// Which of the two runs along the edge is the one to keep is not always
/// all one or all the other. This dash ends on a curve tighter than it is
/// wide, where the band turns inside out and winds the other way beside
/// part of the longer run. Dropping the shorter as a copy of it left the
/// dash 783 units² outside the fill.
#[test]
fn a_band_folded_beside_its_own_edge_stays_in_the_fill() {
    let shape = path("M20,20H140C175,20 175,70 140,70H80V160H20Z");
    let fill = flat(&shape);
    let source = lines(&fill);
    let out = one_dash(
        &shape,
        110.0,
        StrokeAlignment::Inside,
        Cap::Square,
        181.922,
        522.338,
    );
    let outside = grid(&shape, 110.0, 1.0)
        .filter(|&p| out.winding(p) != 0 && fill.winding(p) == 0)
        .filter(|&p| source.iter().all(|&l| distance(l, p) > SLACK))
        .count();
    assert_eq!(outside, 0, "units² outside the fill");
}

const BOWTIE: &str = "M20,20L180,140V20L20,140Z";

/// Around the crossing of a bowtie, a dash with square caps that goes right
/// through it paints everything outside the fill and nothing inside. It used
/// to close straight across between the ends of the two caps, over the tip of
/// the lobe they lie on.
#[test]
fn a_square_cap_past_a_crossing_is_cut_along_the_edge() {
    let bowtie = path(BOWTIE);
    let source = lines(&bowtie);
    for width in [25.0, 45.0, 70.0] {
        let align = StrokeAlignment::Outside;
        let out = one_dash(&bowtie, width, align, Cap::Square, 384.0, 73.067);
        let crossing = Point::new(100.0, 80.0);
        let (mut inside, mut missing, mut seen) = (0, 0, 0);
        for p in grid(&bowtie, 0.0, 0.5) {
            // The caps reach half the width past the crossing.
            if (p - crossing).hypot() > 0.4 * width
                || source.iter().any(|&l| distance(l, p) < SLACK)
            {
                continue;
            }
            let painted = out.winding(p) != 0;
            let filled = bowtie.winding(p) != 0;
            seen += 1;
            inside += usize::from(filled && painted);
            missing += usize::from(!filled && !painted);
        }
        assert!(seen > 500, "{width}: only {seen} samples");
        assert_eq!(
            (inside, missing),
            (0, 0),
            "{width} wide: painted inside, missing outside"
        );
    }
}

/// [`check_sides`] for square caps, on a path that crosses itself.
fn check_crossing(shape: &BezPath) {
    let widths = [25.0, 45.0, 70.0, 110.0];
    check_sides(shape, &widths, &[Cap::Square], &[0.2, 0.33, 0.6]);
}

#[test]
fn square_caps_keep_to_their_side_of_a_crossing() {
    check_crossing(&path(BOWTIE));
}

#[test]
fn square_caps_keep_to_their_side_of_a_turned_crossing() {
    let turn = kurbo::Affine::rotate_about(0.58, Point::new(100.0, 90.0));
    check_crossing(&(turn * path(BOWTIE)));
}

#[test]
fn square_caps_keep_to_their_side_of_a_lopsided_crossing() {
    check_crossing(&path("M20,20L180,110V30L40,150Z"));
}

#[test]
fn square_caps_keep_to_their_side_of_a_crossing_between_bars() {
    check_crossing(&path("M20,40H60L140,120H180V40H140L60,120H20Z"));
}

/// A square with one side curving in, so that it meets the sides above and
/// below at 21 degrees.
const GATE: &str = "M20,20H180V180H20C100,150 100,50 20,20Z";

/// A dash that takes in the whole curved side and both its corners is inside
/// the fill, and covers all within its width of the path.
#[test]
fn a_dash_round_a_curved_side_stays_in_the_fill() {
    let gate = path(GATE);
    let source = lines(&flat(&gate));
    let (on, start) = (380.0, 430.0);
    for width in [5.0, 10.0, 15.0] {
        for cap in [Cap::Butt, Cap::Round, Cap::Square] {
            let out = lines(&one_dash(
                &gate,
                width,
                StrokeAlignment::Inside,
                cap,
                on,
                start,
            ));
            let (mut outside, mut missing, mut covered) = (0, 0, 0);
            for p in grid(&gate, 10.0, 1.0) {
                // The nearest point of the path, and how far along it.
                let (mut near, mut at, mut along) = (f64::INFINITY, 0.0, 0.0);
                for &l in &source {
                    if distance(l, p) < near {
                        near = distance(l, p);
                        at = along + beside(l, p).0.clamp(0.0, 1.0) * l.length();
                    }
                    along += l.length();
                }
                if near < SLACK {
                    continue;
                }
                let hit = painted(&out, p);
                if !painted(&source, p) {
                    outside += usize::from(hit);
                    continue;
                }
                // Away from the dash's ends.
                let into = (at - start).rem_euclid(along);
                if near < width - SLACK && into > width && into < on - width {
                    covered += 1;
                    missing += usize::from(!hit);
                }
            }
            assert!(covered > 500, "{cap:?} {width}: only {covered} samples");
            assert_eq!(
                (outside, missing),
                (0, 0),
                "{cap:?} caps, {width} wide: units² outside the fill, and missing"
            );
        }
    }
}

#[test]
fn dashes_keep_to_their_side_of_a_curved_corner() {
    let caps = [Cap::Butt, Cap::Square];
    check_sides(&path(GATE), &[5.0, 15.0, 30.0], &caps, &[0.33, 0.6]);
}

/// The same with an uneven curve and no side along an axis.
#[test]
fn dashes_keep_to_their_side_of_a_turned_curved_corner() {
    let caps = [Cap::Butt, Cap::Square];
    let turn = kurbo::Affine::rotate_about(0.58, Point::new(100.0, 90.0));
    let needle = path("M20,20H180V120H20C110,95 110,48 20,20Z");
    check_sides(&(turn * needle), &[5.0, 10.0, 25.0], &caps, &[0.33, 0.6]);
}
