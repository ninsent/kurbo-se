// Copyright 2026 the kurbo-se Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! The inside of a corner beside a curve, for bands on one side of the path.
//!
//! There the band's edge goes from one offset to the next where the two
//! cross. Between two lines that is where their offset lines do. A curve's
//! offset leaves its tangent, though, and the corner used to be cut where
//! the tangents of the offsets crossed all the same: a strip beside the
//! other side, up to that cut, was left unpainted.
//!
//! What a band has to cover is read from the path itself: each point on its
//! side that is nearer than the band's width to a place on the path well
//! within the stroke or the dash.

use kurbo::{BezPath, Join, Line, PathEl, Point, Shape};
use kurbo_se::{DashStyle, StrokeAlignment, StrokeSide, StrokeStyle, stroke_aligned};

const TOL: f64 = 0.05;
/// Samples this close to where the answer changes are left out.
const SLACK: f64 = 0.4;

fn path(svg: &str) -> BezPath {
    BezPath::from_svg(svg).unwrap()
}

/// `path` as lines.
fn lines(path: &BezPath) -> Vec<Line> {
    let mut out = Vec::new();
    let (mut start, mut last) = (Point::ZERO, Point::ZERO);
    kurbo::flatten(path.iter(), 0.005, |el| match el {
        PathEl::MoveTo(p) => (start, last) = (p, p),
        PathEl::LineTo(p) => {
            out.push(Line::new(last, p));
            last = p;
        }
        PathEl::ClosePath => {
            out.push(Line::new(last, start));
            last = start;
        }
        PathEl::QuadTo(..) | PathEl::CurveTo(..) => unreachable!(),
    });
    out.retain(|l| l.p0 != l.p1);
    out
}

/// Whether the closed outline `lines` paints `p` under the nonzero rule.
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

/// The place on a path nearest to a point.
struct Nearest {
    distance: f64,
    /// How far along the path it is.
    along: f64,
    /// Whether the point is on the path's right there, or `None` where two
    /// lines meet and the point is beyond both.
    right: Option<bool>,
}

fn nearest(path: &[Line], p: Point) -> Nearest {
    let mut best = Nearest {
        distance: f64::INFINITY,
        along: 0.0,
        right: None,
    };
    let mut along = 0.0;
    for l in path {
        let dir = l.p1 - l.p0;
        let t = (p - l.p0).dot(dir) / dir.hypot2();
        let at = l.p0 + dir * t.clamp(0.0, 1.0);
        let distance = (p - at).hypot();
        if distance < best.distance {
            best = Nearest {
                distance,
                along: along + t.clamp(0.0, 1.0) * dir.hypot(),
                right: (0.0..=1.0).contains(&t).then(|| dir.cross(p - l.p0) > 0.0),
            };
        }
        along += dir.hypot();
    }
    best
}

/// Points over the box of `path` grown by 20, `step` apart.
fn grid(path: &BezPath, step: f64) -> impl Iterator<Item = Point> {
    let bbox = path.bounding_box().inflate(20.0, 20.0);
    let count = |len: f64| (len / step) as usize;
    let (nx, ny) = (count(bbox.width()), count(bbox.height()));
    (0..nx * ny).map(move |i| {
        let (x, y) = ((i % nx) as f64 + 0.31, (i / nx) as f64 + 0.17);
        Point::new(bbox.x0 + x * step, bbox.y0 + y * step)
    })
}

/// An open path that meets a curve at 21 degrees at both its ends, stroked
/// on the side the corners are inside of, covers all of that side.
#[test]
fn an_open_stroke_covers_a_corner_beside_a_curve() {
    let gate = path("M180,180H20C100,150 100,50 20,20H180");
    let source = lines(&gate);
    let length: f64 = source.iter().map(|l| l.length()).sum();
    for width in [5.0, 10.0, 15.0] {
        let style = StrokeStyle::new(width)
            .with_side(StrokeSide::Right)
            .with_join(Join::Round);
        let out = lines(&stroke_aligned(&gate, &style, TOL));
        let (mut covered, mut missing, mut beyond) = (0, 0, 0);
        for p in grid(&gate, 1.0) {
            let near = nearest(&source, p);
            let hit = painted(&out, p);
            beyond += usize::from(hit && near.distance > width + SLACK);
            let within = near.along > width && near.along < length - width;
            if within && near.right == Some(true) && near.distance < width - SLACK {
                covered += 1;
                missing += usize::from(!hit);
            }
        }
        assert!(covered > 1500, "{width}: only {covered} samples");
        assert_eq!(
            (missing, beyond),
            (0, 0),
            "{width} wide: units² missing, and further out than the width"
        );
    }
}

/// The units² missing from an inside dash of `on`, `start` along `shape`,
/// away from its ends by `clear`, and the units² it paints outside the
/// fill.
fn dash_faults(shape: &BezPath, width: f64, on: f64, start: f64, clear: f64) -> (usize, usize) {
    let source = lines(shape);
    let length: f64 = source.iter().map(|l| l.length()).sum();
    let style = StrokeStyle::new(width)
        .with_alignment(StrokeAlignment::Inside)
        .with_join(Join::Round)
        .with_dash(DashStyle::new(on, length + 2.0 - on).with_offset(-start));
    let out = stroke_aligned(shape, &style, TOL);
    assert!(out.is_finite());
    let out = lines(&out);
    let (mut covered, mut missing, mut outside) = (0, 0, 0);
    for p in grid(shape, 1.0) {
        let near = nearest(&source, p);
        if near.distance < SLACK {
            continue;
        }
        let hit = painted(&out, p);
        if !painted(&source, p) {
            outside += usize::from(hit);
            continue;
        }
        let into = (near.along - start).rem_euclid(length);
        if into > clear && into < on - clear && near.distance < width - SLACK {
            covered += 1;
            missing += usize::from(!hit);
        }
    }
    assert!(covered > 100, "only {covered} samples");
    (missing, outside)
}

/// The same inside closed shapes: between a side and a curve, where the dash
/// takes in the whole of the curve, and between two curves.
#[test]
fn an_inside_dash_covers_corners_beside_curves() {
    let gate = path("M20,20H180V180H20C100,150 100,50 20,20Z");
    let leaf = path("M20,100C60,40 140,40 180,100C140,160 60,160 20,100Z");
    let quads = path("M20,20Q100,60 180,20Q140,90 180,160Q100,120 20,160Q60,90 20,20Z");
    let cases = [
        ("gate", &gate, 15.0, 380.0, 430.0),
        ("gate", &gate, 10.0, 380.0, 430.0),
        ("gate", &gate, 5.0, 380.0, 430.0),
        ("leaf", &leaf, 10.0, 200.0, 95.0),
        ("leaf", &leaf, 15.0, 200.0, 95.0),
        ("quads", &quads, 10.0, 320.0, 85.0),
        ("quads", &quads, 15.0, 320.0, 85.0),
    ];
    for (name, shape, width, on, start) in cases {
        assert_eq!(
            dash_faults(shape, width, on, start, width),
            (0, 0),
            "{name}, {width} wide: units² missing, and outside the fill"
        );
    }
}

/// Beside a curve that turns more tightly than the band is wide, the corner
/// stays where the tangents put it: a part of that curve's offset runs
/// backwards, and what it crosses there is no corner. The stroke is sound
/// all the same.
#[test]
fn a_corner_beside_a_curve_tighter_than_the_band_is_sound() {
    let shape = path(
        "M123.48,155.78C96.24,149.2 72.46,181.58 55.92,166.21\
         C73.32,121.08 71.92,89.45 124.56,34.58Z",
    );
    for start in [10.64, 60.0, 200.0, 300.0] {
        for width in [5.0, 15.0, 30.0] {
            let (_, outside) = dash_faults(&shape, width, 205.86, start, width);
            assert_eq!(
                outside, 0,
                "{width} wide from {start}: units² outside the fill"
            );
        }
    }
}
