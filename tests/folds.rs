// Copyright 2026 the kurbo-se Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Bands wider than their path's radius of curvature.
//!
//! A band on one side is swept by the path's normals, and past the center
//! of curvature they sweep it the other way round. The two windings used to
//! cancel, and a wide dash that went most of the way round a circle left
//! its middle unpainted. What the normals cover has to be painted, however
//! often and whichever way round, and what is painted has to lie on the
//! right side of the fill and within the width of the path.

use kurbo::{
    BezPath, Cap, Circle, CubicBez, Ellipse, Join, ParamCurve, ParamCurveDeriv, PathEl, PathSeg,
    Point, RoundedRect, Shape, Vec2,
};
use kurbo_se::{DashStyle, StrokeAlignment, StrokeStyle, stroke_aligned};

const TOL: f64 = 0.05;
/// How near an edge of anything a point may lie and not be looked at.
const SLACK: f64 = 0.4;

/// An outline as lines. kurbo's `winding` of a curved one is not reliable
/// where a level ray grazes it.
struct Lines(Vec<(Point, Point)>);

impl Lines {
    fn new(path: &BezPath) -> Self {
        let mut lines = Vec::new();
        let (mut start, mut last) = (Point::ZERO, Point::ZERO);
        kurbo::flatten(path.iter(), 0.01, |el| match el {
            PathEl::MoveTo(p) => {
                lines.push((last, start));
                (start, last) = (p, p);
            }
            PathEl::LineTo(p) => {
                lines.push((last, p));
                last = p;
            }
            PathEl::ClosePath => {
                lines.push((last, start));
                last = start;
            }
            _ => unreachable!("flattened"),
        });
        lines.push((last, start));
        lines.retain(|(a, b)| a != b);
        Lines(lines)
    }

    fn covers(&self, p: Point) -> bool {
        let winding: i32 = self
            .0
            .iter()
            .map(|&(a, b)| {
                let side = (b - a).cross(p - a);
                i32::from(a.y <= p.y && b.y > p.y && side > 0.0)
                    - i32::from(a.y > p.y && b.y <= p.y && side < 0.0)
            })
            .sum();
        winding != 0
    }

    fn distance(&self, p: Point) -> f64 {
        self.0
            .iter()
            .map(|&(a, b)| (p - foot(a, b, p).0).hypot())
            .fold(f64::INFINITY, f64::min)
    }
}

/// The point of the line from `a` to `b` nearest `p`, and how far along it
/// that is.
fn foot(a: Point, b: Point, p: Point) -> (Point, f64) {
    let ab = b - a;
    let t = ((p - a).dot(ab) / ab.hypot2()).clamp(0.0, 1.0);
    (a + t * ab, t * ab.hypot())
}

/// A path as points along it with the path's direction at each, so close
/// that it turns by under four degrees from one to the next.
fn walk(path: &BezPath) -> Vec<(Point, Vec2)> {
    fn direction(c: &CubicBez, t: f64) -> Vec2 {
        let handles = if t == 0.0 {
            [c.p1 - c.p0, c.p2 - c.p0, c.p3 - c.p0]
        } else if t == 1.0 {
            [c.p3 - c.p2, c.p3 - c.p1, c.p3 - c.p0]
        } else {
            [c.deriv().eval(t).to_vec2(); 3]
        };
        let found = handles.into_iter().find(|v| v.hypot() > 1e-6);
        found.unwrap_or(handles[0]).normalize()
    }
    fn between(c: &CubicBez, t0: f64, t1: f64, depth: u32, out: &mut Vec<(Point, Vec2)>) {
        let (a, b) = (direction(c, t0), direction(c, t1));
        let far = (c.eval(t1) - c.eval(t0)).hypot() > 4.0;
        if depth < 30 && (a.dot(b) < 0.998 || (far && depth < 5)) {
            let mid = 0.5 * (t0 + t1);
            between(c, t0, mid, depth + 1, out);
            between(c, mid, t1, depth + 1, out);
        } else {
            out.push((c.eval(t1), b));
        }
    }
    let mut out = Vec::new();
    for seg in path.segments() {
        let c = seg.to_cubic();
        if (c.p1 - c.p0).hypot() + (c.p3 - c.p0).hypot() < 1e-9 {
            continue;
        }
        out.push((c.p0, direction(&c, 0.0)));
        for i in 0..16 {
            between(
                &c,
                f64::from(i) / 16.0,
                f64::from(i + 1) / 16.0,
                0,
                &mut out,
            );
        }
    }
    out
}

/// Whether a normal of `dash` goes through `p` on its way out to `width`,
/// to the right of the path if `right`.
fn swept(dash: &[(Point, Vec2)], right: bool, width: f64, p: Point) -> bool {
    dash.windows(2).any(|w| {
        let [(p0, t0), (p1, t1)] = [w[0], w[1]];
        let (s0, s1) = ((p - p0).dot(t0), (p - p1).dot(t1));
        if (s0 > 0.0) == (s1 > 0.0) {
            return false;
        }
        let f = s0 / (s0 - s1);
        let out = (p - p0.lerp(p1, f)).dot(t0.lerp(t1, f).normalize().turn_90());
        (0.0..=width).contains(&if right { out } else { -out })
    })
}

/// `p` and four points about it: what holds for all of them holds clear of
/// any edge at `p`.
fn about(p: Point) -> [Point; 5] {
    let s = SLACK;
    [(0.0, 0.0), (s, 0.0), (-s, 0.0), (0.0, s), (0.0, -s)].map(|v| p + Vec2::from(v))
}

/// A stroke and the side of the path it is on.
struct Case<'a> {
    name: &'a str,
    path: &'a BezPath,
    style: StrokeStyle,
    right: bool,
}

impl<'a> Case<'a> {
    fn new(
        name: &'a str,
        path: &'a BezPath,
        alignment: StrokeAlignment,
        width: f64,
        dash: Option<DashStyle>,
    ) -> Self {
        // The first contour's own disk is the fill, on its right if it runs
        // clockwise. An open path has inside on its right by convention.
        let first: BezPath = path.subpaths().next().unwrap().iter().copied().collect();
        let closed = matches!(first.elements().last(), Some(PathEl::ClosePath));
        let fill_right = !closed || first.area() > 0.0;
        let mut style = StrokeStyle::new(width)
            .with_alignment(alignment)
            .with_join(Join::Round);
        style.dash = dash;
        Case {
            name,
            path,
            style,
            right: fill_right == (alignment == StrokeAlignment::Inside),
        }
    }

    /// Points over the path and the width about it, `n` by `n`.
    fn points(&self, n: usize) -> impl Iterator<Item = Point> + '_ {
        let reach = match self.style.alignment {
            StrokeAlignment::Inside if self.is_closed() => 4.0,
            _ => self.style.width + 4.0,
        };
        let bbox = self.path.bounding_box().inflate(reach, reach);
        let at = move |i: usize, off: f64| (i as f64 + off) / n as f64;
        (0..n * n).map(move |k| {
            Point::new(
                bbox.x0 + at(k % n, 0.43) * bbox.width(),
                bbox.y0 + at(k / n, 0.57) * bbox.height(),
            )
        })
    }

    fn is_closed(&self) -> bool {
        matches!(self.path.elements().last(), Some(PathEl::ClosePath))
    }

    /// All that the normals of `dash` cover is painted, but for what lies
    /// on the wrong side of the fill, and nothing is painted there or
    /// further from the path than the width.
    fn check(&self, dash: &BezPath, n: usize) {
        let (width, alignment) = (self.style.width, self.style.alignment);
        let out = stroke_aligned(self.path, &self.style, TOL);
        assert!(out.is_finite());
        let (out, source, dash) = (Lines::new(&out), Lines::new(self.path), walk(dash));
        let (mut unpainted, mut astray) = (Vec::new(), Vec::new());
        for p in self.points(n) {
            let right_side =
                !self.is_closed() || source.covers(p) == (alignment == StrokeAlignment::Inside);
            let from_path = source.distance(p);
            if self.is_closed() && from_path < SLACK {
                continue;
            }
            if out.covers(p) {
                if !right_side || from_path > width + SLACK {
                    astray.push(p);
                }
            } else if right_side && about(p).iter().all(|&q| swept(&dash, self.right, width, q)) {
                unpainted.push(p);
            }
        }
        let label = format!(
            "{} {alignment:?} {width} wide, dash {:?}",
            self.name, self.style.dash
        );
        assert!(
            unpainted.is_empty(),
            "{label}: {} points left out, as {:?}",
            unpainted.len(),
            unpainted[unpainted.len() / 2]
        );
        assert!(
            astray.is_empty(),
            "{label}: {} points painted astray, as {:?}",
            astray.len(),
            astray[astray.len() / 2]
        );
    }

    /// The painted area, by points.
    fn area(&self, n: usize) -> f64 {
        let out = Lines::new(&stroke_aligned(self.path, &self.style, TOL));
        let points: Vec<Point> = self.points(n).collect();
        let (dx, dy) = (points[1].x - points[0].x, points[n].y - points[0].y);
        dx * dy * points.iter().filter(|p| out.covers(**p)).count() as f64
    }
}

/// The one dash of a pattern as long as `path`, the first `len` of it.
fn one_dash(path: &BezPath, len: f64) -> (DashStyle, BezPath) {
    let total: f64 = path
        .segments()
        .map(|s| s.to_path(0.0))
        .fold(0.0, |sum, s| sum + s.perimeter(1e-9));
    let gap = total - len;
    let dash = kurbo::dash(path.iter(), 0.0, &[len, gap]).collect();
    (DashStyle::new(len, gap), dash)
}

fn closed(mut path: BezPath) -> BezPath {
    if !matches!(path.elements().last(), Some(PathEl::ClosePath)) {
        path.close_path();
    }
    path
}

fn circle(r: f64) -> BezPath {
    Circle::new((100.0, 100.0), r).to_path(0.01)
}

/// The circle of the report: 377 round, 11,310 units² of fill.
#[test]
fn a_dash_most_of_the_way_round_covers_the_disc() {
    let path = circle(60.0);
    for (len, width, least) in [
        (371.0, 70.0, 11_100.0),
        (371.0, 90.0, 11_100.0),
        (371.0, 110.0, 11_200.0),
        // Wider than the circle, where the mask cuts the band as well.
        (371.0, 125.0, 11_250.0),
        (371.0, 300.0, 11_250.0),
        // Half way round: its half, and across the center as far as the
        // width reaches.
        (190.0, 110.0, 9_570.0),
        (190.0, 125.0, 11_250.0),
    ] {
        let dash = DashStyle::new(len, 377.0 - len);
        let case = Case::new("circle", &path, StrokeAlignment::Inside, width, Some(dash));
        let area = case.area(220);
        assert!(
            (least..11_360.0).contains(&area),
            "dash {len}, {width} wide: {area:.0} painted"
        );
    }
}

#[test]
fn a_dash_wider_than_the_radius_covers_what_its_normals_do() {
    let squircle = "M100,20 C160,20 180,40 180,100 C180,160 160,180 100,180 \
                    C40,180 20,160 20,100 C20,40 40,20 100,20Z";
    let ellipse = Ellipse::new((100.0, 100.0), (90.0, 45.0), 0.3).to_path(0.01);
    let shapes = [
        ("circle", circle(60.0)),
        ("circle the other way", circle(60.0).reverse_subpaths()),
        ("ellipse", closed(ellipse)),
        (
            "rounded rectangle",
            RoundedRect::new(20.0, 20.0, 180.0, 120.0, 25.0).to_path(0.01),
        ),
        ("squircle", BezPath::from_svg(squircle).unwrap()),
    ];
    for (name, path) in &shapes {
        for (len, cap) in [(170.0, Cap::Butt), (290.0, Cap::Round), (350.0, Cap::Butt)] {
            let (style, dash) = one_dash(path, len);
            for width in [30.0, 47.0, 80.0, 130.0] {
                let style = Some(style.clone().with_cap(cap));
                Case::new(name, path, StrokeAlignment::Inside, width, style).check(&dash, 44);
            }
        }
    }
}

/// Outside, the path turns towards the band in a hole and in a bay.
#[test]
fn a_dash_outside_covers_a_hole_and_a_bay() {
    // The hole alone is dashed long enough to matter. Its contour comes
    // first here, for `Case` to read the side from: the fill is about it.
    let hole = Circle::new((100.0, 100.0), 45.0).to_path(0.01);
    let mut donut = circle(90.0);
    donut.extend(hole.reverse_subpaths().iter());
    for width in [50.0, 70.0, 88.0, 120.0] {
        let dash = Some(DashStyle::new(270.0, 12.74));
        let style = StrokeStyle {
            dash,
            ..StrokeStyle::new(width).with_alignment(StrokeAlignment::Outside)
        };
        let out = Lines::new(&stroke_aligned(&donut, &style, TOL));
        for k in 0..60 {
            let at = Vec2::from_angle(f64::from(k) * 1.7) * (f64::from(k) * 0.7);
            // The gap is at the start of the contour, to the right.
            if at.x < 0.0 || at.y.abs() > 0.4 * at.x {
                let p = Point::new(100.0, 100.0) + at;
                assert!(out.covers(p), "{width} wide: {p:?} in the hole");
            }
        }
    }
    let bay = "M20,20 H70 C70,120 130,120 130,20 H180 V180 H20Z";
    let bay = BezPath::from_svg(bay).unwrap();
    let c = CubicBez::new((70.0, 20.0), (70.0, 120.0), (130.0, 120.0), (130.0, 20.0));
    for width in [30.0, 45.0, 70.0] {
        // One dash over all of the bay and its corners.
        let dash = Some(DashStyle::new(400.0, 1e4));
        let case = Case::new("bay", &bay, StrokeAlignment::Outside, width, dash);
        case.check(&PathSeg::Cubic(c).to_path(0.0), 50);
    }
}

/// A stroke drawing itself on: each frame paints what the one before did,
/// and the last ones nearly all.
#[test]
fn a_stroke_drawing_itself_on_only_gains_paint() {
    let path = circle(60.0);
    for width in [75.0, 110.0, 140.0] {
        let mut last = 0.0;
        for k in 1..=47 {
            let len = 8.0 * f64::from(k);
            let dash = Some(DashStyle::new(len, 400.0));
            let area = Case::new("", &path, StrokeAlignment::Inside, width, dash).area(90);
            assert!(
                area > last - 25.0,
                "{width} wide: from {last:.0} to {area:.0} as the dash reaches {len}"
            );
            last = area;
        }
        assert!(last > 11_150.0, "{width} wide: {last:.0} in the end");
    }
}

/// A dash's edge going round a corner between tight curves cuts the band's
/// edge back, folds and all.
#[test]
fn a_dash_ending_beside_a_corner_keeps_its_middle() {
    let petal = "M100,180 C20,140 20,20 100,20 C180,20 180,140 100,180Z";
    let petal = BezPath::from_svg(petal).unwrap();
    let mut lines = Vec::new();
    let mut len = 0.0;
    for (a, b) in Lines::new(&petal).0 {
        lines.push((a, b, len));
        len += (b - a).hypot();
    }
    for width in [55.0, 62.0, 70.0] {
        for start in [-60.0, -25.0, 0.0, 10.0, 40.0, 90.0] {
            for on in [0.6 * len, 0.75 * len] {
                let dash = DashStyle::new(on, len - on).with_offset(-start);
                let case = Case::new("petal", &petal, StrokeAlignment::Inside, width, Some(dash));
                let out = Lines::new(&stroke_aligned(&petal, &case.style, TOL));
                let source = Lines::new(&petal);
                for p in case.points(40) {
                    if source.distance(p) < SLACK {
                        continue;
                    }
                    let covered = out.covers(p);
                    assert!(!covered || source.covers(p), "{p:?} outside the fill");
                    // Where the nearest place on the path is well inside
                    // the dash, clear of where its edges turn.
                    let (d, s) = lines
                        .iter()
                        .map(|&(a, b, s)| {
                            let (at, along) = foot(a, b, p);
                            ((p - at).hypot(), s + along)
                        })
                        .min_by(|a, b| a.0.total_cmp(&b.0))
                        .unwrap();
                    let into = (s - start).rem_euclid(len);
                    let margin = 1.7 * width;
                    if source.covers(p) && d < width - SLACK && into > margin && into < on - margin
                    {
                        assert!(
                            covered,
                            "{width} wide, {on:.0} from {start}: {p:?} left out"
                        );
                    }
                }
            }
        }
    }
}

/// An open path has no fill, and its solid stroke is one dash all along.
#[test]
fn an_open_stroke_covers_what_its_normals_do() {
    let paths = [
        ("arch", "M20,120 C20,-20 180,-20 180,120"),
        ("wave", "M20,150 C60,-40 120,260 180,40"),
        // At rest where it starts, and where it ends.
        ("hook", "M40,40 C40,40 160,20 120,140"),
        ("crook", "M120,140 C160,20 40,40 40,40"),
        // A cusp: the tip is round one way and flat the other.
        ("cusp", "M50,200 C200,50 0,50 250,200"),
        // Next to one, by a ten thousandth.
        ("blunt cusp", "M50,200 C199.985,50.015 0.025,50.015 250,200"),
    ];
    for (name, svg) in paths {
        let path = BezPath::from_svg(svg).unwrap();
        for alignment in [StrokeAlignment::Inside, StrokeAlignment::Outside] {
            for width in [12.0, 45.0, 90.0, 150.0] {
                let solid = Case::new(name, &path, alignment, width, None);
                solid.check(&path, 60);
                let whole = DashStyle::new(1e4, 10.0).with_cap(Cap::Butt);
                let dashed = Case::new(name, &path, alignment, width, Some(whole));
                dashed.check(&path, 60);
            }
        }
    }
}

/// Curves of all kinds, stroked on one side at all kinds of widths.
#[test]
fn curves_stroked_on_one_side_have_no_holes() {
    let mut state = 0x9e37_79b9_7f4a_7c15_u64;
    let mut random = || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state >> 11) as f64 / (1u64 << 53) as f64
    };
    let mut wide = 0;
    for k in 0..260 {
        let mut p = || Point::new(200.0 * random(), 200.0 * random());
        let (p0, p1, p2, p3) = (p(), p(), p(), p());
        let c = match k % 5 {
            0 => CubicBez::new(p0, p0, p2, p3),
            1 => CubicBez::new(p0, p1, p3, p3),
            _ => CubicBez::new(p0, p1, p2, p3),
        };
        let path = PathSeg::Cubic(c).to_path(0.0);
        let width = 3.0 + 150.0 * random() * random();
        let alignment = [StrokeAlignment::Inside, StrokeAlignment::Outside][k % 2];
        // A curve that crosses itself is stroked as the loop and the rest,
        // each on the side its fill gives it.
        let lines = Lines::new(&path).0;
        let crosses = lines.iter().enumerate().any(|(i, &(a, b))| {
            lines[..lines.len() - 1].iter().skip(i + 2).any(|&(c, d)| {
                (b - a).cross(c - a) * (b - a).cross(d - a) < 0.0
                    && (d - c).cross(a - c) * (d - c).cross(b - c) < 0.0
            })
        });
        if crosses {
            continue;
        }
        wide += usize::from(walk(&path).windows(2).any(|w| {
            let turned = w[0].1.cross(w[1].1).abs();
            turned > 1e-6 && (w[1].0 - w[0].0).hypot() < width * turned
        }));
        Case::new(&format!("{c:?}"), &path, alignment, width, None).check(&path, 36);
    }
    // Most have a stretch that turns more tightly than they are wide.
    assert!(wide > 130, "only {wide}");
}
