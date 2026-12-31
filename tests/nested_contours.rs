// Copyright 2026 the kurbo-se Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Contours that are not the outline of the fill: nested in another of the
//! same direction, crossing, running along each other, or crossing
//! themselves so that the fill is wound twice.
//!
//! Such a contour has the fill on both its sides somewhere, and is still
//! part of the path. The strokes are what the crate docs define, whatever
//! the contours do: `{ p : dist(p, path) ≤ w/2 }` centered, and
//! `{ p : dist(p, path) ≤ w }` in the fill or out of it. Until 0.3.1 a
//! contour nested the same way had no band at all centered and was painted
//! solid by the other two (report of 2026-12: the coin of a banknote icon).

use kurbo::{Affine, BezPath, Circle, Join, Line, ParamCurveNearest, PathEl, Point, Rect, Shape};
use kurbo_se::{DashStyle, StrokeAlignment, StrokeSide, StrokeStyle, stroke_aligned};

const ALIGNMENTS: [StrokeAlignment; 3] = [
    StrokeAlignment::Center,
    StrokeAlignment::Inside,
    StrokeAlignment::Outside,
];

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> BezPath {
    Rect::new(x0, y0, x1, y1).to_path(0.1)
}

fn circle(x: f64, y: f64, r: f64) -> BezPath {
    Circle::new((x, y), r).to_path(1e-3)
}

fn all(contours: &[BezPath]) -> BezPath {
    let mut path = BezPath::new();
    for c in contours {
        path.extend(c.iter());
    }
    path
}

/// The star `{n/step}`, drawn in one line.
fn star(n: u32, step: u32, center: (f64, f64), r: f64) -> BezPath {
    let mut p = BezPath::new();
    for k in 0..n {
        let a = std::f64::consts::TAU * f64::from(k * step) / f64::from(n);
        let at = (center.0 + r * a.sin(), center.1 - r * a.cos());
        if k == 0 {
            p.move_to(at);
        } else {
            p.line_to(at);
        }
    }
    p.close_path();
    p
}

fn shapes() -> Vec<(&'static str, BezPath)> {
    let svg = |d: &str| BezPath::from_svg(d).expect("valid path data");
    let frame = || rect(0.0, 0.0, 104.0, 80.0);
    let coin = || circle(52.0, 40.0, 17.0);
    let turned = Affine::rotate_about(0.7, Point::new(50.0, 50.0)) * circle(50.0, 50.0, 30.0);
    vec![
        ("coin in a frame", all(&[frame(), coin()])),
        ("both reversed", all(&[frame(), coin()]).reverse_subpaths()),
        ("three deep", {
            all(&[
                rect(0.0, 0.0, 140.0, 120.0),
                rect(20.0, 20.0, 120.0, 100.0),
                circle(70.0, 60.0, 18.0),
            ])
        }),
        ("a hole in the nested one", {
            all(&[
                rect(0.0, 0.0, 140.0, 120.0),
                circle(70.0, 60.0, 40.0),
                circle(70.0, 60.0, 14.0).reverse_subpaths(),
            ])
        }),
        (
            "one edge shared",
            all(&[frame(), rect(0.0, 20.0, 50.0, 60.0)]),
        ),
        (
            "two edges shared",
            all(&[frame(), rect(0.0, 0.0, 50.0, 40.0)]),
        ),
        ("touching inside", {
            all(&[circle(60.0, 60.0, 50.0), circle(60.0, 40.0, 30.0)])
        }),
        ("the same twice", all(&[coin(), coin()])),
        (
            "the same from elsewhere",
            all(&[circle(50.0, 50.0, 30.0), turned]),
        ),
        ("the same twice in a frame", all(&[frame(), coin(), coin()])),
        (
            "there and back",
            all(&[frame(), frame().reverse_subpaths()]),
        ),
        ("crossing", {
            all(&[rect(0.0, 0.0, 80.0, 60.0), rect(50.0, 30.0, 130.0, 100.0)])
        }),
        ("crossing, one reversed", {
            all(&[
                rect(0.0, 0.0, 80.0, 60.0),
                rect(50.0, 30.0, 130.0, 100.0).reverse_subpaths(),
            ])
        }),
        ("three circles", {
            all(&[
                circle(50.0, 50.0, 30.0),
                circle(85.0, 50.0, 30.0),
                circle(68.0, 80.0, 30.0),
            ])
        }),
        ("a plus of two bars", {
            all(&[rect(40.0, 0.0, 70.0, 110.0), rect(0.0, 40.0, 110.0, 70.0)])
        }),
        ("pentagram", star(5, 2, (60.0, 60.0), 55.0)),
        ("heptagram", star(7, 3, (60.0, 60.0), 55.0)),
        ("two pentagrams", {
            all(&[
                star(5, 2, (60.0, 60.0), 55.0),
                star(5, 2, (110.0, 70.0), 45.0),
            ])
        }),
        (
            "pretzel",
            svg("M20,80 C20,10 120,10 110,60 C100,110 40,110 50,60 \
                 C60,10 140,10 150,80 C150,130 20,130 20,80 Z"),
        ),
        (
            "tangle",
            svg("M10,10 L120,100 L120,20 L20,90 L70,0 L90,120 Z"),
        ),
        // Each of these is an outline as it is, and always came out right.
        ("ring", {
            all(&[
                circle(60.0, 60.0, 50.0),
                circle(60.0, 60.0, 22.0).reverse_subpaths(),
            ])
        }),
        ("tiles", {
            all(&[rect(0.0, 0.0, 50.0, 60.0), rect(50.0, 20.0, 110.0, 80.0)])
        }),
        ("bowtie", svg("M20,20 L140,110 L140,20 L20,110 Z")),
    ]
}

/// `path` as lines, with every subpath closed.
fn flat(path: &BezPath) -> Vec<Line> {
    let mut out = Vec::new();
    let (mut start, mut last) = (Point::ORIGIN, Point::ORIGIN);
    kurbo::flatten(path.iter(), 0.01, |el| match el {
        PathEl::MoveTo(p) => (start, last) = (p, p),
        PathEl::LineTo(p) => {
            out.push(Line::new(last, p));
            last = p;
        }
        _ => {
            if last != start {
                out.push(Line::new(last, start));
            }
            last = start;
        }
    });
    out
}

fn winding(lines: &[Line], p: Point) -> i32 {
    let side = |l: &Line| (l.p1 - l.p0).cross(p - l.p0);
    lines
        .iter()
        .map(|l| {
            if l.p0.y <= p.y {
                i32::from(l.p1.y > p.y && side(l) > 0.0)
            } else {
                -i32::from(l.p1.y <= p.y && side(l) < 0.0)
            }
        })
        .sum()
}

fn dist(lines: &[Line], p: Point) -> f64 {
    lines
        .iter()
        .map(|l| l.nearest(p, 1e-9).distance_sq)
        .fold(f64::INFINITY, f64::min)
        .sqrt()
}

/// The points to look at round `lines`: a grid that goes `reach` past them.
fn grid(lines: &[Line], reach: f64, n: usize) -> impl Iterator<Item = Point> {
    let bbox = lines
        .iter()
        .map(|l| Rect::from_points(l.p0, l.p1))
        .reduce(|a, b| a.union(b))
        .expect("a path")
        .inflate(reach + 3.0, reach + 3.0);
    (0..n * n).map(move |i| {
        Point::new(
            bbox.x0 + ((i % n) as f64 + 0.37) / n as f64 * bbox.width(),
            bbox.y0 + ((i / n) as f64 + 0.41) / n as f64 * bbox.height(),
        )
    })
}

fn is_on_side(alignment: StrokeAlignment, filled: bool) -> bool {
    match alignment {
        StrokeAlignment::Center => true,
        StrokeAlignment::Inside => filled,
        StrokeAlignment::Outside => !filled,
    }
}

/// The report's shape, across the middle of the coin: 17 is its edge.
#[test]
fn a_contour_nested_the_same_way_keeps_its_band() {
    let both = all(&[rect(0.0, 0.0, 104.0, 80.0), circle(52.0, 40.0, 17.0)]);
    for path in [both.clone(), both.reverse_subpaths()] {
        let painted = |alignment, x: f64| {
            let style = StrokeStyle::new(8.0).with_alignment(alignment);
            stroke_aligned(&path, &style, 0.01).winding(Point::new(52.0 + x, 40.3)) != 0
        };
        // Centered, 4 to either side.
        for (x, want) in [(11.0, false), (15.0, true), (19.0, true), (23.0, false)] {
            let got = painted(StrokeAlignment::Center, x);
            assert_eq!(got, want, "center at {x}");
        }
        // Both sides are fill, so inside goes 8 to either side.
        for (x, want) in [(7.0, false), (11.0, true), (23.0, true), (27.0, false)] {
            let got = painted(StrokeAlignment::Inside, x);
            assert_eq!(got, want, "inside at {x}");
        }
        // There is no void beside the coin for a stroke outside to be in.
        for x in [0.0, 11.0, 15.0, 19.0, 23.0] {
            assert!(!painted(StrokeAlignment::Outside, x), "outside at {x}");
        }
    }
}

/// Every shape at every alignment is its set definition.
#[test]
fn strokes_are_their_definition_whatever_the_contours_do() {
    for (name, path) in shapes() {
        let lines = flat(&path);
        for alignment in ALIGNMENTS {
            for w in [0.8, 8.0, 30.0] {
                let reach = if alignment == StrokeAlignment::Center {
                    0.5 * w
                } else {
                    w
                };
                for tol in [0.25, 0.01] {
                    let style = StrokeStyle::new(w)
                        .with_alignment(alignment)
                        .with_join(Join::Round);
                    let out = stroke_aligned(&path, &style, tol);
                    assert!(out.is_finite(), "{name}/{alignment:?}: not finite");
                    let out = flat(&out);
                    let slack = 0.3 + 2.0 * tol;
                    let (mut seen, mut wrong) = (0, Vec::new());
                    for p in grid(&lines, reach, 44) {
                        let d = dist(&lines, p);
                        if d < 0.15 + 2.0 * tol || (d - reach).abs() < slack {
                            continue;
                        }
                        let filled = winding(&lines, p) != 0;
                        let want = d < reach && is_on_side(alignment, filled);
                        seen += 1;
                        if (winding(&out, p) != 0) != want {
                            wrong.push((p, want));
                        }
                    }
                    assert!(seen > 500, "{name}: {seen} points");
                    assert!(
                        wrong.is_empty(),
                        "{name}/{alignment:?} w={w} tol={tol}: {} of {seen} points wrong, \
                         {:?} should be painted: {}",
                        wrong.len(),
                        wrong[0].0,
                        wrong[0].1
                    );
                }
            }
        }
    }
}

/// A raw side is a side of each contour, fill or no fill.
#[test]
fn a_raw_side_is_the_same_on_every_contour() {
    let path = all(&[
        rect(0.0, 0.0, 104.0, 80.0),
        circle(52.0, 40.0, 17.0),
        rect(104.0, 0.0, 150.0, 80.0),
    ]);
    // All run clockwise, with their own disks on the right.
    for (side, sign) in [(StrokeSide::Right, -1.0), (StrokeSide::Left, 1.0)] {
        let out = stroke_aligned(&path, &StrokeStyle::new(6.0).with_side(side), 0.01);
        let painted = |x: f64, y: f64| out.winding(Point::new(x, y)) != 0;
        assert!(
            painted(52.0 + 17.0 + 3.0 * sign, 40.3),
            "{side:?}: the coin"
        );
        assert!(
            !painted(52.0 + 17.0 - 3.0 * sign, 40.3),
            "{side:?}: the coin"
        );
        assert!(painted(30.0, -3.0 * sign), "{side:?}: the frame");
        assert!(!painted(30.0, 3.0 * sign), "{side:?}: the frame");
        // The edge the two tiles share is a right side of both.
        assert!(painted(104.0 - 3.0, 41.0) && painted(104.0 + 3.0, 41.0));
    }
}

/// Dashes keep to their side of the fill too, and go to both sides of an
/// edge that has the fill on both, as the solid stroke does.
#[test]
fn dashes_follow_the_same_fill() {
    for (name, path) in shapes() {
        let lines = flat(&path);
        for alignment in [StrokeAlignment::Inside, StrokeAlignment::Outside] {
            for w in [6.0, 24.0] {
                for (cap, offset) in [(kurbo_se::Cap::Butt, 0.0), (kurbo_se::Cap::Round, 5.0)] {
                    let style = StrokeStyle::new(w)
                        .with_alignment(alignment)
                        .with_join(Join::Round)
                        .with_dash(DashStyle::new(12.0, 7.0).with_offset(offset).with_cap(cap));
                    let out = flat(&stroke_aligned(&path, &style, 0.05));
                    let wrong: Vec<Point> = grid(&lines, w, 40)
                        .filter(|&p| dist(&lines, p) > 0.3)
                        .filter(|&p| !is_on_side(alignment, winding(&lines, p) != 0))
                        .filter(|&p| winding(&out, p) != 0)
                        .collect();
                    assert!(
                        wrong.is_empty(),
                        "{name}/{alignment:?}/{cap:?} w={w}: {} points on the wrong side, {:?}",
                        wrong.len(),
                        wrong[0]
                    );
                }
            }
        }
    }
    // The first dash of the coin sets out from its rightmost point.
    let path = all(&[rect(0.0, 0.0, 104.0, 80.0), circle(52.0, 40.0, 17.0)]);
    let style = StrokeStyle::new(8.0)
        .with_alignment(StrokeAlignment::Inside)
        .with_dash(DashStyle::new(12.0, 7.0));
    let out = stroke_aligned(&path, &style, 0.01);
    for (r, want) in [(8.0, false), (11.0, true), (23.0, true), (26.0, false)] {
        let p = Point::new(52.0, 40.0) + r * kurbo::Vec2::from_angle(0.3);
        assert_eq!(out.winding(p) != 0, want, "at {r}");
    }
}

/// A dash all the way round such a contour is its solid stroke, alone or
/// beside contours that are cut into dashes.
#[test]
fn a_dash_all_the_way_round_a_nested_contour_is_its_solid_stroke() {
    // The coin is 107 long and the frame 368.
    let path = all(&[rect(0.0, 0.0, 104.0, 80.0), circle(52.0, 40.0, 17.0)]);
    for alignment in ALIGNMENTS {
        let solid = StrokeStyle::new(8.0).with_alignment(alignment);
        let want = stroke_aligned(&path, &solid, 0.01);
        let whole = solid.clone().with_dash(DashStyle::new(400.0, 10.0));
        let coin_only = solid.clone().with_dash(DashStyle::new(110.0, 30.0));
        let whole = stroke_aligned(&path, &whole, 0.01);
        let coin_only = stroke_aligned(&path, &coin_only, 0.01);
        for i in 0..60 {
            for r in [4.0, 11.0, 15.0, 19.0, 23.0, 27.0] {
                let p = Point::new(52.0, 40.0) + r * kurbo::Vec2::from_angle(f64::from(i) * 0.1);
                let want = want.winding(p) != 0;
                assert_eq!(
                    whole.winding(p) != 0,
                    want,
                    "{alignment:?}, all round, {p:?}"
                );
                assert_eq!(
                    coin_only.winding(p) != 0,
                    want,
                    "{alignment:?}, the coin, {p:?}"
                );
            }
        }
    }
}
