// Copyright 2026 the kurbo-se Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Regression tests for the extreme-weight and self-intersection reports
//! from the 2026-08-20 sandbox session:
//!
//! 1. extreme weights saturate, so the band fills the shape rather than
//!    folding over itself, and never cross the fill boundary;
//! 2. self-overlapping open paths do not punch unpainted pockets;
//! 3. self-intersecting closed shapes resolve inside/outside per lobe
//!    against the fill, as Figma does.
//!
//! The set-theoretic contract itself lives in `set_semantics.rs`. These are
//! the concrete shapes and widths from the reports.

use kurbo::{BezPath, Circle, ParamCurve, ParamCurveDeriv, Point, Rect, Shape};
use kurbo_se::{StrokeAlignment, StrokeStyle, stroke_aligned};

fn grid_check(
    out: &BezPath,
    src: &BezPath,
    bbox: kurbo::Rect,
    n: usize,
    mut expect: impl FnMut(Point, bool, bool) -> Result<(), &'static str>,
) {
    for iy in 0..n {
        for ix in 0..n {
            let p = Point::new(
                bbox.x0 + (ix as f64 + 0.5) / n as f64 * bbox.width(),
                bbox.y0 + (iy as f64 + 0.5) / n as f64 * bbox.height(),
            );
            let in_out = out.winding(p) != 0;
            let in_src = src.winding(p) != 0;
            if let Err(msg) = expect(p, in_out, in_src) {
                panic!("{msg} at {p:?}");
            }
        }
    }
}

/// Bug 1a: star at weight 60 — the stroke must stay inside the star and
/// cover it solidly (every fill point is within 60 of the boundary).
#[test]
fn star_extreme_weight_inside() {
    let mut star = BezPath::new();
    for i in 0..10 {
        let r = if i % 2 == 0 { 100.0 } else { 40.0 };
        let a = std::f64::consts::PI * (i as f64) / 5.0;
        let pt = (150.0 + r * a.cos(), 150.0 + r * a.sin());
        if i == 0 {
            star.move_to(pt);
        } else {
            star.line_to(pt);
        }
    }
    star.close_path();
    let style = StrokeStyle::new(60.0).with_alignment(StrokeAlignment::Inside);
    let out = stroke_aligned(&star, &style, 1e-3);
    assert!(out.is_finite());
    let bbox = star.bounding_box().inflate(10.0, 10.0);
    grid_check(&out, &star, bbox, 72, |_, in_out, in_src| {
        if in_out && !in_src {
            return Err("stroke leaked outside the star");
        }
        Ok(())
    });
    // Every point of the star is within 60 of its outline (the inner radius
    // is 40), so the stroke saturates: the shape is filled completely.
    let bbox2 = star.bounding_box();
    for iy in 0..64 {
        for ix in 0..64 {
            let p = Point::new(
                bbox2.x0 + (ix as f64 + 0.5) / 64.0 * bbox2.width(),
                bbox2.y0 + (iy as f64 + 0.5) / 64.0 * bbox2.height(),
            );
            if star.winding(p) != 0 {
                assert!(out.winding(p) != 0, "saturated star has a hole at {p:?}");
            }
        }
    }
}

/// Bug 1b: donut at weight 100 — the hole must stay unpainted and the ring
/// must be fully covered (Figma parity via the pair clamp).
#[test]
fn donut_extreme_weight_inside() {
    let mut donut = Circle::new((130.0, 130.0), 100.0).to_path(1e-6);
    donut.extend(
        Circle::new((130.0, 130.0), 45.0)
            .to_path(1e-6)
            .reverse_subpaths()
            .iter(),
    );
    let style = StrokeStyle::new(100.0).with_alignment(StrokeAlignment::Inside);
    let out = stroke_aligned(&donut, &style, 1e-3);
    assert!(out.is_finite());
    // Hole center and hole interior stay clean.
    for r in [0.0, 20.0, 40.0] {
        let p = Point::new(130.0 + r, 130.0);
        assert_eq!(out.winding(p), 0, "hole painted at radius {r}");
    }
    // Ring fully covered (between r=45 and r=100).
    for r in [50.0, 70.0, 95.0] {
        let p = Point::new(130.0 + r, 130.0);
        assert!(out.winding(p) != 0, "ring not covered at radius {r}");
    }
    // Nothing outside the outer circle.
    for r in [105.0, 130.0] {
        let p = Point::new(130.0 + r, 130.0);
        assert_eq!(out.winding(p), 0, "stroke leaked outside at radius {r}");
    }
}

/// Bug 1c: rect 80×60 at weight 35 (2w exceeds the short side) — the whole
/// rect is within 35 of an edge, so the inside stroke covers it without
/// cancellation holes.
#[test]
fn rect_overlapping_inside_band() {
    let rect = Rect::new(40.0, 80.0, 120.0, 140.0);
    let src = rect.to_path(1e-9);
    let style = StrokeStyle::new(35.0).with_alignment(StrokeAlignment::Inside);
    let out = stroke_aligned(rect, &style, 1e-3);
    // 2w exceeds the short side, so the band saturates: the rect is filled
    // solid, including the centre line where the two sides would overlap.
    for p in [
        (80.0, 85.0),
        (80.0, 135.0),
        (45.0, 110.0),
        (115.0, 110.0),
        (80.0, 110.0),
        (80.0, 108.0),
        (80.0, 112.0),
    ] {
        assert!(out.winding(p.into()) != 0, "unpainted hole at {p:?}");
    }
    let bbox = src.bounding_box().inflate(8.0, 8.0);
    grid_check(&out, &src, bbox, 64, |_, in_out, in_src| {
        if in_out && !in_src {
            return Err("stroke leaked outside the rect");
        }
        Ok(())
    });
}

/// Bug 1d: sharp wedge at weight 60 — no leak beyond the source triangle.
#[test]
fn wedge_extreme_weight_containment() {
    let mut wedge = BezPath::new();
    wedge.move_to((20.0, 180.0));
    wedge.line_to((230.0, 160.0));
    wedge.line_to((20.0, 140.0));
    wedge.close_path();
    let style = StrokeStyle::new(60.0).with_alignment(StrokeAlignment::Inside);
    let out = stroke_aligned(&wedge, &style, 1e-3);
    assert!(out.is_finite());
    let bbox = wedge.bounding_box().inflate(20.0, 20.0);
    grid_check(&out, &wedge, bbox, 72, |_, in_out, in_src| {
        if in_out && !in_src {
            return Err("wedge stroke leaked outside");
        }
        // The wedge is thinner than 2*60 everywhere, so it saturates.
        if in_src && !in_out {
            return Err("saturated wedge has a hole");
        }
        Ok(())
    });
}

/// Bug 3: bowtie — inside hugs the fill of *each lobe*; outside never
/// enters the fill. (Figma reference screenshots.)
#[test]
fn bowtie_lobes_follow_fill() {
    let mut bowtie = BezPath::new();
    bowtie.move_to((20.0, 20.0));
    bowtie.line_to((220.0, 180.0));
    bowtie.line_to((220.0, 20.0));
    bowtie.line_to((20.0, 180.0));
    bowtie.close_path();

    let inside = stroke_aligned(
        &bowtie,
        &StrokeStyle::new(12.0).with_alignment(StrokeAlignment::Inside),
        1e-3,
    );
    let outside = stroke_aligned(
        &bowtie,
        &StrokeStyle::new(12.0).with_alignment(StrokeAlignment::Outside),
        1e-3,
    );
    let bbox = bowtie.bounding_box().inflate(16.0, 16.0);
    // Inside ⊆ fill, outside ∩ fill = ∅ — even though the lobes wind in
    // opposite directions.
    grid_check(&inside, &bowtie, bbox, 80, |_, in_out, in_src| {
        if in_out && !in_src {
            return Err("inside stroke left the fill");
        }
        Ok(())
    });
    grid_check(&outside, &bowtie, bbox, 80, |_, in_out, in_src| {
        if in_out && in_src {
            return Err("outside stroke entered the fill");
        }
        Ok(())
    });
    // And the inside stroke actually hugs BOTH lobes (probe near each lobe's
    // boundary, a few px inside the fill).
    for p in [(40.0, 40.0), (200.0, 40.0), (40.0, 160.0), (200.0, 160.0)] {
        let p: Point = p.into();
        if bowtie.winding(p) != 0 {
            assert!(inside.winding(p) != 0, "lobe not hugged at {p:?}");
        }
    }
}

/// Bug 2: open curve with a loop — the loop lobe and the strands band
/// independently; overlaps add instead of cancelling (no unpainted bowties).
#[test]
fn open_loop_curve_no_cancellation() {
    let mut p = BezPath::new();
    p.move_to((20.0, 150.0));
    p.curve_to((200.0, 20.0), (0.0, 20.0), (180.0, 150.0));
    let style = StrokeStyle::new(30.0).with_alignment(StrokeAlignment::Outside);
    let out = stroke_aligned(&p, &style, 1e-3);
    assert!(out.is_finite());
    assert!(!out.is_empty());
    // The band region along the left-of-travel side near the start and end
    // must be painted; sample by offsetting from curve points.
    // Start heads up-right (toward the first control point); left of travel
    // is up-left.
    let probes = [
        Point::new(15.0, 135.0),  // left of the start segment
        Point::new(185.0, 135.0), // left of the end (travel down-right, left = up-right)
    ];
    for p in probes {
        assert!(out.winding(p) != 0, "band missing at {p:?}");
    }
}

/// The same curve's loop, stroked inside and outside: each band must stay
/// on its own side of the loop. The loop's fill is probed just below its
/// top, where the curve is level. A level ray from there grazes the top,
/// and kurbo's winding count can take that near double root for no
/// crossing. The loop then reads as unfilled, and an outside stroke goes
/// into it instead of round it.
#[test]
fn open_loop_curve_bands_the_loop_on_its_own_side() {
    let c = kurbo::CubicBez::new((20.0, 150.0), (200.0, 20.0), (0.0, 20.0), (180.0, 150.0));
    let mut p = BezPath::new();
    p.move_to(c.p0);
    p.curve_to(c.p1, c.p2, c.p3);
    // The loop runs between the parameters where the curve crosses itself.
    let (t1, t2) = (0.301_32, 0.698_68);
    let mut lobe = BezPath::new();
    lobe.move_to(c.eval(t1));
    for i in 1..=200 {
        lobe.line_to(c.eval(t1 + (t2 - t1) * i as f64 / 200.0));
    }
    lobe.close_path();
    for alignment in [StrokeAlignment::Inside, StrokeAlignment::Outside] {
        let style = StrokeStyle::new(12.0).with_alignment(alignment);
        let out = stroke_aligned(&p, &style, 1e-3);
        for i in 5..=95 {
            let t = t1 + (t2 - t1) * i as f64 / 100.0;
            let d = c.deriv().eval(t).to_vec2().normalize();
            for off in [4.0, -4.0] {
                let q = c.eval(t) + kurbo::Vec2::new(-d.y, d.x) * off;
                let want = (lobe.winding(q) != 0) == (alignment == StrokeAlignment::Inside);
                assert_eq!(
                    out.winding(q) != 0,
                    want,
                    "{alignment:?}: at {q:?}, {off} off the loop at t = {t:.3}"
                );
            }
        }
    }
}

/// Degenerate-width regression (sandbox session, 2026-08-20): at the exact
/// width where an offset degenerates, the pipeline used to shred it into
/// thousands of fuzz segments (donut at half its ring thickness) or spend
/// over 100 ms cutting a collapsed offset cluster (circle at w = r). The
/// output must stay small and correctly saturated.
#[test]
fn degenerate_widths_stay_bounded() {
    // Donut at exactly half the ring thickness: inward offsets coincide.
    let mut donut = Circle::new((130.0, 130.0), 100.0).to_path(1e-6);
    donut.extend(
        Circle::new((130.0, 130.0), 45.0)
            .to_path(1e-6)
            .reverse_subpaths()
            .iter(),
    );
    let style = StrokeStyle::new(27.5).with_alignment(StrokeAlignment::Inside);
    let out = stroke_aligned(&donut, &style, 0.01);
    assert!(out.is_finite());
    assert!(
        out.segments().count() < 200,
        "coincident offsets shredded into {} segments",
        out.segments().count()
    );
    // The ring saturates: mid-ring points are painted, the hole stays clean.
    assert!(
        out.winding((130.0 + 72.5, 130.0).into()) != 0,
        "ring not covered"
    );
    assert_eq!(out.winding((130.0, 130.0).into()), 0, "hole painted");

    // Circle at w = r: the inside offset collapses to a point.
    let circle = Circle::new((120.0, 120.0), 80.0).to_path(1e-6);
    let style = StrokeStyle::new(80.0).with_alignment(StrokeAlignment::Inside);
    let out = stroke_aligned(&circle, &style, 0.01);
    assert!(out.is_finite());
    assert!(
        out.segments().count() < 100,
        "collapsed offset leaked {} segments",
        out.segments().count()
    );
    // Saturated: the whole disc is painted.
    assert!(
        out.winding((120.0, 120.0).into()) != 0,
        "center not painted"
    );
    assert!(
        out.winding((120.0 + 79.0, 120.0).into()) != 0,
        "rim not painted"
    );
}

/// A rounded rectangle stroked inside by its corner radius, or centered at
/// twice that. Each corner's inward offset collapses to a point, while the
/// loop it belongs to does not, so the whole-loop saturation above never
/// sees it. The offset of a cubic arc by its own radius is a speck with
/// cusps all along it. Fitted as it stands it came out as hundreds of
/// pieces a corner, which were then cut against one another: 1,238
/// elements for this rectangle, in 2.9 ms against 5 µs beside that width.
#[test]
fn rounded_rect_at_its_corner_radius_stays_small() {
    let r = 8.0;
    let path = Rect::new(0.0, 0.0, 120.0, 40.0)
        .to_rounded_rect(r)
        .to_path(1e-6);
    for f in [0.999, 0.9999, 1.0, 1.0001, 1.001] {
        for (align, scale) in [
            (StrokeAlignment::Inside, 1.0),
            (StrokeAlignment::Center, 2.0),
        ] {
            let style = StrokeStyle::new(r * f * scale).with_alignment(align);
            let out = stroke_aligned(&path, &style, 0.25);
            let label = format!("{align:?} at {f} of the radius");
            assert!(out.is_finite(), "{label}");
            assert!(
                out.elements().len() < 80,
                "{label}: collapsed corners leaked {} elements",
                out.elements().len()
            );
            // The band reaches a radius in from every edge and corner, and
            // no further.
            for (p, painted) in [
                ((60.0, 4.0), true),
                ((4.0, 20.0), true),
                ((116.0, 20.0), true),
                ((4.0, 4.0), true),
                ((7.0, 7.0), true),
                ((113.0, 33.0), true),
                ((60.0, 20.0), false),
                ((9.5, 9.5), false),
                ((110.5, 30.5), false),
            ] {
                assert_eq!(
                    out.winding(p.into()) != 0,
                    painted,
                    "{label}: wrong at {p:?}"
                );
            }
        }
    }
}

/// The sandbox "Multi-subpath mixed" gallery shape: an open polyline above
/// a rect and a reversed circle.
fn mixed_shape() -> BezPath {
    let mut p = BezPath::new();
    p.move_to((20.0, 40.0));
    p.line_to((120.0, 20.0));
    p.line_to((220.0, 40.0));
    p.extend(Rect::new(40.0, 80.0, 120.0, 140.0).to_path(1e-9).iter());
    p.extend(
        Circle::new((190.0, 110.0), 35.0)
            .to_path(1e-6)
            .reverse_subpaths()
            .iter(),
    );
    p
}

/// Every fill-interior cell must stay unpainted by an outside stroke.
fn assert_outside_avoids_fill(out: &BezPath, src: &BezPath, bbox: Rect, n: usize, label: &str) {
    for iy in 0..n {
        for ix in 0..n {
            let p = Point::new(
                bbox.x0 + (ix as f64 + 0.5) / n as f64 * bbox.width(),
                bbox.y0 + (iy as f64 + 0.5) / n as f64 * bbox.height(),
            );
            if src.winding(p) != 0 {
                assert_eq!(
                    out.winding(p),
                    0,
                    "{label}: outside stroke inside fill at {p:?}"
                );
            }
        }
    }
}

/// Outside stroke on a mixed open+closed path (2026-08-20 report): the open
/// polyline must not take part in the closed contours' region construction.
/// Previously its proximity pruned chunks out of the rect/circle dilations
/// at weights above ~24, and the stitch bridged the holes with chords
/// across the fill.
#[test]
fn mixed_open_closed_outside_extreme() {
    let p = mixed_shape();
    for join in [kurbo::Join::Round, kurbo::Join::Miter, kurbo::Join::Bevel] {
        for w in [11.0, 21.0, 25.5, 30.0, 44.0, 47.0, 60.0] {
            let style = StrokeStyle::new(w)
                .with_alignment(StrokeAlignment::Outside)
                .with_join(join);
            let out = stroke_aligned(&p, &style, 1e-3);
            assert!(out.is_finite());
            // Outside stroke never enters any fill — dense grids over both
            // closed shapes (the miter-wedge bug painted a vertical strip
            // through the circle's left half).
            assert_outside_avoids_fill(
                &out,
                &p,
                Rect::new(40.0, 80.0, 120.0, 140.0),
                24,
                &format!("rect {join:?} w={w}"),
            );
            assert_outside_avoids_fill(
                &out,
                &p,
                Rect::new(155.0, 75.0, 225.0, 145.0),
                24,
                &format!("circle {join:?} w={w}"),
            );
            // The ring must hug the rect's top-left corner outward — the
            // corner nearest the roof polyline, where the open-path pruning
            // used to carve it off. Diagonal reach depends on the join:
            // bevel chords stop at w/√2, round at w, miter at w·√2.
            let factor = if join == kurbo::Join::Bevel {
                0.55
            } else {
                0.9
            };
            let d = w / core::f64::consts::SQRT_2 * factor;
            let probe = Point::new(40.0 - d, 80.0 - d);
            assert!(
                out.winding(probe) != 0,
                "rect corner ring missing {join:?} w={w} ({probe:?})"
            );
            // Once the two dilations overlap (gap is 35), the merged band
            // must cover the midpoint between the shapes.
            if w > 20.0 {
                assert!(
                    out.winding((137.5, 110.0).into()) != 0,
                    "merged band has a gap {join:?} w={w}"
                );
            }
        }
    }
}

/// Saturation is monotone in the weight (2026-08-21 report): once the band
/// covers the shape, every larger weight must keep covering it — no holes
/// reappearing, no leaks outside.
///
/// The star regressed here at w ≈ 79–95 while 60 and 100 were fine: the
/// distance prune exempted join geometry outright, so at extreme widths the
/// enormous join fans at the star's reflex corners survived inside the fill
/// and stitched into a bogus erosion loop. The prune now tests the band
/// with its styled joins, so join geometry counts only as far as the join
/// reaches. See `Corner` in `region.rs`.
#[test]
fn extreme_inside_saturation_is_monotone() {
    let mut star = BezPath::new();
    for i in 0..10 {
        let r = if i % 2 == 0 { 100.0 } else { 40.0 };
        let a = std::f64::consts::PI * (i as f64) / 5.0 - std::f64::consts::FRAC_PI_2;
        let pt = (150.0 + r * a.cos(), 150.0 + r * a.sin());
        if i == 0 {
            star.move_to(pt);
        } else {
            star.line_to(pt);
        }
    }
    star.close_path();

    let mut wedge = BezPath::new();
    wedge.move_to((20.0, 180.0));
    wedge.line_to((230.0, 160.0));
    wedge.line_to((20.0, 140.0));
    wedge.close_path();

    let rect = Rect::new(40.0, 80.0, 160.0, 140.0).to_path(1e-9);
    let circle = Circle::new((150.0, 150.0), 100.0).to_path(1e-6);

    // Past these weights each shape is fully within reach of its own
    // boundary, so the inside stroke must paint it solid.
    for (name, src, saturated_at) in [
        ("star", &star, 40.0),
        ("wedge", &wedge, 25.0),
        ("rect", &rect, 35.0),
        ("circle", &circle, 105.0),
    ] {
        for join in [kurbo::Join::Miter, kurbo::Join::Round, kurbo::Join::Bevel] {
            // A bevel reaches less far into a concave corner than the round
            // join the weights above assume. The star's inner corners turn
            // by 69.7°, so the bevel chord sits w·cos(34.83°) ≈ 0.82·w from
            // the corner. A bevelled band covers the star's middle only from
            // w ≈ 48.7 and leaves a small pentagon open between 40 and that.
            let saturated_at = if name == "star" && join == kurbo::Join::Bevel {
                49.0
            } else {
                saturated_at
            };
            for w in [
                saturated_at,
                saturated_at * 1.5,
                79.0_f64.max(saturated_at),
                85.0_f64.max(saturated_at),
                95.0_f64.max(saturated_at),
                saturated_at * 4.0,
                saturated_at * 20.0,
            ] {
                let style = StrokeStyle::new(w)
                    .with_alignment(StrokeAlignment::Inside)
                    .with_join(join);
                let out = stroke_aligned(src, &style, 1e-3);
                assert!(out.is_finite(), "{name}/{join:?}/w{w}: non-finite");
                let bbox = src.bounding_box().inflate(8.0, 8.0);
                grid_check(&out, src, bbox, 96, |_, in_out, in_src| {
                    if in_out && !in_src {
                        return Err("saturated stroke leaked outside the shape");
                    }
                    if in_src && !in_out {
                        return Err("saturated stroke left a hole");
                    }
                    Ok(())
                });
            }
        }
    }
}

/// Dashed one-sided strokes are masked by the fill (2026-08-21 report).
///
/// A dash is banded directly — the region construction cannot be used once
/// the contour is cut into dashes — so a band that does not fit the local
/// geometry used to escape: a dash starting at a star tip (where the wedge
/// is far thinner than the weight) sat mostly outside the shape, and dashes
/// near the bowtie's crossing reached into the neighbouring lobe's fill.
#[test]
fn dashed_one_sided_stays_masked() {
    let mut star = BezPath::new();
    for i in 0..10 {
        let r = if i % 2 == 0 { 100.0 } else { 40.0 };
        let a = std::f64::consts::PI * (i as f64) / 5.0 - std::f64::consts::FRAC_PI_2;
        let pt = (150.0 + r * a.cos(), 150.0 + r * a.sin());
        if i == 0 {
            star.move_to(pt);
        } else {
            star.line_to(pt);
        }
    }
    star.close_path();

    let mut bowtie = BezPath::new();
    bowtie.move_to((20.0, 20.0));
    bowtie.line_to((220.0, 180.0));
    bowtie.line_to((220.0, 20.0));
    bowtie.line_to((20.0, 180.0));
    bowtie.close_path();

    let circle = Circle::new((150.0, 150.0), 100.0).to_path(1e-6);

    for (name, src) in [("star", &star), ("bowtie", &bowtie), ("circle", &circle)] {
        for cap in [
            kurbo_se::Cap::Round,
            kurbo_se::Cap::Butt,
            kurbo_se::Cap::Square,
        ] {
            for (alignment, inside) in [
                (StrokeAlignment::Inside, true),
                (StrokeAlignment::Outside, false),
            ] {
                // Two phases: the reported one, plus a shift that lands dash
                // ends elsewhere on the corners.
                for offset in [-39.0, 0.0, 7.5] {
                    let style = StrokeStyle::new(10.0).with_alignment(alignment).with_dash(
                        kurbo_se::DashStyle::from_pattern([20.0, 29.0])
                            .with_offset(offset)
                            .with_cap(cap),
                    );
                    let out = stroke_aligned(src, &style, 1e-3);
                    assert!(out.is_finite(), "{name}/{alignment:?}/{cap:?} non-finite");
                    let label = format!("{name}/{alignment:?}/{cap:?}/off{offset}");
                    let bbox = src.bounding_box().inflate(20.0, 20.0);
                    grid_check(&out, src, bbox, 96, |_, in_out, in_src| {
                        if inside && in_out && !in_src {
                            return Err("dashed inside stroke left the fill");
                        }
                        if !inside && in_out && in_src {
                            return Err("dashed outside stroke entered the fill");
                        }
                        Ok(())
                    });
                    // The mask must trim, not erase: dashes still paint.
                    assert!(
                        out.area().abs() > 500.0,
                        "{label}: dashes vanished (area {})",
                        out.area().abs()
                    );
                }
            }
        }
    }
}

/// Figure-eight is now handled by lobe splitting: inside stays inside the
/// fill of both lobes (previously a documented limitation).
#[test]
fn figure_eight_now_correct() {
    let mut p = BezPath::new();
    p.move_to((120.0, 100.0));
    p.curve_to((150.0, 55.0), (210.0, 55.0), (240.0, 100.0));
    p.curve_to((210.0, 145.0), (150.0, 145.0), (120.0, 100.0));
    p.curve_to((90.0, 55.0), (30.0, 55.0), (0.0, 100.0));
    p.curve_to((30.0, 145.0), (90.0, 145.0), (120.0, 100.0));
    p.close_path();
    let style = StrokeStyle::new(8.0).with_alignment(StrokeAlignment::Inside);
    let out = stroke_aligned(&p, &style, 1e-3);
    let bbox = p.bounding_box().inflate(10.0, 10.0);
    grid_check(&out, &p, bbox, 80, |_, in_out, in_src| {
        if in_out && !in_src {
            return Err("figure-eight inside stroke escaped the fill");
        }
        Ok(())
    });
    // Both lobes hugged (probe just inside each lobe's extreme point).
    for probe in [(234.0, 100.0), (6.0, 100.0)] {
        let p2: Point = probe.into();
        assert!(out.winding(p2) != 0, "lobe not hugged at {p2:?}");
    }
}

/// A square dash cap does not go round and round a loop shorter than
/// itself.
///
/// A dash's square cap is the dash carried on half a width along the path.
/// Round a closed subpath that followed the path past its start and on,
/// once for every length of the loop: a loop a thousandth of a unit long
/// under a stroke 4 wide was gone round 2,000 times, each turn a piece of
/// the dash's outline, and a speck a billionth long under a stroke 60 wide
/// thirty thousand million times, which no machine has the memory for. A
/// random stress run took one down that way (2026-12). The two caps now
/// share what the dash leaves of the loop, so the dash covers it once at
/// most.
///
/// The loops here are long enough that the old code only made thousands of
/// pieces of them, which is slow to nothing but this count.
#[test]
fn square_dash_caps_go_once_round_a_tiny_loop() {
    let mut speck = BezPath::new();
    speck.move_to((27.0, 176.0));
    speck.line_to((27.0003, 176.0007));
    speck.close_path();
    let mut triangle = BezPath::new();
    triangle.move_to((50.0, 50.0));
    triangle.line_to((50.001, 50.0));
    triangle.line_to((50.0, 50.001));
    triangle.close_path();
    for (name, path) in [("speck", &speck), ("triangle", &triangle)] {
        for alignment in [
            StrokeAlignment::Center,
            StrokeAlignment::Inside,
            StrokeAlignment::Outside,
        ] {
            for join in [kurbo::Join::Miter, kurbo::Join::Round, kurbo::Join::Bevel] {
                let style = StrokeStyle::new(4.0)
                    .with_alignment(alignment)
                    .with_join(join)
                    .with_dash(
                        kurbo_se::DashStyle::from_pattern([3.0, 0.5])
                            .with_offset(1.375)
                            .with_cap(kurbo::Cap::Square),
                    );
                let out = stroke_aligned(path, &style, 0.1);
                let n = out.elements().len();
                assert!(
                    n < 300,
                    "{name}, {alignment:?}, {join:?}: {n} elements for a dash on a loop \
                     a thousandth of a unit long"
                );
                let bb = out.bounding_box();
                assert!(
                    n == 0 || bb.width().max(bb.height()) < 40.0,
                    "{name}, {alignment:?}, {join:?}: the dash reaches {bb:?}"
                );
            }
        }
    }
}

fn all_finite(out: &BezPath) -> bool {
    out.elements().iter().all(|el| match *el {
        kurbo::PathEl::MoveTo(a) | kurbo::PathEl::LineTo(a) => a.is_finite(),
        kurbo::PathEl::QuadTo(a, b) => a.is_finite() && b.is_finite(),
        kurbo::PathEl::CurveTo(a, b, c) => a.is_finite() && b.is_finite() && c.is_finite(),
        kurbo::PathEl::ClosePath => true,
    })
}

/// A dash under a stroke far wider than the path's features is stroked
/// without a panic.
///
/// Both edges of such a dash can lie in corners' windows while the band's
/// inner boundary, folded over itself, is a few points long. Cutting the
/// end edge back then took the start edge's window with it, and the start
/// edge's cut indexed the boundary past its end: `range end index 4 out of
/// range for slice of length 3`. 0.2.2 did the same on three of the four
/// cases a random run found (2026-12). This is one of those.
#[test]
fn a_dash_under_a_stroke_wider_than_the_path_does_not_panic() {
    let path = BezPath::from_svg(
        "M199.53621077442514,119.02357631277074 L69.42658500409267,185.65407428536923 \
         Q130.83272661167052,174.71152295421294 88.65728716271997,108.98243675835045 \
         L51.361610567265004,26.552066845918198 L88.65728716271997,108.98243675835045 \
         L88.65728716271997,108.98243675835045 L88.65728716301997,108.98243675905044 \
         L88.65728716301997,108.98243675905044 Z",
    )
    .unwrap();
    let style = StrokeStyle::new(300.0)
        .with_join(kurbo::Join::Bevel)
        .with_end_cap(kurbo::Cap::Square)
        .with_dash(kurbo_se::DashStyle::from_pattern([0.5, 10.0]).with_cap(kurbo::Cap::Square));
    let out = stroke_aligned(&path, &style, 0.25);
    assert!(all_finite(&out));
}

/// A dash that ends where a curve does comes out finite when the curve's
/// last handle is on its end point.
///
/// Such a curve has no speed at its end, and kurbo's offset of a piece of
/// it up to that end is sometimes not a number: one piece in eighty of the
/// cubic here, on the inside of its bend. The dash's outline went out with
/// `NaN` in it, in 0.2.2 as well for other pieces (random run, 2026-12).
#[test]
fn a_dash_ending_on_a_curve_without_end_speed_is_finite() {
    let path = BezPath::from_svg(
        "M103.21892966697075,16.23560542298117 \
         C164.76552001212414,39.53032059998703 92.72937254103527,71.30479941130386 \
         107.07367265733711,89.77422437037654 L125,150 L138.39014508343277,91.68458184689527 \
         L0.5105915448728071,65.27456220750506 \
         C143.8373962228369,68.5633180460719 138.39014508343277,91.68458184689527 \
         138.39014508343277,91.68458184689527",
    )
    .unwrap();
    let base = StrokeStyle::new(60.0)
        .with_miter_angle(1.0)
        .with_start_cap(kurbo::Cap::Round);
    // Every place a dash can end on the last curve.
    for k in 0..200 {
        let style = base.clone().with_dash(
            kurbo_se::DashStyle::from_pattern([100.0, 0.0]).with_offset(0.5 * f64::from(k)),
        );
        let out = stroke_aligned(&path, &style, 1.0);
        assert!(all_finite(&out), "offset {}", 0.5 * f64::from(k));
    }
    // And the solid stroke, on either side.
    for alignment in [
        StrokeAlignment::Center,
        StrokeAlignment::Inside,
        StrokeAlignment::Outside,
    ] {
        let out = stroke_aligned(&path, &base.clone().with_alignment(alignment), 0.25);
        assert!(all_finite(&out), "{alignment:?}");
    }
}

/// A pattern far too short for its path renders solid.
///
/// Nothing bounded the number of dashes before 0.3.0. Each pattern here
/// asks for hundreds of millions of them, and the stroker went on cutting
/// until the memory ran out, in 0.2.2 as well. A stroke that would have
/// more than [`kurbo_se::MAX_DASHES`] is now the solid stroke, to the bit,
/// whatever its dash caps and offset.
#[test]
fn a_pattern_asking_for_too_many_dashes_renders_solid() {
    let mut open = BezPath::new();
    open.move_to((0.0, 0.0));
    open.line_to((600.0, 0.0));
    open.quad_to((700.0, 100.0), (600.0, 300.0));
    let mut two = Rect::new(0.0, 0.0, 300.0, 200.0).to_path(0.1);
    two.extend(Circle::new((500.0, 100.0), 80.0).to_path(0.01));
    for path in [&open, &two] {
        for alignment in [
            StrokeAlignment::Center,
            StrokeAlignment::Inside,
            StrokeAlignment::Outside,
        ] {
            let solid = StrokeStyle::new(8.0).with_alignment(alignment);
            let want = stroke_aligned(path, &solid, 0.25);
            for pattern in [&[1e-6, 1e-6][..], &[0.0, 1e-6], &[1e-6], &[5e-324, 0.0]] {
                for cap in [kurbo::Cap::Butt, kurbo::Cap::Round, kurbo::Cap::Square] {
                    let dash = kurbo_se::DashStyle::from_pattern(pattern.iter().copied())
                        .with_cap(cap)
                        .with_offset(3.7);
                    let out = stroke_aligned(path, &solid.clone().with_dash(dash), 0.25);
                    assert_eq!(out, want, "{alignment:?} {pattern:?} {cap:?}");
                }
            }
        }
    }
}

/// The ceiling is where it says: a little under it a line is cut into all
/// its dashes, a little over it is one solid stroke.
#[test]
fn a_stroke_is_dashed_up_to_the_ceiling() {
    let mut line = BezPath::new();
    line.move_to((0.0, 0.0));
    line.line_to((1000.0, 0.0));
    let pieces = |dashes: usize| {
        let pitch = 1000.0 / dashes as f64;
        let style =
            StrokeStyle::new(2.0).with_dash(kurbo_se::DashStyle::new(0.5 * pitch, 0.5 * pitch));
        stroke_aligned(&line, &style, 0.25)
            .elements()
            .iter()
            .filter(|el| matches!(el, kurbo::PathEl::MoveTo(_)))
            .count()
    };
    let under = kurbo_se::MAX_DASHES / 10 * 9;
    assert!(pieces(under).abs_diff(under) <= 1, "{}", pieces(under));
    assert_eq!(pieces(kurbo_se::MAX_DASHES / 10 * 11), 1);
}

/// Whether an outline paints a point, under the nonzero rule. The outline
/// is flattened first: a winding number counted on curves can miss.
fn paints(out: &BezPath, p: Point) -> bool {
    let mut flat = BezPath::new();
    kurbo::flatten(out.iter(), 1e-3, |el| flat.push(el));
    flat.winding(p) != 0
}

/// The share of a grid over both outlines that only one of them paints.
fn painted_apart(a: &BezPath, b: &BezPath) -> f64 {
    let bbox = a.bounding_box().union(b.bounding_box());
    let (mut flat_a, mut flat_b) = (BezPath::new(), BezPath::new());
    kurbo::flatten(a.iter(), 1e-2, |el| flat_a.push(el));
    kurbo::flatten(b.iter(), 1e-2, |el| flat_b.push(el));
    let n = 90;
    let (mut either, mut one) = (0_u32, 0_u32);
    for iy in 0..n {
        for ix in 0..n {
            let p = Point::new(
                bbox.x0 + (f64::from(ix) + 0.371) / f64::from(n) * bbox.width(),
                bbox.y0 + (f64::from(iy) + 0.371) / f64::from(n) * bbox.height(),
            );
            let (in_a, in_b) = (flat_a.winding(p) != 0, flat_b.winding(p) != 0);
            either += u32::from(in_a || in_b);
            one += u32::from(in_a != in_b);
        }
    }
    f64::from(one) / f64::from(either.max(1))
}

/// The inside stroke of a curve's loop keeps its inner edge.
///
/// The loop of `M20,150 C200,20 0,20 180,150` is 4.6 wide. Its inner edge,
/// the loop drawn in by the stroke's width, crosses itself at the foot of
/// the loop, and is kept from there round. Since 0.13.2 kurbo can give that
/// edge as one cubic, which crosses itself between its own ends, where
/// nothing looked: the edge was dropped whole and the loop came out
/// filled, 1 wide at a tolerance of 0.25. A stroke 0.05 wide did the same
/// under kurbo 0.13.1, in 0.3.0.
#[test]
fn a_loops_inside_stroke_keeps_its_inner_edge() {
    let path = BezPath::from_svg("M20,150 C200,20 0,20 180,150").unwrap();
    for (width, tolerance) in [(1.0, 0.25), (1.0, 0.001), (0.05, 0.25), (0.05, 0.001)] {
        let style = StrokeStyle::new(width).with_alignment(StrokeAlignment::Inside);
        let out = stroke_aligned(&path, &style, tolerance);
        // The middle of the loop, 2.3 from its edge on either side.
        assert!(
            !paints(&out, Point::new(100.0, 57.0)),
            "the loop is filled at width {width}, tolerance {tolerance}"
        );
    }
    // And the band is there: half a width in from the top of the loop.
    let style = StrokeStyle::new(1.0).with_alignment(StrokeAlignment::Inside);
    let out = stroke_aligned(&path, &style, 0.001);
    assert!(paints(&out, Point::new(100.0, 53.0)));
}

/// A closed path in one dash is its solid stroke.
///
/// A dash longer than the path goes all the way round, which is what the
/// last frame of a stroke drawing itself on looks like. In 0.2.2 and 0.3.0
/// it came out wrong for every closed path: the dasher, as `kurbo::dash`
/// does, closed such a dash before its last piece. Outside a rectangle
/// that was no outline at all, inside and centered it filled the
/// rectangle, and a circle had a chord for its last quarter.
#[test]
fn one_dash_all_the_way_round_is_the_solid_stroke() {
    let star = {
        let mut p = BezPath::new();
        for k in 0..10 {
            let a = f64::from(k) * std::f64::consts::PI / 5.0;
            let r = if k % 2 == 0 { 80.0 } else { 40.0 };
            let at = Point::new(100.0 + r * a.sin(), 100.0 - r * a.cos());
            if k == 0 { p.move_to(at) } else { p.line_to(at) }
        }
        p.close_path();
        p
    };
    let shapes = [
        ("circle", Circle::new((100.0, 100.0), 60.0).to_path(0.1)),
        (
            "rectangle",
            Rect::new(40.0, 80.0, 160.0, 140.0).to_path(0.1),
        ),
        (
            "rounded rectangle",
            kurbo::RoundedRect::new(40.0, 80.0, 160.0, 140.0, 12.0).to_path(0.1),
        ),
        ("star", star),
    ];
    for (name, path) in &shapes {
        for alignment in [
            StrokeAlignment::Center,
            StrokeAlignment::Inside,
            StrokeAlignment::Outside,
        ] {
            let solid = StrokeStyle::new(6.0).with_alignment(alignment);
            let want = stroke_aligned(path, &solid, 0.05);
            for cap in [kurbo::Cap::Butt, kurbo::Cap::Round, kurbo::Cap::Square] {
                for (pattern, offset) in [([5000.0, 10.0], 0.0), ([5000.0, 5000.0], 7.3)] {
                    let dash = kurbo_se::DashStyle::from_pattern(pattern)
                        .with_offset(offset)
                        .with_cap(cap);
                    let out = stroke_aligned(path, &solid.clone().with_dash(dash), 0.05);
                    let apart = painted_apart(&out, &want);
                    assert!(
                        apart < 0.002,
                        "{name} {alignment:?} {cap:?} {pattern:?}: {:.1}% painted by one only",
                        100.0 * apart
                    );
                }
            }
        }
    }
}

/// A dash made to the length of the path goes all the way round it, and
/// draws what the solid stroke draws, element for element. The length is a
/// sum, so the dash is a rounding error long or short of the path as often
/// as not, and that decides nothing.
#[test]
fn a_dash_as_long_as_the_path_is_the_solid_stroke() {
    let polygon = BezPath::from_svg("M20.3,31.7 L141.1,18.9 L171.7,96.3 L83.9,151.1 Z").unwrap();
    let circle = Circle::new((100.0, 100.0), 40.0).to_path(1e-3);
    for path in [&polygon, &circle] {
        let len = path.perimeter(1e-10);
        for alignment in [
            StrokeAlignment::Center,
            StrokeAlignment::Inside,
            StrokeAlignment::Outside,
        ] {
            let solid = StrokeStyle::new(90.0).with_alignment(alignment);
            let want = stroke_aligned(path, &solid, 0.05);
            for dash in [len * (1.0 - 1e-13), len, len * (1.0 + 1e-13)] {
                let dashed = solid
                    .clone()
                    .with_dash(kurbo_se::DashStyle::new(dash, 25.0));
                assert_eq!(
                    stroke_aligned(path, &dashed, 0.05),
                    want,
                    "{alignment:?}, dash {dash}"
                );
            }
            // A dash that really is shorter is a dash.
            let short = solid.with_dash(kurbo_se::DashStyle::new(0.9 * len, 25.0));
            assert_ne!(stroke_aligned(path, &short, 0.05), want);
        }
    }
}

/// A dash over an exact cusp has the cap round the tip on the side the
/// solid stroke has it, and not on the other.
///
/// `M50,200 C200,50 0,50 250,200` stops at (112.5, 87.5) and turns back.
/// Which way an offset swings round such a point is not in the curve, and
/// kurbo decides it by rounding: for the whole curve one way, for a piece
/// of it either way, differently in 0.13.1 and 0.13.2. The solid stroke
/// inside has a cap over the tip and the one outside has none. Under
/// 0.13.1 a dash over the cusp had the cap on both sides, and under 0.13.2
/// on the wrong one.
#[test]
fn a_dash_over_a_cusp_caps_the_tip_as_the_solid_stroke_does() {
    let path = BezPath::from_svg("M50,200 C200,50 0,50 250,200").unwrap();
    let tip = Point::new(112.5, 87.5);
    // Past the tip, the way it points: a cap 4 wide reaches these.
    let beyond: Vec<Point> = [1.0, 2.0, 3.0]
        .iter()
        .map(|r| tip - *r * kurbo::Vec2::new(1.0, 3.0).normalize())
        .collect();
    for (alignment, capped) in [
        (StrokeAlignment::Inside, true),
        (StrokeAlignment::Outside, false),
    ] {
        let solid = StrokeStyle::new(4.0).with_alignment(alignment);
        let whole = stroke_aligned(&path, &solid, 0.05);
        for p in &beyond {
            assert_eq!(paints(&whole, *p), capped, "solid {alignment:?} at {p:?}");
        }
        // Wherever the pattern lies, the dashes paint past the tip only
        // where the solid stroke does, and somewhere a dash is over it.
        let mut covered = 0;
        for k in 0..48 {
            let offset = 0.25 * f64::from(k);
            let dash = kurbo_se::DashStyle::from_pattern([7.0, 0.0, 3.0, 2.0]).with_offset(offset);
            let out = stroke_aligned(&path, &solid.clone().with_dash(dash), 0.05);
            let painted = beyond.iter().filter(|p| paints(&out, **p)).count();
            assert!(
                capped || painted == 0,
                "{alignment:?}, offset {offset}: a dash paints past the tip"
            );
            covered += usize::from(painted == beyond.len());
        }
        assert_eq!(
            capped,
            covered > 0,
            "{alignment:?}: {covered} offsets with the cap"
        );
    }
}
