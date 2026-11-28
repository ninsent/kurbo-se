// Copyright 2026 the kurbo-se Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Dashing: pattern sanitization, per-subpath orchestration of
//! `kurbo::dash`, cap bookkeeping, and dot synthesis for zero-length
//! dashes.
//!
//! The ordering is load-bearing. The caller resolves the side from the
//! undashed subpath. Dashes are cut from the original centerline, so their
//! lengths never distort with alignment. Each dash is then expanded on its
//! own. Interior dash edges wear the dash cap, while the true endpoints of
//! an open subpath keep the style's start and end caps. Closed contours use
//! kurbo's default seam-merge, so a dash spanning the seam stays one piece
//! and animating the offset never pops.
//!
//! Nor does a dash pop at corners. Stroked as a run of its own, as kurbo and
//! SVG stroke dashes, a dash draws a corner's join whole as soon as it
//! reaches past the vertex and not at all while it stops short of it, and
//! its cap turns to the new direction at once. Here a dash is a window onto
//! the solid stroke instead. Each corner has a window along the path (see
//! [`SourceSegs::new`]). A dash edge in one is a straight cut across the
//! band, from its inner edge to its outer edge. The cut stays square to the
//! path until its inner end reaches the corner's pivot, where the band's
//! inner edges meet. It then turns about the pivot, eased, until it is
//! square to the path after the corner, its outer end going round the join,
//! and moves on. So the dash is always exactly a stretch of the solid
//! stroke, and nothing about it jumps. Where the band's inner edge is the
//! path itself, the pivot is the vertex: the cut's end on the path waits
//! there while the cut turns, and then catches up. [`plan_run`] rebuilds such a dash's run from
//! the source to cover the corner's window. [`Band::run_dash`] cuts it back
//! to the edge. Dashes with both edges outside every window are expanded
//! as they are.
//!
//! Caps go with it. A square cap is the band's own extension, so a square
//! edge near a corner pivots from half a width past the edge, butt. A round
//! cap is the usual half circle, turned with the cut and set where the
//! band's middle crosses it. The same holds for one-sided bands, whose edge
//! on the path stays on the path.

use alloc::vec::Vec;

use kurbo::{
    BezPath, Cap, ParamCurve, ParamCurveArclen, ParamCurveDeriv, ParamCurveNearest as _, PathEl,
    PathSeg, Point, Shape as _, Vec2,
};

use crate::clip::{ClipSource, ClipWork};
use crate::expand::{Band, BandParams, Pivot};
use crate::math;
use crate::style::DashStyle;

/// How a dash band is masked by the fill (see [`crate::clip`]).
#[derive(Copy, Clone)]
pub(crate) struct DashClip<'a> {
    pub source: &'a ClipSource,
    /// `true` for inside alignment (keep the part in the fill), `false` for
    /// outside (keep the part outside it).
    pub keep_inside: bool,
    pub accuracy: f64,
}

/// Working storage for dashing. `AlignedStrokeCtx` keeps it, so every dash
/// of every stroke reuses the same buffers: the dash being collected, its
/// band before masking, and the mask's own storage.
#[derive(Default, Debug)]
pub(crate) struct DashWork {
    group: Vec<PathEl>,
    /// The run a dash going round a corner expands, rebuilt from the
    /// source to cover the corner's window, with its working storage.
    run: Vec<PathEl>,
    plan: Plan,
    band: BezPath,
    clip: ClipWork,
}

/// Where a piece sits in its subpath's dash pattern.
///
/// An unsplit subpath uses `Phase::default()`. A piece split at
/// self-intersections copies the fields of its
/// [`SplitArc`](crate::split::SplitArc).
#[derive(Copy, Clone, Default)]
pub(crate) struct Phase {
    /// Arc length where the piece starts in the original subpath. It keeps
    /// the pattern continuous across pieces.
    pub s0: f64,
    /// Index of the piece's first element after the start point of its
    /// closed subpath, where the pattern restarts. See
    /// [`SplitArc::seam`](crate::split::SplitArc::seam).
    pub seam: Option<usize>,
    /// Whether another piece picks up the pattern where this one ends. See
    /// [`SplitArc::shares_end`](crate::split::SplitArc::shares_end).
    pub shares_end: bool,
}

/// Arc-length accuracy, matching kurbo's internal `DASH_ACCURACY`.
const DASH_ACCURACY: f64 = 1e-6;

/// A validated dash configuration.
///
/// kurbo's raw `dash()` panics on an empty pattern and can loop forever on
/// patterns with negative sums. Anything unusable maps to `None`, which
/// renders solid, per the crate's documented contract.
pub(crate) struct SanitizedDash<'a> {
    pub pattern: &'a [f64],
    pub offset: f64,
    pub cap: Cap,
    /// Whether the pattern has zero-length "on" entries, which become dots.
    pub has_zero_dashes: bool,
}

pub(crate) fn sanitize(dash: &DashStyle) -> Option<SanitizedDash<'_>> {
    let pattern = dash.pattern.as_slice();
    if pattern.is_empty() {
        return None;
    }
    let mut sum = 0.0;
    for &d in pattern {
        if !d.is_finite() || d < 0.0 {
            return None;
        }
        sum += d;
    }
    if sum <= 0.0 || !sum.is_finite() {
        return None;
    }
    let offset = if dash.offset.is_finite() {
        dash.offset
    } else {
        debug_assert!(false, "dash offset must be finite, got {}", dash.offset);
        0.0
    };
    // "On" entries sit at even indices. With an odd-length pattern the
    // repetition flips parity, so every entry takes both roles.
    let has_zero_dashes = pattern
        .iter()
        .enumerate()
        .any(|(i, &d)| d == 0.0 && (pattern.len() % 2 == 1 || i % 2 == 0));
    Some(SanitizedDash {
        pattern,
        offset,
        cap: dash.cap,
        has_zero_dashes,
    })
}

/// Dash one subpath, or one split piece, and expand every dash with the
/// given band parameters.
///
/// `params.start_cap` and `end_cap` are the style's end caps. They apply
/// only to the leading or trailing edge of the dashes that touch
/// `true_start` and `true_end`, the original subpath's endpoints. Those are
/// `None` when this piece has no true endpoint, as for an arc cut at a
/// crossing. Every other dash edge gets `dash.cap`.
///
/// `phase` places a split piece in its original subpath's pattern.
#[allow(clippy::too_many_arguments)]
pub(crate) fn expand_dashed_subpath(
    subpath: &[PathEl],
    closed: bool,
    dash: &SanitizedDash<'_>,
    params: BandParams<'_>,
    phase: Phase,
    true_start: Option<Point>,
    true_end: Option<Point>,
    clip: Option<DashClip<'_>>,
    work: &mut DashWork,
    left: &mut BezPath,
    right: &mut BezPath,
    scratch: &mut BezPath,
    out: &mut BezPath,
) {
    let DashWork {
        group,
        run,
        plan,
        band: band_buf,
        clip: clip_work,
    } = work;
    // kurbo reads the offset like SVG's `stroke-dashoffset`: at arc length
    // `s` the pattern is at `offset + s`. So a piece that starts `s0` into
    // the original subpath starts `offset + s0` into the pattern.
    let offset = dash.offset + phase.s0;

    // kurbo restarts the pattern at the start point of a closed subpath. A
    // piece that runs through that point is dashed in two parts: the part
    // before it continues from `s0`, the part after starts again at arc
    // length 0. The dash that crosses the point is joined back into one
    // further down, as kurbo's seam-merge does.
    let (before, after) = match phase.seam {
        Some(k) if k >= 2 && k < subpath.len() => {
            let seam_pt = subpath[k - 1].end_point().unwrap_or(Point::ORIGIN);
            let mut after = Vec::with_capacity(subpath.len() - k + 1);
            after.push(PathEl::MoveTo(seam_pt));
            after.extend_from_slice(&subpath[k..]);
            (&subpath[..k], Some((after, seam_pt)))
        }
        _ => (subpath, None),
    };

    // Zero-length dashes become dots, synthesized separately: the dash
    // stream represents them as degenerate pairs with no tangent.
    // Arc-length cutting noise can fatten an exact-zero dash into a sliver
    // around 1e-9 long, whose caps would render a duplicate dot. So when
    // the pattern contains zeros, negligibly short dash groups are dropped
    // in favour of the synthesized dot at that position.
    let mut tiny_group_threshold = 0.0;
    if dash.has_zero_dashes && dash.cap != Cap::Butt {
        let length = |els: &[PathEl]| -> f64 {
            kurbo::segments(non_degenerate(els))
                .map(|seg| math::arclen(&seg, DASH_ACCURACY))
                .sum()
        };
        let before_len = length(before);
        let after_len = after.as_ref().map_or(0.0, |(els, _)| length(els));
        // A dot exactly at the end of a part belongs to whatever starts
        // there: the start of an unsplit closed contour, the part after the
        // start point, or the next piece at a crossing. Only the true end of
        // an open path draws one.
        let dots = |buf: &mut BezPath| {
            let before_shares_end = closed || after.is_some() || phase.shares_end;
            // Only an unsplit closed contour turns from its last segment
            // into its first.
            let wrap = closed && after.is_none();
            synthesize_dots(
                before,
                before_shares_end,
                wrap,
                dash,
                &params,
                offset,
                before_len,
                buf,
            );
            if let Some((els, _)) = &after {
                synthesize_dots(
                    els,
                    phase.shares_end,
                    false,
                    dash,
                    &params,
                    dash.offset,
                    after_len,
                    buf,
                );
            }
        };
        match clip {
            Some(c) => {
                band_buf.truncate(0);
                dots(band_buf);
                crate::clip::clip_band(
                    band_buf,
                    c.source,
                    c.keep_inside,
                    c.accuracy,
                    clip_work,
                    out,
                );
                band_buf.truncate(0);
            }
            None => dots(out),
        }
        tiny_group_threshold = 1e-6 * (before_len + after_len).max(1.0);
    }

    // The pipeline's resolution along this subpath. A dash shorter than
    // this is rounding noise: when the phase lands a hair past a pattern
    // boundary at a segment end, kurbo starts a dash about 1e-14 long, and
    // its caps would draw a stray dot. Also, kurbo ends a dash on a line by
    // evaluating the segment at `t = 1`, which can land an ulp short of the
    // subpath's end point. A dash edge this close to a true endpoint counts
    // as that endpoint and keeps its cap.
    let noise = crate::normalize::RESOLUTION * crate::normalize::extent(subpath);
    let is_true_end = |pt: Option<Point>, end: Option<Point>| match (pt, end) {
        (Some(pt), Some(end)) => (pt - end).hypot() <= noise,
        _ => false,
    };
    // The source segments and their corners' windows, set up when the
    // first dash needs them. A centered band with round joins and round dash
    // caps needs none: the cap and the join together always cover the disc
    // about the vertex, so its dashes go round corners continuously and
    // without gaps as they are.
    let mut source: Option<SourceSegs> = None;
    let pivots_needed = !(params.d_left == params.d_right
        && params.join == kurbo::Join::Round
        && dash.cap == Cap::Round);

    // Stream the dashed elements, grouping per dash; each dash starts with
    // a MoveTo. kurbo may emit the zero-length dash last, out of its
    // seam-merge stash, so caps are assigned geometrically rather than by
    // position in the stream.
    let mut flush = |group: &mut Vec<PathEl>| {
        drop_unplaced(group);
        if group.is_empty() {
            return;
        }
        let len = group_len(group);
        if len <= noise || (tiny_group_threshold > 0.0 && len < tiny_group_threshold) {
            group.clear();
            return;
        }
        let ring = matches!(group.last(), Some(PathEl::ClosePath));
        if !ring {
            trim_ends(group, noise);
        }
        let mut p = params;
        if ring {
            // Gap-free closed contour: expand as a ring, no caps involved.
        } else if closed {
            p.start_cap = dash.cap;
            p.end_cap = dash.cap;
        } else {
            let leading = match group.first() {
                Some(PathEl::MoveTo(pt)) => Some(*pt),
                _ => None,
            };
            let trailing = group.last().and_then(|el| el.end_point());
            p.start_cap = if is_true_end(leading, true_start) {
                params.start_cap
            } else {
                dash.cap
            };
            p.end_cap = if is_true_end(trailing, true_end) {
                params.end_cap
            } else {
                dash.cap
            };
        }
        // A dash edge in a corner's window pivots through the corner: the
        // dash expands as a run over the whole window, cut back to the edge
        // (see the module docs).
        let mut pivots = [None, None];
        let els: &[PathEl] = if ring || !pivots_needed {
            group
        } else {
            let src = source.get_or_insert_with(|| SourceSegs::new(subpath, closed, &p, noise));
            let caps = [p.start_cap, p.end_cap];
            match plan_run(group, src, noise, caps, 0.5 * p.width(), run, plan) {
                Some(found) => {
                    // A square cap on a pivoting edge is the run's own
                    // extension past the edge (see `plan_run`).
                    if found[0].is_some() && p.start_cap == Cap::Square {
                        p.start_cap = Cap::Butt;
                    }
                    if found[1].is_some() && p.end_cap == Cap::Square {
                        p.end_cap = Cap::Butt;
                    }
                    pivots = found;
                    run
                }
                None => group,
            }
        };
        let expand = |band: &mut Band<'_>| {
            if ring {
                band.run(els.iter().copied());
            } else {
                band.run_dash(els, pivots);
            }
        };
        match clip {
            // Expand into a scratch buffer so the mask sees one dash at a
            // time, then intersect it with the fill, or subtract it.
            Some(c) => {
                band_buf.truncate(0);
                expand(&mut Band::new(p, left, right, scratch, band_buf));
                crate::clip::clip_band(
                    band_buf,
                    c.source,
                    c.keep_inside,
                    c.accuracy,
                    clip_work,
                    out,
                );
                band_buf.truncate(0);
            }
            None => expand(&mut Band::new(p, left, right, scratch, out)),
        }
        group.clear();
    };

    group.clear();
    let Some((after, seam_pt)) = after else {
        for el in kurbo::dash(non_degenerate(subpath), offset, dash.pattern) {
            if matches!(el, PathEl::MoveTo(_)) {
                flush(group);
            }
            group.push(el);
        }
        flush(group);
        return;
    };

    // Only pieces of closed self-intersecting subpaths get here, so
    // collecting the dashes of both parts first costs little.
    let mut before_dashes = dash_groups(before, offset, dash.pattern);
    let mut after_dashes = dash_groups(&after, dash.offset, dash.pattern);
    // The dash running into the start point can end an ulp off it, as
    // above, so it is matched within `noise`. The dash running out of it
    // starts exactly there, with that point as its `MoveTo`.
    let into = before_dashes.iter().position(|g| {
        g.last()
            .and_then(|el| el.end_point())
            .is_some_and(|p| (p - seam_pt).hypot() <= noise)
    });
    // kurbo joins the dash running into the start point only to the dash it
    // stashed there. That dash exists only when the pattern is on at the
    // start, and on an open run kurbo emits it last. Another dash can also
    // start there, when the offset sits exactly on the end of a gap or
    // after a gap of length zero. kurbo keeps that one separate.
    let out_of = starts_on(dash)
        .then(|| {
            after_dashes
                .iter()
                .rposition(|g| g.first() == Some(&PathEl::MoveTo(seam_pt)))
        })
        .flatten();
    if let (Some(i), Some(j)) = (into, out_of) {
        let continued = after_dashes.remove(j);
        before_dashes[i].extend(continued.into_iter().skip(1));
    }
    for mut g in before_dashes.into_iter().chain(after_dashes) {
        flush(&mut g);
    }
}

/// Drop a first or last piece of `group` that covers no more than `noise`.
///
/// kurbo can start or end a dash a hair off a vertex, with a sliver of the
/// segment on the far side of it, an ulp or so long. The sliver's direction
/// is rounding noise, and where the dash does not pivot, as with round caps
/// on round joins, the band would cap the dash across it. Without the
/// sliver the dash starts or ends on the vertex itself, as it does a hair
/// further along.
fn trim_ends(group: &mut Vec<PathEl>, noise: f64) {
    let poly = |seg: &kurbo::PathSeg| -> f64 {
        let pts: [Point; 4] = match *seg {
            kurbo::PathSeg::Line(l) => [l.p0, l.p1, l.p1, l.p1],
            kurbo::PathSeg::Quad(q) => [q.p0, q.p1, q.p2, q.p2],
            kurbo::PathSeg::Cubic(c) => [c.p0, c.p1, c.p2, c.p3],
        };
        pts.windows(2).map(|w| (w[1] - w[0]).hypot()).sum()
    };
    let (first_ix, first) = {
        let mut segs = crate::expand::drawn_segments(group);
        let (Some(first), Some(_)) = (segs.next(), segs.next()) else {
            return;
        };
        first
    };
    let Some((last_ix, last)) = crate::expand::drawn_segments(group).last() else {
        return;
    };
    // The end first, so the start's indices still hold. Two pieces both
    // this short make a dash short enough to have been dropped already.
    if poly(&last) <= noise {
        group.truncate(last_ix);
    }
    if poly(&first) <= noise {
        group.drain(1..=first_ix);
        group[0] = PathEl::MoveTo(first.end());
    }
}

/// A corner's window: how far either side of the vertex, along the path, a
/// dash edge pivots through the corner. See [`Pivot`].
#[derive(Copy, Clone, Debug)]
struct Window {
    /// Where the pivot is, from the vertex: the inner corner, or the vertex
    /// itself where the band's inner edge is the path.
    a: f64,
    /// How far the window reaches before and after the vertex.
    before: f64,
    after: f64,
    /// How long the cut's end on the path stops at the vertex, where `a`
    /// is 0.
    dwell: f64,
}

/// The segments of the piece being dashed, as `kurbo::dash` walks them,
/// with their corners' windows.
struct SourceSegs {
    segs: Vec<PathSeg>,
    /// Indices into `segs`, ordered by the `x` of their start points.
    by_x: Vec<usize>,
    /// Arc lengths, measured when first needed; `NaN` until then.
    lens: Vec<f64>,
    /// The window of the corner where each segment starts.
    windows: Vec<Option<Window>>,
    /// Whether any corner has a window.
    any: bool,
    /// Whether the piece is a whole closed contour, whose first segment
    /// follows its last.
    wrap: bool,
    /// The segment the last dash ended on. Dashes come in order along the
    /// path, so the next one is looked for from there.
    hint: usize,
}

impl SourceSegs {
    /// The segments of `subpath` and their corners' windows for a band
    /// with `params`. Corners the band treats as straight, by
    /// `join_thresh`, and exact reversals, which turn neither way, have no
    /// window, nor does one whose window would be shorter than `eps`.
    ///
    /// For a turn of `θ` with the band's inner edge `d_i` off the path, the
    /// cut turns about the inner corner, where the inner edges meet,
    /// `a = d_i·tan(θ/2)` along the path either side of the vertex. The run
    /// reaches a little further, until the cut square to the path has the
    /// band's inner strip corner at the vertex behind it. Where the inner
    /// edge is the path itself, the cut's end on the path stops at the
    /// vertex for `d_o·tan(θ/2)`, with `d_o` the outer edge's distance,
    /// while the cut turns, and then catches up over twice that.
    ///
    /// A corner whose inner edges meet more than one and a half widths from
    /// the vertex has no window: every dash near it would be a long sliver
    /// fanning from there. The stop at the vertex is that long at most.
    ///
    /// The two windows at a segment's ends share it in proportion to what
    /// they want, so they never overlap. Short of room, a window reaches
    /// less far past its pivot, and one without room for the pivot itself
    /// is dropped. A stop at the vertex gets shorter with its catching up.
    fn new(subpath: &[PathEl], wrap: bool, params: &BandParams<'_>, eps: f64) -> Self {
        let segs: Vec<PathSeg> = kurbo::segments(non_degenerate(subpath)).collect();
        let n = segs.len();
        let mut by_x: Vec<usize> = (0..n).collect();
        by_x.sort_by(|&i, &j| segs[i].start().x.total_cmp(&segs[j].start().x));
        let mut src = SourceSegs {
            segs,
            by_x,
            lens: alloc::vec![f64::NAN; n],
            windows: alloc::vec![None; n],
            any: false,
            wrap,
            hint: 0,
        };
        // What each corner's window would take before and after its vertex.
        let mut want: Vec<Option<Window>> = alloc::vec![None; n];
        for (j, want) in want.iter_mut().enumerate() {
            let i = match j {
                0 if wrap && n > 1 => n - 1,
                0 => continue,
                _ => j - 1,
            };
            let t_in = crate::expand::tangents(&src.segs[i]).1;
            let t_out = crate::expand::tangents(&src.segs[j]).0;
            let cross = t_in.cross(t_out);
            let dot = t_in.dot(t_out);
            let hypot = math::hypot(cross, dot);
            if cross == 0.0 || (dot > 0.0 && cross.abs() < hypot * params.join_thresh) {
                continue;
            }
            // A positive cross turns towards the right side, so the left
            // side is on the outside of the turn.
            let (d_in, d_out) = if cross > 0.0 {
                (params.d_right, params.d_left)
            } else {
                (params.d_left, params.d_right)
            };
            let tan_half = math::tan(0.5 * math::abs(math::atan2(cross, dot)));
            // At a needle-sharp corner the inner edges meet far back from
            // the vertex, and every dash near it would be a long sliver
            // fanning from there. A corner whose inner edges meet more than
            // one and a half widths from the vertex keeps the plain run.
            // Where the inner edge is the path, the stop at the vertex is
            // as long at most.
            let most = 1.5 * params.width();
            if d_in * tan_half > most {
                continue;
            }
            *want = Some(if d_in > 0.0 {
                // The run reaches past the pivot until the band's inner
                // strip corner at the vertex, `d_in·sin θ` along the
                // other segment, is behind the cut square to the path.
                let a = d_in * tan_half;
                let sin = math::abs(cross) / hypot;
                let reach = a + (0.5 * a).max(d_in * sin - a);
                Window {
                    a,
                    before: reach,
                    after: reach,
                    dwell: 0.0,
                }
            } else {
                // The cut turns about the vertex while its end on the path
                // stops there, and catches up over twice as long again.
                // The run starts a little before the vertex, square, so
                // that it holds the join.
                let dwell = (d_out * tan_half).min(most);
                Window {
                    a: 0.0,
                    before: 0.5 * dwell,
                    after: 3.0 * dwell,
                    dwell,
                }
            });
        }
        // How much of segment `j` the window of the corner at its start
        // (`at_start`) or at its end may take: all it wants if both fit,
        // else a share in proportion to what each wants.
        let share = |src: &mut SourceSegs, j: usize, at_start: bool| -> f64 {
            let len = src.len(j);
            let next = if j + 1 < n {
                Some(j + 1)
            } else if wrap {
                Some(0)
            } else {
                None
            };
            let after = want[j].map_or(0.0, |w| w.after);
            let before = next.and_then(|k| want[k]).map_or(0.0, |w| w.before);
            let (mine, other) = if at_start {
                (after, before)
            } else {
                (before, after)
            };
            if !(mine + other).is_finite() {
                return if mine.is_finite() {
                    0.0
                } else {
                    len - other.min(len)
                };
            }
            if mine + other <= len {
                mine
            } else {
                len * mine / (mine + other)
            }
        };
        for (j, w) in want.iter().enumerate() {
            let Some(w) = *w else {
                continue;
            };
            let i = if j == 0 { n - 1 } else { j - 1 };
            let room_in = share(&mut src, i, false);
            let room_out = share(&mut src, j, true);
            let window = if w.a > 0.0 {
                // Short of room, the run's reach past the pivot gives way.
                // A corner without room for the pivot itself keeps the
                // plain run, as a needle-sharp one does.
                let room = room_in.min(room_out);
                let reach = w.after.min(room);
                if reach < w.a {
                    continue;
                }
                let a = w.a;
                Window {
                    a,
                    before: reach,
                    after: reach,
                    dwell: 0.0,
                }
            } else {
                let scale = (room_out / w.after).min(1.0);
                Window {
                    a: 0.0,
                    before: w.before.min(room_in),
                    after: w.after * scale,
                    dwell: w.dwell * scale,
                }
            };
            if !window.after.is_finite()
                || window.after <= eps
                || (window.a <= eps && window.dwell <= eps)
            {
                continue;
            }
            src.windows[j] = Some(window);
            src.any = true;
        }
        src
    }

    fn len(&mut self, j: usize) -> f64 {
        if self.lens[j].is_nan() {
            self.lens[j] = math::arclen(&self.segs[j], DASH_ACCURACY);
        }
        self.lens[j]
    }

    /// The segment that starts within `eps` of `pt`. Where several do, as
    /// at a point the path passes twice, the one heading along `tan`.
    fn starting_at(&self, pt: Point, tan: Vec2, eps: f64) -> Option<usize> {
        let from = self
            .by_x
            .partition_point(|&i| self.segs[i].start().x < pt.x - eps);
        let mut best: Option<(usize, f64)> = None;
        for &i in &self.by_x[from..] {
            let seg = &self.segs[i];
            let start = seg.start();
            if start.x > pt.x + eps {
                break;
            }
            if (start - pt).hypot() > eps {
                continue;
            }
            let t = crate::expand::tangents(seg).0;
            let along = t.dot(tan) / (t.hypot() * tan.hypot()).max(f64::MIN_POSITIVE);
            if best.is_none_or(|(_, b)| along > b) {
                best = Some((i, along));
            }
        }
        best.map(|(i, _)| i)
    }

    /// The segment that `piece`, a piece of a single segment, lies on, and
    /// how far into that segment it starts. The search starts where the
    /// last dash ended.
    fn containing(&mut self, piece: &PathSeg, eps: f64) -> Option<(usize, f64)> {
        let n = self.segs.len();
        let (p, q) = (piece.start(), piece.end());
        for k in 0..n {
            let j = (self.hint + k) % n;
            let seg = self.segs[j];
            let bounds = seg.bounding_box().inflate(2.0 * eps, 2.0 * eps);
            if !bounds.contains(p) || !bounds.contains(q) {
                continue;
            }
            let at_p = seg.nearest(p, 1e-9);
            if at_p.distance_sq > eps * eps || seg.nearest(q, 1e-9).distance_sq > eps * eps {
                continue;
            }
            let along = if at_p.t <= 0.0 {
                0.0
            } else {
                math::arclen(&seg.subsegment(0.0..at_p.t), DASH_ACCURACY)
            };
            return Some((j, along));
        }
        None
    }

    /// The point `along` into segment `j`, and its parameter there.
    fn param(&mut self, j: usize, along: f64) -> f64 {
        if along <= 0.0 {
            0.0
        } else if along >= self.len(j) {
            1.0
        } else {
            self.segs[j].inv_arclen(along, DASH_ACCURACY)
        }
    }
}

/// Working storage for [`plan_run`]: the run's cut positions and where
/// each of its drawing elements starts, as an unrolled segment index and a
/// distance into that segment.
#[derive(Default, Debug)]
pub(crate) struct Plan {
    cuts: Vec<(isize, f64)>,
    starts: Vec<(isize, f64)>,
}

/// Where a dash edge lies in a corner's window: the unrolled index of the
/// segment starting at the corner, the edge's distance past the vertex, and
/// the window.
type InWindow = (isize, f64, Window);

/// Rebuild `group` into `run` if one of its edges lies in a corner's
/// window, and return the edges' pivots. `None` leaves the dash as it is.
///
/// The run follows the source from the start of the start edge's window,
/// or from the start edge, to the end of the end edge's window, or to the
/// end edge. It is cut at both ends of each window and at `±a`, which the
/// band needs to straighten the inner side and find its way along it.
#[allow(clippy::too_many_arguments)]
fn plan_run(
    group: &[PathEl],
    src: &mut SourceSegs,
    eps: f64,
    caps: [Cap; 2],
    half: f64,
    run: &mut Vec<PathEl>,
    plan: &mut Plan,
) -> Option<[Option<Pivot>; 2]> {
    if !src.any {
        return None;
    }
    let n = src.segs.len();
    let mut pieces = crate::expand::drawn_segments(group).map(|(_, seg)| seg);
    let first = pieces.next()?;
    let (mut count, mut second, mut last) = (1usize, None, first);
    for seg in pieces {
        second.get_or_insert(seg);
        last = seg;
        count += 1;
    }
    // The segment the first piece lies on, and how far into it the dash
    // starts. A dash with several pieces has its first one end at a vertex,
    // where the second starts a segment of its own.
    let (j0, start) = match second {
        Some(next) => {
            let j1 = src.starting_at(next.start(), crate::expand::tangents(&next).0, eps)?;
            let j0 = match j1 {
                0 if src.wrap => n - 1,
                0 => return None,
                _ => j1 - 1,
            };
            let len = src.len(j0);
            (j0, len - math::arclen(&first, DASH_ACCURACY))
        }
        None => src.containing(&first, eps)?,
    };
    let k_last = count as isize - 1;
    let seg_of = |k: isize| (j0 as isize + k).rem_euclid(n as isize) as usize;
    src.hint = seg_of(k_last);
    let window_at = |src: &SourceSegs, kc: isize| {
        let j = j0 as isize + kc;
        if !src.wrap && (j <= 0 || j >= n as isize) {
            None
        } else {
            src.windows[seg_of(kc)]
        }
    };
    let end = if count >= 2 {
        math::arclen(&last, DASH_ACCURACY)
    } else {
        start + math::arclen(&first, DASH_ACCURACY)
    };
    // Arc length along the path from the start of the first piece's
    // segment, to `along` into unrolled segment `k`.
    let abs_at = |src: &mut SourceSegs, k: isize, along: f64| -> f64 {
        let mut s = along;
        for i in 0..k {
            s += src.len(seg_of(i));
        }
        for i in k..0 {
            s -= src.len(seg_of(i));
        }
        s
    };
    // The unrolled segment and distance into it at arc length `s`, looked
    // for from segment `k`; `None` off either end of an open piece.
    let locate = |src: &mut SourceSegs, mut k: isize, s: f64| -> Option<(isize, f64)> {
        let mut along = s - abs_at(src, k, 0.0);
        loop {
            let j = j0 as isize + k;
            if !src.wrap && (j < 0 || j >= n as isize) {
                return None;
            }
            let len = src.len(seg_of(k));
            if along < 0.0 {
                k -= 1;
                if !src.wrap && j0 as isize + k < 0 {
                    return None;
                }
                along += src.len(seg_of(k));
            } else if along > len {
                along -= len;
                k += 1;
            } else {
                return Some((k, along));
            }
        }
    };
    // The window, if any, that the stretch from `lo` to `hi` meets, among
    // the corners from the start of segment `k_lo` to the end of segment
    // `k_hi`. Where two windows meet it, the one holding `at` wins.
    let meets = |src: &mut SourceSegs, lo: f64, hi: f64, at: f64, k_lo: isize, k_hi: isize| {
        let mut found = None;
        for kc in k_lo..=k_hi + 1 {
            let Some(w) = window_at(src, kc) else {
                continue;
            };
            let v = abs_at(src, kc, 0.0);
            if v - w.before <= hi && lo <= v + w.after {
                if v - w.before <= at && at <= v + w.after {
                    return Some((kc, v, w));
                }
                found.get_or_insert((kc, v, w));
            }
        }
        found
    };
    // An edge pivots when what it covers meets a corner's window: the edge
    // itself, and for a square cap the half width the cap reaches past it.
    // A square cap is the band's own extension, so its edge pivots from
    // there, butt: on a straight segment that is the usual square cap
    // exactly. A round cap sits on the edge's own cut (see
    // `Band::run_dash`). Where the reach would run off the end of an open
    // piece, the edge keeps its usual cap. The run covers the window and
    // all the edge covers.
    let reach = |cap: Cap| if cap == Cap::Square { half } else { 0.0 };
    let (s0, s1) = (start, abs_at(src, k_last, end));
    let (r0, r1) = (reach(caps[0]), reach(caps[1]));
    let start_in = locate(src, 0, s0 - r0)
        .and_then(|(k_lo, _)| meets(src, s0 - r0, s0, s0 - r0, k_lo, 0))
        .map(|(kc, v, w)| ((kc, s0 - r0 - v, w), (s0 - r0).min(v - w.before)));
    let end_in = locate(src, k_last, s1 + r1)
        .and_then(|(k_hi, _)| meets(src, s1, s1 + r1, s1 + r1, k_last, k_hi))
        .map(|(kc, v, w)| ((kc, s1 + r1 - v, w), (s1 + r1).max(v + w.after)));
    if start_in.is_none() && end_in.is_none() {
        return None;
    }

    // Cut positions, as an unrolled segment index and a distance into it.
    // A position at either end of a segment is the vertex at its start.
    let norm = |src: &mut SourceSegs, k: isize, along: f64| -> (isize, f64) {
        let len = src.len(seg_of(k));
        if along >= len - eps {
            (k + 1, 0.0)
        } else if along <= eps {
            (k, 0.0)
        } else {
            (k, along)
        }
    };
    let window_cuts = |src: &mut SourceSegs, (kc, _, w): InWindow| -> [(isize, f64); 4] {
        let len = src.len(seg_of(kc - 1));
        [
            norm(src, kc - 1, len - w.before),
            norm(src, kc - 1, len - w.a),
            norm(src, kc, w.a),
            norm(src, kc, w.after),
        ]
    };
    let start_cuts = start_in.map(|(w, _)| window_cuts(src, w));
    let end_cuts = end_in.map(|(w, _)| window_cuts(src, w));
    let from = locate(src, 0, start_in.map_or(s0, |(_, at)| at))?;
    let from = norm(src, from.0, from.1);
    let to = locate(src, k_last, end_in.map_or(s1, |(_, at)| at))?;
    let to = norm(src, to.0, to.1);
    let (start_in, end_in) = (start_in.map(|(w, _)| w), end_in.map(|(w, _)| w));
    let Plan { cuts, starts } = plan;
    cuts.clear();
    cuts.extend(
        start_cuts
            .into_iter()
            .chain(end_cuts)
            .flatten()
            .filter(|c| c.1 > 0.0),
    );
    cuts.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));

    // The run, and where each of its drawing elements starts.
    run.clear();
    starts.clear();
    let j_from = seg_of(from.0);
    let t_from = src.param(j_from, from.1);
    run.push(PathEl::MoveTo(src.segs[j_from].eval(t_from)));
    for k in from.0..=to.0 {
        let j = seg_of(k);
        let len = src.len(j);
        let lo = if k == from.0 { from.1 } else { 0.0 };
        let hi = if k == to.0 { to.1 } else { len };
        let mut at = lo;
        let inner = cuts
            .iter()
            .filter(|c| c.0 == k && c.1 > lo + eps && c.1 < hi - eps);
        for next in inner.map(|c| c.1).chain([hi]) {
            if next - at > eps {
                let (t0, t1) = (src.param(j, at), src.param(j, next));
                run.push(crate::expand::seg_el(&src.segs[j].subsegment(t0..t1)));
                starts.push((k, at));
                at = next;
            }
        }
    }
    let mark = |pos: (isize, f64)| -> Option<usize> {
        if pos.0 == to.0 && (pos.1 - to.1).abs() <= eps {
            return Some(usize::MAX);
        }
        starts
            .iter()
            .position(|s| s.0 == pos.0 && (s.1 - pos.1).abs() <= eps)
    };
    let mut pivot =
        |inw: Option<InWindow>, cuts: Option<[(isize, f64); 4]>| -> Option<Option<Pivot>> {
            let (Some((kc, x, w)), Some(cuts)) = (inw, cuts) else {
                return Some(None);
            };
            let marks = [
                mark(cuts[0])?,
                mark(cuts[1])?,
                mark(cuts[2])?,
                mark(cuts[3])?,
            ];
            let (i, j) = (seg_of(kc - 1), seg_of(kc));
            let t_in = crate::expand::tangents(&src.segs[i]).1;
            let t_out = crate::expand::tangents(&src.segs[j]).0;
            let len = src.len(i);
            let t_ws = src.param(i, len - w.before);
            let t_we = src.param(j, w.after);
            let t_start = seg_tangent(&src.segs[i], t_ws);
            let t_end = seg_tangent(&src.segs[j], t_we);
            let angle = |a: Vec2, b: Vec2| math::atan2(a.cross(b), a.dot(b));
            // The run's drawing element `k` is `run[k + 1]`, from where
            // `run[k]` ends.
            let mut path = [None; 4];
            let pieces = (marks[0]..marks[3].min(run.len() - 1)).map(|k| {
                let from = run[k].end_point().unwrap_or(Point::ORIGIN);
                crate::expand::seg_from(from, run[k + 1])
            });
            for (slot, seg) in path.iter_mut().zip(pieces) {
                *slot = seg;
            }
            Some(Some(Pivot {
                marks,
                x,
                a: w.a,
                before: w.before,
                after: w.after,
                dwell: w.dwell,
                inner_left: t_in.cross(t_out) < 0.0,
                t_start,
                turns: [
                    angle(t_start, t_in),
                    angle(t_in, t_out),
                    angle(t_out, t_end),
                ],
                path,
            }))
        };
    let start_pivot = pivot(start_in, start_cuts)?;
    let end_pivot = pivot(end_in, end_cuts)?;
    Some([start_pivot, end_pivot])
}

/// The dashes of `els` as separate element runs, each led by its `MoveTo`.
fn dash_groups(els: &[PathEl], offset: f64, pattern: &[f64]) -> Vec<Vec<PathEl>> {
    let mut groups: Vec<Vec<PathEl>> = Vec::new();
    for el in kurbo::dash(non_degenerate(els), offset, pattern) {
        match (el, groups.last_mut()) {
            (PathEl::MoveTo(_), _) | (_, None) => groups.push(alloc::vec![el]),
            (_, Some(g)) => g.push(el),
        }
    }
    for g in &mut groups {
        drop_unplaced(g);
    }
    groups.retain(|g| !g.is_empty());
    groups
}

/// Whether the pattern is on at the start of the path. If it is,
/// `kurbo::dash` begins with a dash it stashes for the seam. This copies
/// kurbo's phase search: a dash whose remaining length comes out exactly
/// zero still counts as on.
fn starts_on(dash: &SanitizedDash<'_>) -> bool {
    let pattern = dash.pattern;
    let period: f64 = pattern.iter().sum::<f64>() * if pattern.len() % 2 == 1 { 2.0 } else { 1.0 };
    let mut ix = 0;
    let mut remaining = pattern[0] - math::rem_euclid(dash.offset, period);
    let mut on = true;
    while remaining < 0.0 {
        ix = (ix + 1) % pattern.len();
        remaining += pattern[ix];
        on = !on;
    }
    on
}

/// Drop the elements `kurbo::dash` could not place.
///
/// When a zero-length pattern entry lands exactly on a segment end,
/// rounding can leave a sliver of the segment after its parameter has
/// already reached 1. kurbo then measures the empty rest as `0 / 0`, and
/// the element comes out `NaN`. It covers no distance, so it is dropped. A
/// dash whose `MoveTo` is `NaN` is dropped whole, so it does not join the
/// dash before it.
fn drop_unplaced(group: &mut Vec<PathEl>) {
    group.retain(|el| el.is_finite());
    if !matches!(group.first(), Some(PathEl::MoveTo(_))) {
        group.clear();
    }
}

/// Drop drawing elements that cover no distance.
///
/// [`kurbo::dash`] walks the element stream by arc length. A zero-length
/// quad or cubic carries no direction and its arc-length inverse is
/// degenerate, which stalls the pattern phase: everything past such an
/// element comes back as one uninterrupted dash. Filtering them out first
/// is free, since the band expansion skips them anyway, and it keeps the
/// dash lengths and phase exactly as they would be on the cleaned path.
fn non_degenerate(els: &[PathEl]) -> impl Iterator<Item = PathEl> + '_ {
    use kurbo::{CubicBez, Line, PathSeg, QuadBez};
    let mut cur: Option<Point> = None;
    els.iter().copied().filter(move |el| {
        let keep = match (cur, el) {
            (Some(p0), PathEl::LineTo(p)) => {
                !crate::math::is_degenerate(&PathSeg::Line(Line::new(p0, *p)))
            }
            (Some(p0), PathEl::QuadTo(p1, p2)) => {
                !crate::math::is_degenerate(&PathSeg::Quad(QuadBez::new(p0, *p1, *p2)))
            }
            (Some(p0), PathEl::CurveTo(p1, p2, p3)) => {
                !crate::math::is_degenerate(&PathSeg::Cubic(CubicBez::new(p0, *p1, *p2, *p3)))
            }
            _ => true,
        };
        if let Some(p) = el.end_point() {
            cur = Some(p);
        }
        keep
    })
}

/// Length of a dash group's control polygon. It is never less than the arc
/// length, and zero only for a dash that covers no distance. Chords between
/// end points are not enough: a dash that runs once around a loop cut off
/// at a crossing can be a single curve that ends where it starts, so its
/// chord is zero.
fn group_len(group: &[PathEl]) -> f64 {
    let mut len = 0.0;
    let mut last: Option<Point> = None;
    for el in group {
        let points: &[Point] = match el {
            PathEl::MoveTo(p) => {
                last = Some(*p);
                continue;
            }
            PathEl::LineTo(p) => &[*p],
            PathEl::QuadTo(p1, p2) => &[*p1, *p2],
            PathEl::CurveTo(p1, p2, p3) => &[*p1, *p2, *p3],
            PathEl::ClosePath => continue,
        };
        for &p in points {
            if let Some(prev) = last {
                len += (p - prev).hypot();
            }
            last = Some(p);
        }
    }
    len
}

/// Emit dots for zero-length dashes.
///
/// kurbo's dash stream represents a zero-length dash as a degenerate
/// `MoveTo p, LineTo p` pair. It carries no tangent, and the band expansion
/// rightly skips it. Positions are recomputed here by pattern arithmetic
/// and then located on the source segments, which also yields the tangent
/// needed to offset the band midpoint and orient square dots.
#[allow(clippy::too_many_arguments)]
fn synthesize_dots(
    subpath: &[PathEl],
    shares_end: bool,
    wrap: bool,
    dash: &SanitizedDash<'_>,
    params: &BandParams<'_>,
    effective_offset: f64,
    total: f64,
    out: &mut BezPath,
) {
    // Effective even-length pattern (odd patterns repeat with flipped parity).
    let n = dash.pattern.len();
    let doubled = n % 2 == 1;
    let eff_len = if doubled { 2 * n } else { n };
    let entry = |i: usize| dash.pattern[i % n];
    let period: f64 = dash.pattern.iter().sum::<f64>() * if doubled { 2.0 } else { 1.0 };
    let offset = math::rem_euclid(effective_offset, period);

    if total <= 0.0 || !total.is_finite() {
        return;
    }

    // Cumulative start positions of "on" entries with zero length, phased by
    // the offset, repeated over the path length.
    // `offset ∈ [0, period)`, so the cursor starts within one period of 0.
    let mut cursor = -offset;
    let mut i = 0usize;
    let mut positions: Vec<f64> = Vec::new();
    let mut guard = 0usize;
    let max_iters = eff_len * (math::ceil(total / period) as usize + 2) + eff_len;
    while cursor <= total && guard < max_iters {
        let len = entry(i);
        let is_on = i % 2 == 0;
        if is_on && len == 0.0 && cursor >= 0.0 {
            // A dot at position `total` belongs to whatever starts there: on
            // a closed contour, position 0. The test allows for rounding.
            // The cursor and `total` sum different lengths, so a dot a hair
            // short of the end is still the dot at the shared point.
            if !(shares_end && cursor >= total - 1e-9 * total.max(1.0)) {
                positions.push(cursor);
            }
        }
        cursor += len;
        i = (i + 1) % eff_len;
        guard += 1;
    }

    if positions.is_empty() {
        return;
    }

    // Locate each position on the source segments. A square dot near a
    // corner turns with the path; a round one has no direction to turn.
    let half = 0.5 * params.width();
    let mid_shift = 0.5 * (params.d_right - params.d_left);
    let segs: Vec<(kurbo::PathSeg, f64)> = kurbo::segments(non_degenerate(subpath))
        .map(|seg| (seg, math::arclen(&seg, DASH_ACCURACY)))
        .collect();
    let mut pos_ix = 0;
    let mut acc = 0.0;
    for (k, &(seg, len)) in segs.iter().enumerate() {
        if pos_ix >= positions.len() {
            break;
        }
        while pos_ix < positions.len() {
            let s = positions[pos_ix];
            if s > acc + len && !(s >= total && acc + len >= total) {
                break;
            }
            let local = (s - acc).clamp(0.0, len);
            let t = seg.inv_arclen(local, DASH_ACCURACY);
            let pt = seg.eval(t);
            let mut tan = seg_tangent(&seg, t);
            if dash.cap == Cap::Square {
                if let Some(turned) = dot_turn(&segs, k, local, half, wrap, params.join_thresh) {
                    tan = turned;
                }
            }
            emit_dot(out, pt, tan, half, mid_shift, dash.cap, params.tolerance);
            pos_ix += 1;
        }
        acc += len;
    }
}

/// The direction of a square dot `local` into segment `k` of `segs`, when
/// it is close enough to a corner to turn with the path.
///
/// A square dot crossing a corner would otherwise turn from the incoming
/// direction to the outgoing one at once. Within `g` of the vertex on either
/// side it swings between the two at a steady rate instead: half-way at the
/// vertex, all the way at `g`. `g` is half of `half`, a quarter of the
/// width, or less where a segment beside the corner is shorter than twice
/// that, so the swings at the two ends of a segment never meet. Corners the
/// band expansion treats as straight do not turn the dot.
fn dot_turn(
    segs: &[(kurbo::PathSeg, f64)],
    k: usize,
    local: f64,
    half: f64,
    wrap: bool,
    join_thresh: f64,
) -> Option<Vec2> {
    let n = segs.len();
    let len = segs[k].1;
    // The corner nearer the dot, and the dot's signed distance past it.
    let (i, j, past) = if local < len - local {
        let i = match k {
            0 if wrap => n - 1,
            0 => return None,
            _ => k - 1,
        };
        (i, k, local)
    } else {
        let j = if k + 1 < n {
            k + 1
        } else if wrap {
            0
        } else {
            return None;
        };
        (k, j, local - len)
    };
    let g = 0.5 * half.min(segs[i].1).min(segs[j].1);
    if past.abs() >= g {
        return None;
    }
    let t_in = crate::expand::tangents(&segs[i].0).1;
    let t_out = crate::expand::tangents(&segs[j].0).0;
    let cross = t_in.cross(t_out);
    let dot = t_in.dot(t_out);
    if dot > 0.0 && cross.abs() < math::hypot(cross, dot) * join_thresh {
        return None;
    }
    let swing = 0.5 + 0.5 * past / g;
    let unit = t_in * (1.0 / math::hypot(t_in.x, t_in.y));
    Some(crate::expand::rotate(unit, math::atan2(cross, dot) * swing))
}

/// Tangent of a segment at parameter `t`, with degenerate fallbacks.
fn seg_tangent(seg: &kurbo::PathSeg, t: f64) -> Vec2 {
    let d = match seg {
        kurbo::PathSeg::Line(l) => l.p1 - l.p0,
        kurbo::PathSeg::Quad(q) => q.deriv().eval(t).to_vec2(),
        kurbo::PathSeg::Cubic(c) => c.deriv().eval(t).to_vec2(),
    };
    if d.hypot2() > 1e-24 {
        d
    } else {
        let (t0, t1) = crate::expand::tangents(seg);
        if t < 0.5 { t0 } else { t1 }
    }
}

/// One dot: a circle (round cap) or an oriented square (square cap) of
/// diameter `2·half`, centered on the band midpoint.
fn emit_dot(
    out: &mut BezPath,
    pt: Point,
    tan: Vec2,
    half: f64,
    mid_shift: f64,
    cap: Cap,
    tolerance: f64,
) {
    let h2 = tan.hypot2();
    if h2 <= 0.0 || !h2.is_finite() {
        // No orientation: still emit a centered round dot; skip squares.
        if cap == Cap::Round {
            out.extend(kurbo::Circle::new(pt, half).path_elements(tolerance));
        }
        return;
    }
    let t_unit = tan * (1.0 / math::sqrt(h2));
    let n_unit = t_unit.turn_90();
    let mid = pt + mid_shift * n_unit;
    match cap {
        Cap::Round => {
            out.extend(kurbo::Circle::new(mid, half).path_elements(tolerance));
        }
        Cap::Square => {
            let ht = half * t_unit;
            let hn = half * n_unit;
            out.move_to(mid - ht - hn);
            out.line_to(mid + ht - hn);
            out.line_to(mid + ht + hn);
            out.line_to(mid - ht + hn);
            out.close_path();
        }
        Cap::Butt => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::style::DashStyle;

    #[test]
    fn sanitize_rejects_bad_patterns() {
        assert!(sanitize(&DashStyle::from_pattern([])).is_none());
        assert!(sanitize(&DashStyle::from_pattern([0.0, 0.0])).is_none());
        assert!(sanitize(&DashStyle::from_pattern([4.0, -2.0])).is_none());
        assert!(sanitize(&DashStyle::from_pattern([4.0, f64::NAN])).is_none());
        assert!(sanitize(&DashStyle::from_pattern([4.0, f64::INFINITY])).is_none());
        assert!(sanitize(&DashStyle::from_pattern([4.0, 2.0])).is_some());
    }

    #[test]
    fn sanitize_normalizes_offset() {
        let mut d = DashStyle::new(4.0, 2.0);
        d.offset = f64::NAN;
        // debug builds assert; release builds fall back to 0. Test the
        // release behavior only when debug_assertions are off.
        if !cfg!(debug_assertions) {
            let s = sanitize(&d).unwrap();
            assert_eq!(s.offset, 0.0);
        }
    }

    #[test]
    fn detects_zero_dashes() {
        assert!(
            sanitize(&DashStyle::from_pattern([0.0, 5.0]))
                .unwrap()
                .has_zero_dashes
        );
        assert!(
            !sanitize(&DashStyle::from_pattern([5.0, 0.0]))
                .unwrap()
                .has_zero_dashes
        );
        // Odd-length: every entry takes both roles.
        assert!(
            sanitize(&DashStyle::from_pattern([5.0, 5.0, 0.0]))
                .unwrap()
                .has_zero_dashes
        );
    }
}
