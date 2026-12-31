// Copyright 2026 the kurbo-se Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Dashing: pattern sanitization, per-subpath orchestration of the dasher
//! ([`crate::dasher::dash`], a port of `kurbo::dash`, which the comments
//! here still call kurbo's where they describe what it inherits), cap
//! bookkeeping, and dot synthesis for zero-length dashes.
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
//! Caps go with it. A square cap is the band's own extension, everywhere:
//! a dash with square caps is the dash half a width longer at each end,
//! butt, so its cap follows a curve and a corner as the stroke does, and a
//! square edge near a corner pivots from half a width past the edge. Past
//! the end of an open path the extension carries on straight. A round
//! cap is the usual half circle, turned with the cut and set where the
//! band's middle crosses it. The same holds for one-sided bands, whose edge
//! on the path stays on the path.
//!
//! A round dash end goes into a pointed corner instead of turning in it
//! (see [`plan_sweep`]): into a miter, where the band is centered on the
//! path or lies on the outside of the turn, and into the path's own
//! corner, where the band lies on the inside of a turn between straight
//! segments. It keeps the shape it has on a straight stretch and goes
//! straight on into the corner, where the point's far edge cuts off what
//! reaches past it, until the point is all that is left of the round end.
//! Then it comes out along the next segment, round again, with the point
//! whole behind it. So such a corner is the solid stroke's own point for
//! as long as a dash is on it, and what happens before and after is a
//! round end going in and coming out, not a corner changing shape. That
//! holds however sharp the corner. A pivoting cut with a half circle on it
//! was a spike with a blob beside it at a sharp tip, and a miter grown out
//! of the round join behind the dash's edge was a corner that swelled and
//! shrank as each dash went by.
//!
//! A centered band with round dash caps needs no cut at a round join or
//! a bevel either. Its dashes are expanded as they are there, round ends
//! and all: the cap and a round join cover the same disc, and a cap stops
//! at a bevel's edge (see [`Rounding`]). None of it reaches outside the
//! solid stroke.

use alloc::vec::Vec;

use kurbo::{
    BezPath, Cap, Join, ParamCurve, ParamCurveDeriv, ParamCurveNearest as _, PathEl, PathSeg,
    Point, Shape as _, Vec2,
};

use crate::clip::{ClipSource, ClipWork, Look};
use crate::dasher::{Meter, Span};
use crate::expand::Draw;
use crate::expand::{Band, BandParams, Pivot, Rounding, Sweep, Whole};
use crate::fit::{From, Kept, NO_SEGMENT};
use crate::fold::Folds;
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
    pub look: Look,
}

/// Working storage for dashing. `AlignedStrokeCtx` keeps it, so every dash
/// of every stroke reuses the same buffers: the dash being collected, its
/// band before masking, and the mask's own storage.
#[derive(Default, Debug)]
pub(crate) struct DashWork {
    group: Vec<PathEl>,
    /// The first dash of the subpath, held back while the rest come out,
    /// and where each dash lies; see [`crate::dasher::dash`].
    stash: Vec<PathEl>,
    spans: Vec<Option<Span>>,
    /// The run a dash going round a corner expands, rebuilt from the
    /// source to cover the corner's window, with its working storage.
    run: Vec<PathEl>,
    plan: Plan,
    band: BezPath,
    clip: ClipWork,
    /// Where the edge of the band in hand runs backwards.
    pub(crate) folds: Folds,
    /// The subpath's segments, what is kept for its curves from one stroke
    /// to the next (see [`crate::fit`]), and where each piece of the dash
    /// in hand lies on its segment.
    segs: Vec<PathSeg>,
    kept: Kept,
    from: Vec<From>,
}

impl DashWork {
    /// Mask the band of a contour with one dash all the way round, as
    /// [`crate::clip::clip_ring`] does, with the storage the dashes use.
    pub(crate) fn mask_ring(
        &mut self,
        ring: &BezPath,
        source: &ClipSource,
        keep_inside: bool,
        accuracy: f64,
        out: &mut BezPath,
    ) {
        crate::clip::clip_ring(ring, source, keep_inside, accuracy, &mut self.clip, out);
    }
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

/// A validated dash configuration.
///
/// The dasher, like kurbo's raw `dash()` up to 0.13.1, panics on an empty
/// pattern and can loop forever on patterns with negative sums. Anything unusable maps
/// to `None`, which renders solid, per the crate's documented contract.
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

/// Whether `dash` cuts the path `els` into no more than
/// [`MAX_DASHES`](crate::MAX_DASHES) dashes.
///
/// Nothing else bounds their number. Every pattern entry the path runs
/// through is a step of the dasher, and every dash an outline in the
/// result, so a pattern short enough for the path takes all the time and
/// memory there is. Past the ceiling the stroke is solid, as it is with a
/// pattern that cannot be used. Skia gives up dashing in the same way (its
/// `kMaxDashCount`).
///
/// The count is the one Skia takes: the path's length over the pattern's
/// period, times the dashes in a period. That is what the dasher makes, to
/// within a dash or two for each subpath. It does not depend on the offset,
/// so a stroke does not go solid and back as its dashes move. A zero-length
/// dash counts: it is a dot under round and square caps, and a step of the
/// dasher under any.
pub(crate) fn within_ceiling(dash: &SanitizedDash<'_>, els: &[PathEl]) -> bool {
    let n = dash.pattern.len();
    let sum: f64 = dash.pattern.iter().sum();
    // An odd-length pattern repeats with dashes and gaps swapped: its
    // period is twice its sum, and has as many dashes as the pattern has
    // entries.
    let (period, dashes) = if n % 2 == 1 {
        (2.0 * sum, n)
    } else {
        (sum, n / 2)
    };
    // The longest path the pattern may run along.
    let most = crate::style::MAX_DASHES as f64 * (period / dashes as f64);
    // A curve is no longer than its control polygon, which takes next to
    // nothing to measure, so the stroke that is nowhere near the ceiling
    // pays next to nothing for it. Only a path whose polygons are too long
    // has its curves measured.
    let polygons: f64 = kurbo::segments(els.iter().copied())
        .map(|seg| match seg {
            PathSeg::Line(l) => (l.p1 - l.p0).hypot(),
            PathSeg::Quad(q) => (q.p1 - q.p0).hypot() + (q.p2 - q.p1).hypot(),
            PathSeg::Cubic(c) => {
                (c.p1 - c.p0).hypot() + (c.p2 - c.p1).hypot() + (c.p3 - c.p2).hypot()
            }
        })
        .sum();
    if polygons <= most {
        return true;
    }
    let len: f64 = kurbo::segments(non_degenerate(els))
        .map(|seg| crate::dasher::arclen(&seg))
        .sum();
    // A length that is not a number is over as well.
    len <= most
}

/// Whether one dash goes all the way round the closed `subpath`, so that
/// its stroke is the solid one.
///
/// Expanded as a dash it would be a ring of its own, two loops one inside
/// the other. Past the local thickness the inner one turns inside out, and
/// the ring leaves the fill on the far side. The solid construction has
/// neither fault, so the caller gives such a contour to that.
pub(crate) fn goes_round(dash: &SanitizedDash<'_>, subpath: &[PathEl]) -> bool {
    let noise = crate::normalize::RESOLUTION * crate::normalize::extent(subpath);
    crate::dasher::goes_round(non_degenerate(subpath), dash.offset, dash.pattern, noise)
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
    scratch: &mut [BezPath; 2],
    out: &mut BezPath,
) {
    let DashWork {
        group,
        stash,
        spans,
        run,
        plan,
        band: band_buf,
        clip: clip_work,
        folds,
        segs,
        kept,
        from,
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
                .map(|seg| crate::dasher::arclen(&seg))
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
                crate::clip::clip_each(
                    band_buf,
                    c.look,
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
    // first dash needs them. A centered band with round dash caps turns no
    // cut. With round joins the cap and the join together always cover the
    // disc about the vertex, so its dashes go round corners continuously
    // and without gaps as they are, and at a bevel a cap stops at the
    // bevel's edge. At a miter the round end goes straight on into the
    // point (see `plan_sweep`), which takes the miters' windows.
    let round_caps = dash.cap == Cap::Round;
    let rounded = params.d_left == params.d_right && round_caps;
    let pivots_needed = !rounded;
    let one_sided = params.d_left == 0.0 || params.d_right == 0.0;
    let sweeping = round_caps && (one_sided || (rounded && params.join == Join::Miter));
    // Where dashes may pivot, the corners' windows are worked out before
    // the first dash is cut, which tells whether any dash will have to be
    // placed on the path: one with an edge in a window, or with a square
    // cap. Only then does the dasher keep track of where its dashes lie.
    let mut source: Option<SourceSegs> = (pivots_needed || sweeping).then(|| {
        SourceSegs::new(
            subpath,
            closed,
            &params,
            noise,
            pivots_needed,
            round_caps,
            sweeping,
        )
    });
    let placing =
        source.as_ref().is_some_and(|src| src.any || src.any_sweep) || dash.cap == Cap::Square;
    // A curve's dashes are cut from the fitted offset of the whole curve
    // where that is cheaper than offsetting each on its own (see
    // `crate::fit`), which also takes knowing where each dash lies.
    //
    // Only a curve some periods of the pattern long is fitted whole (see
    // `crate::fit::LEAST`), twice as long where the band has one edge on
    // the path, and a subpath without one is dashed as it always was, with
    // nothing set up or followed for it.
    let period: f64 = dash.pattern.iter().sum();
    let period = if dash.pattern.len() % 2 == 1 {
        2.0 * period
    } else {
        period
    };
    let least = period
        * if one_sided {
            crate::fit::LEAST_ONE_SIDED
        } else {
            crate::fit::LEAST
        };
    let has_curves = {
        let mut last = Point::ORIGIN;
        let mut found = false;
        for el in subpath {
            match *el {
                PathEl::MoveTo(p) | PathEl::LineTo(p) => last = p,
                PathEl::QuadTo(p1, p2) => {
                    let c = kurbo::QuadBez::new(last, p1, p2).raise();
                    found = crate::fit::candidate(&c, least);
                    last = p2;
                }
                PathEl::CurveTo(p1, p2, p3) => {
                    let c = kurbo::CubicBez::new(last, p1, p2, p3);
                    found = crate::fit::candidate(&c, least);
                    last = p3;
                }
                PathEl::ClosePath => {}
            }
            if found {
                break;
            }
        }
        found
    };
    plan.placing = has_curves;
    let (mut fits, mut meters) = if has_curves {
        segs.clear();
        segs.extend(kurbo::segments(non_degenerate(subpath)));
        let (fits, meters) =
            kept.subpath(segs, params.d_left, params.d_right, params.tolerance, least);
        (Some(fits), Some(meters))
    } else {
        (None, None)
    };

    // Stream the dashed elements, grouping per dash; each dash starts with
    // a MoveTo. kurbo may emit the zero-length dash last, out of its
    // seam-merge stash, so caps are assigned geometrically rather than by
    // position in the stream.
    let mut flush = |group: &mut Vec<PathEl>, span: Option<Span>| {
        // The dasher's word on where the dash lies holds for the dash as
        // it came out. One that loses an element here is found from its
        // pieces, as every dash used to be.
        let whole = group.len();
        drop_unplaced(group);
        if group.is_empty() {
            return;
        }
        let mut span = span.filter(|s| group.len() == whole && group[0] == PathEl::MoveTo(s.at));
        let len = group_len(group);
        if len <= noise || (tiny_group_threshold > 0.0 && len < tiny_group_threshold) {
            group.clear();
            return;
        }
        let ring = matches!(group.last(), Some(PathEl::ClosePath));
        if !ring {
            trim_ends(group, noise);
            span = span.filter(|s| group.len() == whole && group[0] == PathEl::MoveTo(s.at));
        }
        let mut p = params;
        // Which of the dash's edges are true ends of the path.
        let mut fixed = [false, false];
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
            fixed = [
                is_true_end(leading, true_start),
                is_true_end(trailing, true_end),
            ];
            p.start_cap = if fixed[0] { params.start_cap } else { dash.cap };
            p.end_cap = if fixed[1] { params.end_cap } else { dash.cap };
        }
        // A round end near a miter it sweeps is moved along the path, and
        // may stop in the corner with its cap in the miter (see
        // `plan_sweep`).
        let mut swept = Swept::default();
        if sweeping && !ring {
            if let Some(src) = source.as_mut() {
                swept = plan_sweep(group, src, noise, fixed, &mut span);
            }
        }
        // A dash edge in a corner's window pivots through the corner: the
        // dash expands as a run over the whole window, cut back to the edge
        // (see the module docs).
        let mut found: [Option<Pivot>; 2] = [None, None];
        let mut planned = false;
        if !ring && pivots_needed && !swept.off_path {
            let src = source.get_or_insert_with(|| {
                SourceSegs::new(subpath, closed, &p, noise, true, round_caps, sweeping)
            });
            let caps = [p.start_cap, p.end_cap];
            match plan_run(
                group,
                src,
                noise,
                caps,
                fixed,
                0.5 * p.width(),
                run,
                plan,
                span,
                &mut found,
                swept.moved,
                swept.ext,
            ) {
                Some(reached) => {
                    // A square cap is the run's own extension past the
                    // edge (see `plan_run`).
                    if reached[0] && p.start_cap == Cap::Square {
                        p.start_cap = Cap::Butt;
                    }
                    if reached[1] && p.end_cap == Cap::Square {
                        p.end_cap = Cap::Butt;
                    }
                    planned = true;
                }
                None => found = [None, None],
            }
        }
        // Without a run, a swept edge's straight stretch off the path goes
        // onto the dash itself.
        if !planned {
            if let (Some(p0), Some(PathEl::MoveTo(first))) = (swept.ext[0], group.first().copied())
            {
                group[0] = PathEl::MoveTo(p0);
                group.insert(1, PathEl::LineTo(first));
            }
            if let Some(p1) = swept.ext[1] {
                group.push(PathEl::LineTo(p1));
            }
        }
        let els: &[PathEl] = if planned { run } else { group };
        // A round-capped dash on a centered band keeps its round ends at
        // bevels, where a cap stops at the bevel's edge, and has them go
        // into its miters.
        let mut rounding = Rounding {
            sweeps: swept.sweeps,
            ..Rounding::default()
        };
        if rounded && !ring && p.join != Join::Round {
            let src = source.get_or_insert_with(|| {
                SourceSegs::new(subpath, closed, &p, noise, false, round_caps, false)
            });
            let caps = [
                if fixed[0] { Cap::Butt } else { p.start_cap },
                if fixed[1] { Cap::Butt } else { p.end_cap },
            ];
            if src.bevels {
                rounding.chords = cap_chords(group, src, noise, &p, caps, span);
            }
        } else if dash.cap == Cap::Round && !ring && p.join != Join::Round {
            // A one-sided band's round cap stops at a bevel too, where its
            // edge is not pivoting: a pivoting cut has the chord itself.
            if let Some(src) = source.as_mut().filter(|src| src.bevels) {
                let caps = [
                    if fixed[0] || found[0].is_some() {
                        Cap::Butt
                    } else {
                        p.start_cap
                    },
                    if fixed[1] || found[1].is_some() {
                        Cap::Butt
                    } else {
                        p.end_cap
                    },
                ];
                rounding.chords = cap_chords(group, src, noise, &p, caps, span);
            }
        }
        // Where each piece lies on its segment: the run's as it was
        // built, the dash's own from the dasher's account of it, a piece
        // to a segment from the one it starts on.
        let from: &[From] = if fits.is_none() || ring {
            &[]
        } else if planned {
            &plan.origin
        } else {
            from.clear();
            let n = fits.as_ref().map_or(0, |fits| fits.segs().len());
            if let Some(s) = span.filter(|s| n > 0 && group.len() == s.more as usize + 2) {
                from.push((NO_SEGMENT, 0.0, 0.0));
                let last = s.more as usize;
                for k in 0..=last {
                    let t0 = if k == 0 { s.t0 } else { 0.0 };
                    let t1 = if k == last { s.t1 } else { 1.0 };
                    from.push((((s.first + k) % n) as u32, t0, t1));
                }
            }
            from
        };
        let whole = match fits.as_deref_mut() {
            Some(fits) if !from.is_empty() => Some(Whole { fits, from }),
            _ => None,
        };
        let pivots = [found[0].as_ref(), found[1].as_ref()];
        // A piece of band beside a swept edge: straight, with the round cap
        // at its far end.
        let beside = |k: usize| {
            swept.extras[k].map(|(p0, p1)| {
                let mut q = p;
                (q.start_cap, q.end_cap) = if k == 0 {
                    (Cap::Round, Cap::Butt)
                } else {
                    (Cap::Butt, Cap::Round)
                };
                (q, [PathEl::MoveTo(p0), PathEl::LineTo(p1)])
            })
        };
        match clip {
            // Expand into a scratch buffer so the mask sees one dash at a
            // time, then intersect it with the fill, or subtract it. A
            // piece beside the dash is masked on its own: the mask leaves
            // outlines that overlap as they are.
            Some(c) => {
                band_buf.truncate(0);
                let mut band = Band::new(p, left, right, scratch, band_buf);
                if !ring {
                    band.unfold_with(folds);
                }
                expand_dash(band, els, ring, pivots, rounding, whole);
                let clip_band = if ring {
                    crate::clip::clip_band
                } else {
                    // One outline, or a few where the band folds, each
                    // whole by itself.
                    crate::clip::clip_each
                };
                clip_band(
                    band_buf,
                    c.look,
                    c.source,
                    c.keep_inside,
                    c.accuracy,
                    clip_work,
                    out,
                );
                band_buf.truncate(0);
                for (q, line) in [beside(0), beside(1)].into_iter().flatten() {
                    let band = Band::new(q, left, right, scratch, band_buf);
                    expand_dash(band, &line, false, [None, None], Rounding::default(), None);
                    crate::clip::clip_band(
                        band_buf,
                        c.look,
                        c.source,
                        c.keep_inside,
                        c.accuracy,
                        clip_work,
                        out,
                    );
                    band_buf.truncate(0);
                }
            }
            None => {
                let mut band = Band::new(p, left, right, scratch, out);
                if !ring {
                    band.unfold_with(folds);
                }
                expand_dash(band, els, ring, pivots, rounding, whole);
                for (q, line) in [beside(0), beside(1)].into_iter().flatten() {
                    let band = Band::new(q, left, right, scratch, out);
                    expand_dash(band, &line, false, [None, None], Rounding::default(), None);
                }
            }
        }
        group.clear();
    };

    group.clear();
    let Some((after, seam_pt)) = after else {
        let mut dashes = crate::dasher::dash(
            non_degenerate(subpath),
            offset,
            dash.pattern,
            stash,
            (placing || has_curves).then_some(spans),
            meters.take(),
        );
        while let Some(el) = dashes.next() {
            if matches!(el, PathEl::MoveTo(_)) && !group.is_empty() {
                let span = dashes.span();
                flush(group, span);
            }
            group.push(el);
        }
        if !group.is_empty() {
            let span = dashes.span();
            flush(group, span);
        }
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
        flush(&mut g, None);
    }
}

/// Expand one dash with `band`: a ring as it is, any other as
/// [`Band::run_dash`] expands it.
fn expand_dash<'a>(
    mut band: Band<'a>,
    els: &[PathEl],
    ring: bool,
    pivots: [Option<&'a Pivot>; 2],
    rounding: Rounding,
    whole: Option<Whole<'a>>,
) {
    if ring {
        band.run(els.iter().copied());
    } else {
        band.run_dash(els, pivots, rounding, whole);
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
    // A dash of one piece, as nearly all are on a long straight stretch,
    // has no sliver beside it.
    if group.len() < 3 {
        return;
    }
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

/// A corner whose miter a round dash end goes into (see [`plan_sweep`]),
/// and how far either side of its vertex a dash's edges are moved for it.
///
/// The band has a corner of its own, on its middle line: at the vertex for
/// a centered band, and `e` further on for one that lies on the outside of
/// the turn, whose middle is longer than the path there. The miter's tip
/// is `a` further on again.
///
/// For a band on the inside of the turn `e` is `−a`. Its middle is shorter
/// than the path, its corner is level with a place `a` before the vertex
/// on either segment, and the point `a` further on is the path's own
/// corner.
#[derive(Copy, Clone, Debug)]
struct SweepWin {
    a: f64,
    e: f64,
    /// A dash's end is moved from this far before the vertex to this far
    /// after it.
    end_before: f64,
    end_after: f64,
    /// And a dash's start from this far after it back to this far before.
    start_after: f64,
    start_before: f64,
}

/// Where a dash's edge is drawn at a corner it sweeps, in the order an end
/// goes through them. A start goes through them backwards, with the two
/// segments' parts exchanged.
#[derive(Copy, Clone, Debug)]
enum Place {
    /// On the segment it comes along, this far past the vertex, so not
    /// past it.
    Near(f64),
    /// Straight on past the vertex by this much, where the band's middle
    /// is longer than the path.
    Ext(f64),
    /// At the band's own corner, with its cap this deep in the miter.
    Fill(f64),
    /// Past the band's corner by this much, the point whole, and not yet
    /// far enough along the far segment to be a dash through the corner:
    /// level with the vertex for a band on the outside of the turn, and
    /// clear of where the band's inner edges meet for one on the inside.
    Emerge(f64),
    /// On the far segment, this far along it.
    Far(f64),
}

impl SweepWin {
    /// Where an end `x` past the vertex along the path is drawn, for a
    /// window from `before` the vertex to `after` it.
    ///
    /// Over the window the edge goes at one speed from its own place at
    /// the window's start to its own place at its end, by way of the
    /// band's corner and the miter's tip and back: `a` further than the
    /// band's middle is long, which itself is `2e` longer than the path.
    fn place(&self, x: f64, before: f64, after: f64, eps: f64) -> Place {
        let (a, e) = (self.a, self.e);
        if e < 0.0 {
            // On the inside of the turn the band's middle is shorter than
            // the path, and the edge is at the band's corner already where
            // the window starts. It goes into the point at its own speed,
            // is in as it gets to the vertex, and comes out at half speed,
            // back at its own place where the window ends.
            if x <= 0.0 {
                let depth = (x + before) * (a / before);
                return if depth <= eps {
                    Place::Near(e)
                } else {
                    Place::Fill(depth.min(a))
                };
            }
            let past = x * (-e / after);
            return if past <= eps {
                Place::Fill(a)
            } else {
                Place::Emerge(past.min(-e))
            };
        }
        let run_in = e + before;
        let total = run_in + a + after + e;
        let p = ((x + before) * (total / (before + after))).clamp(0.0, total);
        if p <= run_in + eps {
            let along = p - before;
            if along <= eps {
                Place::Near(along.min(0.0))
            } else {
                Place::Ext(along.min(e))
            }
        } else if p < run_in + a - eps {
            Place::Fill(p - run_in)
        } else {
            let past = p - run_in - a;
            if past <= eps {
                Place::Fill(a)
            } else if past < e - eps {
                Place::Emerge(past)
            } else if past <= e + eps {
                if e > 0.0 {
                    Place::Emerge(e)
                } else {
                    Place::Fill(a)
                }
            } else {
                Place::Far(past - e)
            }
        }
    }
}

/// What [`plan_sweep`] asks for one dash, besides moving its edges.
#[derive(Default)]
struct Swept {
    /// The start's and the end's cap in a miter.
    sweeps: [Option<Sweep>; 2],
    /// A point the dash starts from, straight before its first element,
    /// and one it goes straight on to after its last.
    ext: [Option<Point>; 2],
    /// A straight stretch of band beside the dash's start, with a round
    /// start and a butt end, and one beside its end, the other way round.
    extras: [Option<(Point, Point)>; 2],
    /// Which edges were moved: those do not pivot.
    moved: [bool; 2],
    /// The dash is a straight line off the path now, and is not looked
    /// for on it.
    off_path: bool,
}

/// The segments of the piece being dashed, as the dasher walks them,
/// with their corners' windows.
struct SourceSegs {
    segs: Vec<PathSeg>,
    /// Indices into `segs`, ordered by the `x` of their start points.
    /// Empty until a dash has to be looked for by its points, which the
    /// dasher's own account of it nearly always spares.
    by_x: Vec<usize>,
    /// Arc lengths, measured when first needed; `NaN` until then.
    lens: Vec<f64>,
    /// The measures of the segments last asked about, with their indices,
    /// and which to replace next. A dash's cuts come several to a segment,
    /// on the two or three segments it touches, and the next dash starts
    /// where it ended.
    meters: [Option<(usize, Meter)>; 4],
    oldest: usize,
    /// The arc length from the start of the piece to the start of each
    /// segment, and to the piece's end: one more entry than segments.
    /// Empty until first asked for.
    offsets: Vec<f64>,
    /// The window of the corner where each segment starts.
    windows: Vec<Option<Window>>,
    /// Whether any corner has a window.
    any: bool,
    /// The corners whose miter a round dash end goes into instead (see
    /// [`plan_sweep`]): such a corner has no window to pivot in.
    sweeps: Vec<Option<SweepWin>>,
    any_sweep: bool,
    /// Whether the band bevels any corner: a bevel join, or a miter past
    /// its limit. Only then can a round cap reach past the stroke's edge,
    /// so it is only looked into for round dash caps.
    bevels: bool,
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
    ///
    /// Without `windowed` it has the segments alone, for a dash that only
    /// has to be found on them.
    ///
    /// With `sweeping`, for round dash caps, a corner the band miters has
    /// the windows of [`plan_sweep`] instead, if the band is centered on
    /// the path or lies wholly on the outside of the turn. Those take what
    /// the pivots' windows leave of a segment, and share it among
    /// themselves the same way. A corner the band lies wholly on the
    /// inside of sweeps too, whatever the join, if both its segments are
    /// straight and long enough for it: it needs twice as much of each as
    /// the band's own corner is back from the vertex, whole. Without that
    /// it pivots, or keeps the plain run, as it would with any other cap.
    fn new(
        subpath: &[PathEl],
        wrap: bool,
        params: &BandParams<'_>,
        eps: f64,
        windowed: bool,
        round_caps: bool,
        sweeping: bool,
    ) -> Self {
        let segs: Vec<PathSeg> = kurbo::segments(non_degenerate(subpath)).collect();
        let n = segs.len();
        let mut src = SourceSegs {
            segs,
            by_x: Vec::new(),
            lens: alloc::vec![f64::NAN; n],
            meters: [None, None, None, None],
            oldest: 0,
            offsets: Vec::new(),
            windows: alloc::vec![None; n],
            any: false,
            sweeps: Vec::new(),
            any_sweep: false,
            bevels: false,
            wrap,
            hint: 0,
        };
        src.bevels = round_caps && (0..n).any(|j| src.bevel_chord(j, params).is_some());
        if !windowed && !sweeping {
            return src;
        }
        // For each corner that sweeps, how far its miter's tip is past the
        // band's own corner, and how far that is past the vertex.
        let mut swept: Vec<Option<(f64, f64)>> = alloc::vec![None; if sweeping { n } else { 0 }];
        // And for each corner that may sweep from the inside of its turn,
        // how far the band's corner is before the vertex.
        let mut inner: Vec<Option<f64>> = alloc::vec![None; swept.len()];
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
            // The band's own test for a miter within its limit.
            let mitered = params.join == Join::Miter
                && 2.0 * hypot < (hypot + dot) * params.miter_limit * params.miter_limit;
            // A positive cross turns towards the right side, so the left
            // side is on the outside of the turn.
            let (d_in, d_out) = if cross > 0.0 {
                (params.d_right, params.d_left)
            } else {
                (params.d_left, params.d_right)
            };
            // `tan(θ/2)` without the angle: `sin θ / (1 + cos θ)`, or
            // `(1 − cos θ) / sin θ` past a right angle, where the first
            // would subtract two nearly equal numbers.
            let tan_half = if dot >= 0.0 {
                math::abs(cross) / (hypot + dot)
            } else {
                (hypot - dot) / math::abs(cross)
            };
            if sweeping && mitered && (d_in == d_out || d_in == 0.0) {
                let a = 0.5 * (d_out + d_in) * tan_half;
                let e = 0.5 * (d_out - d_in) * tan_half;
                if a.is_finite() && a > eps {
                    swept[j] = Some((a, e));
                }
                continue;
            }
            // On the inside of a turn between two straight segments the
            // band has a point of its own to fill, the path's corner,
            // whatever the join. Whether there is room for that is settled
            // below, and the corner pivots if there is not.
            if sweeping
                && d_out == 0.0
                && d_in > 0.0
                && matches!(src.segs[i], PathSeg::Line(_))
                && matches!(src.segs[j], PathSeg::Line(_))
            {
                let a = 0.5 * d_in * tan_half;
                if a.is_finite() && a > eps {
                    inner[j] = Some(a);
                }
            }
            if !windowed {
                continue;
            }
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
        // A corner swept from the inside takes `2a` of each of its
        // segments, and no less: the band's corner lies `a` back from the
        // vertex on either one, and a dash edge is drawn in its own way
        // for as far again. It sweeps if both segments are that long, and
        // long enough for the corner at their other end to do the same.
        // A pivot's window there, or a miter's, makes do with what is
        // left. Without the room the corner pivots, or keeps the plain
        // run.
        for j in 0..inner.len() {
            let Some(a) = inner[j] else {
                continue;
            };
            let i = if j == 0 { n - 1 } else { j - 1 };
            let next = if j + 1 < n {
                Some(j + 1)
            } else if wrap {
                Some(0)
            } else {
                None
            };
            // What the corner `k` takes of a segment for sure.
            let takes = |k: usize| inner[k].map_or(0.0, |a| 2.0 * a);
            let other_in = if i > 0 || wrap { takes(i) } else { 0.0 };
            let other_out = next.map_or(0.0, takes);
            if src.len(i) >= 2.0 * a + other_in && src.len(j) >= 2.0 * a + other_out {
                swept[j] = Some((a, -a));
                want[j] = None;
            } else {
                inner[j] = None;
            }
        }
        // How much of segment `j` the window of the corner at its start
        // (`at_start`) or at its end may take: all it wants if both fit,
        // else a share in proportion to what each wants.
        let share = |src: &mut SourceSegs, j: usize, at_start: bool| -> f64 {
            let next = if j + 1 < n {
                Some(j + 1)
            } else if wrap {
                Some(0)
            } else {
                None
            };
            // A corner swept from the inside at the segment's other end
            // has its part of it for sure.
            let held = if at_start { next } else { Some(j) }
                .and_then(|k| inner.get(k).copied().flatten())
                .map_or(0.0, |a| 2.0 * a);
            let len = (src.len(j) - held).max(0.0);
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
                // Never more than the segment: a window with the segment
                // to itself would else come out a rounding error longer
                // than it, and start before the piece does.
                (len * mine / (mine + other)).min(len)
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
        if !sweeping {
            return src;
        }
        // What a sweeping corner may take of the two segments it joins. A
        // dash end is moved over `a + e` before the vertex and `e` after
        // it, and a dash start the other way round, so each has its own
        // share of a segment.
        src.sweeps = alloc::vec![None; n];
        let room = |src: &mut SourceSegs, s: usize, ends: bool| -> (f64, f64) {
            let len = src.len(s);
            let next = if s + 1 < n {
                Some(s + 1)
            } else if wrap {
                Some(0)
            } else {
                None
            };
            // What the corner at the segment's start wants of it, and the
            // one at its end, and whether that is a pivot's, which is
            // settled.
            let (w0, fixed0) = match (swept[s], src.windows[s]) {
                (Some((a, e)), _) if e < 0.0 => (if ends { 2.0 * a } else { a }, true),
                (Some((a, e)), _) => (if ends { e } else { a + e }, false),
                (None, Some(w)) => (w.after, true),
                (None, None) => (0.0, true),
            };
            let (w1, fixed1) = match next.map(|q| (swept[q], src.windows[q])) {
                Some((Some((a, e)), _)) if e < 0.0 => (if ends { a } else { 2.0 * a }, true),
                Some((Some((a, e)), _)) => (if ends { a + e } else { e }, false),
                Some((None, Some(w))) => (w.before, true),
                _ => (0.0, true),
            };
            match (fixed0, fixed1) {
                (true, false) => {
                    let g0 = w0.min(len);
                    (g0, w1.min(len - g0))
                }
                (false, true) => {
                    let g1 = w1.min(len);
                    (w0.min(len - g1), g1)
                }
                _ if w0 + w1 <= len => (w0, w1),
                _ => {
                    let k = len / (w0 + w1);
                    (w0 * k, w1 * k)
                }
            }
        };
        for (j, corner) in swept.iter().enumerate() {
            let Some((a, e)) = *corner else {
                continue;
            };
            if e < 0.0 {
                // Room for these was made sure of above.
                src.sweeps[j] = Some(SweepWin {
                    a,
                    e,
                    end_before: a,
                    end_after: 2.0 * a,
                    start_after: a,
                    start_before: 2.0 * a,
                });
                src.any_sweep = true;
                continue;
            }
            let i = if j == 0 { n - 1 } else { j - 1 };
            // The part after the vertex is no longer than lets the cap be
            // in the miter's tip by the time the edge is at the vertex.
            let most = e / (e + a);
            let end_before = room(&mut src, i, true).1;
            let end_after = room(&mut src, j, true).0.min(end_before * most);
            let start_after = room(&mut src, j, false).0;
            let start_before = room(&mut src, i, false).1.min(start_after * most);
            if end_before <= eps && start_after <= eps {
                continue;
            }
            src.sweeps[j] = Some(SweepWin {
                a,
                e,
                end_before: if end_before > eps { end_before } else { 0.0 },
                end_after: if end_before > eps { end_after } else { 0.0 },
                start_after: if start_after > eps { start_after } else { 0.0 },
                start_before: if start_after > eps { start_before } else { 0.0 },
            });
            src.any_sweep = true;
        }
        src
    }

    /// The outer edge of the bevel at the corner where segment `j` starts,
    /// from the incoming segment's side to the outgoing one's, if the band
    /// bevels that corner: a bevel join, or a miter past its limit.
    fn bevel_chord(&self, j: usize, params: &BandParams<'_>) -> Option<(Point, Point)> {
        let n = self.segs.len();
        let i = match j {
            0 if self.wrap && n > 1 => n - 1,
            0 => return None,
            _ => j - 1,
        };
        let t_in = crate::expand::tangents(&self.segs[i]).1;
        let t_out = crate::expand::tangents(&self.segs[j]).0;
        crate::expand::bevel_chord(self.segs[j].start(), t_in, t_out, params)
    }

    /// The measure of segment `j`.
    fn meter(&mut self, j: usize) -> &Meter {
        let held = |m: &Option<(usize, Meter)>| m.as_ref().is_some_and(|(at, _)| *at == j);
        let slot = match self.meters.iter().position(held) {
            Some(slot) => slot,
            None => {
                let slot = self.oldest;
                self.oldest = (slot + 1) % self.meters.len();
                self.meters[slot] = Some((j, Meter::new(self.segs[j])));
                slot
            }
        };
        &self.meters[slot].as_ref().unwrap().1
    }

    #[inline]
    fn len(&mut self, j: usize) -> f64 {
        if self.lens[j].is_nan() {
            self.lens[j] = match self.segs[j] {
                PathSeg::Line(_) => crate::dasher::arclen(&self.segs[j]),
                _ => self.meter(j).len(),
            };
        }
        self.lens[j]
    }

    /// Fill in `offsets`: the arc length from the start of the piece to
    /// the start of each segment, and to the piece's end.
    ///
    /// These are summed once. Summing the segments between two places on
    /// the path each time one was asked for, as this did, made a dash cost
    /// as much as the piece has segments: half the time of dashing a
    /// polyline of 1,000 points went there, and four times as much for one
    /// twice as long.
    fn measure(&mut self) {
        if self.offsets.is_empty() {
            let n = self.segs.len();
            let mut at = 0.0;
            self.offsets.reserve(n + 1);
            self.offsets.push(at);
            for i in 0..n {
                at += self.len(i);
                self.offsets.push(at);
            }
        }
    }

    /// Whether the place `along` into segment `j` lies in the window of
    /// the corner at either end of that segment. A window reaches no
    /// further than the two segments that meet at its corner, so no other
    /// window can hold the place.
    fn by_corner(&mut self, j: usize, along: f64) -> bool {
        if self.windows[j].is_some_and(|w| along <= w.after) {
            return true;
        }
        let next = if j + 1 < self.segs.len() {
            j + 1
        } else if self.wrap {
            0
        } else {
            return false;
        };
        match self.windows[next] {
            Some(w) => self.len(j) - along <= w.before,
            None => false,
        }
    }

    /// The segment that starts within `eps` of `pt`. Where several do, as
    /// at a point the path passes twice, the one heading along `tan`.
    fn starting_at(&mut self, pt: Point, tan: Vec2, eps: f64) -> Option<usize> {
        if self.by_x.is_empty() {
            let segs = &self.segs;
            self.by_x.extend(0..segs.len());
            self.by_x
                .sort_by(|&i, &j| segs[i].start().x.total_cmp(&segs[j].start().x));
        }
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
            let size = bounds.size().max_side();
            let (t_p, off_p) = foot(&seg, p, size);
            if off_p > eps || foot(&seg, q, size).1 > eps {
                continue;
            }
            let along = if t_p <= 0.0 {
                0.0
            } else {
                crate::dasher::arclen(&seg.subsegment(0.0..t_p))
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
        } else if matches!(self.segs[j], PathSeg::Line(_)) {
            along / self.len(j)
        } else {
            self.meter(j).param(along)
        }
    }
}

/// The parameter of the point of `seg` nearest to `p`, and how far from `p`
/// that point is.
///
/// kurbo looks for the nearest point of a curve on quadratics fitted to it,
/// and the distance it reports is the distance to those. For a point that
/// lies on a cubic to within rounding, that came out 3e-7 on a curve 230
/// long, more than the resolution a dash is matched to its segment by. The
/// dash was then not found on the path, and kept the plain run for that one
/// position of the offset. A few steps on the curve itself settle the
/// parameter, and the distance is measured there.
///
/// So kurbo's search only has to land near the point: it runs at a
/// millionth of the segment's `size`, which takes a fraction of the
/// quadratics.
fn foot(seg: &PathSeg, p: Point, size: f64) -> (f64, f64) {
    if matches!(seg, PathSeg::Line(_)) {
        let t = seg.nearest(p, (1e-6 * size).max(f64::MIN_POSITIVE)).t;
        return (t, (seg.eval(t) - p).hypot());
    }
    // A few steps on the curve itself, from `t`: the parameter they settle
    // on and how far from `p` the curve is there.
    let settle = |mut t: f64| {
        for _ in 0..6 {
            let d = seg_tangent(seg, t);
            let h2 = d.hypot2();
            if h2 == 0.0 {
                break;
            }
            let step = (seg.eval(t) - p).dot(d) / h2;
            t = (t - step).clamp(0.0, 1.0);
            if math::abs(step) < 1e-15 {
                break;
            }
        }
        (t, (seg.eval(t) - p).hypot())
    };
    // The point asked about is nearly always on the curve: an end of a
    // piece of it. Then the nearest of a few points of the curve is close
    // enough for those steps to land on it, and kurbo's search, which
    // solves a quintic, is not needed. It was an eighth of what a
    // square-capped dash on a curve cost.
    let mut seed = (0.0, f64::INFINITY);
    for k in 0..=8 {
        let t = f64::from(k) / 8.0;
        let d2 = (seg.eval(t) - p).hypot2();
        if d2 < seed.1 {
            seed = (t, d2);
        }
    }
    let found = settle(seed.0);
    if found.1 <= 1e-10 * size {
        return found;
    }
    settle(seg.nearest(p, (1e-6 * size).max(f64::MIN_POSITIVE)).t)
}

/// Working storage for [`plan_run`]: the run's cut positions and where
/// each of its drawing elements starts, as an unrolled segment index and a
/// distance into that segment.
#[derive(Default, Debug)]
pub(crate) struct Plan {
    cuts: Vec<(isize, f64)>,
    starts: Vec<(isize, f64)>,
    /// For each element of the run, the segment it is a piece of and the
    /// parameters it runs between, where `placing` asks for them; see
    /// [`crate::fit`].
    origin: Vec<From>,
    placing: bool,
}

/// Where a dash edge lies in a corner's window: the unrolled index of the
/// segment starting at the corner, the edge's distance past the vertex, and
/// the window.
type InWindow = (isize, f64, Window);

/// Rebuild `group` into `run` if one of its edges lies in a corner's
/// window or wears a square dash cap. The edges' pivots go to `found`, and
/// what comes back is which edges the run already reaches half a width
/// past, so that a square cap there is butt. `None` leaves the dash as it
/// is, and `found` is then not to be read.
///
/// The run follows the source from the start of the start edge's window,
/// or from the start edge, to the end of the end edge's window, or to the
/// end edge. It is cut at both ends of each window and at `±a`, which the
/// band needs to straighten the inner side and find its way along it.
///
/// A square dash cap is the band's own extension: the run reaches half a
/// width further along the path at such an edge, and ends butt. On a
/// straight stretch that is the usual square cap exactly, and on a curve
/// the cap follows the curve, as it has to near a corner. So the dash
/// stays a stretch of the solid stroke, and nothing steps where its edge
/// enters or leaves a corner's window. Past the end of an open piece the
/// run carries on straight. An edge that is `fixed`, a true end of the
/// path, keeps the style's own cap.
#[allow(clippy::too_many_arguments)]
fn plan_run(
    group: &[PathEl],
    src: &mut SourceSegs,
    eps: f64,
    caps: [Cap; 2],
    fixed: [bool; 2],
    half: f64,
    run: &mut Vec<PathEl>,
    plan: &mut Plan,
    span: Option<Span>,
    found: &mut [Option<Pivot>; 2],
    moved: [bool; 2],
    ext: [Option<Point>; 2],
) -> Option<[bool; 2]> {
    let square = [
        caps[0] == Cap::Square && !fixed[0],
        caps[1] == Cap::Square && !fixed[1],
    ];
    if !src.any && !square[0] && !square[1] {
        return None;
    }
    let n = src.segs.len();
    let (j0, start, k_last, end) = placed(span, n).or_else(|| locate(group, src, eps))?;
    let seg_of = |k: isize| (j0 as isize + k).rem_euclid(n as isize) as usize;
    let last = seg_of(k_last);
    src.hint = last;
    // Most dashes have neither edge in a corner's window, and without a
    // square cap, which reaches further, that is all there is to know.
    if caps[0] != Cap::Square
        && caps[1] != Cap::Square
        && !src.by_corner(j0, start)
        && !src.by_corner(last, end)
    {
        return None;
    }
    src.measure();
    let window_at = |src: &SourceSegs, kc: isize| {
        let j = j0 as isize + kc;
        if !src.wrap && (j <= 0 || j >= n as isize) {
            None
        } else {
            src.windows[seg_of(kc)]
        }
    };
    // Arc length along the path from the start of the first piece's
    // segment, to `along` into unrolled segment `k`.
    let abs_at = |src: &mut SourceSegs, k: isize, along: f64| -> f64 {
        if k == 0 {
            return along;
        }
        // Each turn of a closed piece adds its whole length.
        let at = j0 as isize + k;
        let turns = at.div_euclid(n as isize) as f64;
        let j = at.rem_euclid(n as isize) as usize;
        along + turns * src.offsets[n] + (src.offsets[j] - src.offsets[j0])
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
                    // A rounding error before the start of an open piece
                    // is its start: a window may reach exactly that far.
                    return (along >= -eps).then_some((k + 1, 0.0));
                }
                along += src.len(seg_of(k));
            } else if along > len {
                if !src.wrap && j + 1 >= n as isize && along - len <= eps {
                    // And one past its end is its end.
                    return Some((k, len));
                }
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
    let (mut r0, mut r1) = (reach(caps[0]), reach(caps[1]));
    // Round a closed piece the reach follows the path, and on a loop
    // shorter than the dash with its caps it would follow it round again:
    // once for every length of the loop, which is a thousand million
    // times round a speck under a wide stroke, each turn a piece of the
    // run. The whole loop is the most a dash can cover, so the two caps
    // share what the dash leaves of it, and the run's ends meet.
    if src.wrap && r0 + r1 > 0.0 {
        let spare = (src.offsets[n] - (s1 - s0)).max(0.0);
        if r0 + r1 > spare {
            let share = spare / (r0 + r1);
            (r0, r1) = (r0 * share, r1 * share);
        }
    }
    let start_in = locate(src, 0, s0 - r0)
        .and_then(|(k_lo, _)| meets(src, s0 - r0, s0, s0 - r0, k_lo, 0))
        .map(|(kc, v, w)| ((kc, s0 - r0 - v, w), (s0 - r0).min(v - w.before)));
    let end_in = locate(src, k_last, s1 + r1)
        .and_then(|(k_hi, _)| meets(src, s1, s1 + r1, s1 + r1, k_last, k_hi))
        .map(|(kc, v, w)| ((kc, s1 + r1 - v, w), (s1 + r1).max(v + w.after)));
    // An edge that sweeps its corner has been moved for that already, and
    // turns no cut.
    let (start_in, end_in) = (start_in.filter(|_| !moved[0]), end_in.filter(|_| !moved[1]));
    if start_in.is_none() && end_in.is_none() && !square[0] && !square[1] {
        return None;
    }
    // Where the run starts and ends, and how far a square cap reaches
    // past the end of an open piece, where the run carries on straight.
    let piece = if src.wrap {
        None
    } else {
        let before = -(j0 as isize);
        Some((
            abs_at(src, before, 0.0),
            abs_at(src, before + n as isize, 0.0),
        ))
    };
    let mut lead = [0.0, 0.0];
    let from_s = match start_in {
        Some((_, at)) => at,
        None if square[0] => match piece {
            Some((first, _)) if s0 - r0 < first => {
                lead[0] = first - (s0 - r0);
                first
            }
            _ => s0 - r0,
        },
        None => s0,
    };
    let to_s = match end_in {
        Some((_, at)) => at,
        None if square[1] => match piece {
            Some((_, last)) if s1 + r1 > last => {
                lead[1] = s1 + r1 - last;
                last
            }
            _ => s1 + r1,
        },
        None => s1,
    };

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
    let from = if lead[0] > 0.0 {
        (-(j0 as isize), 0.0)
    } else {
        locate(src, 0, from_s)?
    };
    let from = norm(src, from.0, from.1);
    let to = if lead[1] > 0.0 {
        let k = n as isize - 1 - j0 as isize;
        (k, src.len(seg_of(k)))
    } else {
        locate(src, k_last, to_s)?
    };
    let to = norm(src, to.0, to.1);
    let (start_in, end_in) = (start_in.map(|(w, _)| w), end_in.map(|(w, _)| w));
    let Plan {
        cuts,
        starts,
        origin,
        placing,
    } = plan;
    let placing = *placing;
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
    origin.clear();
    let j_from = seg_of(from.0);
    let t_from = src.param(j_from, from.1);
    run.push(PathEl::MoveTo(src.segs[j_from].eval(t_from)));
    if placing {
        origin.push((NO_SEGMENT, 0.0, 0.0));
    }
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
                let el = if let PathSeg::Line(l) = src.segs[j] {
                    // A straight piece is drawn to where it ends.
                    if placing {
                        origin.push((NO_SEGMENT, 0.0, 0.0));
                    }
                    PathEl::LineTo(l.eval(src.param(j, next)))
                } else {
                    let (t0, t1) = (src.param(j, at), src.param(j, next));
                    if placing {
                        origin.push((j as u32, t0, t1));
                    }
                    crate::expand::seg_el(&src.segs[j].subsegment(t0..t1))
                };
                run.push(el);
                starts.push((k, at));
                at = next;
            }
        }
    }
    // Past the end of an open piece, a square cap's reach is a straight
    // line on from the piece. The one before the piece comes first among
    // the run's drawing elements, so the others' places move up by one.
    let straight = |t: Vec2, len: f64| {
        let h = t.hypot();
        if h > 0.0 { t * (len / h) } else { Vec2::ZERO }
    };
    if lead[1] > 0.0 {
        if let Some(end) = run.last().and_then(|el| el.end_point()) {
            let t = crate::expand::tangents(&src.segs[n - 1]).1;
            run.push(PathEl::LineTo(end + straight(t, lead[1])));
            if placing {
                origin.push((NO_SEGMENT, 0.0, 0.0));
            }
        }
    }
    if lead[0] > 0.0 {
        if let Some(PathEl::MoveTo(first)) = run.first().copied() {
            let t = crate::expand::tangents(&src.segs[0]).0;
            run[0] = PathEl::MoveTo(first - straight(t, lead[0]));
            run.insert(1, PathEl::LineTo(first));
            if placing {
                origin.insert(1, (NO_SEGMENT, 0.0, 0.0));
            }
            starts.insert(0, (isize::MIN, 0.0));
        }
    }
    // A swept edge's straight stretch off the path goes on the same way.
    if let Some(p1) = ext[1] {
        run.push(PathEl::LineTo(p1));
        if placing {
            origin.push((NO_SEGMENT, 0.0, 0.0));
        }
    }
    if let (Some(p0), Some(PathEl::MoveTo(first))) = (ext[0], run.first().copied()) {
        run[0] = PathEl::MoveTo(p0);
        run.insert(1, PathEl::LineTo(first));
        if placing {
            origin.insert(1, (NO_SEGMENT, 0.0, 0.0));
        }
        starts.insert(0, (isize::MIN, 0.0));
    }
    // The drawing element that starts where the source part of the run
    // ends: the straight line on from it, or none.
    let end_mark = if lead[1] > 0.0 || ext[1].is_some() {
        starts.len()
    } else {
        usize::MAX
    };
    let mark = |pos: (isize, f64)| -> Option<usize> {
        if pos.0 == to.0 && (pos.1 - to.1).abs() <= eps {
            return Some(end_mark);
        }
        starts
            .iter()
            .position(|s| s.0 == pos.0 && (s.1 - pos.1).abs() <= eps)
    };
    let mut pivot =
        |inw: Option<InWindow>, cuts: Option<[(isize, f64); 4]>, slot: &mut Option<Pivot>| {
            *slot = None;
            let (Some((kc, x, w)), Some(cuts)) = (inw, cuts) else {
                return Some(());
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
            let angle = |a: Vec2, b: Vec2| math::atan2(a.cross(b), a.dot(b));
            // A straight neighbour heads the same way all along, and
            // turns the cut by nothing.
            let (t_start, turn_in) = if matches!(src.segs[i], PathSeg::Line(_)) {
                (t_in, 0.0)
            } else {
                let len = src.len(i);
                let t_ws = src.param(i, len - w.before);
                let t_start = seg_tangent(&src.segs[i], t_ws);
                (t_start, angle(t_start, t_in))
            };
            let turn_out = if matches!(src.segs[j], PathSeg::Line(_)) {
                0.0
            } else {
                let t_we = src.param(j, w.after);
                angle(t_out, seg_tangent(&src.segs[j], t_we))
            };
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
            *slot = Some(Pivot {
                marks,
                x,
                a: w.a,
                before: w.before,
                after: w.after,
                dwell: w.dwell,
                inner_left: t_in.cross(t_out) < 0.0,
                t_start,
                turns: [turn_in, angle(t_in, t_out), turn_out],
                path,
                vertex: src.segs[j].start(),
                t_in,
                t_out,
            });
            Some(())
        };
    let [start_pivot, end_pivot] = found;
    pivot(start_in, start_cuts, start_pivot)?;
    pivot(end_in, end_cuts, end_pivot)?;
    Some([
        start_pivot.is_some() || square[0],
        end_pivot.is_some() || square[1],
    ])
}

/// What [`locate`] finds, from the dasher's own account of the dash, if
/// it gave one for a path of `n` segments.
fn placed(span: Option<Span>, n: usize) -> Option<(usize, f64, isize, f64)> {
    span.filter(|s| s.first < n)
        .map(|s| (s.first, s.start, s.more, s.end))
}

/// Where the dash `group` lies on the source: the segment its first piece
/// lies on and how far into it the dash starts, the index of its last piece
/// counted from the first, and how far into that piece's segment the dash
/// ends.
fn locate(group: &[PathEl], src: &mut SourceSegs, eps: f64) -> Option<(usize, f64, isize, f64)> {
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
            (j0, len - crate::dasher::arclen(&first))
        }
        None => src.containing(&first, eps)?,
    };
    let end = if count >= 2 {
        crate::dasher::arclen(&last)
    } else {
        start + crate::dasher::arclen(&first)
    };
    Some((j0, start, count as isize - 1, end))
}

/// For the start and the end cap of the dash `group`, the bevel chord of
/// the corner the cap faces, where the cap is round and that corner lies
/// within its reach of half a width: the corner behind the dash's start,
/// and the one ahead of its end. See [`Rounding`].
fn cap_chords(
    group: &[PathEl],
    src: &mut SourceSegs,
    eps: f64,
    params: &BandParams<'_>,
    caps: [Cap; 2],
    span: Option<Span>,
) -> [Option<(Point, Point)>; 2] {
    let n = src.segs.len();
    let Some((j0, start, k_last, end)) = placed(span, n).or_else(|| locate(group, src, eps)) else {
        return [None, None];
    };
    let half = 0.5 * params.width();
    let last = (j0 as isize + k_last).rem_euclid(n as isize) as usize;
    src.hint = last;
    let behind = if caps[0] == Cap::Round && start < half {
        src.bevel_chord(j0, params)
    } else {
        None
    };
    let next = if last + 1 < n {
        Some(last + 1)
    } else if src.wrap {
        Some(0)
    } else {
        None
    };
    let ahead = match next {
        Some(j) if caps[1] == Cap::Round && src.len(last) - end < half => {
            src.bevel_chord(j, params)
        }
        _ => None,
    };
    [behind, ahead]
}

/// Move the round ends of the dash `group` that are near a miter they sweep,
/// and say what else the band has to draw for them (see [`Swept`]).
/// `group` and `span` are changed to match.
///
/// A round end keeps its shape and goes straight on into the corner, and
/// the miter's far edge cuts off what reaches past it, until the miter's
/// point is all that is left of the round end (see [`Sweep`]). Then the
/// end comes out along the next segment, from the band's own corner, the
/// usual half circle again, with the miter whole behind it. A dash's start
/// leaves the same way, the other way round. So a corner is either round,
/// before the dash has come to it, or the point it is in the solid stroke,
/// and what is between the two is a round end going into the corner, not a
/// join changing shape.
///
/// The edge has further to go than the path is long there, by the miter's
/// tip and back, so over the corner's window it is drawn ahead of or
/// behind its place (see [`SweepWin::place`]). For a centered band the
/// window ends at the vertex: the tip is in just as the end gets there.
///
/// A band on the outside of the turn has its own corner past the vertex,
/// where its middle line turns. Its end goes straight on to there first,
/// off the path, and comes back level with the vertex along the next
/// segment's line. That last stretch is a piece of band of its own, beside
/// the dash, which ends in the corner with the miter whole.
///
/// A band on the inside of the turn has its corner short of the vertex,
/// and the point it fills is the path's corner. Its end is at the band's
/// corner early, so it goes in at its own speed, and comes out at half
/// that, as a piece of band beside the dash again, until it is clear of
/// the place where the band's inner edges meet. From there on the dash is
/// the two strips cut at that place, as the solid stroke is.
///
/// An edge that is `fixed`, a true end of the path, stays where it is.
fn plan_sweep(
    group: &mut Vec<PathEl>,
    src: &mut SourceSegs,
    eps: f64,
    fixed: [bool; 2],
    span: &mut Option<Span>,
) -> Swept {
    let out = Swept::default();
    if !src.any_sweep {
        return out;
    }
    let (n, wrap) = (src.segs.len(), src.wrap);
    let Some((j0, start, k_last, end)) = placed(*span, n).or_else(|| locate(group, src, eps))
    else {
        return out;
    };
    // The dash is cut again from where it lies, so a piece of no length
    // that the dasher left at a vertex is no matter.
    if k_last < 0 {
        return out;
    }
    let seg_of = |k: isize| (j0 as isize + k).rem_euclid(n as isize) as usize;
    let on_piece = |k: isize| wrap || (0..n as isize).contains(&(j0 as isize + k));
    let next_of = |j: usize| {
        if j + 1 < n {
            Some(j + 1)
        } else if wrap {
            Some(0)
        } else {
            None
        }
    };
    let last = seg_of(k_last);
    src.hint = last;
    let (len_first, len_last) = (src.len(j0), src.len(last));
    // The corner an edge is coming up to, or else the one it has just
    // passed: the unrolled index of the segment that starts there, that
    // segment, the edge's place past the vertex, and the corner's windows.
    let head = if fixed[1] {
        None
    } else {
        next_of(last)
            .and_then(|j| src.sweeps[j].map(|w| (k_last + 1, j, end - len_last, w)))
            .filter(|&(_, _, x, w)| -x < w.end_before)
            .or_else(|| {
                src.sweeps[last]
                    .map(|w| (k_last, last, end, w))
                    .filter(|&(_, _, x, w)| x < w.end_after)
            })
    };
    let tail = if fixed[0] {
        None
    } else {
        src.sweeps[j0]
            .map(|w| (0isize, j0, start, w))
            .filter(|&(_, _, y, w)| y < w.start_after)
            .or_else(|| {
                next_of(j0)
                    .and_then(|j| src.sweeps[j].map(|w| (1isize, j, start - len_first, w)))
                    .filter(|&(_, _, y, w)| -y < w.start_before)
            })
    };
    if head.is_none() && tail.is_none() {
        return out;
    }
    let unit = |t: Vec2| {
        let h = t.hypot();
        if h > 0.0 { t * (1.0 / h) } else { t }
    };
    // A corner's vertex, the unit directions in and out of it, and the
    // length of the segment into it.
    let frame = |src: &mut SourceSegs, j: usize| {
        let i = if j == 0 { n - 1 } else { j - 1 };
        let t_in = unit(crate::expand::tangents(&src.segs[i]).1);
        let t_out = unit(crate::expand::tangents(&src.segs[j]).0);
        (src.segs[j].start(), t_in, t_out, src.len(i))
    };
    // Where each edge of the dash is now: an unrolled segment and a
    // distance into it, with what goes with it.
    struct Edge {
        pos: (isize, f64),
        ext: Option<Point>,
        sweep: Option<Sweep>,
        extra: Option<(Point, Point)>,
        place: Option<Place>,
        /// The corner the edge was moved at: the unrolled index of the
        /// segment that starts there, the vertex, the unit directions in
        /// and out of it, and the length of the segment into it.
        frame: Option<(isize, Point, Vec2, Vec2, f64)>,
        /// Where the edge is on its corner's own straight line, if it is
        /// level with the band's corner or short of it.
        at: Point,
    }
    let mut from = Edge {
        pos: (0, start),
        ext: None,
        sweep: None,
        extra: None,
        place: None,
        frame: None,
        at: Point::ORIGIN,
    };
    let mut to = Edge {
        pos: (k_last, end),
        ..from
    };
    if let Some((kc, j, x, w)) = head {
        let (v, t_in, t_out, len_in) = frame(src, j);
        // The band's own corner is level with these on the two segments'
        // lines.
        let (on, back) = (v + w.e * t_in, v - w.e * t_out);
        let place = w.place(x, w.end_before, w.end_after, eps);
        to.place = Some(place);
        to.frame = Some((kc, v, t_in, t_out, len_in));
        // The dash stops level with the band's corner: at the vertex, with
        // a straight stretch on from there, or short of it.
        to.pos = (kc - 1, len_in + w.e.min(0.0));
        to.at = on;
        match place {
            Place::Near(along) => to.pos = (kc - 1, len_in + along),
            Place::Ext(along) => {
                to.ext = Some(v + along * t_in);
                to.at = v + along * t_in;
            }
            Place::Fill(depth) => {
                to.ext = (w.e > 0.0).then_some(on);
                to.sweep = Some(Sweep { depth, away: t_out });
            }
            Place::Emerge(past) => {
                to.ext = (w.e > 0.0).then_some(on);
                to.sweep = Some(Sweep {
                    depth: w.a,
                    away: t_out,
                });
                to.extra = Some((back, back + past * t_out));
            }
            Place::Far(along) => to.pos = (kc, along),
        }
    }
    if let Some((kc, j, y, w)) = tail {
        let (v, t_in, t_out, len_in) = frame(src, j);
        let (on, back) = (v + w.e * t_in, v - w.e * t_out);
        // A start goes the other way: seen from the far segment.
        let place = w.place(-y, w.start_after, w.start_before, eps);
        from.place = Some(place);
        from.frame = Some((kc, v, t_in, t_out, len_in));
        from.pos = (kc, (-w.e).max(0.0));
        from.at = back;
        match place {
            Place::Near(along) => from.pos = (kc, -along),
            Place::Ext(along) => {
                from.ext = Some(v - along * t_out);
                from.at = v - along * t_out;
            }
            Place::Fill(depth) => {
                from.ext = (w.e > 0.0).then_some(back);
                from.sweep = Some(Sweep { depth, away: -t_in });
            }
            Place::Emerge(past) => {
                from.ext = (w.e > 0.0).then_some(back);
                from.sweep = Some(Sweep {
                    depth: w.a,
                    away: -t_in,
                });
                from.extra = Some((on - past * t_in, on));
            }
            Place::Far(along) => from.pos = (kc - 1, len_in - along),
        }
    }
    // Both edges on one straight stretch beside a corner: the dash is that
    // stretch, and the edge that would be a piece of band beside the dash
    // is the dash's own. That is a start still short of the band's corner
    // on the near segment's line with the end no further than that corner,
    // or an end coming out along the far segment's line with the start on
    // that line already. On the outside of a turn such a stretch is off
    // the path. On the inside it is a piece of a straight segment.
    let mut line = None;
    if let (Some(Place::Emerge(_)), Some((kc, v, t_in, _, len_in)), Some((p0, _))) =
        (from.place, from.frame, from.extra)
    {
        let same = to.frame.is_some_and(|f| f.0 == kc);
        let p1 = match to.place {
            Some(Place::Ext(_) | Place::Fill(_) | Place::Emerge(_)) if same => Some(to.at),
            _ if to.pos.0 == kc - 1 => Some(v - (len_in - to.pos.1) * t_in),
            _ => None,
        };
        if let Some(p1) = p1 {
            (from.sweep, from.extra) = (None, None);
            line = Some((p0, p1, t_in));
        }
    }
    if line.is_none() {
        if let (Some(Place::Emerge(_)), Some((kc, v, _, t_out, _)), Some((_, p1))) =
            (to.place, to.frame, to.extra)
        {
            let same = from.frame.is_some_and(|f| f.0 == kc);
            let p0 = match from.place {
                Some(Place::Ext(_) | Place::Fill(_)) if same => Some(from.at),
                _ if from.pos.0 == kc => Some(v + from.pos.1 * t_out),
                _ => None,
            };
            if let Some(p0) = p0 {
                (to.sweep, to.extra) = (None, None);
                line = Some((p0, p1, t_out));
            }
        }
    }
    if let Some((p0, p1, along)) = line {
        if (p1 - p0).dot(along) <= eps {
            return out;
        }
        group.clear();
        group.push(PathEl::MoveTo(p0));
        group.push(PathEl::LineTo(p1));
        *span = None;
        return Swept {
            sweeps: [from.sweep, to.sweep],
            ext: [None, None],
            extras: [from.extra, to.extra],
            moved: [true, true],
            off_path: true,
        };
    }
    // A place at an end of its segment is the vertex there, counted to the
    // segment the dash has a piece of.
    let (mut a, mut b) = (from.pos, to.pos);
    if !on_piece(a.0) || !on_piece(b.0) {
        return out;
    }
    if a.1 >= src.len(seg_of(a.0)) - eps {
        a = (a.0 + 1, 0.0);
    }
    if b.1 <= eps {
        b = (b.0 - 1, f64::INFINITY);
    }
    if !on_piece(a.0) || !on_piece(b.0) {
        return out;
    }
    a.1 = a.1.max(0.0);
    b.1 = b.1.min(src.len(seg_of(b.0)));
    if a.0 > b.0 || (a.0 == b.0 && b.1 - a.1 <= eps) {
        return out;
    }
    // The dash's pieces, cut again from where it starts now to where it
    // ends.
    let piece = |src: &mut SourceSegs, j: usize, lo: f64, hi: f64| -> (Point, PathEl, f64, f64) {
        let seg = src.segs[j];
        let (t0, t1) = (src.param(j, lo), src.param(j, hi));
        if t0 <= 0.0 && t1 >= 1.0 {
            return (seg.start(), crate::expand::seg_el(&seg), 0.0, 1.0);
        }
        if let PathSeg::Line(l) = seg {
            let at = |t: f64| {
                if t <= 0.0 {
                    l.p0
                } else if t >= 1.0 {
                    l.p1
                } else {
                    l.eval(t)
                }
            };
            (at(t0), PathEl::LineTo(at(t1)), t0, t1)
        } else {
            let cut = seg.subsegment(t0..t1);
            (cut.start(), crate::expand::seg_el(&cut), t0, t1)
        }
    };
    group.clear();
    let (mut at, mut t_first, mut t_last) = (Point::ORIGIN, 0.0, 1.0);
    for k in a.0..=b.0 {
        let j = seg_of(k);
        let lo = if k == a.0 { a.1 } else { 0.0 };
        let hi = if k == b.0 { b.1 } else { src.len(j) };
        let (start, el, t0, t1) = piece(src, j, lo, hi);
        if k == a.0 {
            group.push(PathEl::MoveTo(start));
            (at, t_first) = (start, t0);
        }
        if k == b.0 {
            t_last = t1;
        }
        group.push(el);
    }
    *span = Some(Span {
        at,
        first: seg_of(a.0),
        start: a.1,
        more: b.0 - a.0,
        end: b.1,
        t0: t_first,
        t1: t_last,
    });
    Swept {
        sweeps: [from.sweep, to.sweep],
        ext: [from.ext, to.ext],
        extras: [from.extra, to.extra],
        moved: [tail.is_some(), head.is_some()],
        off_path: false,
    }
}

/// The dashes of `els` as separate element runs, each led by its `MoveTo`.
fn dash_groups(els: &[PathEl], offset: f64, pattern: &[f64]) -> Vec<Vec<PathEl>> {
    let mut groups: Vec<Vec<PathEl>> = Vec::new();
    let mut stash = Vec::new();
    for el in crate::dasher::dash(non_degenerate(els), offset, pattern, &mut stash, None, None) {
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
/// the dasher begins with a dash it stashes for the seam. This copies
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

/// Drop the elements the dasher could not place.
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
/// [`crate::dasher::dash`] walks the element stream by arc length. A zero-length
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
        .map(|seg| (seg, crate::dasher::arclen(&seg)))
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
            let t = Meter::new(seg).param(local);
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
            out.start_at(mid - ht - hn);
            out.line(mid + ht - hn);
            out.line(mid + ht + hn);
            out.line(mid - ht + hn);
            out.close();
        }
        Cap::Butt => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::style::DashStyle;

    /// The dasher says where each dash lies as it cuts it, and says what
    /// finding the dash again from its pieces finds: the same segment, the
    /// same number of pieces, the same distances along. That has to hold
    /// for the dash held back at the start of a subpath, which comes out
    /// last, and for the one that runs over the seam of a closed subpath.
    #[test]
    fn the_dasher_places_dashes_where_they_are_found() {
        let mut open = BezPath::new();
        open.move_to((0.0, 0.0));
        for p in [
            (40.0, 3.0),
            (55.0, 40.0),
            (20.0, 70.0),
            (90.0, 71.5),
            (120.0, 20.0),
        ] {
            open.line_to(p);
        }
        let mut closed = open.clone();
        closed.close_path();
        let mut curved = BezPath::new();
        curved.move_to((0.0, 0.0));
        curved.curve_to((30.0, 40.0), (70.0, 40.0), (100.0, 0.0));
        curved.line_to((100.0, 60.0));
        curved.quad_to((50.0, 110.0), (0.0, 60.0));
        curved.close_path();
        let circle = kurbo::Circle::new((50.0, 50.0), 40.0).to_path(1e-3);
        let params = BandParams {
            d_left: 2.0,
            d_right: 2.0,
            join: Join::Miter,
            miter_limit: 4.0,
            start_cap: Cap::Butt,
            end_cap: Cap::Butt,
            tolerance: 0.25,
            join_thresh: 0.1,
            crossings: &[],
            crossing_eps: 0.0,
            raw_offset: false,
        };
        let patterns: [&[f64]; 5] = [
            &[12.0, 6.0],
            &[5.0],
            &[30.0, 2.0, 1.0, 2.0],
            &[400.0, 3.0],
            &[7.0, 0.0, 3.0, 2.0],
        ];
        let (mut dashes_seen, mut over_the_seam) = (0, 0);
        for (i, path) in [open, closed, curved, circle].iter().enumerate() {
            let els = path.elements();
            let wrap = matches!(els.last(), Some(PathEl::ClosePath));
            let eps = crate::normalize::RESOLUTION * crate::normalize::extent(els);
            for pattern in patterns {
                for offset in [0.0, 3.7, 11.0, -41.3, 250.25] {
                    let mut src = SourceSegs::new(els, wrap, &params, eps, false, false, false);
                    let n = src.segs.len();
                    let (mut stash, mut spans) = (Vec::new(), Vec::new());
                    let mut dashes = crate::dasher::dash(
                        non_degenerate(els),
                        offset,
                        pattern,
                        &mut stash,
                        Some(&mut spans),
                        None,
                    );
                    let mut group: Vec<PathEl> = Vec::new();
                    let mut check = |group: &[PathEl], span: Option<Span>| {
                        let label = alloc::format!("path {i}, {pattern:?} at {offset}: {group:?}");
                        // A ring has no start to place, and a dash too
                        // short to find is not asked about either.
                        if group.contains(&PathEl::ClosePath) || group_len(group) <= eps {
                            return;
                        }
                        let found = locate(group, &mut src, eps);
                        let said = placed(span, n);
                        let (Some(found), Some(said)) = (found, said) else {
                            panic!("{label}: found {found:?}, said {said:?}");
                        };
                        assert_eq!(
                            span.map(|s| PathEl::MoveTo(s.at)),
                            group.first().copied(),
                            "{label}"
                        );
                        assert_eq!((said.0, said.2), (found.0, found.2), "{label}");
                        assert!(
                            (said.1 - found.1).abs() < 1e-7,
                            "{label}: start {} against {}",
                            said.1,
                            found.1
                        );
                        assert!(
                            (said.3 - found.3).abs() < 1e-7,
                            "{label}: end {} against {}",
                            said.3,
                            found.3
                        );
                        dashes_seen += 1;
                        over_the_seam += usize::from(said.0 as isize + said.2 >= n as isize);
                    };
                    while let Some(el) = dashes.next() {
                        if matches!(el, PathEl::MoveTo(_)) && !group.is_empty() {
                            let span = dashes.span();
                            check(&group, span);
                            group.clear();
                        }
                        group.push(el);
                    }
                    if !group.is_empty() {
                        let span = dashes.span();
                        check(&group, span);
                    }
                }
            }
        }
        assert!(dashes_seen > 500, "only {dashes_seen} dashes compared");
        assert!(
            over_the_seam > 10,
            "only {over_the_seam} dashes over a seam"
        );
    }

    /// A point on a cubic is on it: `foot` finds no distance to speak of,
    /// where the distance kurbo reports to its fitted quadratics is past
    /// the resolution a dash is matched to its segment by (2e-7 here).
    #[test]
    fn foot_settles_on_the_curve() {
        let seg = PathSeg::Cubic(kurbo::CubicBez::new(
            (50.0, 150.0),
            (100.0, 60.0),
            (200.0, 60.0),
            (250.0, 150.0),
        ));
        for i in 0..=1000 {
            let t = f64::from(i) / 1000.0;
            let (at, off) = foot(&seg, seg.eval(t), 200.0);
            assert!(off < 1e-10, "t = {t}: {off:e} off the curve");
            assert!((at - t).abs() < 1e-9, "t = {t}: found {at}");
        }
    }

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

    fn fits(path: &BezPath, pattern: impl IntoIterator<Item = f64>) -> bool {
        let style = DashStyle::from_pattern(pattern);
        within_ceiling(&sanitize(&style).unwrap(), path.elements())
    }

    /// The length one dash and its gap have when a path `len` long is cut
    /// into `share` of the dashes there may be.
    fn pitch(len: f64, share: f64) -> f64 {
        len / (crate::style::MAX_DASHES as f64 * share)
    }

    /// The ceiling is on the dashes of the pattern, however it is written:
    /// one dash and a gap, several, an odd number of entries (which repeat
    /// with dashes and gaps swapped), or dots.
    #[test]
    fn the_ceiling_counts_the_dashes_of_any_pattern() {
        let mut line = BezPath::new();
        line.move_to((0.0, 0.0));
        line.line_to((1000.0, 0.0));
        let (under, over) = (pitch(1000.0, 0.99), pitch(1000.0, 1.01));
        for (p, fit) in [(under, true), (over, false)] {
            assert_eq!(fits(&line, [0.5 * p, 0.5 * p]), fit);
            assert_eq!(fits(&line, [0.25 * p, 0.75 * p, 0.5 * p, 0.5 * p]), fit);
            assert_eq!(fits(&line, [0.5 * p]), fit);
            assert_eq!(fits(&line, [0.5 * p, 0.25 * p, 0.75 * p]), fit);
            assert_eq!(fits(&line, [0.0, p]), fit);
            assert_eq!(fits(&line, [p, 0.0]), fit);
        }
        // The shortest pattern there is, the longest, and nothing to dash.
        assert!(!fits(&line, [5e-324, 0.0]));
        assert!(fits(&line, [1e300, 1e300]));
        assert!(fits(&BezPath::new(), [1e-9, 1e-9]));
    }

    /// The count is over the whole path: its subpaths together, the line
    /// that closes one, and curves by their own length, not by their
    /// control polygons'.
    #[test]
    fn the_ceiling_counts_along_the_whole_path() {
        let dashed = |path: &BezPath, len: f64| {
            let (under, over) = (pitch(len, 0.99), pitch(len, 1.01));
            (
                fits(path, [0.5 * under, 0.5 * under]),
                fits(path, [0.5 * over, 0.5 * over]),
            )
        };

        let mut two = BezPath::new();
        for y in [0.0, 50.0] {
            two.move_to((0.0, y));
            two.line_to((500.0, y));
        }
        assert_eq!(dashed(&two, 1000.0), (true, false));

        // Its closing side is five twelfths of this triangle.
        let mut triangle = BezPath::new();
        triangle.move_to((0.0, 0.0));
        triangle.line_to((300.0, 0.0));
        triangle.line_to((300.0, 400.0));
        triangle.close_path();
        assert_eq!(dashed(&triangle, 1200.0), (true, false));

        // An arch much shorter than its control polygon.
        let arch = kurbo::CubicBez::new((0.0, 0.0), (0.0, 900.0), (300.0, 900.0), (300.0, 0.0));
        let len = kurbo::ParamCurveArclen::arclen(&arch, 1e-9);
        assert!(len < 0.9 * 2100.0, "{len}");
        let mut curve = BezPath::new();
        curve.move_to(arch.p0);
        curve.curve_to(arch.p1, arch.p2, arch.p3);
        assert_eq!(dashed(&curve, len), (true, false));
    }
}
