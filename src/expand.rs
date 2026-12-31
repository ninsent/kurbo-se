// Copyright 2026 the kurbo-se Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Asymmetric stroke band expansion.
//!
//! A re-derivation of kurbo's private stroke machinery (`stroke.rs`,
//! `StrokeCtx`), generalized from symmetric `±width/2` offsets to
//! independent per-side distances `(d_left, d_right)`:
//!
//! - the left boundary accumulates points offset by `−d_left·n̂`,
//! - the right boundary accumulates points offset by `+d_right·n̂`,
//!
//! where `n̂ = t̂.turn_90()` is the unit right normal in Y-down coordinates.
//! `(w/2, w/2)` reproduces centered stroking. `(0, w)` or `(w, 0)` makes one
//! boundary the source path itself, copied exactly.
//!
//! Four deliberate differences from kurbo's stroker:
//!
//! - Join and cap arcs honor the caller's tolerance. kurbo hardcodes `1e-3`
//!   there, marked `TODO: scale` upstream.
//! - A boundary at distance `0` copies source segments verbatim instead of
//!   calling the offsetter, and emits no join: its corner is the joint.
//! - Round start caps are followed by an explicit `ClosePath`.
//! - An open run's band on one side of the path does not cancel itself
//!   where it is wider than the path's radius of curvature: what it sweeps
//!   past the centers of curvature goes out as outlines of its own (see
//!   [`crate::fold`]).
//!
//! The output is meaningful only under the nonzero winding rule.
//!
//! # Dash edges at corners
//!
//! [`Band::run_dash`] expands one dash. Where an edge of the dash is going
//! round a corner, the run arrives covering the corner's whole window, and
//! the band cuts it back to that edge's [`Pivot`]: a straight cut between
//! its inner and outer edge, which the solid stroke shares. The inner side
//! first goes straight across the inner corner, where the two inner edges
//! meet. The cut's inner end then lands on that edge, and its outer end
//! where the turned cut meets the outer edge, join included. A round or
//! square cap on such an edge is the usual one, as wide as the band,
//! turned with the cut and set where the band's middle crosses it. The
//! rest of a slanted cut is butt. A round cap stretched over the whole of
//! it would bulge out of the stroke.
//!
//! A centered band with round dash caps turns no cut. Its dash keeps the
//! round ends it has along a straight stretch, each the half circle about
//! a point of the path. No join's outline lets that out of the stroke but
//! a bevel's, and a cap within reach of a bevel stops at the bevel's edge
//! ([`Rounding`]).
//!
//! At a miter a round end goes into the corner, for a centered band and
//! for one that lies on the outside of the turn. The dash stops at the
//! band's own corner, and its cap is the round end gone straight on from
//! there, as far as the miter's far edge lets it ([`swept_cap`]): cut off
//! more and more until the miter's point is all of it. Until the dash
//! reaches the corner there is no miter, and once the dash has turned the
//! corner the miter is whole, so nothing about the corner itself changes
//! shape. The dasher moves the dash's edges for this and says how deep the
//! cap is ([`Sweep`]). A band on the inside of a turn between straight
//! segments does the same with the point it has there, which is the
//! path's own corner: seen from the band's middle line that is a miter
//! too.
//!
//! For any dash, the inner side of a bevel or round join routes through
//! the vertex wherever a piece beside it is shorter than half the width.
//! The direct route cuts a notch into the strip on the other side, which
//! only a strip at least that long covers.

use core::f64::consts::{FRAC_PI_2, PI};
use core::ops::Range;

use kurbo::common::solve_quadratic;
use kurbo::offset::{offset_cubic, offset_cubic_pair};
use kurbo::{
    Affine, BezPath, Cap, CubicBez, Join, Line, ParamCurve, ParamCurveArclen, ParamCurveDeriv,
    PathEl, PathSeg, Point, QuadBez, Vec2,
};

use crate::fold::Folds;
use crate::math;

/// Building a path without leaving this crate.
///
/// kurbo's `BezPath::push`, and with it `move_to`, `line_to` and the rest,
/// is compiled in kurbo and called from here: one call for every element
/// of every outline. Its `Extend` is generic, so it is compiled here and
/// the element is written in place.
pub(crate) trait Draw {
    /// Append `el`.
    fn put(&mut self, el: PathEl);

    /// Append a `MoveTo`.
    #[inline(always)]
    fn start_at(&mut self, p: Point) {
        self.put(PathEl::MoveTo(p));
    }

    /// Append a `LineTo`.
    #[inline(always)]
    fn line(&mut self, p: Point) {
        self.put(PathEl::LineTo(p));
    }

    /// Append a `QuadTo`.
    #[inline(always)]
    fn quad(&mut self, p1: Point, p2: Point) {
        self.put(PathEl::QuadTo(p1, p2));
    }

    /// Append a `CurveTo`.
    #[inline(always)]
    fn curve(&mut self, p1: Point, p2: Point, p3: Point) {
        self.put(PathEl::CurveTo(p1, p2, p3));
    }

    /// Append a `ClosePath`.
    #[inline(always)]
    fn close(&mut self) {
        self.put(PathEl::ClosePath);
    }
}

impl Draw for BezPath {
    #[inline(always)]
    fn put(&mut self, el: PathEl) {
        self.extend(core::iter::once(el));
    }
}

/// An offset that stays within this fraction of the tolerance of one point
/// is drawn as a line to its end; see [`collapsed_offset`].
pub(crate) const COLLAPSE: f64 = 0.1;

/// The end of `c`'s offset, if the whole offset has collapsed to a point.
///
/// `s` is the signed distance along the curve's normal, and the offset
/// counts as collapsed when all of it stays within `eps` of where it
/// starts. That is the offset of an arc towards its centre by its own
/// radius: a rounded rectangle stroked inside by its corner radius, or
/// centered at twice that. The radius of a cubic arc wavers by a millionth
/// or so, so the true offset is a speck with cusps all along it, and
/// `offset_cubic` fits it with hundreds of pieces, each far below the
/// tolerance, which the region construction then has to cut against one
/// another. A 120 by 40 rectangle with corners of radius 8 took 2.9 ms at
/// that width against 5 µs just beside it, and came out as 1,238 elements.
///
/// Whether it has collapsed is read from points along the offset. A curve
/// whose offset starts and ends at one point with a long way round between
/// would need its curvature to leave the collapsing value and return
/// inside an eighth of the curve, which one cubic does not do while
/// holding that value at nine points.
#[inline]
pub(crate) fn collapsed_offset(c: &CubicBez, s: f64, eps: f64) -> Option<Point> {
    // Nearly every curve is ruled out here, from its control points alone.
    // The offset's ends are the curve's ends moved `s` along the normals
    // there, so they can only meet where the chord is no longer than
    // `|s|` times the difference of those normals: where the curve turns
    // enough, over its length, to be an arc of that radius. In squares,
    // and with the angle `θ` between the end tangents, that needs
    // `chord² <= 4 s² (1 - cos θ) + 2 eps²`, which is put here as a bound
    // on `cos θ` and tested without a root.
    let (t0, t1) = (c.p1 - c.p0, c.p3 - c.p2);
    let most = 1.0 - ((c.p3 - c.p0).hypot2() - 2.0 * eps * eps) / (4.0 * s * s);
    if most < 1.0 {
        let (dot, scale) = (t0.dot(t1), most * most * t0.hypot2() * t1.hypot2());
        let turns_enough = if most >= 0.0 {
            dot <= 0.0 || dot * dot <= scale
        } else {
            dot < 0.0 && dot * dot >= scale
        };
        if !turns_enough {
            return None;
        }
    }
    collapsed_end(c, s, eps)
}

/// The points of [`collapsed_offset`], for a curve its control points
/// have not ruled out. Kept out of line: next to no curve gets here.
#[inline(never)]
fn collapsed_end(c: &CubicBez, s: f64, eps: f64) -> Option<Point> {
    let deriv = c.deriv();
    let at = |t: f64| {
        let tan = deriv.eval(t).to_vec2();
        let hypot2 = tan.hypot2();
        (hypot2 > 0.0).then(|| c.eval(t) + tan.turn_90() * (s / math::sqrt(hypot2)))
    };
    let start = at(0.0)?;
    let end = at(1.0)?;
    let near = |p: Point| (p - start).hypot2() <= eps * eps;
    if !near(end) {
        return None;
    }
    for k in 1..8 {
        if !near(at(f64::from(k) / 8.0)?) {
            return None;
        }
    }
    Some(end)
}

/// Set on an inner mark (see `Band::inner_marks`) whose line healed a
/// joint that got no join, where the offsets may or may not cross.
pub(crate) const HEALED: u32 = 1 << 31;

/// Per-run parameters of the band expansion.
#[derive(Copy, Clone)]
pub(crate) struct BandParams<'c> {
    pub d_left: f64,
    pub d_right: f64,
    pub join: Join,
    pub miter_limit: f64,
    pub start_cap: Cap,
    pub end_cap: Cap,
    pub tolerance: f64,
    /// Join-omission threshold, `2·tolerance / (d_left + d_right)`. This is
    /// kurbo's `join_thresh` with `width = d_left + d_right`.
    pub join_thresh: f64,
    /// Self-intersection vertices of the piece's source subpath. At these
    /// corners a one-sided band on the outer side of the turn suppresses
    /// its join fan and routes through the vertex, so sibling lobes tile
    /// the crossing without invading each other's fill, as Figma does.
    pub crossings: &'c [Point],
    /// Match radius for `crossings`, scaled from the split accuracy.
    pub crossing_eps: f64,
    /// Emit the mathematically raw offset: no inner-side corner clip and no
    /// crossing-tip handling, so reflex corners keep their overshoot loops.
    /// The region pruner (see `region`) removes them by distance, which is
    /// exact where the local clip is only an approximation.
    pub raw_offset: bool,
}

impl BandParams<'_> {
    pub(crate) fn width(&self) -> f64 {
        self.d_left + self.d_right
    }

    /// Whether one of the band's edges is the path.
    fn one_sided(&self) -> bool {
        self.d_left == 0.0 || self.d_right == 0.0
    }

    fn at_crossing(&self, p: Point) -> bool {
        let e2 = self.crossing_eps * self.crossing_eps;
        self.crossings.iter().any(|c| (*c - p).hypot2() <= e2)
    }
}

/// A dash edge going round a corner, for [`Band::run_dash`].
///
/// Near a corner, a dash edge is a straight cut from the band's inner edge
/// to its outer one, and the dash is exactly the stretch of the solid
/// stroke behind it. The cut is square to the path until its inner end
/// reaches the pivot, the inner corner where the band's two inner edges
/// meet, `a` along the path either side of the vertex. It then turns about
/// the pivot until it is square to the path on the other side, its outer
/// end going round the join on the outer edge, and moves on from there.
/// The turn is eased so that the outer end keeps the speed it came with
/// at both ends of the turn and goes faster in between.
///
/// Where the band's inner edge is the path itself, `a` is 0 and the
/// pivot is the vertex. There the cut's end on the path stops at the
/// vertex for `dwell` while the cut turns, and then catches up with the
/// edge by the end of the window, speeding up and slowing down smoothly.
///
/// The run covers the corner's window, from `before` the vertex to `after`
/// it, and is cut at both ends of the window and at `±a`. Those cuts are
/// the marks below. The band cuts the run back to the edge.
#[derive(Copy, Clone, Debug, PartialEq)]
pub(crate) struct Pivot {
    /// The drawing elements of the run that start at the window's start,
    /// at `−a`, at `+a` and at the window's end, in that order. The run's
    /// own end, which has no element after it, is `usize::MAX`.
    pub marks: [usize; 4],
    /// Where the edge is along the path, from the vertex: negative before
    /// it.
    pub x: f64,
    /// Where the pivot is along the path, from the vertex.
    pub a: f64,
    /// How far the window reaches before and after the vertex.
    pub before: f64,
    pub after: f64,
    /// How long the cut's end stops at the vertex when `a` is 0.
    pub dwell: f64,
    /// Whether the band's left side is on the inside of the turn.
    pub inner_left: bool,
    /// The path's unit tangent at the window's start.
    pub t_start: Vec2,
    /// How far the path turns, signed like [`rotate`]: from the window's
    /// start to the vertex, at the vertex, and from there to the window's
    /// end.
    pub turns: [f64; 3],
    /// The path across the window: the pieces of the run between its
    /// first and last mark, at most four.
    pub path: [Option<PathSeg>; 4],
    /// The corner: its vertex, and the path's tangents into and out of it.
    pub vertex: Point,
    pub t_in: Vec2,
    pub t_out: Vec2,
}

impl Pivot {
    /// The inner edge's element count out of a pair of boundary counts.
    fn pick(&self, rec: (usize, usize)) -> usize {
        if self.inner_left { rec.0 } else { rec.1 }
    }

    /// The outer edge's element count out of the same pair.
    fn pick_outer(&self, rec: (usize, usize)) -> usize {
        if self.inner_left { rec.1 } else { rec.0 }
    }

    /// Where along the path the cut turns.
    fn turn_span(&self) -> (f64, f64) {
        if self.a > 0.0 {
            (-self.a, self.a)
        } else {
            (0.0, self.dwell)
        }
    }

    /// How far the cut at `y` along the path has turned from square at the
    /// window's start, for a band `width` wide. The path's own curve on
    /// either side turns it steadily; the corner turns it over the turn's
    /// span, so that its outer end, `width` from the pivot when the turn
    /// starts and ends, keeps the speed it has outside the turn.
    fn turned(&self, y: f64, width: f64) -> f64 {
        let (from, to) = self.turn_span();
        let [curve_in, corner, curve_out] = self.turns;
        let share = |y: f64, a: f64, b: f64| {
            if b > a {
                ((y - a) / (b - a)).clamp(0.0, 1.0)
            } else if y >= b {
                1.0
            } else {
                0.0
            }
        };
        let span = to - from;
        let corner_part = if span > 0.0 {
            let slope = if corner != 0.0 && width > 0.0 {
                (span / (width * math::abs(corner))).min(3.0)
            } else {
                1.0
            };
            corner * hermite(share(y, from, to), slope)
        } else if y >= to {
            corner
        } else {
            0.0
        };
        curve_in * share(y, -self.before, from) + corner_part + curve_out * share(y, to, self.after)
    }

    /// The path's unit direction at the window's start. Turned by
    /// [`Pivot::turned`], it is the way the cut faces.
    fn unit_start(&self) -> Vec2 {
        self.t_start * (1.0 / math::hypot(self.t_start.x, self.t_start.y))
    }

    /// Where the inner end of the cut at `y` along the path is, along the
    /// inner edge from the window's start, given that edge's lengths:
    /// `before` up to the stretch across the inner corner, `across` it and
    /// `after` it to the window's end. Outside the window it carries on at
    /// the edge's own pace.
    fn inner_at(&self, y: f64, [before, across, after]: [f64; 3]) -> f64 {
        let scaled = |len: f64, span: f64| if span > 0.0 { len / span } else { 1.0 };
        if y < -self.a {
            return before + (y + self.a) * scaled(before, self.before - self.a);
        }
        if self.a > 0.0 {
            if y <= self.a {
                return before + across * ((y + self.a) / (2.0 * self.a));
            }
            return before + across + (y - self.a) * scaled(after, self.after - self.a);
        }
        // Stop at the vertex, then catch up by the window's end.
        let catch = self.after - self.dwell;
        if y <= self.dwell {
            before
        } else if y <= self.after && catch > 0.0 {
            let t = (y - self.dwell) / catch;
            let caught = (y - self.dwell) + self.dwell * smooth(t);
            before + across + caught * scaled(after, self.after)
        } else {
            before + across + after + (y - self.after)
        }
    }

    /// Where the cut from `inner` to `outer` crosses the path. A one-sided
    /// band's end on the path is that end itself.
    fn on_path(&self, inner: Point, outer: Point) -> Point {
        let across = outer - inner;
        let len2 = across.hypot2();
        let mut best: Option<(f64, Point)> = None;
        for seg in self.path.iter().flatten() {
            let (ts, n) = line_crossings(seg, inner, across);
            for &t in &ts[..n] {
                let at = seg.eval(t);
                let along = (at - inner).dot(across) / len2;
                let miss = math::abs(along - 0.5);
                if (0.0..=1.0).contains(&along) && best.is_none_or(|(m, _)| miss < m) {
                    best = Some((miss, at));
                }
            }
        }
        best.map_or(inner.midpoint(outer), |(_, at)| at)
    }
}

/// What a dash with round caps needs at miter and bevel corners where it
/// turns no cut, for [`Band::run_dash`]. See the module docs.
#[derive(Copy, Clone, Default)]
pub(crate) struct Rounding {
    /// For the start and the end cap, how far it has gone into the miter of
    /// the corner the dash starts or ends in.
    pub sweeps: [Option<Sweep>; 2],
    /// For the start and the end cap, the bevel chord of the corner the cap
    /// faces, where that corner is within the cap's reach.
    pub chords: [Option<(Point, Point)>; 2],
}

/// A round cap gone on into a miter: the dash stops at the band's own
/// corner, where its middle line turns, and its cap has kept going
/// straight, `depth` past there, as far as the miter lets it. See
/// [`swept_cap`].
///
/// A centered band's corner is the path's vertex. A band on the outside of
/// the turn has its corner further on, so its dash arrives there along a
/// straight stretch off the path. One on the inside has it short of the
/// vertex, and its dash stops there.
#[derive(Copy, Clone, Debug)]
pub(crate) struct Sweep {
    /// How far past the band's corner the cap's center is: from 0, the
    /// usual cap about the corner, to `(w/2)·tan(θ/2)` for a band `w` wide
    /// and a turn of `θ`, where the miter is whole.
    pub depth: f64,
    /// The unit direction from the corner along the segment on its other
    /// side, the one the dash is not on.
    pub away: Vec2,
}

/// An inner corner cut by [`Band::inner_clip`], and what undoes the cut.
#[derive(Copy, Clone)]
struct Corner {
    /// Whether it is on the left boundary.
    left: bool,
    /// The first element of the offset that leads into the corner.
    from: usize,
    /// The element that ends at the cut, and the one it was before if it is
    /// not there for the cut alone.
    cut: usize,
    was: Option<PathEl>,
}

/// What lets a dash's curves be cut from the fitted offsets of the whole
/// segments they are pieces of, for [`Band::run_dash`]; see [`crate::fit`].
pub(crate) struct Whole<'a> {
    pub fits: &'a mut crate::fit::Fits,
    /// For each element of the dash, the segment it is a piece of and the
    /// parameters it runs between.
    pub from: &'a [crate::fit::From],
}

/// Hermite from 0 to 1 over `[0, 1]` with slope `m` at both ends.
fn hermite(t: f64, m: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    let (t2, t3) = (t * t, t * t * t);
    m * (t3 - 2.0 * t2 + t) + (3.0 * t2 - 2.0 * t3) + m * (t3 - t2)
}

/// `3t² − 2t³` on `[0, 1]`: from 0 to 1, flat at both ends.
fn smooth(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Working state of one expansion run. Buffers are borrowed from the
/// caller's context so repeated runs reuse allocations.
pub(crate) struct Band<'a> {
    pub(crate) p: BandParams<'a>,
    left: &'a mut BezPath,
    right: &'a mut BezPath,
    /// Where an offset is worked out before a boundary takes it. Two, for
    /// the two sides of a centered band, which are offset in one pass.
    scratch: &'a mut [BezPath; 2],
    out: &'a mut BezPath,
    start_pt: Point,
    start_tan: Vec2,
    /// Unit right normal at the subpath start (for the start cap).
    start_norm: Vec2,
    last_pt: Point,
    last_tan: Vec2,
    /// When set, `finish_*` computes joins and reanchoring but emits
    /// nothing, leaving the boundary accumulators intact. The region
    /// construction uses this to read a raw offset boundary directly.
    pub(crate) suppress_finish: bool,
    /// Where to note the inner corners of a raw offset, as the index of
    /// the element that connects the two offsets across each. The region
    /// construction cuts the corner there (see `region`). The left
    /// boundary's, and the right's: a band that offsets both sides raw
    /// notes each side's corners apart.
    pub(crate) inner_marks: [Option<&'a mut alloc::vec::Vec<u32>>; 2],
    /// Whether the joint the band last passed got no join, for turning too
    /// little.
    unjoined: bool,
    /// The inner corner the band last cut, until the next offset is there
    /// to say where it is; see [`Band::meet`].
    corner: Option<Corner>,
    /// How many elements the left and right boundaries held where the last
    /// drawing element's offsets start, and that element if it is a curve.
    offsets_from: (usize, usize),
    last_curve: Option<CubicBez>,
    /// Set while [`Band::run_dash`] runs.
    dash: bool,
    /// The dash's start and end edges where they are going round a
    /// corner; see [`Band::run_dash`]. Borrowed: a pivot is several
    /// hundred bytes, and a band is made for every dash.
    pivots: [Option<&'a Pivot>; 2],
    /// Set by [`Band::run_dash`] for a dash with round caps that turns no
    /// cut at a miter or a bevel.
    rounding: Rounding,
    /// For each of those, how many elements the left and right boundaries
    /// held when the run reached each of the pivot's marks.
    marked: [[(usize, usize); 4]; 2],
    /// Drawing elements expanded so far in the current subpath.
    drawn: usize,
    /// The index of the drawing element whose leading join is being
    /// emitted, while `do_join` runs between two elements.
    boundary: Option<usize>,
    /// Chords of the drawing elements on either side of `boundary`. Their
    /// lengths are only asked for at a dash's bevel and round joins.
    prev_chord: Vec2,
    next_chord: Vec2,
    /// The fitted offsets of the dash's segments, where its curves are cut
    /// from them (see [`crate::fit`]), and whether any was.
    whole: Option<Whole<'a>>,
    whole_cut: bool,
    /// Where the edge off the path of a one-sided band runs backwards, for
    /// [`Band::unfold_with`].
    folds: Option<&'a mut Folds>,
}

impl<'a> Band<'a> {
    pub(crate) fn new(
        p: BandParams<'a>,
        left: &'a mut BezPath,
        right: &'a mut BezPath,
        scratch: &'a mut [BezPath; 2],
        out: &'a mut BezPath,
    ) -> Self {
        // Nearly always empty already, and kurbo's `truncate` is a call.
        if !left.elements().is_empty() {
            left.truncate(0);
        }
        if !right.elements().is_empty() {
            right.truncate(0);
        }
        Band {
            p,
            left,
            right,
            scratch,
            out,
            start_pt: Point::ORIGIN,
            start_tan: Vec2::ZERO,
            start_norm: Vec2::ZERO,
            last_pt: Point::ORIGIN,
            last_tan: Vec2::ZERO,
            suppress_finish: false,
            inner_marks: [None, None],
            unjoined: false,
            corner: None,
            offsets_from: (0, 0),
            last_curve: None,
            dash: false,
            pivots: [None, None],
            rounding: Rounding::default(),
            marked: [[(0, 0); 4]; 2],
            drawn: 0,
            boundary: None,
            prev_chord: Vec2::ZERO,
            next_chord: Vec2::ZERO,
            whole: None,
            whole_cut: false,
            folds: None,
        }
    }

    /// Have the band, of an open run, not cancel itself where it is wider
    /// than the path's radius of curvature. `folds` is working storage.
    #[inline]
    pub(crate) fn unfold_with(&mut self, folds: &'a mut Folds) {
        folds.clear();
        self.folds = Some(folds);
    }

    /// Expand one dash: a single open run, cut from a longer path, as
    /// [`Band::run`] does, except that the inner side of a bevel or round
    /// join routes through the vertex wherever a piece beside it is shorter
    /// than half the width (see the module docs).
    ///
    /// `pivots` holds the dash's start and end edges where they are going
    /// round a corner. The run then covers that corner's whole window, and
    /// the band cuts it back to the edge's pivoting cut (see [`Pivot`]).
    ///
    /// `rounding` is set for a dash whose round caps go into a miter or
    /// stop at a bevel instead of pivoting (see the module docs).
    pub(crate) fn run_dash(
        &mut self,
        els: &[PathEl],
        pivots: [Option<&'a Pivot>; 2],
        rounding: Rounding,
        whole: Option<Whole<'a>>,
    ) {
        self.dash = true;
        self.pivots = pivots;
        self.rounding = rounding;
        self.whole = whole;
        if pivots[0].is_some() || pivots[1].is_some() {
            self.marked = [[(0, 0); 4]; 2];
        }
        self.run(els.iter().copied());
        self.dash = false;
        self.pivots = [None, None];
        self.rounding = Rounding::default();
        self.whole = None;
    }

    /// Expand a stream of path elements. One or more subpaths, all sharing
    /// this band's caps. Mirrors kurbo's `stroke_undashed` loop.
    ///
    /// Degenerate input: underflow-scale segments, which have no
    /// normalizable tangent, are dropped by `normalize::collect_canonical`
    /// before any element stream reaches here. The exact-equality checks
    /// below therefore only need to catch the exactly coincident points
    /// that dashing produces, since a zero-length dash arrives as a
    /// `MoveTo p, LineTo p` pair. The closing chord is synthesized here,
    /// after canonicalization, so it can still be subnormal and gets the
    /// underflow-aware gate.
    pub(crate) fn run(&mut self, els: impl IntoIterator<Item = PathEl>) {
        for (ix, el) in els.into_iter().enumerate() {
            let p0 = self.last_pt;
            match el {
                PathEl::MoveTo(p) => {
                    self.finish_open();
                    self.start_pt = p;
                    self.last_pt = p;
                    self.drawn = 0;
                    self.whole_cut = false;
                }
                PathEl::LineTo(p1) => {
                    if p1 != p0 {
                        let tangent = p1 - p0;
                        self.join_into(tangent, p1 - p0);
                        self.last_tan = tangent;
                        self.do_line(tangent, p1);
                    }
                }
                PathEl::QuadTo(p1, p2) => {
                    if p1 != p0 || p2 != p0 {
                        let q = QuadBez::new(p0, p1, p2);
                        let (tan0, tan1) = tangents(&PathSeg::Quad(q));
                        self.join_into(tan0, p2 - p0);
                        self.lead_into(q.raise());
                        self.do_curve(q.raise(), ix);
                        self.last_tan = tan1;
                    }
                }
                PathEl::CurveTo(p1, p2, p3) => {
                    if p1 != p0 || p2 != p0 || p3 != p0 {
                        let c = CubicBez::new(p0, p1, p2, p3);
                        let (tan0, tan1) = tangents(&PathSeg::Cubic(c));
                        self.join_into(tan0, p3 - p0);
                        self.lead_into(c);
                        self.do_curve(c, ix);
                        self.last_tan = tan1;
                    }
                }
                PathEl::ClosePath => {
                    if (self.start_pt - p0).hypot2() > 0.0 {
                        let tangent = self.start_pt - p0;
                        self.join_into(tangent, tangent);
                        self.last_tan = tangent;
                        self.do_line(tangent, self.start_pt);
                    }
                    self.finish_closed();
                }
            }
        }
        self.finish_open();
    }

    /// The join leading into the next drawing element, whose end lies
    /// `chord` from its start. Tracks which element boundary the join sits
    /// on, and records the boundaries where a pivot asks for it, for
    /// [`Band::run_dash`].
    fn join_into(&mut self, tan0: Vec2, chord: Vec2) {
        self.next_chord = chord;
        let i = self.drawn;
        self.boundary = Some(i);
        self.corner = None;
        self.do_join(tan0);
        self.mark(i);
        self.offsets_from = (self.left.elements().len(), self.right.elements().len());
        self.boundary = None;
        self.prev_chord = chord;
        self.drawn += 1;
    }

    /// Before the curve `c` is offset: leave the inner corner that leads
    /// into it as it was cut, if the curve's offset may turn back; see
    /// [`Band::meet`].
    fn lead_into(&mut self, c: CubicBez) {
        if let Some(corner) = self.corner {
            let d = if corner.left {
                -self.p.d_left
            } else {
                self.p.d_right
            };
            if !runs_forwards(&c, d) {
                self.corner = None;
            }
        }
        self.last_curve = Some(c);
    }

    /// Record the boundaries' lengths for every pivot mark at drawing
    /// element `i`.
    fn mark(&mut self, i: usize) {
        let lens = (self.left.elements().len(), self.right.elements().len());
        for (pivot, marked) in self.pivots.iter().zip(&mut self.marked) {
            if let Some(pivot) = pivot {
                for (&m, rec) in pivot.marks.iter().zip(marked.iter_mut()) {
                    if m == i {
                        *rec = lens;
                    }
                }
            }
        }
    }

    /// Unit right normal of a tangent.
    fn unit_norm(tan: Vec2) -> Vec2 {
        let h = tan.hypot();
        if h == 0.0 {
            // The run() gates keep degenerate segments out, but a tangent
            // can still underflow through the curve fallbacks when every
            // control point clusters below about 1e-162. No direction is
            // recoverable there. A zero normal collapses the offset onto
            // the path, which is winding-neutral, instead of dividing by
            // zero and poisoning the output.
            return Vec2::ZERO;
        }
        tan.turn_90() * (1.0 / h)
    }

    fn do_line(&mut self, tangent: Vec2, p1: Point) {
        let n = Self::unit_norm(tangent);
        self.last_curve = None;
        // Between two lines the corner is cut exactly.
        if let Some(corner) = self.corner.filter(|c| c.was.is_none() || c.cut != c.from) {
            let d = if corner.left {
                -self.p.d_left
            } else {
                self.p.d_right
            };
            self.scratch[0].truncate(0);
            self.scratch[0].start_at(self.last_pt + d * n);
            self.scratch[0].line(p1 + d * n);
            self.meet(corner.left, 0);
        }
        self.left.line(p1 - self.p.d_left * n);
        self.right.line(p1 + self.p.d_right * n);
        self.last_pt = p1;
    }

    /// Offset the curve `c`, element `ix` of the stream: from the fitted
    /// offset of the whole segment it is a piece of, where there is one,
    /// and on its own otherwise.
    fn do_curve(&mut self, c: CubicBez, ix: usize) {
        if self.whole.is_some() {
            // A whole fit is for offsets that do not turn back, and the
            // segment is only looked at in three places for that.
            let d = self.p.d_right - self.p.d_left;
            let folds = match &mut self.folds {
                Some(folds) if self.p.one_sided() => folds.has(&c, d),
                _ => false,
            };
            if !folds && self.cut_whole(c, ix) {
                return;
            }
        }
        self.do_cubic(c);
    }

    /// [`Band::do_whole`] with the fits the band holds: whether it drew.
    #[inline(never)]
    fn cut_whole(&mut self, c: CubicBez, ix: usize) -> bool {
        let Some(mut whole) = self.whole.take() else {
            return false;
        };
        let done = self.do_whole(&mut whole, c, ix).is_some();
        self.whole = Some(whole);
        done
    }

    /// Give both boundaries their stretch of the whole segment's fitted
    /// offsets, between the cuts at the piece's two ends. `None`, with
    /// nothing drawn, where the segment is not fitted whole or a cut is
    /// not found.
    fn do_whole(&mut self, whole: &mut Whole<'a>, c: CubicBez, ix: usize) -> Option<()> {
        let &(j, t0, t1) = whole.from.get(ix)?;
        if j == crate::fit::NO_SEGMENT {
            return None;
        }
        let (tan0, tan1) = tangents(&PathSeg::Cubic(c));
        let tolerance = self.p.tolerance;
        let sides = [-self.p.d_left, self.p.d_right];
        let mut cuts = [None; 2];
        for (side, &d) in sides.iter().enumerate() {
            if d == 0.0 {
                continue;
            }
            let fit = whole
                .fits
                .side(j as usize, side, d, tolerance, &mut self.scratch[0])?;
            let (start, end) = whole.fits.ends(fit);
            let a = if t0 <= 0.0 {
                start
            } else {
                whole.fits.cut(fit, t0, c.p0, tan0, d, tolerance)?
            };
            let b = if t1 >= 1.0 {
                end
            } else {
                whole.fits.cut(fit, t1, c.p3, tan1, d, tolerance)?
            };
            if b < a {
                return None;
            }
            cuts[side] = Some((fit, a, b));
        }
        for (side, cut) in cuts.into_iter().enumerate() {
            if let Some((fit, a, b)) = cut {
                whole.fits.write(fit, a, b, &mut self.scratch[0]);
                self.meet(side == 0, 0);
            }
            let boundary = if side == 0 {
                &mut *self.left
            } else {
                &mut *self.right
            };
            if cut.is_none() {
                // The band's edge on the path is the path.
                boundary.curve(c.p1, c.p2, c.p3);
                continue;
            }
            let els = self.scratch[0].elements();
            let Some(PathEl::MoveTo(start)) = els.first().copied() else {
                continue;
            };
            if let [PathEl::MoveTo(_)] = boundary.elements() {
                // The dash starts here, on the fitted offset, a hair off
                // the true one the join put it at.
                boundary.elements_mut()[0] = PathEl::MoveTo(start);
            } else {
                continue_past_rounding(boundary, start);
            }
            boundary.extend(els[1..].iter().copied());
        }
        self.last_pt = c.p3;
        self.whole_cut = true;
        Some(())
    }

    /// Continue the edge off the path of a one-sided band with the offset
    /// of `c`, held in scratch, and note where it runs backwards.
    #[inline]
    fn take_offset_of(&mut self, c: &CubicBez, d: f64) {
        self.take_offset(d < 0.0, 0);
        let Some(folds) = &mut self.folds else {
            return;
        };
        if !self.p.one_sided() || !crate::fold::may_fold(c, d) {
            return;
        }
        let edge = if d < 0.0 {
            &mut *self.left
        } else {
            &mut *self.right
        };
        let offset = &mut self.scratch[0];
        let (n, first) = (
            offset.elements().len(),
            edge.elements().len() + 1 - offset.elements().len(),
        );
        let (tan0, tan1) = tangents(&PathSeg::Cubic(*c));
        folds.find(&eased(c, tan0, tan1), d, self.p.tolerance, offset, first);
        if offset.elements().len() != n {
            // It was cut where it turns back.
            edge.truncate(first);
            edge.extend(offset.iter().skip(1));
        }
    }

    fn do_cubic(&mut self, c: CubicBez) {
        if let Some((p, ref_pt, ref_vec)) = flat_line(&c, self.p.tolerance) {
            // Control points nearly collinear: handle as line(s).
            self.do_linear(c, p, ref_pt, ref_vec);
            return;
        }

        let eps = COLLAPSE * self.p.tolerance;
        let (d_left, d_right, tolerance) = (self.p.d_left, self.p.d_right, self.p.tolerance);
        // A centered band has the same curve to offset by the same distance
        // either way, and kurbo does both in one pass: what it works out
        // from the curve alone, it works out once.
        if d_left == d_right
            && d_left != 0.0
            && collapsed_offset(&c, -d_left, eps).is_none()
            && collapsed_offset(&c, d_right, eps).is_none()
        {
            let [right, left] = &mut *self.scratch;
            offset_piece_pair(c, d_right, tolerance, right, left);
            self.take_offset(true, 1);
            self.take_offset(false, 0);
            self.last_pt = c.p3;
            return;
        }
        if d_left == 0.0 {
            self.left.curve(c.p1, c.p2, c.p3);
        } else if let Some(end) = collapsed_offset(&c, -d_left, eps) {
            continue_past_rounding(self.left, end);
        } else {
            offset_piece(c, -d_left, tolerance, &mut self.scratch[0]);
            self.take_offset_of(&c, -d_left);
        }
        if d_right == 0.0 {
            self.right.curve(c.p1, c.p2, c.p3);
        } else if let Some(end) = collapsed_offset(&c, d_right, eps) {
            continue_past_rounding(self.right, end);
        } else {
            offset_piece(c, d_right, tolerance, &mut self.scratch[0]);
            self.take_offset_of(&c, d_right);
        }
        self.last_pt = c.p3;
    }

    /// Continue the left boundary, or the right, with the offset held in
    /// scratch path `held`: a line to where it starts, if the boundary is
    /// not there, and then the offset.
    #[inline(always)]
    fn take_offset(&mut self, left: bool, held: usize) {
        self.meet(left, held);
        let side = if left {
            &mut *self.left
        } else {
            &mut *self.right
        };
        let healed = heal_start(side, &self.scratch[held], self.p.raw_offset);
        self.mark_healed(healed, left);
        let side = if left {
            &mut *self.left
        } else {
            &mut *self.right
        };
        side.extend(self.scratch[held].iter().skip(1));
    }

    /// Note the line that just healed a raw offset onto the next curve's
    /// offset, on the left boundary or the right. Where no join is drawn,
    /// at a joint that barely turns, that line is all there is between
    /// the two offsets, and on the inside of the turn they cross beside
    /// it, as at any inner corner (see `inner_marks`).
    fn mark_healed(&mut self, healed: bool, left: bool) {
        // After a join, the boundary already stands where the offset
        // starts, and a line that heals what is left of the gap is no
        // corner: the join's own shape must stay as it is.
        if !healed || !self.p.raw_offset || !self.unjoined {
            return;
        }
        if let Some(marks) = self.inner_marks[usize::from(!left)].as_mut() {
            let side = if left { &*self.left } else { &*self.right };
            let at = (side.elements().len() - 1) as u32;
            if marks.last().map(|m| m & !HEALED) != Some(at) {
                marks.push(at | HEALED);
            }
        }
    }

    /// A cubic that is actually linear, possibly with interior cusps.
    ///
    /// `p` holds the control points projected onto the reference chord.
    /// `ref_pt` and `ref_vec` map projections back to points. Cusps are
    /// modeled as the limit of finite curvature, which forces round joins
    /// (Nehab).
    fn do_linear(&mut self, c: CubicBez, p: [f64; 4], ref_pt: Point, ref_vec: Vec2) {
        let saved_join = self.p.join;
        self.p.join = Join::Round;

        let (tan0, tan1) = tangents(&PathSeg::Cubic(c));
        self.last_tan = tan0;
        // dx/dt roots of the projected cubic = cusp candidates.
        let c0 = p[1] - p[0];
        let c1 = 2.0 * p[2] - 4.0 * p[1] + 2.0 * p[0];
        let c2 = p[3] - 3.0 * p[2] + 3.0 * p[1] - p[0];
        let roots = solve_quadratic(c0, c1, c2);
        const EPSILON: f64 = 1e-6;
        for t in roots {
            if t > EPSILON && t < 1.0 - EPSILON {
                let mt = 1.0 - t;
                let z = mt * (mt * mt * p[0] + 3.0 * t * (mt * p[1] + t * p[2])) + t * t * t * p[3];
                let p = ref_pt + z * ref_vec;
                // Underflow-aware, like the run() gates: a sub-resolution
                // hop to the cusp point has no usable tangent.
                if (p - self.last_pt).hypot2() > 0.0 {
                    let tan = p - self.last_pt;
                    self.do_join(tan);
                    self.do_line(tan, p);
                    self.last_tan = tan;
                }
            }
        }
        if (c.p3 - self.last_pt).hypot2() > 0.0 {
            let tan = c.p3 - self.last_pt;
            self.do_join(tan);
            self.do_line(tan, c.p3);
            self.last_tan = tan;
        }
        self.do_join(tan1);

        self.p.join = saved_join;
    }

    fn do_join(&mut self, tan0: Vec2) {
        let n = Self::unit_norm(tan0);
        let nl = self.p.d_left * n;
        let nr = self.p.d_right * n;
        let p0 = self.last_pt;
        if self.left.elements().is_empty() {
            self.left.start_at(p0 - nl);
            self.right.start_at(p0 + nr);
            self.start_tan = tan0;
            self.start_norm = n;
            return;
        }
        let ab = self.last_tan;
        let cd = tan0;
        let cross = ab.cross(cd);
        let dot = ab.dot(cd);
        let hypot = math::hypot(cross, dot);
        // Omit the join entirely for nearly straight continuations.
        self.unjoined = dot > 0.0 && cross.abs() < hypot * self.p.join_thresh;
        if self.unjoined {
            return;
        }
        // One-sided bands: when the offset side is the inner side of this
        // turn and the opposite boundary rides the source path (d == 0),
        // the strip-end points would poke past the adjacent segment,
        // leaking paint across the source boundary — an inside stroke
        // escaping the fill. Clip the boundary at the offset-line
        // intersection instead. The styled join belongs to the outer side,
        // which has no geometry here, so the clip replaces the whole join.
        // When the clip point overshoots the neighboring strips — segments
        // short relative to the width, as at tight polyline corners — fall
        // back to kurbo's additive routing through the joint center. That
        // may overpaint, but overlaps add winding instead of cancelling.
        let one_sided_outer_left =
            !self.p.raw_offset && cross > 0.0 && self.p.d_left > 0.0 && self.p.d_right == 0.0;
        let one_sided_outer_right =
            !self.p.raw_offset && cross < 0.0 && self.p.d_right > 0.0 && self.p.d_left == 0.0;
        if (one_sided_outer_left || one_sided_outer_right) && self.p.at_crossing(p0) {
            // Crossing tip: emit no join fan and route through the vertex,
            // so the sibling lobe's band can tile the other side of it.
            if one_sided_outer_left {
                self.left.line(p0);
                self.left.line(p0 - nl);
            } else {
                self.right.line(p0);
                self.right.line(p0 + nr);
            }
            return;
        }
        let miter_ok = 2.0 * hypot < (hypot + dot) * self.p.miter_limit * self.p.miter_limit;
        if self.p.raw_offset {
            // Fall through to the plain join emission below, which bevels
            // the inner side and leaves the overshoot loop the pruner needs.
        } else if cross > 0.0 && self.p.d_left == 0.0 && self.p.d_right > 0.0 {
            // Right side is inner (right turn).
            if self.inner_clip(ab, cd, cross, p0, nr, false) {
                return;
            }
            self.right.line(p0);
        } else if cross < 0.0 && self.p.d_right == 0.0 && self.p.d_left > 0.0 {
            // Left side is inner (left turn).
            if self.inner_clip(ab, cd, cross, p0, nl, true) {
                return;
            }
            self.left.line(p0);
        }
        // Inside a dash, a piece shorter than half the width beside this
        // corner cannot cover the notch that the direct inner route of a
        // bevel or round join cuts into the other piece. When that piece
        // ends the dash, the notch would also come and go as the dash moves.
        // Routing through the vertex adds the two strips instead. Miters
        // already route that way.
        let half = 0.5 * self.p.width();
        let short = |chord: Vec2| math::hypot(chord.x, chord.y) < half;
        if self.dash
            && self.boundary.is_some()
            && (short(self.prev_chord) || short(self.next_chord))
            && !(self.p.join == Join::Miter && miter_ok)
        {
            if cross > 0.0 && self.p.d_right > 0.0 {
                continue_to(self.right, p0);
            } else if cross < 0.0 && self.p.d_left > 0.0 {
                continue_to(self.left, p0);
            }
        }
        // On the inside of the turn a boundary gets one line here, from
        // the end of one offset to the start of the next.
        let inner_at = if cross > 0.0 {
            self.right.elements().len()
        } else {
            self.left.elements().len()
        };
        match self.p.join {
            Join::Bevel => {
                self.bevel_to(p0, nl, nr);
            }
            Join::Miter => {
                if miter_ok {
                    // Miter on the outer side. The inner side routes
                    // through the joint center; nonzero winding cancels the
                    // resulting overlap. A raw offset is each side's own
                    // and goes straight across, as under a bevel.
                    if cross > 0.0 && self.p.d_left > 0.0 {
                        let last_n = Self::unit_norm(ab);
                        let fp_last = p0 - self.p.d_left * last_n;
                        let fp_this = p0 - nl;
                        let h = ab.cross(fp_this - fp_last) / cross;
                        let miter_pt = fp_this - cd * h;
                        self.left.line(miter_pt);
                        if self.p.d_right > 0.0 && !self.p.raw_offset {
                            self.right.line(p0);
                        }
                    } else if cross < 0.0 && self.p.d_right > 0.0 {
                        let last_n = Self::unit_norm(ab);
                        let fp_last = p0 + self.p.d_right * last_n;
                        let fp_this = p0 + nr;
                        let h = ab.cross(fp_this - fp_last) / cross;
                        let miter_pt = fp_this - cd * h;
                        self.right.line(miter_pt);
                        if self.p.d_left > 0.0 && !self.p.raw_offset {
                            self.left.line(p0);
                        }
                    }
                }
                self.bevel_to(p0, nl, nr);
            }
            Join::Round => {
                let angle = math::atan2(cross, dot);
                if angle > 0.0 {
                    // Left side is outer.
                    if self.p.d_right > 0.0 {
                        self.right.line(p0 + nr);
                    }
                    if self.p.d_left > 0.0 {
                        round_join(self.left, self.p.tolerance, p0, nl, angle);
                    }
                } else {
                    if self.p.d_left > 0.0 {
                        self.left.line(p0 - nl);
                    }
                    if self.p.d_right > 0.0 {
                        round_join_rev(self.right, self.p.tolerance, p0, -nr, -angle);
                    }
                }
            }
        }
        if self.p.raw_offset {
            let (inner, marks) = if cross > 0.0 {
                (&*self.right, &mut self.inner_marks[1])
            } else {
                (&*self.left, &mut self.inner_marks[0])
            };
            if let Some(marks) = marks.as_mut() {
                let els = inner.elements();
                if els.len() == inner_at + 1 && matches!(els[inner_at], PathEl::LineTo(_)) {
                    marks.push(inner_at as u32);
                }
            }
        }
    }

    /// Inner-side clip for one-sided bands. See `do_join` for why.
    ///
    /// Replaces the strip-end points around the corner with the
    /// intersection of the two offset lines, `X = fp_this − cd·h`. This is
    /// the outer miter's construction, applied to the inner side and
    /// unlimited. For a corner between two line segments it is exact: the
    /// incoming strip end (a `LineTo`) is rewritten to `X`, and the
    /// outgoing offset line passes through `X` on its way to the next
    /// point. Beside a curve it is a first guess, which [`Band::meet`]
    /// moves once the next offset is there.
    ///
    /// Returns `false` for near-reversals, where the intersection shoots
    /// off to infinity; the caller then falls back to the regular join.
    fn inner_clip(
        &mut self,
        ab: Vec2,
        cd: Vec2,
        cross: f64,
        p0: Point,
        n_new: Vec2,
        left: bool,
    ) -> bool {
        let d = if left { self.p.d_left } else { self.p.d_right };
        let sign = if left { -1.0 } else { 1.0 };
        let last_n = Self::unit_norm(ab);
        let fp_last = p0 + sign * d * last_n;
        let fp_this = p0 + sign * n_new;
        let delta = fp_this - fp_last;
        // X = fp_last + ab·g = fp_this + cd·(−h). The clip is only valid
        // when it lands within both adjacent strips: g, h ∈ [−1, 0],
        // measured in tangent lengths, which is exact for line neighbours.
        // Overshoot means the segments are short relative to the width, and
        // cutting would zigzag the boundary backwards into
        // winding-cancellation pockets.
        let h = ab.cross(delta) / cross;
        let g = delta.cross(cd) / cross;
        const SLACK: f64 = 1e-9;
        if !(-1.0 - SLACK..=SLACK).contains(&h) || !(-1.0 - SLACK..=SLACK).contains(&g) {
            return false;
        }
        let x = fp_this - cd * h;
        // Reversal guard: near 180° the intersection runs away. The poke
        // there is the U-turn band itself, which the regular join handles.
        const CLIP_LIMIT: f64 = 1e4;
        if !x.is_finite() || (x - p0).hypot2() > (CLIP_LIMIT * d) * (CLIP_LIMIT * d) {
            return false;
        }
        let (side, from) = if left {
            (&mut *self.left, self.offsets_from.0)
        } else {
            (&mut *self.right, self.offsets_from.1)
        };
        let mut was = None;
        if let Some(el @ PathEl::LineTo(_)) = side.elements_mut().last_mut() {
            was = Some(*el);
            *el = PathEl::LineTo(x);
        } else {
            side.line(x);
        }
        let cut = side.elements().len() - 1;
        if self.last_curve.is_none_or(|c| runs_forwards(&c, sign * d)) {
            self.corner = Some(Corner {
                left,
                from,
                cut,
                was,
            });
        }
        true
    }

    /// Move the inner corner the band has just cut to where its two offsets
    /// cross, now that the second is there, in scratch path `held`.
    ///
    /// [`Band::inner_clip`] cuts where the tangents of the two offsets at
    /// the corner cross. An offset that curves leaves its tangent, and the
    /// two cross elsewhere. Where it curves away from the other, that is
    /// nearer the corner, and the cut took off a part of the strip beside
    /// the other that nothing else covers. Between a side and a curve that
    /// meet at 21 degrees, stroked 15 wide, that was a gap some 45 long.
    ///
    /// The cut stays where the two do not cross, or cross more than once,
    /// and beside a curve that turns more tightly than the band is wide. The
    /// offset of such a curve runs backwards for a part of it, and what it
    /// crosses there is no corner of the band.
    fn meet(&mut self, left: bool, held: usize) {
        let Some(corner) = self.corner.take_if(|corner| corner.left == left) else {
            return;
        };
        let side = if left {
            &mut *self.left
        } else {
            &mut *self.right
        };
        let offset = &mut self.scratch[held];
        let clipped = side.elements()[corner.cut];
        if let Some(was) = corner.was {
            side.elements_mut()[corner.cut] = was;
        } else {
            side.truncate(corner.cut);
        }
        let Some([(i, s), (j, t)]) = sole_crossing(
            side.elements(),
            corner.from,
            offset.elements(),
            self.p.tolerance,
        ) else {
            if corner.was.is_some() {
                side.elements_mut()[corner.cut] = clipped;
            } else {
                side.extend([clipped]);
            }
            return;
        };
        cut_back(side, i, s);
        cut_front(offset, j, t);
        if let Some(at) = side.elements().last().and_then(|el| el.end_point()) {
            offset.elements_mut()[0] = PathEl::MoveTo(at);
        }
        // The offset of the element being drawn starts here.
        let len = side.elements().len();
        let drawing = self.drawn - 1;
        for (pivot, marked) in self.pivots.iter().zip(&mut self.marked) {
            if let Some(pivot) = pivot {
                for (&m, rec) in pivot.marks.iter().zip(marked.iter_mut()) {
                    if m == drawing {
                        *(if left { &mut rec.0 } else { &mut rec.1 }) = len;
                    }
                }
            }
        }
        if left {
            self.offsets_from.0 = len;
        } else {
            self.offsets_from.1 = len;
        }
    }

    /// Bevel connection to the new segment's start offsets (both sides).
    fn bevel_to(&mut self, p0: Point, nl: Vec2, nr: Vec2) {
        if self.p.d_left > 0.0 {
            self.left.line(p0 - nl);
        }
        if self.p.d_right > 0.0 {
            self.right.line(p0 + nr);
        }
    }

    /// Close out an open subpath: left boundary, end cap, reversed right
    /// boundary, then start cap.
    fn finish_open(&mut self) {
        if self.left.elements().is_empty() || self.suppress_finish {
            return;
        }
        let tol = self.p.tolerance;
        let half = 0.5 * self.p.width();
        // A dash edge going round a corner ends in a slanted cut, and its
        // cap sits across that cut, facing the way the cut has turned.
        let [cap_start, cap_end] = if self.pivots[0].is_none() && self.pivots[1].is_none() {
            [None, None]
        } else {
            self.pivot()
        };
        let folds = self.folds.as_deref_mut().filter(|f| !f.is_empty());
        let folded = folds.is_some();
        if let Some(folds) = folds {
            let d = self.p.d_right - self.p.d_left;
            let side = if d > 0.0 {
                &mut *self.right
            } else {
                &mut *self.left
            };
            let [scratch, loops] = &mut *self.scratch;
            loops.truncate(0);
            let butt = [self.p.start_cap, self.p.end_cap].map(|cap| cap == Cap::Butt);
            folds.unfold(side, d, self.p.tolerance, butt, scratch, loops);
        }
        self.out.extend(self.left.iter());

        let right_els = self.right.elements();
        let right_end = right_els[right_els.len() - 1].end_point().unwrap();
        let shift = 0.5 * (self.p.d_right - self.p.d_left);
        if let Some((fwd, on_path)) = cap_end {
            let left_end = self.left.elements().last().and_then(|el| el.end_point());
            let cut = Cut {
                from: left_end.unwrap(),
                to: right_end,
                on_path,
                shift,
                chord: self.pivot_chord(1),
            };
            cut.cap(self.out, self.p.end_cap, tol, half, fwd, false);
        } else {
            // End cap across the band cross-section.
            let n_end = Self::unit_norm(self.last_tan);
            let mut mid_end = self.last_pt + 0.5 * (self.p.d_right - self.p.d_left) * n_end;
            let mut cap_n_end = -half * n_end; // current point (left end) minus midpoint
            // Boundaries cut from fitted offsets end a hair off the true
            // ones, on the same normal, and the cap sits on their ends.
            if self.whole_cut {
                if let Some(left_end) = self.left.elements().last().and_then(|el| el.end_point()) {
                    mid_end = left_end.midpoint(right_end);
                    cap_n_end = 0.5 * (left_end - right_end);
                }
            }
            match self.p.end_cap {
                Cap::Butt => self.out.line(right_end),
                Cap::Round => match self.rounding.sweeps[1] {
                    Some(sweep) => swept_cap(
                        self.out,
                        tol,
                        mid_end,
                        unit(self.last_tan),
                        sweep,
                        half,
                        right_end,
                    ),
                    None => {
                        let chord = self.rounding.chords[1];
                        round_cap_behind(self.out, tol, mid_end, cap_n_end, chord);
                    }
                },
                Cap::Square => square_cap(self.out, false, mid_end, cap_n_end),
            }
        }
        extend_reversed(self.out, right_els);
        // Start cap; the current point is the right boundary's start.
        if let Some((fwd, on_path)) = cap_start {
            let left_start = self.left.elements().first().and_then(|el| el.end_point());
            let cut = Cut {
                from: right_els[0].end_point().unwrap(),
                to: left_start.unwrap(),
                on_path,
                shift: -shift,
                chord: self.pivot_chord(0),
            };
            cut.cap(self.out, self.p.start_cap, tol, half, fwd, true);
        } else {
            let n0 = self.start_norm;
            let mut mid_start = self.start_pt + 0.5 * (self.p.d_right - self.p.d_left) * n0;
            let mut cap_n_start = half * n0;
            if self.whole_cut {
                if let (Some(left_start), Some(right_start)) = (
                    self.left.elements().first().and_then(|el| el.end_point()),
                    right_els.first().and_then(|el| el.end_point()),
                ) {
                    mid_start = left_start.midpoint(right_start);
                    cap_n_start = 0.5 * (right_start - left_start);
                }
            }
            match self.p.start_cap {
                Cap::Butt => self.out.close(),
                Cap::Round => {
                    let left_start = self.left.elements().first().and_then(|el| el.end_point());
                    match (self.rounding.sweeps[0], left_start) {
                        (Some(sweep), Some(to)) => {
                            let back = -unit(self.start_tan);
                            swept_cap(self.out, tol, mid_start, back, sweep, half, to);
                        }
                        _ => {
                            let chord = self.rounding.chords[0];
                            round_cap_behind(self.out, tol, mid_start, cap_n_start, chord);
                        }
                    }
                    self.out.close();
                }
                Cap::Square => square_cap(self.out, true, mid_start, cap_n_start),
            }
        }
        if folded {
            self.out.extend(self.scratch[1].iter());
        }

        self.left.truncate(0);
        self.right.truncate(0);
    }

    /// Cut the dash's boundaries back to its pivoting edges. Returns, for
    /// the start and the end edge, the unit direction its cap faces and
    /// where its cut crosses the path, or `None` where the edge is not
    /// pivoting and keeps its usual cap.
    ///
    /// For each pivot, the run covers the corner's whole window. The inner
    /// side first goes straight across the inner corner: its stretch
    /// between the marks at `−a` and `+a` becomes a line, which for line
    /// neighbours is the corner itself, where the two inner edges meet.
    /// The inner edge then ends where [`Pivot::inner_at`] puts the cut's
    /// inner end, and the outer edge where the cut through that point,
    /// turned by [`Pivot::turned`], meets it.
    fn pivot(&mut self) -> [Option<(Vec2, Point)>; 2] {
        if self.pivots.iter().all(Option::is_none) {
            return [None, None];
        }
        let folded = self.folds.as_ref().is_some_and(|f| !f.is_empty());
        // Marks at the run's end.
        let lens = (self.left.elements().len(), self.right.elements().len());
        for (pivot, marked) in self.pivots.iter().zip(&mut self.marked) {
            if let Some(pivot) = pivot {
                for (&m, rec) in pivot.marks.iter().zip(marked.iter_mut()) {
                    if m == usize::MAX {
                        *rec = lens;
                    }
                }
            }
        }
        // Lines an ulp or so long, as where an offset curve heals onto the
        // next, have no direction the fill mask could judge them by.
        for left in [true, false] {
            let side = if left {
                &mut *self.left
            } else {
                &mut *self.right
            };
            let mut i = 1;
            while i < side.elements().len() {
                let els = side.elements();
                let (Some(p0), PathEl::LineTo(p1)) = (els[i - 1].end_point(), els[i]) else {
                    i += 1;
                    continue;
                };
                let gap = p1 - p0;
                // Nearly every line is far longer than that, by a bound
                // that takes no square root.
                let bound = SLIVER * (1.0 + math::abs(p1.x) + math::abs(p1.y));
                if gap.hypot2() > bound * bound
                    || math::hypot(gap.x, gap.y) > SLIVER * (1.0 + p1.to_vec2().hypot())
                {
                    i += 1;
                    continue;
                }
                let n = els.len();
                side.elements_mut().copy_within(i + 1..n, i);
                side.truncate(n - 1);
                if folded && left == (self.p.d_left > 0.0) {
                    if let Some(folds) = &mut self.folds {
                        folds.follow(i..i + 1, -1);
                    }
                }
                for marked in &mut self.marked {
                    for rec in marked.iter_mut() {
                        let m = if left { &mut rec.0 } else { &mut rec.1 };
                        if *m > i {
                            *m -= 1;
                        }
                    }
                }
            }
        }
        // The inner corners. The end's first: its stretch lies after the
        // start's, so straightening it leaves the start's marks as they
        // are. Both edges in one window share one corner.
        let same = matches!(self.pivots, [Some(s), Some(e)] if s.marks == e.marks);
        for k in [1, 0] {
            let Some(pivot) = self.pivots[k] else {
                continue;
            };
            if k == 0 && same {
                continue;
            }
            let pick = |rec: (usize, usize)| if pivot.inner_left { rec.0 } else { rec.1 };
            let (m1, m2) = (pick(self.marked[k][1]), pick(self.marked[k][2]));
            let side = if pivot.inner_left {
                &mut *self.left
            } else {
                &mut *self.right
            };
            if m2 <= m1 || m1 == 0 || m2 > side.elements().len() {
                continue;
            }
            let shift = straighten(side, m1, m2);
            if folded && pivot.inner_left == (self.p.d_left > 0.0) {
                self.follow(m1..m2, shift);
            }
            for marked in &mut self.marked {
                for rec in marked.iter_mut() {
                    let m = if pivot.inner_left {
                        &mut rec.0
                    } else {
                        &mut rec.1
                    };
                    if *m >= m2 {
                        *m = m.wrapping_add_signed(shift);
                    }
                }
            }
        }
        // The inner edge's lengths across each window, measured before
        // anything is cut.
        let mut track = [[0.0; 3]; 2];
        for (k, track) in track.iter_mut().enumerate() {
            let Some(pivot) = self.pivots[k] else {
                continue;
            };
            let els = self.inner(pivot).elements();
            let [ws, a1, a2, we] = self.marked[k].map(|rec| pivot.pick(rec));
            let span = |from: usize, to: usize| {
                if from == 0 || to > els.len() || to < from {
                    0.0
                } else {
                    drawn_len(&els[from - 1..to])
                }
            };
            *track = [span(ws, a1), span(a1, a2), span(a2, we)];
        }
        // Cut each edge back to its cut. The end first, so the start's
        // indices still hold.
        let width = self.p.width();
        let mut caps = [None, None];
        for k in [1, 0] {
            let Some(pivot) = self.pivots[k] else {
                continue;
            };
            let at_inner = pivot.inner_at(pivot.x, track[k]);
            let ws_in = pivot.pick(self.marked[k][0]);
            // The outer edge is cut inside the window too. The run may go on
            // past the window at the dash's end, and start before it at its
            // start, to cover a square cap's reach.
            let ws_out = pivot.pick_outer(self.marked[k][0]);
            let we_out = pivot.pick_outer(self.marked[k][3]);
            let out_dir = if pivot.inner_left {
                Self::unit_norm(pivot.t_start)
            } else {
                -Self::unit_norm(pivot.t_start)
            };
            // The cut's direction and the way it faces are a quarter turn
            // apart, so one turn serves both.
            let turned = pivot.turned(pivot.x, width);
            let (sin, cos) = (math::sin(turned), math::cos(turned));
            let dir = rotated(out_dir, sin, cos);
            let reach = 4.0 * (width + pivot.before + pivot.after);
            let before = if folded { self.offset_len() } else { 0 };
            let (inner, outer) = if pivot.inner_left {
                (&mut *self.left, &mut *self.right)
            } else {
                (&mut *self.right, &mut *self.left)
            };
            // Under a band far wider than the path's features the inner
            // boundary folds over itself, and cutting the end edge back
            // can take the start edge's window with it. An edge whose
            // window is no longer there keeps its place and its usual cap.
            if ws_in.max(1) > inner.elements().len() {
                continue;
            }
            let (at, far) = if k == 1 {
                let window = drawn_len(&inner.elements()[ws_in.max(1) - 1..]);
                trim_back(inner, window - at_inner);
                let at = inner.elements().last().and_then(|el| el.end_point());
                let span = ws_out..outer.elements().len();
                if let Some((i, t)) = at.and_then(|at| ray_hit(outer, span, at, dir, reach)) {
                    cut_back(outer, i, t);
                }
                (at, outer.elements().last().and_then(|el| el.end_point()))
            } else {
                // The run may start before the window, to cover a square
                // cap's reach.
                let lead_in = drawn_len(&inner.elements()[..ws_in.max(1)]);
                trim_front(inner, lead_in + at_inner);
                let at = inner.elements().first().and_then(|el| el.end_point());
                if let Some((i, t)) = at.and_then(|at| ray_hit(outer, 1..we_out, at, dir, reach)) {
                    cut_front(outer, i, t);
                }
                (at, outer.elements().first().and_then(|el| el.end_point()))
            };
            if folded {
                let after = self.offset_len();
                if k == 1 {
                    self.follow(after..before.max(after), 0);
                } else {
                    let cut = before - after;
                    self.follow(0..cut + 1, -(cut as isize));
                }
            }
            let (Some(at), Some(far)) = (at, far) else {
                continue;
            };
            // A one-sided band's end on the path is on the path already.
            let (left, right) = if pivot.inner_left {
                (at, far)
            } else {
                (far, at)
            };
            let on_path = if self.p.d_left == 0.0 {
                left
            } else if self.p.d_right == 0.0 {
                right
            } else {
                pivot.on_path(at, far)
            };
            let ahead = rotated(pivot.unit_start(), sin, cos);
            caps[k] = Some((if k == 1 { ahead } else { -ahead }, on_path));
        }
        caps
    }

    /// Tell the folds of the edge off the path that `gone` of its elements
    /// were taken out and the later ones moved by `shift`.
    fn follow(&mut self, gone: core::ops::Range<usize>, shift: isize) {
        if let Some(folds) = &mut self.folds {
            folds.follow(gone, shift);
        }
    }

    /// How many elements the edge off the path of a one-sided band has.
    fn offset_len(&self) -> usize {
        if self.p.d_left > 0.0 {
            self.left.elements().len()
        } else {
            self.right.elements().len()
        }
    }

    /// The bevel chord of the corner that the dash's start (0) or end (1)
    /// edge is pivoting through, if the band bevels it.
    fn pivot_chord(&self, k: usize) -> Option<(Point, Point)> {
        let pivot = self.pivots[k]?;
        bevel_chord(pivot.vertex, pivot.t_in, pivot.t_out, &self.p)
    }

    /// The edge on the inside of `pivot`'s turn.
    fn inner(&self, pivot: &Pivot) -> &BezPath {
        if pivot.inner_left {
            self.left
        } else {
            self.right
        }
    }

    /// Close out a closed subpath: two contours, left forward and right
    /// reversed, forming a ring under the nonzero rule.
    fn finish_closed(&mut self) {
        if self.left.elements().is_empty() {
            return;
        }
        self.do_join(self.start_tan);
        reanchor_clipped_seam(self.left);
        reanchor_clipped_seam(self.right);
        if self.suppress_finish {
            return;
        }
        self.out.extend(self.left.iter());
        self.out.close();
        let right_els = self.right.elements();
        let right_end = right_els[right_els.len() - 1].end_point().unwrap();
        self.out.start_at(right_end);
        extend_reversed(self.out, right_els);
        self.out.close();
        self.left.truncate(0);
        self.right.truncate(0);
    }
}

/// Degenerate-linear detection, ported from kurbo. Project the control
/// points onto a reference chord; if the polygon is monotone and flat
/// within `tolerance`, the cubic is a line that may carry cusps, which is
/// `offset_cubic`'s documented precondition. Gives the projections, and the
/// point and vector that map a projection back to a point.
#[inline]
pub(crate) fn flat_line(c: &CubicBez, tolerance: f64) -> Option<([f64; 4], Point, Vec2)> {
    let chord = c.p3 - c.p0;
    let mut chord_ref = chord;
    let mut chord_ref_hypot2 = chord_ref.hypot2();
    let d01 = c.p1 - c.p0;
    if d01.hypot2() > chord_ref_hypot2 {
        chord_ref = d01;
        chord_ref_hypot2 = chord_ref.hypot2();
    }
    let d23 = c.p3 - c.p2;
    if d23.hypot2() > chord_ref_hypot2 {
        chord_ref = d23;
        chord_ref_hypot2 = chord_ref.hypot2();
    }
    let p0 = c.p0.to_vec2().dot(chord_ref);
    let p1 = c.p1.to_vec2().dot(chord_ref);
    let p2 = c.p2.to_vec2().dot(chord_ref);
    let p3 = c.p3.to_vec2().dot(chord_ref);
    const ENDPOINT_D: f64 = 0.01;
    if p3 <= p0 || p1 > p2 || p1 < p0 + ENDPOINT_D * (p3 - p0) || p2 > p3 - ENDPOINT_D * (p3 - p0) {
        let x01 = d01.cross(chord_ref);
        let x23 = d23.cross(chord_ref);
        let x03 = chord.cross(chord_ref);
        let thresh = tolerance * tolerance * chord_ref_hypot2;
        if x01 * x01 < thresh && x23 * x23 < thresh && x03 * x03 < thresh {
            let midpoint = c.p0.midpoint(c.p3);
            let ref_vec = chord_ref * (1.0 / chord_ref_hypot2);
            let ref_pt = midpoint - 0.5 * (p0 + p3) * ref_vec;
            return Some(([p0, p1, p2, p3], ref_pt, ref_vec));
        }
    }
    None
}

/// Re-anchor a ring whose seam join was inner-clipped.
///
/// Such a ring ends at the clip point rather than back at its `MoveTo`
/// start, so the implicit closing chord retraces a sliver along the first
/// offset line. That is winding-neutral but shows up in wireframes. When
/// the first drawn element is a line, the clip point provably lies on it,
/// so the ring can start there instead.
fn reanchor_clipped_seam(path: &mut BezPath) {
    let els = path.elements();
    if els.len() < 2 || !matches!(els[1], PathEl::LineTo(_)) {
        return;
    }
    let (PathEl::MoveTo(start), Some(last)) = (els[0], els.last().and_then(|el| el.end_point()))
    else {
        return;
    };
    if last != start {
        if let PathEl::MoveTo(p) = &mut path.elements_mut()[0] {
            *p = last;
        }
    }
}

/// Robust endpoint tangents of a path segment.
///
/// A port of kurbo's `pub(crate) PathSeg::tangents`, which falls back
/// across coincident control points. `upstream/01-expose-tangents.md`
/// drafts the PR that would make it public.
pub(crate) fn tangents(seg: &PathSeg) -> (Vec2, Vec2) {
    const EPS: f64 = 1e-12;
    match seg {
        PathSeg::Line(l) => {
            let d = l.p1 - l.p0;
            (d, d)
        }
        PathSeg::Quad(q) => {
            let d01 = q.p1 - q.p0;
            let d0 = if d01.hypot2() > EPS { d01 } else { q.p2 - q.p0 };
            let d12 = q.p2 - q.p1;
            let d1 = if d12.hypot2() > EPS { d12 } else { q.p2 - q.p0 };
            (d0, d1)
        }
        PathSeg::Cubic(c) => {
            let d01 = c.p1 - c.p0;
            let d0 = if d01.hypot2() > EPS {
                d01
            } else {
                let d02 = c.p2 - c.p0;
                if d02.hypot2() > EPS { d02 } else { c.p3 - c.p0 }
            };
            let d23 = c.p3 - c.p2;
            let d1 = if d23.hypot2() > EPS {
                d23
            } else {
                let d13 = c.p3 - c.p1;
                if d13.hypot2() > EPS { d13 } else { c.p3 - c.p0 }
            };
            (d0, d1)
        }
    }
}

/// The drawing elements of `els` that [`Band::run`] expands, as segments
/// with their indices in `els`. The gates are the same as there, so the
/// count is the number of joins between them plus one.
pub(crate) fn drawn_segments(els: &[PathEl]) -> impl Iterator<Item = (usize, PathSeg)> + '_ {
    let mut start = Point::ORIGIN;
    let mut last = Point::ORIGIN;
    els.iter().enumerate().filter_map(move |(i, &el)| {
        let p0 = last;
        let seg = match el {
            PathEl::MoveTo(p) => {
                start = p;
                last = p;
                return None;
            }
            PathEl::LineTo(p1) => (p1 != p0).then(|| PathSeg::Line(Line::new(p0, p1))),
            PathEl::QuadTo(p1, p2) => {
                (p1 != p0 || p2 != p0).then(|| PathSeg::Quad(QuadBez::new(p0, p1, p2)))
            }
            PathEl::CurveTo(p1, p2, p3) => (p1 != p0 || p2 != p0 || p3 != p0)
                .then(|| PathSeg::Cubic(CubicBez::new(p0, p1, p2, p3))),
            PathEl::ClosePath => {
                ((start - p0).hypot2() > 0.0).then(|| PathSeg::Line(Line::new(p0, start)))
            }
        };
        if let Some(seg) = &seg {
            last = seg.end();
        }
        seg.map(|seg| (i, seg))
    })
}

/// `v` rotated by `angle` radians, from `+x` towards `+y`.
pub(crate) fn rotate(v: Vec2, angle: f64) -> Vec2 {
    rotated(v, math::sin(angle), math::cos(angle))
}

/// `v` rotated by the angle with sine `s` and cosine `c`.
fn rotated(v: Vec2, s: f64, c: f64) -> Vec2 {
    Vec2::new(v.x * c - v.y * s, v.x * s + v.y * c)
}

/// The segment `el` draws from `p0`, if it draws one.
pub(crate) fn seg_from(p0: Point, el: PathEl) -> Option<PathSeg> {
    match el {
        PathEl::LineTo(p1) => Some(PathSeg::Line(Line::new(p0, p1))),
        PathEl::QuadTo(p1, p2) => Some(PathSeg::Quad(QuadBez::new(p0, p1, p2))),
        PathEl::CurveTo(p1, p2, p3) => Some(PathSeg::Cubic(CubicBez::new(p0, p1, p2, p3))),
        PathEl::MoveTo(_) | PathEl::ClosePath => None,
    }
}

/// Arc-length accuracy for measuring and trimming a band's edge.
const TRIM_ACCURACY: f64 = 1e-6;

/// How short, relative to its element, a piece left by a cut may be before
/// it counts as none. A sliver an ulp or so long at the end of a band's
/// edge has no direction to speak of, and the fill mask would judge which
/// side it is on by rounding.
const SLIVER: f64 = 1e-9;

/// `t` on `[0, 1]`, snapped to either end within [`SLIVER`].
fn snap(t: f64) -> f64 {
    if t <= SLIVER {
        0.0
    } else if t >= 1.0 - SLIVER {
        1.0
    } else {
        t
    }
}

/// The length drawn by `els[1..]`, starting from where `els[0]` ends.
fn drawn_len(els: &[PathEl]) -> f64 {
    let Some(mut p0) = els.first().and_then(|el| el.end_point()) else {
        return 0.0;
    };
    let mut len = 0.0;
    for &el in &els[1..] {
        if let Some(seg) = seg_from(p0, el) {
            len += math::arclen(&seg, TRIM_ACCURACY);
        }
        if let Some(p) = el.end_point() {
            p0 = p;
        }
    }
    len
}

/// Cut `len` of arc length off the end of the open run `side`, keeping at
/// least its first point.
fn trim_back(side: &mut BezPath, mut len: f64) {
    while len > 0.0 {
        let els = side.elements();
        let n = els.len();
        if n < 2 {
            return;
        }
        let p0 = els[n - 2].end_point().unwrap_or(Point::ORIGIN);
        let Some(seg) = seg_from(p0, els[n - 1]) else {
            return;
        };
        let seg_len = math::arclen(&seg, TRIM_ACCURACY);
        if seg_len <= len + SLIVER * seg_len.max(1.0) {
            side.truncate(n - 1);
            len -= seg_len;
            continue;
        }
        if len > SLIVER * seg_len.max(1.0) {
            let t = seg.inv_arclen(seg_len - len, TRIM_ACCURACY);
            side.elements_mut()[n - 1] = seg_el(&seg.subsegment(0.0..t));
        }
        return;
    }
}

/// Cut `len` of arc length off the start of the open run `side`, keeping
/// at least its last point.
fn trim_front(side: &mut BezPath, mut len: f64) {
    if len <= 0.0 {
        return;
    }
    let els = side.elements();
    let Some(mut p0) = els.first().and_then(|el| el.end_point()) else {
        return;
    };
    let mut cut = (els.len() - 1, 1.0);
    for (i, &el) in els.iter().enumerate().skip(1) {
        let Some(seg) = seg_from(p0, el) else {
            return;
        };
        let seg_len = math::arclen(&seg, TRIM_ACCURACY);
        if seg_len > len + SLIVER * seg_len.max(1.0) {
            cut = (i, seg.inv_arclen(len, TRIM_ACCURACY));
            break;
        }
        len -= seg_len;
        p0 = seg.end();
    }
    cut_front(side, cut.0, cut.1);
}

/// Replace the elements `m1..m2` of `side` with a line to where they end,
/// and return how far that moves the elements after them.
fn straighten(side: &mut BezPath, m1: usize, m2: usize) -> isize {
    let els = side.elements();
    let n = els.len();
    let (Some(from), Some(to)) = (els[m1 - 1].end_point(), els[m2 - 1].end_point()) else {
        return 0;
    };
    // Where the two inner edges meet in one point, as at a symmetric
    // corner, rounding still leaves them apart by an ulp or so, and a line
    // that short has no direction the fill mask could judge it by.
    let gap = to - from;
    let added = usize::from(math::hypot(gap.x, gap.y) > SLIVER * (1.0 + to.to_vec2().hypot()));
    let els = side.elements_mut();
    if added == 1 {
        els[m1] = PathEl::LineTo(to);
    }
    els.copy_within(m2..n, m1 + added);
    side.truncate(n - (m2 - m1 - added));
    added as isize - (m2 - m1) as isize
}

/// The parameters at which `seg` crosses the line through `at` along `dir`,
/// in order, and how many there are.
///
/// kurbo's `intersect_line` solves for them in closed form, as a cubic in
/// the curve's parameter. On a short piece of a gentle curve, and on a
/// quadratic raised to a cubic, that cubic's leading coefficients are
/// rounding noise, and the closed form loses the crossing or puts it in
/// the wrong place. A band's edges are made of such pieces. So the
/// crossings are found where they are: the curve's distance from the line
/// is a cubic too, it runs one way between its turning points, which are
/// the roots of a quadratic, and wherever it changes sign over such a
/// stretch the crossing is closed in on.
#[inline]
fn line_crossings(seg: &PathSeg, at: Point, dir: Vec2) -> ([f64; 4], usize) {
    // A band's edges on a polyline are all lines, and a dash's cut asks
    // each of them, so the straight case is answered without a call.
    if let PathSeg::Line(l) = *seg {
        let off = |p: Point| dir.cross(p - at);
        let (a, b) = (off(l.p0), off(l.p1));
        return if a == 0.0 {
            ([0.0; 4], 1)
        } else if b == 0.0 {
            ([1.0, 0.0, 0.0, 0.0], 1)
        } else if (a < 0.0) != (b < 0.0) {
            ([a / (a - b), 0.0, 0.0, 0.0], 1)
        } else {
            ([0.0; 4], 0)
        };
    }
    curve_crossings(seg, at, dir)
}

/// [`line_crossings`] for a curve.
#[inline(never)]
fn curve_crossings(seg: &PathSeg, at: Point, dir: Vec2) -> ([f64; 4], usize) {
    // The distance from the line, up to scale, as a cubic's Bézier weights.
    let off = |p: Point| dir.cross(p - at);
    let d = match *seg {
        PathSeg::Line(l) => {
            // Straight: at most the one crossing, where the distance's
            // two ends divide the segment.
            let (a, b) = (off(l.p0), off(l.p1));
            return if a == 0.0 {
                ([0.0; 4], 1)
            } else if b == 0.0 {
                ([1.0, 0.0, 0.0, 0.0], 1)
            } else if (a < 0.0) != (b < 0.0) {
                ([a / (a - b), 0.0, 0.0, 0.0], 1)
            } else {
                ([0.0; 4], 0)
            };
        }
        PathSeg::Quad(q) => {
            let (a, b, c) = (off(q.p0), off(q.p1), off(q.p2));
            [a, a + (b - a) * (2.0 / 3.0), c + (b - c) * (2.0 / 3.0), c]
        }
        PathSeg::Cubic(c) => [off(c.p0), off(c.p1), off(c.p2), off(c.p3)],
    };
    let eval = |t: f64| {
        let mt = 1.0 - t;
        let (a, b, c) = (
            mt * d[0] + t * d[1],
            mt * d[1] + t * d[2],
            mt * d[2] + t * d[3],
        );
        mt * (mt * a + t * b) + t * (mt * b + t * c)
    };
    // Where the distance turns: the roots of its derivative.
    let (a, b, c) = (d[1] - d[0], d[2] - d[1], d[3] - d[2]);
    let mut stops = [1.0; 3];
    let mut n_stops = 0;
    for r in solve_quadratic(a, 2.0 * (b - a), a - 2.0 * b + c) {
        if r > 0.0 && r < 1.0 {
            stops[n_stops] = r;
            n_stops += 1;
        }
    }
    if n_stops == 2 && stops[0] > stops[1] {
        stops.swap(0, 1);
    }
    let mut found = ([0.0; 4], 0);
    let mut push = |t: f64| {
        found.0[found.1] = t;
        found.1 += 1;
    };
    let (mut lo, mut f_lo) = (0.0, d[0]);
    for &hi in &stops[..=n_stops] {
        let f_hi = if hi == 1.0 { d[3] } else { eval(hi) };
        if f_lo == 0.0 {
            push(lo);
        } else if f_hi != 0.0 && (f_lo < 0.0) != (f_hi < 0.0) {
            // Newton's steps from where the chord crosses, each kept
            // inside the stretch that still holds the change of sign: a
            // step that leaves it gives way to halving it.
            let (mut lo, mut hi) = (lo, hi);
            let mut t = lo + (hi - lo) * (f_lo / (f_lo - f_hi));
            for _ in 0..64 {
                if !(t > lo && t < hi) {
                    t = 0.5 * (lo + hi);
                }
                let f = eval(t);
                if f == 0.0 {
                    break;
                }
                if (f < 0.0) == (f_lo < 0.0) {
                    lo = t;
                } else {
                    hi = t;
                }
                let mt = 1.0 - t;
                let slope = 3.0 * (mt * (mt * a + 2.0 * t * b) + t * t * c);
                let next = t - f / slope;
                if !(next > lo && next < hi) {
                    if hi - lo <= 4.0 * f64::EPSILON {
                        break;
                    }
                    t = 0.5 * (lo + hi);
                } else if math::abs(next - t) <= 2.0 * f64::EPSILON {
                    t = next;
                    break;
                } else {
                    t = next;
                }
            }
            push(t);
        }
        (lo, f_lo) = (hi, f_hi);
    }
    if f_lo == 0.0 {
        push(1.0);
    }
    found
}

/// The first place, along the ray from `at` in direction `dir` (a unit
/// vector) no further than `reach`, where `side` crosses it, as an element
/// index and a parameter on it.
///
/// A ray that passes through a joint of `side` crosses there, though the
/// curves on either side may each put the crossing a rounding error past
/// their own end and report none. That is no rare ray: at a symmetric
/// corner, the cut of a dash edge that lies exactly on the vertex runs from
/// the inner corner straight through the vertex. So a ray with no other
/// crossing takes the first joint that lies on it.
///
/// Only the elements of `side` in `span` are looked at. A dash that goes
/// nearly all the way round a contour passes the corner its one end is in
/// a second time with its other end, or comes within the ray's reach of it.
/// The place wanted is on the stretch of `side` in the edge's own window,
/// not on the first stretch the ray meets.
fn ray_hit(
    side: &BezPath,
    span: Range<usize>,
    at: Point,
    dir: Vec2,
    reach: f64,
) -> Option<(usize, f64)> {
    let els = side.elements();
    let span = span.start.max(1)..span.end.min(els.len());
    let mut best: Option<(f64, usize, f64)> = None;
    for i in span.clone() {
        let Some(p0) = els[i - 1].end_point() else {
            continue;
        };
        let Some(seg) = seg_from(p0, els[i]) else {
            continue;
        };
        let (ts, n) = line_crossings(&seg, at, dir);
        for &t in &ts[..n] {
            let along = (seg.eval(t) - at).dot(dir);
            if (0.0..=reach).contains(&along) && best.is_none_or(|(b, ..)| along < b) {
                best = Some((along, i, t));
            }
        }
    }
    if best.is_none() {
        // How far off the ray a joint may lie and still be on it: far less
        // than anything drawn, far more than a crossing is ever misplaced.
        let slack = 1e-7 * reach;
        for i in span {
            let (Some(p0), Some(p1)) = (els[i - 1].end_point(), els[i].end_point()) else {
                continue;
            };
            for (joint, t) in [(p0, 0.0), (p1, 1.0)] {
                let to = joint - at;
                let along = to.dot(dir);
                if (0.0..=reach).contains(&along)
                    && math::abs(to.cross(dir)) <= slack
                    && best.is_none_or(|(b, ..)| along < b)
                {
                    best = Some((along, i, t));
                }
            }
        }
    }
    best.map(|(_, i, t)| (i, t))
}

/// Cut `side` off at parameter `t` of its drawing element `i`.
fn cut_back(side: &mut BezPath, i: usize, t: f64) {
    let t = snap(t);
    let els = side.elements();
    let (Some(p0), Some(&el)) = (els[i - 1].end_point(), els.get(i)) else {
        return;
    };
    let Some(seg) = seg_from(p0, el) else {
        return;
    };
    if t <= 0.0 {
        side.truncate(i);
        return;
    }
    side.truncate(i + 1);
    if t < 1.0 {
        side.elements_mut()[i] = seg_el(&seg.subsegment(0.0..t));
    }
}

/// Whether the offset of `c` by `d`, along kurbo's normal, is sure to run
/// the way the curve does all along: whether the curve nowhere turns
/// towards it on a radius as short as `d`.
fn runs_forwards(c: &CubicBez, d: f64) -> bool {
    // The offset moves `1 − κ·d` times as fast as the curve. The curve's
    // velocity is three times the quadratic that the legs of its polygon
    // control, and `κ·|v|³` two thirds of the one that `v0×v1`, `v0×v2 / 2`
    // and `v1×v2` do. A quadratic stays between its controls. `k` is
    // `2/3·d`, over the share of the curve that is looked at.
    fn bounded([v0, v1, v2]: [Vec2; 3], k: f64, depth: u32) -> bool {
        let most = (k * v0.cross(v1))
            .max(0.5 * k * v0.cross(v2))
            .max(k * v1.cross(v2));
        let chord = v0 + v1 + v2;
        let slowest = v0.dot(chord).min(v1.dot(chord)).min(v2.dot(chord));
        let len2 = chord.hypot2();
        if slowest > 0.0
            && (most <= 0.0 || most * len2 * math::sqrt(len2) < slowest * slowest * slowest)
        {
            return true;
        }
        let (a, b) = (v0.lerp(v1, 0.5), v1.lerp(v2, 0.5));
        let m = a.lerp(b, 0.5);
        depth > 0
            && bounded([v0, a, m], 2.0 * k, depth - 1)
            && bounded([m, b, v2], 2.0 * k, depth - 1)
    }
    let legs = [c.p1 - c.p0, c.p2 - c.p1, c.p3 - c.p2];
    bounded(legs, 2.0 / 3.0 * d, 5)
}

/// Where the open runs `a`, from its drawing element `from` on, and `b`
/// cross, if they do in one place only: the element and the parameter on
/// each.
fn sole_crossing(
    a: &[PathEl],
    from: usize,
    b: &[PathEl],
    accuracy: f64,
) -> Option<[(usize, f64); 2]> {
    let seg = |els: &[PathEl], i: usize| seg_from(els[i - 1].end_point()?, els[i]);
    let mut found = None;
    for i in from.max(1)..a.len() {
        let sa = seg(a, i)?;
        let box_a = crate::clip::control_box(&sa);
        for j in 1..b.len() {
            let sb = seg(b, j)?;
            if !crate::broad::overlaps(box_a, crate::clip::control_box(&sb), 0.0) {
                continue;
            }
            for (s, t) in crate::split::segment_pair_params(&sa, &sb, false, false, accuracy) {
                if found.is_some() {
                    return None;
                }
                found = Some([(i, s), (j, t)]);
            }
        }
    }
    found
}

/// Cut everything before parameter `t` of its drawing element `i` off the
/// start of `side`.
fn cut_front(side: &mut BezPath, i: usize, t: f64) {
    let t = snap(t);
    let els = side.elements();
    let n = els.len();
    let (Some(p0), Some(&el)) = (els[i - 1].end_point(), els.get(i)) else {
        return;
    };
    let Some(seg) = seg_from(p0, el) else {
        return;
    };
    let head = if t >= 1.0 {
        [Some(PathEl::MoveTo(seg.end())), None]
    } else if t <= 0.0 {
        [Some(PathEl::MoveTo(p0)), Some(el)]
    } else {
        let rest = seg.subsegment(t..1.0);
        [Some(PathEl::MoveTo(rest.start())), Some(seg_el(&rest))]
    };
    let kept = 1 + usize::from(head[1].is_some());
    let els = side.elements_mut();
    els.copy_within(i + 1..n, kept);
    for (slot, el) in els.iter_mut().zip(head.into_iter().flatten()) {
        *slot = el;
    }
    side.truncate(kept + n - i - 1);
}

/// A dash's slanted end, from `from`, where the output is, to `to`.
struct Cut {
    from: Point,
    to: Point,
    /// Where the cut crosses the path.
    on_path: Point,
    /// How far along the cut, towards `to`, the band's middle is from the
    /// path.
    shift: f64,
    /// The outer edge of the corner's bevel, which a round cap stops at
    /// (see [`half_circle_behind`]).
    chord: Option<(Point, Point)>,
}

impl Cut {
    /// Draw the cut with `cap` on it, facing `fwd`, a unit vector. Either
    /// cap is as wide as the band and `half` deep, set where the band's
    /// middle crosses the cut, and the rest of the cut is butt: the half
    /// circle about that point for a round cap, the rectangle for a square
    /// one. Where the cut is square to the band, both are the usual caps
    /// exactly. A half circle about the band's middle stays inside the
    /// stroke however the cut has turned, which a cap stretched over the
    /// whole of a slanted cut does not. `close` ends a start cap, back at
    /// the run's first point.
    fn cap(&self, out: &mut BezPath, cap: Cap, tolerance: f64, half: f64, fwd: Vec2, close: bool) {
        let along = self.to - self.from;
        let len = math::hypot(along.x, along.y);
        let depth = half * fwd;
        if len > 0.0 && cap != Cap::Butt {
            let u = along * (1.0 / len);
            // The band's middle along the cut, and how much of the cut the
            // cap takes either side of it. A cap that ends within a sliver
            // of the cut's end ends on it: a cut square to the band is all
            // cap, as it always was.
            let at = ((self.on_path - self.from).dot(u) + self.shift).clamp(0.0, len);
            let r = half.min(at).min(len - at);
            let sliver = SLIVER * (1.0 + len);
            let a = if at - r <= sliver {
                self.from
            } else {
                self.from + (at - r) * u
            };
            let b = if at + r >= len - sliver {
                self.to
            } else {
                self.from + (at + r) * u
            };
            if a != self.from {
                out.line(a);
            }
            if cap == Cap::Square {
                out.line(a + depth);
                out.line(b + depth);
                out.line(b);
            } else {
                // The half circle from `a` round to `b`, on the side `fwd`
                // faces.
                let mid = a.midpoint(b);
                let across = a - mid;
                let deep = r * fwd;
                let sign = if across.cross(deep) < 0.0 { -1.0 } else { 1.0 };
                if !half_circle_behind(out, tolerance, mid, across, sign, self.chord) {
                    let m = Affine::new([across.x, across.y, deep.x, deep.y, mid.x, mid.y]);
                    unit_arc(tolerance, 0.0, PI, |p1, p2, p3| {
                        out.curve(m * p1, m * p2, m * p3);
                    });
                }
                // End exactly on the cut. An ulp off it, the outline would
                // close with an edge too short to have a side.
                if let Some(PathEl::CurveTo(_, _, end)) = out.elements_mut().last_mut() {
                    *end = b;
                }
                if b == self.to {
                    if close {
                        out.close();
                    }
                    return;
                }
            }
        }
        if close {
            out.close();
        } else {
            out.line(self.to);
        }
    }
}

/// The drawing element of `seg`.
pub(crate) fn seg_el(seg: &PathSeg) -> PathEl {
    match *seg {
        PathSeg::Line(l) => PathEl::LineTo(l.p1),
        PathSeg::Quad(q) => PathEl::QuadTo(q.p1, q.p2),
        PathSeg::Cubic(c) => PathEl::CurveTo(c.p1, c.p2, c.p3),
    }
}

/// Continue `side` to `pt`, unless it already ends there.
fn continue_to(side: &mut BezPath, pt: Point) {
    if side.elements().last().and_then(|el| el.end_point()) != Some(pt) {
        side.line(pt);
    }
}

/// Continue `side` to `pt`, unless it ends there already to within
/// rounding.
///
/// This draws a collapsed offset; see [`collapsed_offset`]. At exactly the
/// collapsing width the offset's end is the point the boundary stands on,
/// worked out again, and lines an ulp long between such points cross one
/// another at random: four of them at each corner of a rounded rectangle,
/// which sent it down the slow path of the region construction.
pub(crate) fn continue_past_rounding(side: &mut BezPath, pt: Point) {
    let there = side
        .elements()
        .last()
        .and_then(|el| el.end_point())
        .is_some_and(|current| {
            let gap = current - pt;
            math::hypot(gap.x, gap.y) <= SLIVER * (1.0 + pt.to_vec2().hypot())
        });
    if !there {
        side.line(pt);
    }
}

/// Connect `side`'s current endpoint to `offset`'s start point if they
/// differ, and say whether a line was added. They coincide exactly after a
/// regular join. An inner clip leaves the boundary at the clip point
/// instead, and a curve offset has to start from its true offset origin.
///
/// A `raw` offset takes no line for a gap of rounding size. After a join
/// the two points are the same point worked out twice, and a line an ulp
/// long between them would stand between the join's own line and the
/// offset it leads to.
fn heal_start(side: &mut BezPath, offset: &BezPath, raw: bool) -> bool {
    if let (Some(PathEl::MoveTo(start)), Some(current)) = (
        offset.elements().first(),
        side.elements().last().and_then(|el| el.end_point()),
    ) {
        if current != *start {
            let gap = current - *start;
            if raw && math::hypot(gap.x, gap.y) <= SLIVER * (1.0 + start.to_vec2().hypot()) {
                return false;
            }
            side.line(*start);
            return true;
        }
    }
    false
}

/// kurbo's `offset_cubic` of `c` by `d`, into `out`, for any cubic.
///
/// kurbo's offset works from the curve's direction at its ends, and a cubic
/// with a handle on its own end point has none there. For some such
/// pieces what comes back is not a number: of the pieces from a place on
/// one such cubic to its end, one in eighty, at any tolerance. A dash that
/// ends where the curve does is such a piece, and its outline went out
/// with those in it. So a handle that close to its end is first moved a
/// hair off it, along the way the curve does leave: a thousand millionth
/// of the curve's size, which moves the offset by as little.
///
/// Should the offset still not be finite, it is the straight line between
/// its two ends, which are known from the curve's tangents there.
pub(crate) fn offset_piece(c: CubicBez, d: f64, tolerance: f64, out: &mut BezPath) {
    let (tan0, tan1) = tangents(&PathSeg::Cubic(c));
    offset_cubic(eased(&c, tan0, tan1), d, tolerance, out);
    settle(&c, tan0, tan1, d, out);
}

/// [`offset_piece`] of `c` by `d` into `positive` and by `-d` into
/// `negative`, in one pass of kurbo's `offset_cubic_pair`.
///
/// Each path comes out as `offset_piece` leaves it, to the bit: kurbo makes
/// the same decisions for a side whether or not it has the other in hand,
/// and what is done here before and after is done for each as it is there.
pub(crate) fn offset_piece_pair(
    c: CubicBez,
    d: f64,
    tolerance: f64,
    positive: &mut BezPath,
    negative: &mut BezPath,
) {
    let (tan0, tan1) = tangents(&PathSeg::Cubic(c));
    let eased = eased(&c, tan0, tan1);
    // kurbo continues two paths from where they stand, so each is started
    // here, where `offset_cubic` starts it.
    let norm = tangents(&PathSeg::Cubic(eased)).0.normalize().turn_90();
    positive.truncate(0);
    negative.truncate(0);
    positive.start_at(eased.p0 + d * norm);
    negative.start_at(eased.p0 + -d * norm);
    offset_cubic_pair(eased, d, tolerance, positive, negative);
    settle(&c, tan0, tan1, d, positive);
    settle(&c, tan0, tan1, -d, negative);
}

/// `c` as kurbo is given it by [`offset_piece`], whose tangents at its ends
/// are `tan0` and `tan1`: with a handle that lies on its end point moved a
/// hair off it, and made the smallest of loops if it is at rest between its
/// ends (see [`looped`]).
#[inline]
fn eased(c: &CubicBez, tan0: Vec2, tan1: Vec2) -> CubicBez {
    const HAIR: f64 = 1e-9;
    let size = [c.p1 - c.p0, c.p2 - c.p0, c.p3 - c.p0, c.p3 - c.p2]
        .iter()
        .fold(0.0, |m: f64, v| m.max(math::hypot(v.x, v.y)));
    let mut eased = *c;
    let (h0, h1) = (math::hypot(tan0.x, tan0.y), math::hypot(tan1.x, tan1.y));
    if size > 0.0 && h0 > 0.0 && h1 > 0.0 {
        let hair = HAIR * size;
        let (lead, trail) = (c.p1 - c.p0, c.p3 - c.p2);
        if math::hypot(lead.x, lead.y) < hair {
            eased.p1 = c.p0 + tan0 * (hair / h0);
        }
        if math::hypot(trail.x, trail.y) < hair {
            eased.p2 = c.p3 - tan1 * (hair / h1);
        }
    }
    looped(&eased).unwrap_or(eased)
}

/// Make kurbo's offset of `c` by `d`, in `out`, one the band can use: the
/// straight line between the offset's two ends if it is empty or not
/// finite, and otherwise with no piece that crosses itself (see
/// [`uncross`]).
#[inline]
fn settle(c: &CubicBez, tan0: Vec2, tan1: Vec2, d: f64, out: &mut BezPath) {
    let finite = |el: &PathEl| match *el {
        PathEl::MoveTo(a) | PathEl::LineTo(a) => a.is_finite(),
        PathEl::QuadTo(a, b) => a.is_finite() && b.is_finite(),
        PathEl::CurveTo(a, b, c) => a.is_finite() && b.is_finite() && c.is_finite(),
        PathEl::ClosePath => true,
    };
    if out.elements().is_empty() || !out.elements().iter().all(finite) {
        out.truncate(0);
        out.start_at(c.p0 + d * Band::unit_norm(tan0));
        out.line(c.p3 + d * Band::unit_norm(tan1));
        return;
    }
    uncross(out);
}

/// `c` with both handles a hair longer, if it comes to rest between its
/// ends: an exact cusp, made the smallest of loops.
///
/// At a cusp the tangent turns half a turn at once, and which way round is
/// not in the curve: lengthen its handles by anything at all and it is a
/// loop, shorten them and it is a point the curve turns back at. An offset
/// swings round the cusp one way or the other accordingly, over the tip or
/// back through the curve's own strands. kurbo decides by the sign of a
/// quantity that is zero at a cusp. Where it is exactly zero, as for a
/// whole cubic with round coordinates, it reads a loop. For a piece of the
/// same cubic, cut out by a dash, it is rounding either way, and not the
/// same way from one kurbo to the next: over the cusp of `M50,200 C200,50
/// 0,50 250,200`, a dash of a stroke on one side has the cap round the tip
/// that the solid stroke has there under 0.13.1 and lacks it under 0.13.2,
/// and on the other side the dash had a cap the solid stroke never had.
///
/// So the choice is made here, as kurbo makes it for the whole curve:
/// handles a thousand millionth longer put the piece on the loop's side by
/// many times any rounding, and move it by nothing that shows.
fn looped(c: &CubicBez) -> Option<CubicBez> {
    const HAIR: f64 = 1e-9;
    let (d0, d1, d2) = (c.p1 - c.p0, c.p2 - c.p1, c.p3 - c.p2);
    // The velocity is a quadratic with these for control points, and it
    // passes through nothing they do not surround: where they all point
    // within a quarter turn of each other, it does not come near zero.
    if d0.dot(d1) > 0.0 && d1.dot(d2) > 0.0 && d0.dot(d2) > 0.0 {
        return None;
    }
    let reach = d0.hypot2().max(d1.hypot2()).max(d2.hypot2());
    if d0.hypot2() == 0.0 || d2.hypot2() == 0.0 {
        return None;
    }
    let velocity = kurbo::QuadBez::new(d0.to_point(), d1.to_point(), d2.to_point());
    let slowest = kurbo::ParamCurveNearest::nearest(&velocity, Point::ORIGIN, 1e-9);
    let at_rest = slowest.distance_sq <= HAIR * HAIR * reach;
    (at_rest && slowest.t > 0.0 && slowest.t < 1.0)
        .then(|| CubicBez::new(c.p0, c.p1 + HAIR * d0, c.p2 - HAIR * d2, c.p3))
}

/// Where a cubic crosses itself, as its two parameters in order, if it
/// does between its ends.
///
/// With the cubic as `a t³ + b t² + c t + p0`, two parameters `t1` and
/// `t2` of one point have `a (s² − p) + b s + c = 0` for their sum `s` and
/// product `p`, which the cross products with `a` and with `b` solve.
pub(crate) fn self_crossing(c: &CubicBez) -> Option<(f64, f64)> {
    // Nearly every cubic goes one way: its three legs point within a
    // quarter turn of each other, so it moves steadily along the line
    // between them and cannot come back to where it was.
    let (d0, d1, d2) = (c.p1 - c.p0, c.p2 - c.p1, c.p3 - c.p2);
    if d0.dot(d1) > 0.0 && d1.dot(d2) > 0.0 && d0.dot(d2) > 0.0 {
        return None;
    }
    let a = (c.p3 - c.p0) + 3.0 * (c.p1 - c.p2);
    let b = 3.0 * ((c.p2 - c.p1) - (c.p1 - c.p0));
    let c1 = 3.0 * (c.p1 - c.p0);
    let ab = a.cross(b);
    if ab == 0.0 {
        return None;
    }
    let sum = -a.cross(c1) / ab;
    let product = sum * sum - b.cross(c1) / ab;
    let disc = sum * sum - 4.0 * product;
    // Two parameters, not one twice: that is a cusp, which crosses nothing.
    if disc.is_nan() || disc <= 0.0 {
        return None;
    }
    let root = math::sqrt(disc);
    let (t1, t2) = (0.5 * (sum - root), 0.5 * (sum + root));
    // A curve that only closes on itself, end on end, does not cross.
    (t1 >= 0.0 && t2 <= 1.0 && (t1 > 0.0 || t2 < 1.0)).then_some((t1, t2))
}

/// Cut every cubic of `path` that crosses itself in two, between the two
/// places where it does.
///
/// Everything that looks for the crossings of an outline looks between
/// its pieces, since kurbo up to 0.13.1 never gave an offset that crossed
/// itself within one. Since 0.13.2 it does: the offset of a loop towards
/// its inside can be one cubic whose ends cross, and nothing then saw that
/// the loop's inner edge closes there, so the edge was dropped whole and
/// the loop came out filled. In two halves it is the same curve, and its
/// crossing is between pieces again.
fn uncross(path: &mut BezPath) {
    let crossed = |els: &[PathEl]| {
        let mut last = Point::ORIGIN;
        els.iter().any(|el| {
            let found = match *el {
                PathEl::CurveTo(p1, p2, p3) => {
                    self_crossing(&CubicBez::new(last, p1, p2, p3)).is_some()
                }
                _ => false,
            };
            last = el.end_point().unwrap_or(last);
            found
        })
    };
    if !crossed(path.elements()) {
        return;
    }
    let els: alloc::vec::Vec<PathEl> = path.elements().to_vec();
    path.truncate(0);
    let mut last = Point::ORIGIN;
    for el in els {
        match el {
            PathEl::CurveTo(p1, p2, p3) => {
                let c = CubicBez::new(last, p1, p2, p3);
                match self_crossing(&c) {
                    Some((t1, t2)) => {
                        let mid = 0.5 * (t1 + t2);
                        let (head, tail) = (c.subsegment(0.0..mid), c.subsegment(mid..1.0));
                        path.curve(head.p1, head.p2, head.p3);
                        // The halves meet where the whole ends, to the bit.
                        path.curve(tail.p1, tail.p2, p3);
                    }
                    None => path.put(el),
                }
            }
            _ => path.put(el),
        }
        last = el.end_point().unwrap_or(last);
    }
}

/// Append `elements` (an open `MoveTo`-led run) to `out`, reversed.
pub(crate) fn extend_reversed(out: &mut BezPath, elements: &[PathEl]) {
    for i in (1..elements.len()).rev() {
        let end = elements[i - 1].end_point().unwrap();
        match elements[i] {
            PathEl::LineTo(_) => out.line(end),
            PathEl::QuadTo(p1, _) => out.quad(p1, end),
            PathEl::CurveTo(p1, p2, _) => out.curve(p2, p1, end),
            _ => unreachable!("reversed run contains only drawing elements"),
        }
    }
}

/// Half-circle cap. `norm` points from the band midpoint to the arc's
/// start, which is the boundary the output currently sits on, and its
/// length is the radius.
pub(crate) fn round_cap(out: &mut BezPath, tolerance: f64, center: Point, norm: Vec2) {
    round_join(out, tolerance, center, norm, PI);
}

/// The arc about `center` from `center + from`, turning `sweep` radians
/// the way [`rotate`] does.
fn arc(out: &mut BezPath, tolerance: f64, center: Point, from: Vec2, sweep: f64) {
    let a = Affine::new([from.x, from.y, -from.y, from.x, center.x, center.y]);
    unit_arc(tolerance, 0.0, sweep, |p1, p2, p3| {
        out.curve(a * p1, a * p2, a * p3);
    });
}

/// `v` at unit length, or as it is if it has none.
fn unit(v: Vec2) -> Vec2 {
    let h = math::hypot(v.x, v.y);
    if h > 0.0 { v * (1.0 / h) } else { v }
}

/// A round cap that has gone on into a miter, from the current point, on
/// the band's edge to the left of `fwd`, round to `to` on its other edge.
///
/// The dash stops at `corner`, the band's own corner, facing `fwd`, where
/// the band turns towards `sweep.away`. Its round end has kept going
/// straight, `sweep.depth` past the corner, and the miter's far edge has
/// cut off what reached past it: the outline follows the band's own edge
/// on, then what is left of the half circle, then the miter's far edge
/// back to where the next segment's edge starts. From there the cap about
/// the corner takes it round to the band's other edge, as it does where
/// the dash ends a little past the corner. At depth 0 that is the usual
/// cap, and at `(w/2)·tan(θ/2)` the half circle has shrunk to the miter's
/// tip and the miter is whole: a pill pushed into the corner until it
/// fills the point.
///
/// Nothing here is outside the solid stroke, and nothing changes shape but
/// by being cut off: the dash's end stays the round end it was.
fn swept_cap(
    out: &mut BezPath,
    tolerance: f64,
    corner: Point,
    fwd: Vec2,
    sweep: Sweep,
    half: f64,
    to: Point,
) {
    const NONE: f64 = 1e-9;
    let cross = fwd.cross(sweep.away);
    let sin = math::abs(cross);
    let theta = math::atan2(sin, fwd.dot(sweep.away));
    // From the cap's center to where it starts, on the left of `fwd`:
    // `rotate` turns that towards `fwd`.
    let from = half * Vec2::new(fwd.y, -fwd.x);
    let center = corner + sweep.depth * fwd;
    // How much of the half circle the far edge leaves on the miter's side:
    // the whole of the join's arc at depth 0, none once the tip is in.
    let reach = math::acos((1.0 - sweep.depth * sin / half).clamp(-1.0, 1.0));
    let left = (theta - reach).clamp(0.0, theta);
    if cross > 0.0 {
        // The miter is on the side the cap starts on.
        out.line(center + from);
        if left > NONE {
            arc(out, tolerance, center, from, left);
        }
        let next = rotate(from, theta);
        out.line(corner + next);
        if PI - theta > NONE {
            arc(out, tolerance, corner, next, PI - theta);
        }
        // End exactly on the band's other edge.
        match out.elements_mut().last_mut() {
            Some(PathEl::CurveTo(_, _, end)) if PI - theta > NONE => *end = to,
            _ => out.line(to),
        }
    } else {
        if PI - theta > NONE {
            arc(out, tolerance, corner, from, PI - theta);
        }
        if left > NONE {
            let on = rotate(from, PI - left);
            out.line(center + on);
            arc(out, tolerance, center, on, left);
            if let Some(PathEl::CurveTo(_, _, end)) = out.elements_mut().last_mut() {
                *end = center - from;
            }
        } else {
            out.line(center - from);
        }
        out.line(to);
    }
}

/// [`round_cap`], kept behind the line through `chord` where it has one.
fn round_cap_behind(
    out: &mut BezPath,
    tolerance: f64,
    center: Point,
    norm: Vec2,
    chord: Option<(Point, Point)>,
) {
    if !half_circle_behind(out, tolerance, center, norm, 1.0, chord) {
        round_cap(out, tolerance, center, norm);
    }
}

/// The outer edge of the bevel at a corner with vertex `v`, where the path
/// arrives along `t_in` and leaves along `t_out`: from the incoming
/// segment's side to the outgoing one's. `None` unless the band has a join
/// there and it is a bevel, or a miter past its limit.
pub(crate) fn bevel_chord(
    v: Point,
    t_in: Vec2,
    t_out: Vec2,
    p: &BandParams<'_>,
) -> Option<(Point, Point)> {
    let cross = t_in.cross(t_out);
    let dot = t_in.dot(t_out);
    let hypot = math::hypot(cross, dot);
    if cross == 0.0 || (dot > 0.0 && math::abs(cross) < hypot * p.join_thresh) {
        return None;
    }
    let miter_ok = 2.0 * hypot < (hypot + dot) * p.miter_limit * p.miter_limit;
    if p.join == Join::Round || (p.join == Join::Miter && miter_ok) {
        return None;
    }
    // The join lies on the left of a turn to the right, as far out as the
    // band reaches on that side.
    let d = if cross > 0.0 { -p.d_left } else { p.d_right };
    let (h_in, h_out) = (t_in.hypot(), t_out.hypot());
    if d == 0.0 || h_in == 0.0 || h_out == 0.0 {
        return None;
    }
    Some((
        v + t_in.turn_90() * (d / h_in),
        v + t_out.turn_90() * (d / h_out),
    ))
}

/// The half circle about `center` from `center + from` to `center − from`,
/// turning the way `sign` says ([`rotate`]'s way for `1`), kept behind the
/// line through `chord`. Draws nothing and returns `false` when the line
/// does not cut it, so the caller draws its usual cap.
///
/// `chord` is the outer edge of a bevel join the cap faces. The band stops
/// at that edge, and a cap about a point within half a width of the corner
/// would reach past it. The part of the half circle beyond the line is
/// outside the stroke and nothing else: both segments' strips lie behind
/// the line. So the cap goes straight along the line there, and as the
/// dash's edge passes the vertex the cap turns into the bevel without a
/// step.
fn half_circle_behind(
    out: &mut BezPath,
    tolerance: f64,
    center: Point,
    from: Vec2,
    sign: f64,
    chord: Option<(Point, Point)>,
) -> bool {
    let norm = from;
    let r = math::hypot(norm.x, norm.y);
    let cut = chord.and_then(|(a, b)| {
        let along = b - a;
        let len = math::hypot(along.x, along.y);
        if len == 0.0 || r == 0.0 {
            return None;
        }
        // The line's unit normal, away from the cap's center, and how far
        // the center lies behind the line.
        let mut n = along.turn_90() * (1.0 / len);
        let mut behind = (a - center).dot(n);
        if behind < 0.0 {
            n = -n;
            behind = -behind;
        }
        if behind >= r {
            return None;
        }
        // The cap is `center + rotate(norm, sign·t)` for `t` from 0 to π.
        // It is past the line for `t` within `reach` of `facing`.
        let facing = math::atan2(sign * norm.cross(n), norm.dot(n));
        let reach = math::acos(behind / r);
        let (lo, hi) = ((facing - reach).max(0.0), (facing + reach).min(PI));
        (hi - lo > 1e-9).then_some((lo, hi))
    });
    let Some((lo, hi)) = cut else {
        return false;
    };
    if lo > 0.0 {
        arc(out, tolerance, center, norm, sign * lo);
    }
    out.line(center + rotate(norm, sign * hi));
    if hi < PI {
        arc(
            out,
            tolerance,
            center,
            rotate(norm, sign * hi),
            sign * (PI - hi),
        );
    }
    // End where the plain cap does, on the band's other edge.
    match out.elements_mut().last_mut() {
        Some(PathEl::CurveTo(_, _, end)) if hi < PI => *end = center - norm,
        _ => out.line(center - norm),
    }
    true
}

/// Arc on the left boundary from the previous normal to `norm`, sweeping
/// `angle` around `center`. Ported from kurbo.
fn round_join(out: &mut BezPath, tolerance: f64, center: Point, norm: Vec2, angle: f64) {
    let a = Affine::new([norm.x, norm.y, -norm.y, norm.x, center.x, center.y]);
    unit_arc(tolerance, PI - angle, angle, |p1, p2, p3| {
        out.curve(a * p1, a * p2, a * p3);
    });
}

/// Mirror-image of [`round_join`] for the right boundary.
fn round_join_rev(out: &mut BezPath, tolerance: f64, center: Point, norm: Vec2, angle: f64) {
    let a = Affine::new([norm.x, norm.y, norm.y, -norm.x, center.x, center.y]);
    unit_arc(tolerance, PI - angle, angle, |p1, p2, p3| {
        out.curve(a * p1, a * p2, a * p3);
    });
}

/// The unit circle from `start` sweeping `sweep` radians as cubics, cut as
/// kurbo's `Arc::to_cubic_beziers` cuts it, but through [`math`], so the
/// `libm` feature draws the same bits on every target.
fn unit_arc(tolerance: f64, start: f64, sweep: f64, mut curve: impl FnMut(Point, Point, Point)) {
    let sign = sweep.signum();
    let n_err = math::powf(1.1163 / tolerance, 1.0 / 6.0).max(3.999_999);
    let n = math::ceil(n_err * math::abs(sweep) * (1.0 / (2.0 * PI)));
    let step = sweep / n;
    let arm = (4.0 / 3.0) * math::tan(math::abs(0.25 * step)) * sign;
    let at = |angle: f64| Vec2::new(math::cos(angle), math::sin(angle));
    let mut angle = start;
    let mut from = at(angle);
    for _ in 0..n as usize {
        let to_angle = angle + step;
        let to = at(to_angle);
        let p1 = from + arm * at(angle + FRAC_PI_2);
        let p2 = to - arm * at(to_angle + FRAC_PI_2);
        curve(p1.to_point(), p2.to_point(), to.to_point());
        angle = to_angle;
        from = to;
    }
}

/// Square cap. Same `norm` convention as [`round_cap`].
pub(crate) fn square_cap(out: &mut BezPath, close: bool, center: Point, norm: Vec2) {
    let a = Affine::new([norm.x, norm.y, -norm.y, norm.x, center.x, center.y]);
    out.line(a * Point::new(1.0, 1.0));
    out.line(a * Point::new(-1.0, 1.0));
    if close {
        out.close();
    } else {
        out.line(a * Point::new(-1.0, 0.0));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A cubic's crossing with itself is found where it is, and only where
    /// there is one between its ends.
    #[test]
    fn a_cubic_crossing_itself_is_found() {
        // A loop: the two parameters are one point.
        let looped = CubicBez::new((20.0, 150.0), (200.0, 20.0), (0.0, 20.0), (180.0, 150.0));
        let (t1, t2) = self_crossing(&looped).expect("the loop crosses itself");
        assert!(0.0 < t1 && t1 < t2 && t2 < 1.0, "{t1} {t2}");
        assert!((looped.eval(t1) - looped.eval(t2)).hypot() < 1e-9);
        // An arch, an S and a line do not cross themselves.
        for c in [
            CubicBez::new((0.0, 0.0), (0.0, 90.0), (30.0, 90.0), (30.0, 0.0)),
            CubicBez::new((0.0, 0.0), (50.0, -80.0), (50.0, 80.0), (100.0, 0.0)),
            CubicBez::new((0.0, 0.0), (10.0, 10.0), (20.0, 20.0), (30.0, 30.0)),
        ] {
            assert_eq!(self_crossing(&c), None, "{c:?}");
        }
        // A cusp is one parameter twice, which crosses nothing.
        let cusp = CubicBez::new((50.0, 200.0), (200.0, 50.0), (0.0, 50.0), (250.0, 200.0));
        assert_eq!(self_crossing(&cusp), None);
        // A curve that closes end on end meets itself only there.
        let drop = CubicBez::new((100.0, 68.0), (92.0, 47.0), (108.0, 47.0), (100.0, 68.0));
        assert_eq!(self_crossing(&drop), None);
    }

    /// An offset that comes back as one cubic crossing itself goes on as
    /// two that cross each other: the same curve, to rounding.
    #[test]
    fn an_offset_crossing_itself_is_cut_in_two() {
        let whole = CubicBez::new(
            (100.93, 67.53),
            (93.69, 48.82),
            (106.31, 48.82),
            (99.07, 67.53),
        );
        assert!(self_crossing(&whole).is_some());
        let mut path = BezPath::new();
        path.move_to(whole.p0);
        path.curve_to(whole.p1, whole.p2, whole.p3);
        uncross(&mut path);
        let halves: alloc::vec::Vec<CubicBez> = path
            .segments()
            .map(|seg| match seg {
                PathSeg::Cubic(c) => c,
                other => panic!("{other:?}"),
            })
            .collect();
        assert_eq!(halves.len(), 2);
        assert_eq!((halves[0].p0, halves[1].p3), (whole.p0, whole.p3));
        assert!(halves.iter().all(|half| self_crossing(half).is_none()));
        // Each half is a stretch of the whole.
        let (t1, t2) = self_crossing(&whole).unwrap();
        let mid = 0.5 * (t1 + t2);
        for (half, (from, to)) in halves.iter().zip([(0.0, mid), (mid, 1.0)]) {
            for k in 0..=8 {
                let u = f64::from(k) / 8.0;
                let on_whole = whole.eval(from + u * (to - from));
                assert!((half.eval(u) - on_whole).hypot() < 1e-9);
            }
        }
        // And a path with nothing to cut is left as it is.
        let mut plain = BezPath::new();
        plain.move_to((0.0, 0.0));
        plain.curve_to((0.0, 90.0), (30.0, 90.0), (30.0, 0.0));
        let before = plain.clone();
        uncross(&mut plain);
        assert_eq!(plain, before);
    }

    /// A cubic at rest between its ends is made a loop by a hair, and no
    /// other cubic is touched.
    #[test]
    fn an_exact_cusp_is_made_a_loop() {
        let cusp = CubicBez::new((50.0, 200.0), (200.0, 50.0), (0.0, 50.0), (250.0, 200.0));
        let made = looped(&cusp).expect("at rest at its middle");
        assert_eq!((made.p0, made.p3), (cusp.p0, cusp.p3));
        assert!((made.p1 - cusp.p1).hypot() < 1e-6 && (made.p2 - cusp.p2).hypot() < 1e-6);
        assert!(self_crossing(&made).is_some(), "a loop crosses itself");
        // So is a piece of it that holds the cusp, which is what a dash is.
        assert!(looped(&cusp.subsegment(0.31..0.74)).is_some());
        // A piece that stops short of the cusp, a loop, an arch and an S
        // are not at rest anywhere.
        for c in [
            cusp.subsegment(0.0..0.45),
            CubicBez::new((20.0, 150.0), (200.0, 20.0), (0.0, 20.0), (180.0, 150.0)),
            CubicBez::new((0.0, 0.0), (0.0, 90.0), (30.0, 90.0), (30.0, 0.0)),
            CubicBez::new((0.0, 0.0), (50.0, -80.0), (50.0, 80.0), (100.0, 0.0)),
        ] {
            assert_eq!(looped(&c), None, "{c:?}");
        }
    }

    /// The offset of a piece of a cubic whose last handle is on its end
    /// point is finite. kurbo's own offset of these pieces is not: the
    /// ones here are those it failed on of 1,200 tried.
    #[test]
    fn offset_piece_is_finite_without_end_speed() {
        let c = CubicBez::new(
            (0.5105915448728071, 65.27456220750506),
            (143.8373962228369, 68.5633180460719),
            (138.39014508343277, 91.68458184689527),
            (138.39014508343277, 91.68458184689527),
        );
        let mut out = BezPath::new();
        for (t0, d) in [(0.265, 30.0), (0.315, 4.0), (0.345, 150.0), (0.355, 150.0)] {
            let piece = c.subsegment(t0..1.0);
            for tolerance in [1.0, 0.1, 0.01] {
                out.truncate(0);
                offset_piece(piece, d, tolerance, &mut out);
                assert!(out.elements().len() >= 2, "piece from {t0} by {d}");
                for el in out.elements() {
                    let ok = match *el {
                        PathEl::MoveTo(a) | PathEl::LineTo(a) => a.is_finite(),
                        PathEl::QuadTo(a, b) => a.is_finite() && b.is_finite(),
                        PathEl::CurveTo(a, b, c) => a.is_finite() && b.is_finite() && c.is_finite(),
                        PathEl::ClosePath => true,
                    };
                    assert!(
                        ok,
                        "piece from {t0} by {d} at tolerance {tolerance}: {el:?}"
                    );
                }
            }
        }
        // The same the other way round: the first handle on the start.
        let back = CubicBez::new(c.p3, c.p2, c.p1, c.p0);
        for (t0, d) in [(0.265, -30.0), (0.345, -150.0)] {
            out.truncate(0);
            offset_piece(back.subsegment(0.0..1.0 - t0), d, 0.25, &mut out);
            assert!(
                out.elements()
                    .iter()
                    .all(|el| el.end_point().is_none_or(|p| p.is_finite()))
            );
        }
    }

    /// Both sides offset in one pass are the two offset one at a time, to
    /// the bit, start points and all: for ordinary curves, and for the ones
    /// `offset_piece` eases, loops, straightens and uncrosses.
    #[test]
    fn offset_piece_pair_matches_one_side_at_a_time() {
        let without_end_speed = CubicBez::new(
            (0.5105915448728071, 65.27456220750506),
            (143.8373962228369, 68.5633180460719),
            (138.39014508343277, 91.68458184689527),
            (138.39014508343277, 91.68458184689527),
        );
        let cusp = CubicBez::new((50.0, 200.0), (200.0, 50.0), (0.0, 50.0), (250.0, 200.0));
        let k = 8.0 * 0.552_284_749_8;
        let mut cubics = alloc::vec![
            without_end_speed,
            without_end_speed.subsegment(0.265..1.0),
            without_end_speed.subsegment(0.345..1.0),
            CubicBez::new(
                without_end_speed.p3,
                without_end_speed.p2,
                without_end_speed.p1,
                without_end_speed.p0,
            ),
            cusp,
            cusp.subsegment(0.31..0.74),
            cusp.subsegment(0.0..0.45),
            // A loop, whose offset towards its inside crosses itself.
            CubicBez::new((20.0, 150.0), (200.0, 20.0), (0.0, 20.0), (180.0, 150.0)),
            CubicBez::new((0.0, 0.0), (0.0, 90.0), (30.0, 90.0), (30.0, 0.0)),
            CubicBez::new((0.0, 0.0), (50.0, -80.0), (50.0, 80.0), (100.0, 0.0)),
            CubicBez::new((8.0, 0.0), (8.0, k), (k, 8.0), (0.0, 8.0)),
            CubicBez::new((8.0, 0.0), (8.0, 0.0), (k, 8.0), (0.0, 8.0)),
            // Too small to have a direction: kurbo's offset is not a number.
            CubicBez::new((5.0, 5.0), (5.0 + 1e-7, 5.0), (5.0, 5.0 + 1e-7), (5.0, 5.0)),
        ];
        let mut state = 0x9E37_79B9_7F4A_7C15_u64;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 11) as f64 / (1u64 << 53) as f64
        };
        for _ in 0..150 {
            let mut pt = || (200.0 * next(), 200.0 * next());
            let c = CubicBez::new(pt(), pt(), pt(), pt());
            // The curve, and a piece of it, as a dash is.
            let t0 = 0.8 * next();
            cubics.push(c);
            cubics.push(c.subsegment(t0..t0 + 0.2));
        }
        let mut bare = 0;
        let [mut by, mut back, mut positive, mut negative] = [(); 4].map(|()| BezPath::new());
        for c in &cubics {
            for d in [0.4, 3.0, 40.0] {
                for tolerance in [0.25, 1e-3] {
                    offset_piece(*c, d, tolerance, &mut by);
                    offset_piece(*c, -d, tolerance, &mut back);
                    offset_piece_pair(*c, d, tolerance, &mut positive, &mut negative);
                    assert_eq!(positive.elements(), by.elements(), "{c:?} by {d}");
                    assert_eq!(negative.elements(), back.elements(), "{c:?} by -{d}");
                    // And whichever way round the distance is given.
                    offset_piece_pair(*c, -d, tolerance, &mut negative, &mut positive);
                    assert_eq!(positive.elements(), by.elements(), "{c:?} from -{d}");
                    assert_eq!(negative.elements(), back.elements(), "{c:?} from {d}");
                    bare += usize::from(by.elements().len() < 2 || back.elements().len() < 2);
                }
            }
        }
        assert_eq!(bare, 0, "every offset has a start and something after it");
    }

    /// An arc offset towards its centre by its own radius has collapsed.
    /// Offset by a little less, or the other way, it has not.
    #[test]
    fn an_arc_offset_by_its_radius_collapses() {
        // A quarter circle of radius 8 about the origin, as one cubic. Its
        // normal points at the centre.
        let k = 8.0 * 0.552_284_749_8;
        let arc = CubicBez::new((8.0, 0.0), (8.0, k), (k, 8.0), (0.0, 8.0));
        let eps = COLLAPSE * 0.25;
        let end = collapsed_offset(&arc, 8.0, eps).expect("offset by the radius");
        assert!(end.to_vec2().hypot() < eps, "ends at {end:?}");
        assert!(collapsed_offset(&arc, 8.0 * 1.001, eps).is_some());
        assert_eq!(collapsed_offset(&arc, 7.5, eps), None);
        assert_eq!(collapsed_offset(&arc, -8.0, eps), None);
        // A long curve cannot collapse, whatever the distance.
        let long = CubicBez::new((0.0, 0.0), (30.0, 5.0), (60.0, 5.0), (90.0, 0.0));
        assert_eq!(collapsed_offset(&long, 8.0, eps), None);
        // An end without a direction settles nothing.
        let stalled = CubicBez::new((8.0, 0.0), (8.0, 0.0), (k, 8.0), (0.0, 8.0));
        assert_eq!(collapsed_offset(&stalled, 8.0, eps), None);
    }

    /// Through `std`, the ported arc is kurbo's `Arc` to the bit.
    #[cfg(not(feature = "libm"))]
    #[test]
    fn unit_arc_matches_kurbo_arc() {
        for (start, sweep) in [(0.0, PI), (PI - 0.3, 0.3), (1.0, -2.5), (PI - 3.0, 3.0)] {
            for tolerance in [0.25, 0.01, 1e-4] {
                let mut ours = Vec::new();
                unit_arc(tolerance, start, sweep, |p1, p2, p3| {
                    ours.push((p1, p2, p3));
                });
                let mut theirs = Vec::new();
                kurbo::Arc::new(Point::ORIGIN, (1.0, 1.0), start, sweep, 0.0)
                    .to_cubic_beziers(tolerance, |p1, p2, p3| theirs.push((p1, p2, p3)));
                assert_eq!(
                    ours, theirs,
                    "start {start}, sweep {sweep}, tolerance {tolerance}"
                );
            }
        }
    }

    fn band_run(els: &[PathEl], p: BandParams<'_>) -> BezPath {
        let mut left = BezPath::new();
        let mut right = BezPath::new();
        let mut scratch = [BezPath::new(), BezPath::new()];
        let mut out = BezPath::new();
        let mut band = Band::new(p, &mut left, &mut right, &mut scratch, &mut out);
        band.run(els.iter().copied());
        out
    }

    fn params(d_left: f64, d_right: f64) -> BandParams<'static> {
        let tolerance = 1e-3;
        BandParams {
            d_left,
            d_right,
            join: Join::Bevel,
            miter_limit: 4.0,
            start_cap: Cap::Butt,
            end_cap: Cap::Butt,
            tolerance,
            join_thresh: 2.0 * tolerance / (d_left + d_right),
            crossings: &[],
            crossing_eps: 0.0,
            raw_offset: false,
        }
    }

    /// A single horizontal line, right-side band, butt caps: an exact
    /// axis-aligned rectangle below the line (Y-down ⇒ right of east = +y).
    #[test]
    fn one_sided_line_is_a_rect() {
        let els = [
            PathEl::MoveTo((0.0, 0.0).into()),
            PathEl::LineTo((10.0, 0.0).into()),
        ];
        let out = band_run(&els, params(0.0, 4.0));
        let expected = [
            PathEl::MoveTo((0.0, 0.0).into()),
            PathEl::LineTo((10.0, 0.0).into()),
            PathEl::LineTo((10.0, 4.0).into()),
            PathEl::LineTo((0.0, 4.0).into()),
            PathEl::ClosePath,
        ];
        assert_eq!(out.elements(), &expected);
    }

    /// Centered band on the same line matches kurbo's geometry.
    #[test]
    fn centered_line_matches_kurbo_rect() {
        let els = [
            PathEl::MoveTo((0.0, 0.0).into()),
            PathEl::LineTo((10.0, 0.0).into()),
        ];
        let out = band_run(&els, params(2.0, 2.0));
        let expected = [
            PathEl::MoveTo((0.0, -2.0).into()),
            PathEl::LineTo((10.0, -2.0).into()),
            PathEl::LineTo((10.0, 2.0).into()),
            PathEl::LineTo((0.0, 2.0).into()),
            PathEl::ClosePath,
        ];
        assert_eq!(out.elements(), &expected);
    }

    /// Closed CW square, inside (right) band: the left contour is the exact
    /// source square; the ring is (outer area) − (inner area) under nonzero.
    #[test]
    fn closed_square_inside_band() {
        let els = [
            PathEl::MoveTo((0.0, 0.0).into()),
            PathEl::LineTo((10.0, 0.0).into()),
            PathEl::LineTo((10.0, 10.0).into()),
            PathEl::LineTo((0.0, 10.0).into()),
            PathEl::ClosePath,
        ];
        let mut p = params(0.0, 2.0);
        p.join = Join::Miter;
        let out = band_run(&els, p);
        // First contour = source square, exactly (closing segment explicit).
        let first: alloc::vec::Vec<PathEl> = crate::normalize::subpaths(out.elements())
            .next()
            .unwrap()
            .to_vec();
        let expected_first = [
            PathEl::MoveTo((0.0, 0.0).into()),
            PathEl::LineTo((10.0, 0.0).into()),
            PathEl::LineTo((10.0, 10.0).into()),
            PathEl::LineTo((0.0, 10.0).into()),
            PathEl::LineTo((0.0, 0.0).into()),
            PathEl::ClosePath,
        ];
        assert_eq!(&first, &expected_first);
        // Everything stays inside the source square.
        use kurbo::Shape;
        let bb = out.bounding_box();
        assert!(
            bb.x0 >= -1e-12 && bb.y0 >= -1e-12 && bb.x1 <= 10.0 + 1e-12 && bb.y1 <= 10.0 + 1e-12
        );
    }

    /// Right-angle polyline with a miter join, centered: kurbo's own
    /// `dash_miter_join` expected geometry (sanity for the join port).
    #[test]
    fn miter_join_matches_kurbo_expectation() {
        let els = [
            PathEl::MoveTo((70.0, 80.0).into()),
            PathEl::LineTo((0.0, 80.0).into()),
            PathEl::LineTo((0.0, 77.0).into()),
        ];
        let mut p = params(10.0, 10.0);
        p.join = Join::Miter;
        let out = band_run(&els, p);
        let expected = [
            PathEl::MoveTo((70.0, 90.0).into()),
            PathEl::LineTo((0.0, 90.0).into()),
            PathEl::LineTo((-10.0, 90.0).into()),
            PathEl::LineTo((-10.0, 80.0).into()),
            PathEl::LineTo((-10.0, 77.0).into()),
            PathEl::LineTo((10.0, 77.0).into()),
            PathEl::LineTo((10.0, 80.0).into()),
            PathEl::LineTo((0.0, 80.0).into()),
            PathEl::LineTo((0.0, 70.0).into()),
            PathEl::LineTo((70.0, 70.0).into()),
            PathEl::ClosePath,
        ];
        assert_eq!(out.elements(), &expected);
    }
}
