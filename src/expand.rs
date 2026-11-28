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
//! Three deliberate differences from kurbo's stroker:
//!
//! - Join and cap arcs honor the caller's tolerance. kurbo hardcodes `1e-3`
//!   there, marked `TODO: scale` upstream.
//! - A boundary at distance `0` copies source segments verbatim instead of
//!   calling the offsetter, and emits no join: its corner is the joint.
//! - Round start caps are followed by an explicit `ClosePath`.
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
//! square cap on such an edge is the usual one, turned with the cut.
//!
//! For any dash, the inner side of a bevel or round join routes through
//! the vertex wherever a piece beside it is shorter than half the width.
//! The direct route cuts a notch into the strip on the other side, which
//! only a strip at least that long covers.

use core::f64::consts::{FRAC_PI_2, PI};

use kurbo::common::solve_quadratic;
use kurbo::offset::offset_cubic;
use kurbo::{
    Affine, BezPath, Cap, CubicBez, Join, Line, ParamCurve, ParamCurveArclen, PathEl, PathSeg,
    Point, QuadBez, Vec2,
};

use crate::math;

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
}

impl Pivot {
    /// The inner edge's element count out of a pair of boundary counts.
    fn pick(&self, rec: (usize, usize)) -> usize {
        if self.inner_left { rec.0 } else { rec.1 }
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

    /// The unit direction the cut at `y` faces, for a band `width` wide.
    fn ahead(&self, y: f64, width: f64) -> Vec2 {
        let t = self.t_start * (1.0 / math::hypot(self.t_start.x, self.t_start.y));
        rotate(t, self.turned(y, width))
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
        let line = Line::new(inner, outer);
        let mut best: Option<(f64, Point)> = None;
        for seg in self.path.iter().flatten() {
            for hit in seg.intersect_line(line) {
                let miss = math::abs(hit.line_t - 0.5);
                if best.is_none_or(|(m, _)| miss < m) {
                    best = Some((miss, line.eval(hit.line_t)));
                }
            }
        }
        best.map_or(inner.midpoint(outer), |(_, at)| at)
    }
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
    scratch: &'a mut BezPath,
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
    /// Set while [`Band::run_dash`] runs.
    dash: bool,
    /// The dash's start and end edges where they are going round a
    /// corner; see [`Band::run_dash`].
    pivots: [Option<Pivot>; 2],
    /// For each of those, how many elements the left and right boundaries
    /// held when the run reached each of the pivot's marks.
    marked: [[(usize, usize); 4]; 2],
    /// Drawing elements expanded so far in the current subpath.
    drawn: usize,
    /// The index of the drawing element whose leading join is being
    /// emitted, while `do_join` runs between two elements.
    boundary: Option<usize>,
    /// Chords of the drawing elements on either side of `boundary`.
    prev_chord: f64,
    next_chord: f64,
}

impl<'a> Band<'a> {
    pub(crate) fn new(
        p: BandParams<'a>,
        left: &'a mut BezPath,
        right: &'a mut BezPath,
        scratch: &'a mut BezPath,
        out: &'a mut BezPath,
    ) -> Self {
        left.truncate(0);
        right.truncate(0);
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
            dash: false,
            pivots: [None, None],
            marked: [[(0, 0); 4]; 2],
            drawn: 0,
            boundary: None,
            prev_chord: 0.0,
            next_chord: 0.0,
        }
    }

    /// Expand one dash: a single open run, cut from a longer path, as
    /// [`Band::run`] does, except that the inner side of a bevel or round
    /// join routes through the vertex wherever a piece beside it is shorter
    /// than half the width (see the module docs).
    ///
    /// `pivots` holds the dash's start and end edges where they are going
    /// round a corner. The run then covers that corner's whole window, and
    /// the band cuts it back to the edge's pivoting cut (see [`Pivot`]).
    pub(crate) fn run_dash(&mut self, els: &[PathEl], pivots: [Option<Pivot>; 2]) {
        self.dash = true;
        self.pivots = pivots;
        self.marked = [[(0, 0); 4]; 2];
        self.run(els.iter().copied());
        self.dash = false;
        self.pivots = [None, None];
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
        for el in els {
            let p0 = self.last_pt;
            match el {
                PathEl::MoveTo(p) => {
                    self.finish_open();
                    self.start_pt = p;
                    self.last_pt = p;
                    self.drawn = 0;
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
                        self.do_cubic(q.raise());
                        self.last_tan = tan1;
                    }
                }
                PathEl::CurveTo(p1, p2, p3) => {
                    if p1 != p0 || p2 != p0 || p3 != p0 {
                        let c = CubicBez::new(p0, p1, p2, p3);
                        let (tan0, tan1) = tangents(&PathSeg::Cubic(c));
                        self.join_into(tan0, p3 - p0);
                        self.do_cubic(c);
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
        let chord = math::hypot(chord.x, chord.y);
        self.next_chord = chord;
        let i = self.drawn;
        self.boundary = Some(i);
        self.do_join(tan0);
        self.mark(i);
        self.boundary = None;
        self.prev_chord = chord;
        self.drawn += 1;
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
        self.left.line_to(p1 - self.p.d_left * n);
        self.right.line_to(p1 + self.p.d_right * n);
        self.last_pt = p1;
    }

    fn do_cubic(&mut self, c: CubicBez) {
        // Degenerate-linear detection, ported from kurbo. Project the
        // control points onto a reference chord; if the polygon is monotone
        // and flat within tolerance, treat the cubic as a line that may
        // carry cusps. This is offset_cubic's documented precondition.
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
        if p3 <= p0
            || p1 > p2
            || p1 < p0 + ENDPOINT_D * (p3 - p0)
            || p2 > p3 - ENDPOINT_D * (p3 - p0)
        {
            let x01 = d01.cross(chord_ref);
            let x23 = d23.cross(chord_ref);
            let x03 = chord.cross(chord_ref);
            let thresh = self.p.tolerance * self.p.tolerance * chord_ref_hypot2;
            if x01 * x01 < thresh && x23 * x23 < thresh && x03 * x03 < thresh {
                // Control points nearly collinear: handle as line(s).
                let midpoint = c.p0.midpoint(c.p3);
                let ref_vec = chord_ref * (1.0 / chord_ref_hypot2);
                let ref_pt = midpoint - 0.5 * (p0 + p3) * ref_vec;
                self.do_linear(c, [p0, p1, p2, p3], ref_pt, ref_vec);
                return;
            }
        }

        if self.p.d_left == 0.0 {
            self.left.curve_to(c.p1, c.p2, c.p3);
        } else {
            offset_cubic(c, -self.p.d_left, self.p.tolerance, self.scratch);
            heal_start(self.left, self.scratch);
            self.left.extend(self.scratch.iter().skip(1));
        }
        if self.p.d_right == 0.0 {
            self.right.curve_to(c.p1, c.p2, c.p3);
        } else {
            offset_cubic(c, self.p.d_right, self.p.tolerance, self.scratch);
            heal_start(self.right, self.scratch);
            self.right.extend(self.scratch.iter().skip(1));
        }
        self.last_pt = c.p3;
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
            self.left.move_to(p0 - nl);
            self.right.move_to(p0 + nr);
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
        if dot > 0.0 && cross.abs() < hypot * self.p.join_thresh {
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
                self.left.line_to(p0);
                self.left.line_to(p0 - nl);
            } else {
                self.right.line_to(p0);
                self.right.line_to(p0 + nr);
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
            self.right.line_to(p0);
        } else if cross < 0.0 && self.p.d_right == 0.0 && self.p.d_left > 0.0 {
            // Left side is inner (left turn).
            if self.inner_clip(ab, cd, cross, p0, nl, true) {
                return;
            }
            self.left.line_to(p0);
        }
        // Inside a dash, a piece shorter than half the width beside this
        // corner cannot cover the notch that the direct inner route of a
        // bevel or round join cuts into the other piece. When that piece
        // ends the dash, the notch would also come and go as the dash moves.
        // Routing through the vertex adds the two strips instead. Miters
        // already route that way.
        let half = 0.5 * self.p.width();
        if self.dash
            && self.boundary.is_some()
            && (self.prev_chord < half || self.next_chord < half)
            && !(self.p.join == Join::Miter && miter_ok)
        {
            if cross > 0.0 && self.p.d_right > 0.0 {
                continue_to(self.right, p0);
            } else if cross < 0.0 && self.p.d_left > 0.0 {
                continue_to(self.left, p0);
            }
        }
        match self.p.join {
            Join::Bevel => {
                self.bevel_to(p0, nl, nr);
            }
            Join::Miter => {
                if miter_ok {
                    // Miter on the outer side. The inner side routes
                    // through the joint center; nonzero winding cancels the
                    // resulting overlap.
                    if cross > 0.0 && self.p.d_left > 0.0 {
                        let last_n = Self::unit_norm(ab);
                        let fp_last = p0 - self.p.d_left * last_n;
                        let fp_this = p0 - nl;
                        let h = ab.cross(fp_this - fp_last) / cross;
                        let miter_pt = fp_this - cd * h;
                        self.left.line_to(miter_pt);
                        if self.p.d_right > 0.0 {
                            self.right.line_to(p0);
                        }
                    } else if cross < 0.0 && self.p.d_right > 0.0 {
                        let last_n = Self::unit_norm(ab);
                        let fp_last = p0 + self.p.d_right * last_n;
                        let fp_this = p0 + nr;
                        let h = ab.cross(fp_this - fp_last) / cross;
                        let miter_pt = fp_this - cd * h;
                        self.right.line_to(miter_pt);
                        if self.p.d_left > 0.0 {
                            self.left.line_to(p0);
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
                        self.right.line_to(p0 + nr);
                    }
                    if self.p.d_left > 0.0 {
                        round_join(self.left, self.p.tolerance, p0, nl, angle);
                    }
                } else {
                    if self.p.d_left > 0.0 {
                        self.left.line_to(p0 - nl);
                    }
                    if self.p.d_right > 0.0 {
                        round_join_rev(self.right, self.p.tolerance, p0, -nr, -angle);
                    }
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
    /// point. Curve neighbours reconnect through a healing line in
    /// `do_cubic`, which leaves a bounded remnant of the poke.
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
        let side = if left {
            &mut *self.left
        } else {
            &mut *self.right
        };
        if let Some(PathEl::LineTo(p)) = side.elements_mut().last_mut() {
            *p = x;
        } else {
            side.line_to(x);
        }
        true
    }

    /// Bevel connection to the new segment's start offsets (both sides).
    fn bevel_to(&mut self, p0: Point, nl: Vec2, nr: Vec2) {
        if self.p.d_left > 0.0 {
            self.left.line_to(p0 - nl);
        }
        if self.p.d_right > 0.0 {
            self.right.line_to(p0 + nr);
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
        let [cap_start, cap_end] = self.pivot();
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
            };
            cut.cap(self.out, self.p.end_cap, tol, half, fwd, false);
        } else {
            // End cap across the band cross-section.
            let n_end = Self::unit_norm(self.last_tan);
            let mid_end = self.last_pt + 0.5 * (self.p.d_right - self.p.d_left) * n_end;
            let cap_n_end = -half * n_end; // current point (left end) minus midpoint
            match self.p.end_cap {
                Cap::Butt => self.out.line_to(right_end),
                Cap::Round => round_cap(self.out, tol, mid_end, cap_n_end),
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
            };
            cut.cap(self.out, self.p.start_cap, tol, half, fwd, true);
        } else {
            let n0 = self.start_norm;
            let mid_start = self.start_pt + 0.5 * (self.p.d_right - self.p.d_left) * n0;
            let cap_n_start = half * n0;
            match self.p.start_cap {
                Cap::Butt => self.out.close_path(),
                Cap::Round => {
                    round_cap(self.out, tol, mid_start, cap_n_start);
                    self.out.close_path();
                }
                Cap::Square => square_cap(self.out, true, mid_start, cap_n_start),
            }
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
        if self.pivots == [None, None] {
            return [None, None];
        }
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
                if math::hypot(gap.x, gap.y) > SLIVER * (1.0 + p1.to_vec2().hypot()) {
                    i += 1;
                    continue;
                }
                let n = els.len();
                side.elements_mut().copy_within(i + 1..n, i);
                side.truncate(n - 1);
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
            if m2 <= m1 || m1 == 0 {
                continue;
            }
            let side = if pivot.inner_left {
                &mut *self.left
            } else {
                &mut *self.right
            };
            let shift = straighten(side, m1, m2);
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
            let out_dir = if pivot.inner_left {
                Self::unit_norm(pivot.t_start)
            } else {
                -Self::unit_norm(pivot.t_start)
            };
            let dir = rotate(out_dir, pivot.turned(pivot.x, width));
            let reach = 4.0 * (width + pivot.before + pivot.after);
            let (inner, outer) = if pivot.inner_left {
                (&mut *self.left, &mut *self.right)
            } else {
                (&mut *self.right, &mut *self.left)
            };
            let (at, far) = if k == 1 {
                let window = drawn_len(&inner.elements()[ws_in.max(1) - 1..]);
                trim_back(inner, window - at_inner);
                let at = inner.elements().last().and_then(|el| el.end_point());
                if let Some((i, t)) = at.and_then(|at| ray_hit(outer, at, dir, reach)) {
                    cut_back(outer, i, t);
                }
                (at, outer.elements().last().and_then(|el| el.end_point()))
            } else {
                // The run may start before the window, to cover a square
                // cap's reach.
                let lead_in = drawn_len(&inner.elements()[..ws_in.max(1)]);
                trim_front(inner, lead_in + at_inner);
                let at = inner.elements().first().and_then(|el| el.end_point());
                if let Some((i, t)) = at.and_then(|at| ray_hit(outer, at, dir, reach)) {
                    cut_front(outer, i, t);
                }
                (at, outer.elements().first().and_then(|el| el.end_point()))
            };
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
            let ahead = pivot.ahead(pivot.x, width);
            caps[k] = Some((if k == 1 { ahead } else { -ahead }, on_path));
        }
        caps
    }

    /// The edge on the inside of `pivot`'s turn.
    fn inner(&self, pivot: Pivot) -> &BezPath {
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
        self.out.close_path();
        let right_els = self.right.elements();
        let right_end = right_els[right_els.len() - 1].end_point().unwrap();
        self.out.move_to(right_end);
        extend_reversed(self.out, right_els);
        self.out.close_path();
        self.left.truncate(0);
        self.right.truncate(0);
    }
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
    let (s, c) = (math::sin(angle), math::cos(angle));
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

/// The first place, along the ray from `at` in direction `dir` (a unit
/// vector) no further than `reach`, where `side` crosses it, as an element
/// index and a parameter on it.
fn ray_hit(side: &BezPath, at: Point, dir: Vec2, reach: f64) -> Option<(usize, f64)> {
    let els = side.elements();
    let line = Line::new(at, at + reach * dir);
    let mut best: Option<(f64, usize, f64)> = None;
    for i in 1..els.len() {
        let Some(p0) = els[i - 1].end_point() else {
            continue;
        };
        let Some(seg) = seg_from(p0, els[i]) else {
            continue;
        };
        for hit in seg.intersect_line(line) {
            if best.is_none_or(|(t, ..)| hit.line_t < t) {
                best = Some((hit.line_t, i, hit.segment_t));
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
}

impl Cut {
    /// Draw the cut with `cap` on it, facing `fwd`, a unit vector. A round
    /// cap is the half ellipse over the whole cut, `half` deep. A square
    /// cap is as wide as the band and `half` deep, set where the band's
    /// middle crosses the cut, and the rest of the cut is butt. Where the
    /// cut is square to the band, both are the usual caps exactly. `close`
    /// ends a start cap, back at the run's first point.
    fn cap(&self, out: &mut BezPath, cap: Cap, tolerance: f64, half: f64, fwd: Vec2, close: bool) {
        let along = self.to - self.from;
        let len = math::hypot(along.x, along.y);
        let depth = half * fwd;
        match cap {
            Cap::Square if len > 0.0 => {
                let u = along * (1.0 / len);
                let mid = self.on_path + self.shift * u;
                let (a, b) = (mid - half * u, mid + half * u);
                if a != self.from {
                    out.line_to(a);
                }
                out.line_to(a + depth);
                out.line_to(b + depth);
                out.line_to(b);
            }
            Cap::Round if len > 0.0 => {
                let mid = self.from.midpoint(self.to);
                let across = self.from - mid;
                let m = Affine::new([across.x, across.y, depth.x, depth.y, mid.x, mid.y]);
                unit_arc(tolerance, 0.0, PI, |p1, p2, p3| {
                    out.curve_to(m * p1, m * p2, m * p3);
                });
                // End exactly on the cut's end. An ulp short, the outline
                // would close with an edge too short to have a side.
                if let Some(PathEl::CurveTo(_, _, end)) = out.elements_mut().last_mut() {
                    *end = self.to;
                }
                if close {
                    out.close_path();
                }
                return;
            }
            _ => {}
        }
        if close {
            out.close_path();
        } else {
            out.line_to(self.to);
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
        side.line_to(pt);
    }
}

/// Connect `side`'s current endpoint to `offset`'s start point if they
/// differ. They coincide exactly after a regular join. An inner clip leaves
/// the boundary at the clip point instead, and a curve offset has to start
/// from its true offset origin.
fn heal_start(side: &mut BezPath, offset: &BezPath) {
    if let (Some(PathEl::MoveTo(start)), Some(current)) = (
        offset.elements().first(),
        side.elements().last().and_then(|el| el.end_point()),
    ) {
        if current != *start {
            side.line_to(*start);
        }
    }
}

/// Append `elements` (an open `MoveTo`-led run) to `out`, reversed.
fn extend_reversed(out: &mut BezPath, elements: &[PathEl]) {
    for i in (1..elements.len()).rev() {
        let end = elements[i - 1].end_point().unwrap();
        match elements[i] {
            PathEl::LineTo(_) => out.line_to(end),
            PathEl::QuadTo(p1, _) => out.quad_to(p1, end),
            PathEl::CurveTo(p1, p2, _) => out.curve_to(p2, p1, end),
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

/// Arc on the left boundary from the previous normal to `norm`, sweeping
/// `angle` around `center`. Ported from kurbo.
fn round_join(out: &mut BezPath, tolerance: f64, center: Point, norm: Vec2, angle: f64) {
    let a = Affine::new([norm.x, norm.y, -norm.y, norm.x, center.x, center.y]);
    unit_arc(tolerance, PI - angle, angle, |p1, p2, p3| {
        out.curve_to(a * p1, a * p2, a * p3);
    });
}

/// Mirror-image of [`round_join`] for the right boundary.
fn round_join_rev(out: &mut BezPath, tolerance: f64, center: Point, norm: Vec2, angle: f64) {
    let a = Affine::new([norm.x, norm.y, norm.y, -norm.x, center.x, center.y]);
    unit_arc(tolerance, PI - angle, angle, |p1, p2, p3| {
        out.curve_to(a * p1, a * p2, a * p3);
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
    out.line_to(a * Point::new(1.0, 1.0));
    out.line_to(a * Point::new(-1.0, 1.0));
    if close {
        out.close_path();
    } else {
        out.line_to(a * Point::new(-1.0, 0.0));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
        let mut scratch = BezPath::new();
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
