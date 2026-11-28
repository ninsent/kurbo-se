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
//! A dash is a run cut out of a longer path, and the cut is perpendicular
//! to the path. A join, though, belongs to a single point of arc length.
//! Stroked as an independent run, as kurbo and SVG stroke dashes, a dash
//! draws a corner's join whole as soon as it reaches past the vertex and
//! not at all once it stops short of it, and its cap turns from the
//! incoming direction to the outgoing one at once. With an animated dash
//! offset, joins and caps flash on and off.
//!
//! [`Band::run_dash`] makes that continuous. While a dash edge is within
//! half the stroke width of the corner it has just rounded, its cut swings
//! about the vertex instead: the join is drawn only up to the swing, a
//! round or square dash cap rides the swinging cut, and a square cap at the
//! dash's real end grows in from nothing. Once the edge is half a width
//! past the corner, or at the end of the segment after it if that is
//! shorter, the swing is complete and the dash is exactly the independent
//! run again. A dash whose edges are farther from every corner than that
//! is expanded as before, and solid strokes never take this path.

use core::f64::consts::{FRAC_PI_2, PI};

use kurbo::common::solve_quadratic;
use kurbo::offset::offset_cubic;
use kurbo::{
    Affine, BezPath, Cap, CubicBez, Join, Line, ParamCurve, PathEl, PathSeg, Point, QuadBez, Vec2,
};

use crate::math;

/// How the two edges of one dash meet the corners next to them.
///
/// `trail` belongs to the corner after the dash's first piece, `lead` to
/// the corner before its last piece. Each is how far that edge has swung
/// through its corner, from `0` with the edge on the vertex to `1` once it
/// is a full transition length past it. `1` also stands for "no corner".
/// See the module docs and [`Band::run_dash`].
#[derive(Copy, Clone, Debug, PartialEq)]
pub(crate) struct DashEnds {
    pub trail: f64,
    pub lead: f64,
}

impl DashEnds {
    /// Both edges clear of any corner: the dash expands as an independent run.
    pub(crate) const CLEAR: DashEnds = DashEnds {
        trail: 1.0,
        lead: 1.0,
    };
}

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
    /// Set while [`Band::run_dash`] runs; `None` for everything else.
    ends: Option<DashEnds>,
    /// Drawing elements expanded so far in the current subpath, and how
    /// many the dash has in all (known only under `run_dash`).
    drawn: usize,
    n_drawn: usize,
    /// The index of the drawing element whose leading join is being
    /// emitted, while `do_join` runs between two elements.
    boundary: Option<usize>,
    /// Chords of the drawing elements on either side of `boundary`.
    prev_chord: f64,
    next_chord: f64,
    /// How far the dash's end and start edges have swung through their
    /// corners, when they are rounding one: their square caps grow in.
    lead_reach: Option<f64>,
    trail_reach: Option<f64>,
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
            ends: None,
            drawn: 0,
            n_drawn: 0,
            boundary: None,
            prev_chord: 0.0,
            next_chord: 0.0,
            lead_reach: None,
            trail_reach: None,
        }
    }

    /// Expand one dash: a single open run, cut from a longer path.
    ///
    /// `ends` says how far the dash's edges are through the corners next to
    /// them (see the module docs). The joins at those corners and the caps
    /// at those edges follow the swing; everything else expands as
    /// [`Band::run`] would. In addition, the inner side of a bevel or round
    /// join routes through the vertex wherever a piece beside it is shorter
    /// than half the width: a short piece cannot cover the notch the direct
    /// route cuts there.
    pub(crate) fn run_dash(&mut self, els: &[PathEl], mut ends: DashEnds) {
        // A centered band with round joins and a round cap at an edge is
        // already continuous there: the cap and the join together always
        // cover the disc about the vertex. Keep its outline as it was.
        if self.p.d_left == self.p.d_right && self.p.join == Join::Round {
            if self.p.start_cap == Cap::Round {
                ends.trail = 1.0;
            }
            if self.p.end_cap == Cap::Round {
                ends.lead = 1.0;
            }
        }
        self.n_drawn = drawn_segments(els).count();
        self.ends = Some(ends);
        self.run(els.iter().copied());
        self.ends = None;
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
    /// on, for [`Band::run_dash`].
    fn join_into(&mut self, tan0: Vec2, chord: Vec2) {
        let chord = math::hypot(chord.x, chord.y);
        self.next_chord = chord;
        self.boundary = Some(self.drawn);
        self.do_join(tan0);
        self.boundary = None;
        self.prev_chord = chord;
        self.drawn += 1;
    }

    /// The part `[lo, hi]` of this corner's turn that the dash's edges next
    /// to it have swung through, or `None` when neither edge is rounding it.
    fn swing(&self) -> Option<(f64, f64)> {
        let ends = self.ends?;
        let i = self.boundary?;
        if i == 0 {
            return None;
        }
        let lo = if i == 1 { 1.0 - ends.trail } else { 0.0 };
        let hi = if i + 1 == self.n_drawn {
            ends.lead
        } else {
            1.0
        };
        (lo > 0.0 || hi < 1.0).then_some((lo, hi))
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
        if let Some((lo, hi)) = self.swing() {
            self.swung_join(ab, cd, cross, dot, miter_ok, p0, n, lo, hi);
            return;
        }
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
        if self.ends.is_some()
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

    /// The join at a corner a dash edge is rounding: only the part
    /// `[lo, hi]` of the turn that the edge has swung through is drawn, as
    /// the fan of that angle about the vertex cut out of the full join.
    ///
    /// Both boundaries route through the vertex, so the strips on either
    /// side of it and the drawn part of the join add up under the nonzero
    /// rule. The inner-side clip of one-sided bands is skipped for the same
    /// reason: it assumes the strip after the corner is long enough to
    /// cover what it cuts off the strip before.
    ///
    /// The caps on the swung cuts run out of the vertex and back as part of
    /// the boundary, not as loops of their own: the fill mask of one-sided
    /// dashes takes overlapping loops for a ring and leaves them unmasked.
    #[allow(clippy::too_many_arguments)]
    fn swung_join(
        &mut self,
        ab: Vec2,
        cd: Vec2,
        cross: f64,
        dot: f64,
        miter_ok: bool,
        p0: Point,
        n: Vec2,
        lo: f64,
        hi: f64,
    ) {
        let n_in = Self::unit_norm(ab);
        let turn = math::atan2(cross, dot);
        let BandParams {
            d_left,
            d_right,
            join,
            tolerance,
            start_cap,
            end_cap,
            ..
        } = self.p;
        let boundary = self.boundary.unwrap_or(0);
        let ends = self.ends.unwrap_or(DashEnds::CLEAR);
        let lead = (boundary + 1 == self.n_drawn && ends.lead < 1.0).then_some(ends.lead);
        let trail = (boundary == 1 && ends.trail < 1.0).then_some(ends.trail);
        self.lead_reach = lead.or(self.lead_reach);
        self.trail_reach = trail.or(self.trail_reach);
        let Band {
            left,
            right,
            scratch: caps,
            ..
        } = self;
        caps.truncate(0);
        caps.move_to(p0);
        if let Some(t) = lead {
            let cut = rotate(n_in, turn * t);
            swung_cap(caps, p0, cut, d_left, d_right, end_cap, true, tolerance);
        }
        if let Some(t) = trail {
            let cut = rotate(n_in, turn * (1.0 - t));
            swung_cap(caps, p0, cut, d_left, d_right, start_cap, false, tolerance);
        }
        // The loops hang off the left boundary, or off the right one when the
        // left is the source path itself. The right boundary is emitted
        // reversed, so it takes them reversed.
        let mut caps = (caps.elements().len() > 1).then_some(caps.elements());
        let host_left = d_left > 0.0;
        let mut visit = |side: &mut BezPath, is_left: bool| {
            continue_to(side, p0);
            if is_left == host_left {
                if let Some(els) = caps.take() {
                    if is_left {
                        side.extend(els[1..].iter().copied());
                    } else {
                        extend_reversed(side, els);
                    }
                }
            }
        };
        // The join sits on the outer side of the turn, the side the round
        // join draws its arc on.
        let outer_left = turn > 0.0;
        let (outer, inner, d_out, d_in, sign) = if outer_left {
            (&mut **left, &mut **right, d_left, d_right, -1.0)
        } else {
            (&mut **right, &mut **left, d_right, d_left, 1.0)
        };
        if d_in > 0.0 {
            visit(inner, !outer_left);
            inner.line_to(p0 - sign * d_in * n);
        }
        if d_out <= 0.0 {
            return;
        }
        // The outer boundary sits at `a`, the end of the incoming strip; the
        // outgoing strip starts at `b`.
        let a = p0 + sign * d_out * n_in;
        let b = p0 + sign * d_out * n;
        if hi <= lo {
            visit(outer, outer_left);
            outer.line_to(b);
            return;
        }
        // The join's outline as a function of the swing `u ∈ [0, 1]`: where
        // the ray from the vertex at that swing leaves the join.
        let hit = |u: f64, from: Point, to: Point| -> Point {
            let dir = sign * rotate(n_in, turn * u);
            let edge = to - from;
            let s = (from - p0).cross(edge) / dir.cross(edge);
            if s.is_finite() { p0 + s * dir } else { p0 }
        };
        let miter = (join == Join::Miter && miter_ok).then(|| {
            let h = ab.cross(b - a) / cross;
            b - cd * h
        });
        match (join, miter) {
            (Join::Round, _) => {
                // The frames of `round_join` and `round_join_rev`.
                let (norm, angle, rev) = if outer_left {
                    (d_out * n, turn, false)
                } else {
                    (-d_out * n, -turn, true)
                };
                let start = PI - angle + angle * lo;
                let map = arc_frame(p0, norm, rev);
                if lo > 0.0 {
                    visit(outer, outer_left);
                    outer.line_to(map * Point::new(math::cos(start), math::sin(start)));
                }
                unit_arc(tolerance, start, angle * (hi - lo), |p1, p2, p3| {
                    outer.curve_to(map * p1, map * p2, map * p3);
                });
            }
            (_, Some(m)) => {
                let on_kite = |u: f64| if u <= 0.5 { hit(u, a, m) } else { hit(u, m, b) };
                if lo > 0.0 {
                    visit(outer, outer_left);
                    outer.line_to(on_kite(lo));
                }
                if lo < 0.5 && hi > 0.5 {
                    outer.line_to(m);
                }
                outer.line_to(if hi < 1.0 { on_kite(hi) } else { b });
            }
            _ => {
                if lo > 0.0 {
                    visit(outer, outer_left);
                    outer.line_to(hit(lo, a, b));
                }
                outer.line_to(if hi < 1.0 { hit(hi, a, b) } else { b });
            }
        }
        if hi < 1.0 {
            visit(outer, outer_left);
            outer.line_to(b);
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
        let lead = self.lead_reach.take();
        let trail = self.trail_reach.take();
        self.out.extend(self.left.iter());

        let right_els = self.right.elements();
        let right_end = right_els[right_els.len() - 1].end_point().unwrap();
        // End cap across the band cross-section. While the edge rounds a
        // corner, the swung cut carries the full cap and this one grows in
        // from nothing. A centered round cap needs no growing: the round
        // cap on the swung cut already covers it.
        let n_end = Self::unit_norm(self.last_tan);
        let mid_end = self.last_pt + 0.5 * (self.p.d_right - self.p.d_left) * n_end;
        let cap_n_end = -half * n_end; // current point (left end) minus midpoint
        let centered = self.p.d_left == self.p.d_right;
        match self.p.end_cap {
            Cap::Butt => self.out.line_to(right_end),
            Cap::Round if centered || lead.is_none() => {
                round_cap(self.out, tol, mid_end, cap_n_end);
            }
            Cap::Round => grown_round_cap(self.out, tol, mid_end, cap_n_end, lead.unwrap_or(1.0)),
            Cap::Square => {
                let reach = lead.unwrap_or(1.0);
                square_cap(self.out, false, mid_end, cap_n_end, reach);
            }
        }
        extend_reversed(self.out, right_els);
        // Start cap; the current point is the right boundary's start.
        let n0 = self.start_norm;
        let mid_start = self.start_pt + 0.5 * (self.p.d_right - self.p.d_left) * n0;
        let cap_n_start = half * n0;
        match self.p.start_cap {
            Cap::Butt => self.out.close_path(),
            Cap::Round if centered || trail.is_none() => {
                round_cap(self.out, tol, mid_start, cap_n_start);
                self.out.close_path();
            }
            Cap::Round => {
                let reach = trail.unwrap_or(1.0);
                grown_round_cap(self.out, tol, mid_start, cap_n_start, reach);
                self.out.close_path();
            }
            Cap::Square => {
                let reach = trail.unwrap_or(1.0);
                square_cap(self.out, true, mid_start, cap_n_start, reach);
            }
        }
        self.left.truncate(0);
        self.right.truncate(0);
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

/// The drawing elements of `els` that [`Band::run`] expands, as segments.
/// The gates are the same as there, so the count is the number of joins
/// between them plus one.
pub(crate) fn drawn_segments(els: &[PathEl]) -> impl Iterator<Item = PathSeg> + '_ {
    let mut start = Point::ORIGIN;
    let mut last = Point::ORIGIN;
    els.iter().filter_map(move |&el| {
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
        seg
    })
}

/// `v` rotated by `angle` radians, from `+x` towards `+y`.
pub(crate) fn rotate(v: Vec2, angle: f64) -> Vec2 {
    let (s, c) = (math::sin(angle), math::cos(angle));
    Vec2::new(v.x * c - v.y * s, v.x * s + v.y * c)
}

/// Continue `side` to `pt`, unless it already ends there.
fn continue_to(side: &mut BezPath, pt: Point) {
    if side.elements().last().and_then(|el| el.end_point()) != Some(pt) {
        side.line_to(pt);
    }
}

/// Append to `out`, which ends at the vertex `p0`, a loop out of the vertex
/// and back around the cap on a swung cut: the band's cross-section at the
/// vertex with unit right normal `n`. The cap faces forwards along the
/// swung direction for a dash's end, backwards for its start, and the loop
/// winds like the band.
#[allow(clippy::too_many_arguments)]
fn swung_cap(
    out: &mut BezPath,
    p0: Point,
    n: Vec2,
    d_left: f64,
    d_right: f64,
    cap: Cap,
    forward: bool,
    tolerance: f64,
) {
    let half = 0.5 * (d_left + d_right);
    let mid = p0 + 0.5 * (d_right - d_left) * n;
    // From the midpoint to where the cap starts: the left boundary for an
    // end cap, the right one for a start cap, as in `finish_open`.
    let norm = if forward { -half * n } else { half * n };
    // A one-sided cut has the vertex at one end. The loop then starts or
    // ends there rather than running out to it along nothing.
    let (d_from, d_to) = if forward {
        (d_left, d_right)
    } else {
        (d_right, d_left)
    };
    match cap {
        Cap::Butt => return,
        Cap::Round | Cap::Square => {
            if d_from > 0.0 {
                out.line_to(mid + norm);
            }
            if cap == Cap::Round {
                round_cap(out, tolerance, mid, norm);
            } else {
                square_cap(out, false, mid, norm, 1.0);
            }
        }
    }
    if d_to > 0.0 {
        out.line_to(p0);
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

/// A round cap squashed to `reach` times the radius past the cut: half an
/// ellipse, down to a butt end at `0`. Same `norm` convention as
/// [`round_cap`].
fn grown_round_cap(out: &mut BezPath, tolerance: f64, center: Point, norm: Vec2, reach: f64) {
    if reach <= 0.0 {
        out.line_to(center - norm);
        return;
    }
    let a = Affine::new([
        norm.x,
        norm.y,
        -norm.y * reach,
        norm.x * reach,
        center.x,
        center.y,
    ]);
    unit_arc(tolerance, 0.0, PI, |p1, p2, p3| {
        out.curve_to(a * p1, a * p2, a * p3);
    });
}

/// Arc on the left boundary from the previous normal to `norm`, sweeping
/// `angle` around `center`. Ported from kurbo.
fn round_join(out: &mut BezPath, tolerance: f64, center: Point, norm: Vec2, angle: f64) {
    let a = arc_frame(center, norm, false);
    unit_arc(tolerance, PI - angle, angle, |p1, p2, p3| {
        out.curve_to(a * p1, a * p2, a * p3);
    });
}

/// Mirror-image of [`round_join`] for the right boundary.
fn round_join_rev(out: &mut BezPath, tolerance: f64, center: Point, norm: Vec2, angle: f64) {
    let a = arc_frame(center, norm, true);
    unit_arc(tolerance, PI - angle, angle, |p1, p2, p3| {
        out.curve_to(a * p1, a * p2, a * p3);
    });
}

/// The map from the unit circle to a join arc about `center`: local angle
/// `π` lands on `center − norm`, and `rev` mirrors the sweep for the right
/// boundary.
fn arc_frame(center: Point, norm: Vec2, rev: bool) -> Affine {
    if rev {
        Affine::new([norm.x, norm.y, norm.y, -norm.x, center.x, center.y])
    } else {
        Affine::new([norm.x, norm.y, -norm.y, norm.x, center.x, center.y])
    }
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

/// Square cap. Same `norm` convention as [`round_cap`]. It reaches `reach`
/// times the radius past the cut: `1` for a full cap, less while a dash
/// edge is rounding a corner, and `0` is a butt end.
pub(crate) fn square_cap(out: &mut BezPath, close: bool, center: Point, norm: Vec2, reach: f64) {
    let a = Affine::new([norm.x, norm.y, -norm.y, norm.x, center.x, center.y]);
    if reach > 0.0 {
        out.line_to(a * Point::new(1.0, reach));
        out.line_to(a * Point::new(-1.0, reach));
    }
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
