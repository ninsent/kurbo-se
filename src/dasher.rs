// Copyright 2026 the kurbo-se Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Cutting a path into dashes, and the arc lengths that takes.
//!
//! [`dash`] is `kurbo::dash`, ported state for state: the same phase
//! search, the same stash that lets the dash over the seam of a closed
//! subpath come out whole, the same order of elements. What differs is how
//! a curve is measured.
//!
//! kurbo finds where a dash ends on a curve by a root search over arc
//! lengths. Each probe cuts the rest of the curve at a trial parameter and
//! measures the piece afresh, and a search takes ten or more. On a path of
//! 400 cubics dashed 12 on, 6 off, that was over half of everything the
//! dashed stroke cost, more than expanding the dashes.
//!
//! Here a curve is measured once, by a [`Meter`]: its speed, the length of
//! its derivative, is integrated by Gauss–Legendre quadrature over a few
//! spans of its parameter, as many as it takes for the sum to settle. The
//! lengths up to the spans' ends are kept. A dash edge at a given arc
//! length is then a Newton iteration inside one span, whose slope is the
//! speed itself, and it comes out exact to rounding, where kurbo's is
//! within its accuracy of `1e-6`. Dash edges are found from the start of
//! their segment each time and not from the edge before, so the error does
//! not add up along a segment either.
//!
//! Lines are cut with kurbo's own arithmetic, so the dashes of a polyline
//! are the ones `kurbo::dash` makes, to the bit.

use alloc::vec::Vec;

use kurbo::{CubicBez, Line, ParamCurve, ParamCurveArclen, PathEl, PathSeg, Point, QuadBez, Vec2};

use crate::math;

/// The accuracy kurbo measures with where it still does: lines, where it
/// makes no difference, and curves a [`Meter`] gives up on. It is kurbo's
/// own `DASH_ACCURACY`.
const ACCURACY: f64 = 1e-6;

/// Eight-point Gauss–Legendre rule on `[-1, 1]`: the positive nodes with
/// their weights. The other four mirror them.
const GL8: [(f64, f64); 4] = [
    (0.183_434_642_495_649_8, 0.362_683_783_378_362),
    (0.525_532_409_916_329, 0.313_706_645_877_887_3),
    (0.796_666_477_413_626_7, 0.222_381_034_453_374_5),
    (0.960_289_856_497_536_3, 0.101_228_536_290_376_3),
];

/// The four-point rule, likewise.
const GL4: [(f64, f64); 2] = [
    (0.339_981_043_584_856_3, 0.652_145_154_862_546_1),
    (0.861_136_311_594_052_6, 0.347_854_845_137_453_9),
];

/// The most spans a [`Meter`] divides a curve into before leaving it to
/// kurbo.
const MAX_SPANS: usize = 32;

/// The derivative of a quadratic or cubic segment, as a polynomial in the
/// parameter: `c0 + c1·t + c2·t²`. Its length is the speed the segment is
/// drawn at.
#[derive(Copy, Clone, Debug)]
struct Speed {
    c0: Vec2,
    c1: Vec2,
    c2: Vec2,
}

impl Speed {
    /// The derivative of `seg`. A line has no use for one.
    fn of(seg: &PathSeg) -> Option<Self> {
        match *seg {
            PathSeg::Line(_) => None,
            PathSeg::Quad(q) => {
                let (d0, d1) = ((q.p1 - q.p0) * 2.0, (q.p2 - q.p1) * 2.0);
                Some(Speed {
                    c0: d0,
                    c1: d1 - d0,
                    c2: Vec2::ZERO,
                })
            }
            PathSeg::Cubic(c) => {
                let (d0, d1, d2) = (
                    (c.p1 - c.p0) * 3.0,
                    (c.p2 - c.p1) * 3.0,
                    (c.p3 - c.p2) * 3.0,
                );
                Some(Speed {
                    c0: d0,
                    c1: (d1 - d0) * 2.0,
                    c2: d0 - d1 * 2.0 + d2,
                })
            }
        }
    }

    #[inline]
    fn at(&self, t: f64) -> f64 {
        let d = self.c0 + (self.c1 + self.c2 * t) * t;
        math::hypot(d.x, d.y)
    }

    /// The arc length from `t0` to `t1` by the eight-point rule. Negative
    /// where `t1` comes first.
    #[inline]
    fn span8(&self, t0: f64, t1: f64) -> f64 {
        let (mid, half) = (0.5 * (t0 + t1), 0.5 * (t1 - t0));
        let mut sum = 0.0;
        for (x, w) in GL8 {
            sum += w * (self.at(mid - half * x) + self.at(mid + half * x));
        }
        half * sum
    }

    /// The same by the four-point rule, for a stretch short enough.
    #[inline]
    fn span4(&self, t0: f64, t1: f64) -> f64 {
        let (mid, half) = (0.5 * (t0 + t1), 0.5 * (t1 - t0));
        let mut sum = 0.0;
        for (x, w) in GL4 {
            sum += w * (self.at(mid - half * x) + self.at(mid + half * x));
        }
        half * sum
    }
}

/// The arc length of one segment, measured once, and the way back from an
/// arc length to a parameter.
///
/// A curve is cut into equal spans of its parameter, two at first and
/// twice as many each time, until the eight-point rule gives the same
/// length for the whole as it did with half as many. The speed of a curve
/// is smooth unless the curve all but stops, at a cusp or a tight turn, so
/// two or four spans nearly always do. A curve that has not settled by
/// [`MAX_SPANS`] is left to kurbo, whose adaptive measure takes cusps in
/// its stride.
#[derive(Clone, Debug)]
pub(crate) struct Meter {
    seg: PathSeg,
    /// The curve's derivative. `None` for a line, and for a curve left to
    /// kurbo.
    speed: Option<Speed>,
    len: f64,
    spans: usize,
    /// The arc length at the end of each span, after a leading 0.
    cum: [f64; MAX_SPANS + 1],
}

impl Speed {
    /// The curve's arc length and the number of equal spans of the
    /// parameter it took to settle, with the length at each span's end
    /// left in `cum`, after its leading 0. `None` for a curve that has
    /// not settled by [`MAX_SPANS`].
    fn settle(&self, cum: &mut [f64; MAX_SPANS + 1]) -> Option<(f64, usize)> {
        let mut coarse = self.span8(0.0, 1.0);
        let mut spans = 2;
        while spans <= MAX_SPANS {
            // `spans` is a power of two, so the spans' ends are exact.
            let h = 1.0 / spans as f64;
            let mut at = 0.0;
            for i in 0..spans {
                at += self.span8(i as f64 * h, (i + 1) as f64 * h);
                cum[i + 1] = at;
            }
            // Halving the spans of a smooth integrand shrinks the rule's
            // error some sixty thousand times, so two sums this close put
            // the finer one far inside what a dash can show.
            if math::abs(at - coarse) <= 1e-7 + 1e-12 * at {
                return Some((at, spans));
            }
            coarse = at;
            spans *= 2;
        }
        None
    }
}

impl Meter {
    pub(crate) fn new(seg: PathSeg) -> Self {
        let mut meter = Meter {
            seg,
            speed: None,
            len: 0.0,
            spans: 0,
            cum: [0.0; MAX_SPANS + 1],
        };
        match Speed::of(&seg).and_then(|speed| Some((speed, speed.settle(&mut meter.cum)?))) {
            Some((speed, (len, spans))) => {
                meter.speed = Some(speed);
                meter.len = len;
                meter.spans = spans;
            }
            None => meter.len = math::arclen(&seg, ACCURACY),
        }
        meter
    }

    /// Whether this is the measure of `seg`.
    pub(crate) fn is_for(&self, seg: &PathSeg) -> bool {
        self.seg == *seg
    }

    /// The segment's arc length.
    #[inline]
    pub(crate) fn len(&self) -> f64 {
        self.len
    }

    /// The parameter at which the segment has run `s` from its start.
    pub(crate) fn param(&self, s: f64) -> f64 {
        if s.is_nan() || s <= 0.0 {
            return 0.0;
        }
        if s >= self.len {
            return 1.0;
        }
        let Some(speed) = self.speed else {
            return self.seg.inv_arclen(s, ACCURACY);
        };
        // The span holding `s`: its interior ends are `cum[1..spans]`.
        let i = self.cum[1..self.spans].partition_point(|&c| c <= s);
        let h = 1.0 / self.spans as f64;
        let (t_lo, s_lo, s_hi) = (i as f64 * h, self.cum[i], self.cum[i + 1]);
        // Newton's iteration on the arc length, whose slope is the speed,
        // kept inside the bracket the span starts as. The first trial is
        // measured from the span's start, and each short step after it
        // from the trial before, where the four-point rule is exact enough.
        let (mut lo, mut hi) = (t_lo, t_lo + h);
        let tol = 1e-12 * self.len.max(1.0);
        let mut t = t_lo + h * (s - s_lo) / (s_hi - s_lo);
        let mut at = s_lo + speed.span8(t_lo, t);
        for _ in 0..24 {
            let err = s - at;
            if math::abs(err) <= tol {
                break;
            }
            if err > 0.0 {
                lo = t;
            } else {
                hi = t;
            }
            // A stalled curve has no speed to divide by: then, and for
            // any step out of the bracket, halve the bracket.
            let mut next = t + err / speed.at(t);
            if !(next > lo && next < hi) {
                next = 0.5 * (lo + hi);
            }
            if next == t {
                break;
            }
            if math::abs(next - t) <= 0.125 * h {
                at += speed.span4(t, next);
            } else {
                at = s_lo + speed.span8(t_lo, next);
            }
            t = next;
        }
        t
    }
}

/// The arc length of `seg`, as dashes measure it.
pub(crate) fn arclen(seg: &PathSeg) -> f64 {
    let settled = Speed::of(seg).and_then(|speed| speed.settle(&mut [0.0; MAX_SPANS + 1]));
    match settled {
        Some((len, _)) => len,
        None => math::arclen(seg, ACCURACY),
    }
}

/// Where the pattern stands `dash_offset` into it: the entry it is in, how
/// much of that entry is left, and whether the entry is a dash.
fn phase(dash_offset: f64, dashes: &[f64]) -> (usize, f64, bool) {
    // The offset, positive and less than a period. An odd-length pattern
    // repeats with dashes and gaps swapped, so its period is twice its sum.
    let period: f64 = dashes.iter().sum();
    let period = if dashes.len() % 2 == 1 {
        2.0 * period
    } else {
        period
    };
    let dash_offset = math::rem_euclid(dash_offset, period);

    // The place in the pattern the offset starts at.
    let mut dash_ix = 0;
    let mut dash_remaining = dashes[dash_ix] - dash_offset;
    let mut is_active = true;
    while dash_remaining < 0.0 {
        dash_ix = (dash_ix + 1) % dashes.len();
        dash_remaining += dashes[dash_ix];
        is_active = !is_active;
    }
    (dash_ix, dash_remaining, is_active)
}

/// Whether the pattern is on at the start of the closed subpath `inner` and
/// stays on until it is back there: one dash goes all the way round it, and
/// [`dash`] gives it as a ring.
///
/// A dash that stops short of the start by no more than `noise` goes round
/// too. The length of a path is a sum, and a pattern made to fit it is off
/// by a rounding error as often as not.
pub(crate) fn goes_round(
    inner: impl Iterator<Item = PathEl>,
    dash_offset: f64,
    dashes: &[f64],
    noise: f64,
) -> bool {
    let (_, mut left, is_active) = phase(dash_offset, dashes);
    is_active
        && kurbo::segments(inner).all(|seg| {
            // No segment is shorter than its chord, so most patterns are
            // told apart before any curve is measured.
            if left + noise < (seg.end() - seg.start()).hypot() {
                return false;
            }
            left -= arclen(&seg);
            left + noise >= 0.0
        })
}

/// Cut the path `inner` into dashes: `kurbo::dash`, with curves measured
/// by a [`Meter`] (see the module docs). `stash` is working storage, for
/// the first dash of each subpath while the rest come out.
pub(crate) fn dash<'a>(
    inner: impl Iterator<Item = PathEl> + 'a,
    dash_offset: f64,
    dashes: &'a [f64],
    stash: &'a mut Vec<PathEl>,
    spans: Option<&'a mut Vec<Option<Span>>>,
    meters: Option<&'a mut crate::fit::Meters>,
) -> Dasher<'a, impl Iterator<Item = PathEl> + 'a> {
    let (dash_ix, dash_remaining, is_active) = phase(dash_offset, dashes);
    stash.clear();
    let mut spans = spans;
    if let Some(spans) = spans.as_deref_mut() {
        spans.clear();
    }
    let origin = Line::new(Point::ORIGIN, Point::ORIGIN);
    Dasher {
        inner,
        input_done: false,
        closepath_pending: false,
        dashes,
        dash_ix,
        init_dash_ix: dash_ix,
        init_dash_remaining: dash_remaining,
        init_is_active: is_active,
        is_active,
        state: State::NeedInput,
        current_seg: PathSeg::Line(origin),
        meter: None,
        kept_at: None,
        t: 0.0,
        run: 0.0,
        dash_remaining,
        seg_remaining: 0.0,
        start_pt: Point::ORIGIN,
        last_pt: Point::ORIGIN,
        stash,
        stash_ix: 0,
        needs_moveto: true,
        seg_ix: usize::MAX,
        seg_len: 0.0,
        live: Tracker::default(),
        held: Tracker::default(),
        spans,
        taken: 0,
        meters,
    }
}

/// Where a dash lies on the subpath it was cut from.
///
/// The dasher knows this as it cuts, and the dash pipeline needs it for
/// every dash whose edge may be near a corner, or wears a square cap.
/// Before, the pipeline found each dash on the path again from its pieces:
/// which segment starts where the second piece does, how long the first
/// piece is, how far along its segment a lone piece begins. On a polyline
/// that search and the bookkeeping after it cost several times what
/// expanding a dash did.
#[derive(Copy, Clone, Debug, PartialEq)]
pub(crate) struct Span {
    /// The point the dash starts at, its `MoveTo`: a consumer checks it
    /// against the dash it holds.
    pub at: Point,
    /// The segment the first piece lies on, counted from the start of the
    /// subpath, and how far along it the dash starts.
    pub first: usize,
    pub start: f64,
    /// How many pieces follow the first, each on the next segment, round
    /// the seam of a closed subpath if need be.
    pub more: isize,
    /// How far along the last piece's segment the dash ends.
    pub end: f64,
    /// The parameters of those two places on their segments. The dasher
    /// has them from cutting the dash, and a curve's fitted offset is cut
    /// at them (see `fit`).
    pub t0: f64,
    pub t1: f64,
}

/// A [`Span`] being gathered. Pieces that cover no distance do not count,
/// as they do not in `expand::drawn_segments`.
#[derive(Copy, Clone, Debug, Default)]
struct Tracker {
    open: bool,
    at: Point,
    last: Point,
    first: usize,
    start: f64,
    drawn: isize,
    end: f64,
    t0: f64,
    t1: f64,
}

impl Tracker {
    fn begin(&mut self, at: Point) {
        *self = Tracker {
            open: true,
            at,
            last: at,
            ..Tracker::default()
        };
    }

    /// Take the piece `el`, which runs from `from` to `to` along segment
    /// `seg`, between the parameters `ts`.
    fn piece(&mut self, el: PathEl, seg: usize, from: f64, to: f64, ts: (f64, f64)) {
        let p0 = self.last;
        let drawn = match el {
            PathEl::LineTo(p1) => p1 != p0,
            PathEl::QuadTo(p1, p2) => p1 != p0 || p2 != p0,
            PathEl::CurveTo(p1, p2, p3) => p1 != p0 || p2 != p0 || p3 != p0,
            PathEl::MoveTo(_) | PathEl::ClosePath => false,
        };
        if !drawn {
            return;
        }
        if self.drawn == 0 {
            self.first = seg;
            self.start = from;
            self.t0 = ts.0;
        }
        self.drawn += 1;
        self.end = to;
        self.t1 = ts.1;
        self.last = el.end_point().unwrap_or(p0);
    }

    fn span(&self) -> Option<Span> {
        (self.open && self.drawn > 0).then_some(Span {
            at: self.at,
            first: self.first,
            start: self.start,
            more: self.drawn - 1,
            end: self.end,
            t0: self.t0,
            t1: self.t1,
        })
    }

    /// The span of this dash carried on over the seam by `next`, which
    /// starts the subpath.
    fn joined(&self, next: &Tracker) -> Option<Span> {
        let (a, b) = (self.span()?, next.span()?);
        (b.first == 0 && b.start == 0.0).then_some(Span {
            more: a.more + b.more + 1,
            end: b.end,
            t1: b.t1,
            ..a
        })
    }
}

/// kurbo's `DashIterator`. The fields and states are its own, apart from
/// `meter` and `run`, and those from `seg_ix` on, which follow where each
/// dash lies.
pub(crate) struct Dasher<'a, T> {
    inner: T,
    input_done: bool,
    closepath_pending: bool,
    dashes: &'a [f64],
    dash_ix: usize,
    init_dash_ix: usize,
    init_dash_remaining: f64,
    init_is_active: bool,
    is_active: bool,
    state: State,
    current_seg: PathSeg,
    /// The measure of `current_seg`, where it is a curve: this one, or
    /// the one `meters` keeps at `kept_at`.
    meter: Option<Meter>,
    kept_at: Option<usize>,
    t: f64,
    /// How far along `current_seg` the parameter `t` is, for a curve.
    run: f64,
    dash_remaining: f64,
    seg_remaining: f64,
    start_pt: Point,
    last_pt: Point,
    stash: &'a mut Vec<PathEl>,
    stash_ix: usize,
    needs_moveto: bool,
    /// The index of `current_seg` in its subpath, and its length.
    seg_ix: usize,
    seg_len: f64,
    /// The dash being given out, and the one held in the stash.
    live: Tracker,
    held: Tracker,
    /// One entry for each dash given out or about to be, in order; `None`
    /// for a dash without a span. `taken` counts those read. Without the
    /// list, where the dashes lie is not followed at all: on a long line
    /// in short dashes it was a sixth of the dasher's work.
    spans: Option<&'a mut Vec<Option<Span>>>,
    taken: usize,
    /// The measures of the subpath's curves, by segment, kept by the
    /// caller from one stroke of the same subpath to the next. A curve is
    /// measured the same whatever the dash offset, and measuring is a
    /// tenth of dashing a gentle curve.
    meters: Option<&'a mut crate::fit::Meters>,
}

impl<T> Dasher<'_, T> {
    /// Where the next dash lies: call once for each dash, after its last
    /// element has come out, in order.
    pub(crate) fn span(&mut self) -> Option<Span> {
        let spans = self.spans.as_deref_mut()?;
        let span = spans.get(self.taken).copied().flatten();
        self.taken += 1;
        // Read as they come, the entries never number more than two or
        // three, however many dashes the path has.
        if self.taken >= spans.len() {
            spans.clear();
            self.taken = 0;
        }
        span
    }

    /// The dash being given out ends here, if one is.
    fn close_live(&mut self) {
        if self.live.open {
            if let Some(spans) = self.spans.as_deref_mut() {
                spans.push(self.live.span());
            }
            self.live.open = false;
        }
    }

    /// The dash in the stash comes out next, as a dash of its own.
    fn release_held(&mut self) {
        if !self.stash.is_empty() {
            if let Some(spans) = self.spans.as_deref_mut() {
                spans.push(self.held.span());
            }
        }
        self.held.open = false;
    }
}

#[derive(PartialEq, Eq)]
enum State {
    NeedInput,
    ToStash,
    Working,
    FromStash,
}

impl<T: Iterator<Item = PathEl>> Iterator for Dasher<'_, T> {
    type Item = PathEl;

    fn next(&mut self) -> Option<PathEl> {
        loop {
            match self.state {
                State::NeedInput => {
                    if self.input_done {
                        return None;
                    }
                    self.get_input();
                    if self.input_done {
                        return None;
                    }
                    self.state = State::ToStash;
                }
                State::ToStash => {
                    if let Some(el) = self.step() {
                        // The step that gives the last piece of a dash
                        // which went all the way round also closes it, so
                        // the stash ends in its `ClosePath` already, and
                        // the piece belongs before that. kurbo puts it
                        // after, where it reads as closing the dash with a
                        // line in place of its last segment and starting
                        // another: a circle in one dash had a chord for
                        // its last quarter.
                        let closed = self.state == State::FromStash
                            && matches!(self.stash.last(), Some(PathEl::ClosePath));
                        if closed {
                            let at = self.stash.len() - 1;
                            self.stash.insert(at, el);
                        } else {
                            self.stash.push(el);
                        }
                    }
                }
                State::Working => {
                    if let Some(el) = self.step() {
                        return Some(el);
                    }
                }
                State::FromStash => {
                    if let Some(el) = self.stash.get(self.stash_ix) {
                        self.stash_ix += 1;
                        return Some(*el);
                    }
                    self.stash.clear();
                    self.stash_ix = 0;
                    if self.input_done {
                        return None;
                    }
                    if self.closepath_pending {
                        self.closepath_pending = false;
                        self.state = State::NeedInput;
                    } else {
                        self.state = State::ToStash;
                    }
                }
            }
        }
    }
}

fn seg_to_el(el: &PathSeg) -> PathEl {
    match el {
        PathSeg::Line(l) => PathEl::LineTo(l.p1),
        PathSeg::Quad(q) => PathEl::QuadTo(q.p1, q.p2),
        PathSeg::Cubic(c) => PathEl::CurveTo(c.p1, c.p2, c.p3),
    }
}

impl<T: Iterator<Item = PathEl>> Dasher<'_, T> {
    fn get_input(&mut self) {
        loop {
            if self.closepath_pending {
                self.handle_closepath();
                break;
            }
            let Some(next_el) = self.inner.next() else {
                self.input_done = true;
                self.state = State::FromStash;
                self.close_live();
                self.release_held();
                return;
            };
            let p0 = self.last_pt;
            match next_el {
                PathEl::MoveTo(p) => {
                    if !self.stash.is_empty() {
                        self.state = State::FromStash;
                    }
                    self.close_live();
                    self.release_held();
                    self.seg_ix = usize::MAX;
                    self.start_pt = p;
                    self.last_pt = p;
                    self.reset_phase();
                    continue;
                }
                PathEl::LineTo(p1) => {
                    self.take_line(Line::new(p0, p1));
                    self.last_pt = p1;
                }
                PathEl::QuadTo(p1, p2) => {
                    self.take_curve(PathSeg::Quad(QuadBez::new(p0, p1, p2)));
                    self.last_pt = p2;
                }
                PathEl::CurveTo(p1, p2, p3) => {
                    self.take_curve(PathSeg::Cubic(CubicBez::new(p0, p1, p2, p3)));
                    self.last_pt = p3;
                }
                PathEl::ClosePath => {
                    self.closepath_pending = true;
                    if p0 != self.start_pt {
                        self.take_line(Line::new(p0, self.start_pt));
                        self.last_pt = self.start_pt;
                    } else {
                        self.handle_closepath();
                    }
                }
            }
            break;
        }
        self.t = 0.0;
        self.run = 0.0;
    }

    fn take_line(&mut self, line: Line) {
        self.seg_remaining = line.arclen(ACCURACY);
        self.current_seg = PathSeg::Line(line);
        self.meter = None;
        self.kept_at = None;
        self.seg_ix = self.seg_ix.wrapping_add(1);
        self.seg_len = self.seg_remaining;
    }

    fn take_curve(&mut self, seg: PathSeg) {
        let ix = self.seg_ix.wrapping_add(1);
        self.kept_at = match self.meters.as_deref_mut() {
            Some(kept) => kept.place(ix, seg),
            None => None,
        };
        match self.kept_at.and_then(|_| self.measure()) {
            Some(kept) => self.seg_remaining = kept.len(),
            None => {
                // Measured here and put straight where it is read: a
                // measure is 400 bytes, and a copy more for each curve
                // showed.
                self.kept_at = None;
                let meter = Meter::new(seg);
                self.seg_remaining = meter.len();
                self.meter = Some(meter);
            }
        }
        self.current_seg = seg;
        self.seg_ix = ix;
        self.seg_len = self.seg_remaining;
    }

    /// The measure of the curve in hand.
    #[inline]
    fn measure(&self) -> Option<&Meter> {
        match (self.kept_at, &self.meters) {
            (Some(at), Some(kept)) => Some(kept.at(at)),
            _ => self.meter.as_ref(),
        }
    }

    /// Move arc length forward to the next event.
    fn step(&mut self) -> Option<PathEl> {
        let mut result = None;
        // Whether what this step gives goes to the stash.
        let stashing = self.state == State::ToStash;
        if self.state == State::ToStash && self.needs_moveto {
            self.needs_moveto = false;
            if self.is_active {
                let at = self.current_seg.start();
                if self.spans.is_some() {
                    self.held.begin(at);
                }
                result = Some(PathEl::MoveTo(at));
            } else {
                self.state = State::Working;
            }
        } else if self.dash_remaining < self.seg_remaining {
            let (from, t_from) = (self.run, self.t);
            // The next transition is a dash transition.
            if let Some(meter) = self.measure() {
                // On a curve, by its measure: the edge lies `dash_remaining`
                // further along than the last, counted from the curve's
                // start. A zero-length dash stays where it is.
                let run = self.run + self.dash_remaining;
                let t1 = if self.dash_remaining > 0.0 {
                    meter.param(run).max(self.t)
                } else {
                    self.t
                };
                if self.is_active {
                    let subseg = self.current_seg.subsegment(self.t..t1);
                    result = Some(seg_to_el(&subseg));
                    self.state = State::Working;
                } else {
                    result = Some(PathEl::MoveTo(self.current_seg.eval(t1)));
                }
                self.t = t1;
                self.run = run;
            } else {
                // Without a measure, kurbo's arithmetic to the letter: the
                // rest of the segment, the parameter on it by arc length,
                // and the piece up to there. For a line, which is nearly
                // always what has no measure, it is written out, as
                // kurbo's own calls come to it, and compiled in place.
                let t1 = if let PathSeg::Line(l) = self.current_seg {
                    let rest = Line::new(l.eval(self.t), l.eval(1.0));
                    let t1 = self.dash_remaining / (rest.p1 - rest.p0).hypot();
                    let p = rest.eval(t1);
                    if self.is_active {
                        result = Some(PathEl::LineTo(p));
                        self.state = State::Working;
                    } else {
                        result = Some(PathEl::MoveTo(p));
                    }
                    t1
                } else {
                    let seg = self.current_seg.subsegment(self.t..1.0);
                    let t1 = seg.inv_arclen(self.dash_remaining, ACCURACY);
                    if self.is_active {
                        let subseg = seg.subsegment(0.0..t1);
                        result = Some(seg_to_el(&subseg));
                        self.state = State::Working;
                    } else {
                        let p = seg.eval(t1);
                        result = Some(PathEl::MoveTo(p));
                    }
                    t1
                };
                self.t += t1 * (1.0 - self.t);
                self.run += self.dash_remaining;
            }
            // The dash that ends here takes this piece, and one that
            // starts here starts being followed.
            if self.spans.is_some() {
                match result {
                    Some(PathEl::MoveTo(at)) => self.live.begin(at),
                    Some(el) if stashing => {
                        let ts = (t_from, self.t);
                        self.held.piece(el, self.seg_ix, from, self.run, ts);
                    }
                    Some(el) => {
                        let ts = (t_from, self.t);
                        self.live.piece(el, self.seg_ix, from, self.run, ts);
                        self.close_live();
                    }
                    None => {}
                }
            }
            self.is_active = !self.is_active;
            self.seg_remaining -= self.dash_remaining;
            self.dash_ix += 1;
            if self.dash_ix == self.dashes.len() {
                self.dash_ix = 0;
            }
            self.dash_remaining = self.dashes[self.dash_ix];
        } else {
            if self.is_active {
                // The rest of the segment: for a line, the point at its
                // end as kurbo's `subsegment` puts it.
                let el = match self.current_seg {
                    PathSeg::Line(l) => PathEl::LineTo(l.eval(1.0)),
                    seg => seg_to_el(&seg.subsegment(self.t..1.0)),
                };
                if self.spans.is_some() {
                    let tracker = if stashing {
                        &mut self.held
                    } else {
                        &mut self.live
                    };
                    tracker.piece(el, self.seg_ix, self.run, self.seg_len, (self.t, 1.0));
                }
                result = Some(el);
            }
            self.dash_remaining -= self.seg_remaining;
            self.get_input();
        }
        result
    }

    fn handle_closepath(&mut self) {
        if self.state == State::ToStash {
            // Looped back without breaking a dash: play it back as it is.
            // It is a ring, with no start or end to place.
            self.stash.push(PathEl::ClosePath);
            if let Some(spans) = self.spans.as_deref_mut() {
                spans.push(None);
            }
            self.held.open = false;
        } else if self.is_active {
            // Connect with the dash in the stash, skipping its `MoveTo`.
            self.stash_ix = 1;
            if self.stash.is_empty() {
                self.close_live();
            } else if self.live.open {
                let joined = self.live.joined(&self.held);
                if let Some(spans) = self.spans.as_deref_mut() {
                    spans.push(joined);
                }
                self.live.open = false;
            }
            self.held.open = false;
        } else {
            self.release_held();
        }
        self.state = State::FromStash;
        self.reset_phase();
    }

    fn reset_phase(&mut self) {
        self.dash_ix = self.init_dash_ix;
        self.dash_remaining = self.init_dash_remaining;
        self.is_active = self.init_is_active;
        self.needs_moveto = true;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kurbo::{BezPath, Circle, Shape};

    /// Both rules integrate every polynomial they should, which pins their
    /// nodes and weights down.
    #[test]
    fn the_quadrature_rules_are_exact_for_polynomials() {
        fn moment(rule: &[(f64, f64)], k: i32) -> f64 {
            rule.iter().map(|&(x, w)| w * x.powi(k)).sum()
        }
        // An n-point rule is exact to degree `2n - 1`. Odd powers cancel
        // between mirrored nodes, and an even one integrates to
        // `2 / (k + 1)`, half of it from the positive nodes.
        for k in (0..=14).step_by(2) {
            let exact = 1.0 / f64::from(k + 1);
            assert!((moment(&GL8, k) - exact).abs() < 1e-15, "GL8, degree {k}");
            if k <= 6 {
                assert!((moment(&GL4, k) - exact).abs() < 1e-15, "GL4, degree {k}");
            }
        }
    }

    fn curves() -> Vec<(&'static str, PathSeg)> {
        alloc::vec![
            (
                "gentle arc",
                PathSeg::Cubic(CubicBez::new((0., 0.), (30., 40.), (70., 40.), (100., 0.))),
            ),
            (
                "s-curve",
                PathSeg::Cubic(CubicBez::new((0., 0.), (80., 0.), (20., 60.), (100., 60.))),
            ),
            (
                "loop",
                PathSeg::Cubic(CubicBez::new(
                    (0., 0.),
                    (140., 80.),
                    (-40., 80.),
                    (100., 0.)
                )),
            ),
            (
                "tight turn",
                PathSeg::Cubic(CubicBez::new((0., 0.), (90., 10.), (90., -10.), (0., 5.))),
            ),
            (
                "cusp at the middle",
                PathSeg::Cubic(CubicBez::new(
                    (0., 0.),
                    (100., 100.),
                    (0., 100.),
                    (100., 0.)
                )),
            ),
            (
                "quad",
                PathSeg::Quad(QuadBez::new((0., 0.), (50., 90.), (100., 0.))),
            ),
            (
                "lopsided quad",
                PathSeg::Quad(QuadBez::new((0., 0.), (3., 1.), (100., 40.))),
            ),
            (
                "huge",
                PathSeg::Cubic(CubicBez::new(
                    (1e6, 1e6),
                    (1.3e6, 1.4e6),
                    (1.7e6, 1.4e6),
                    (2e6, 1e6)
                )),
            ),
            (
                "tiny",
                PathSeg::Cubic(CubicBez::new(
                    (0., 0.),
                    (3e-4, 4e-4),
                    (7e-4, 4e-4),
                    (1e-3, 0.)
                )),
            ),
        ]
    }

    /// The meter agrees with kurbo's measure run far finer than a dash
    /// needs, both ways: length from parameter, and parameter from length.
    #[test]
    fn the_meter_measures_what_kurbo_measures() {
        for (name, seg) in curves() {
            let meter = Meter::new(seg);
            assert!(meter.speed.is_some(), "{name} did not settle");
            let exact = seg.arclen(1e-13);
            let slack = 1e-9 * exact.max(1.0);
            assert!(
                (meter.len() - exact).abs() <= slack,
                "{name}: {} against {exact}",
                meter.len()
            );
            assert_eq!(meter.param(0.0), 0.0, "{name}");
            assert_eq!(meter.param(-1.0), 0.0, "{name}");
            assert_eq!(meter.param(f64::NAN), 0.0, "{name}");
            assert_eq!(meter.param(meter.len()), 1.0, "{name}");
            assert_eq!(meter.param(2.0 * meter.len()), 1.0, "{name}");
            let mut last = 0.0;
            for k in 1..200 {
                let s = meter.len() * f64::from(k) / 200.0;
                let t = meter.param(s);
                assert!(t > last && t < 1.0, "{name}: {t} after {last}");
                let back = seg.subsegment(0.0..t).arclen(1e-13);
                assert!((back - s).abs() <= slack, "{name}: {s} came back as {back}");
                last = t;
            }
        }
    }

    /// A hairpin whose speed all but vanishes at the turn never settles:
    /// it is 200 long and 3 wide, and at the turn it moves a five
    /// hundredth as fast as it sets out. It is measured by kurbo, to
    /// kurbo's accuracy.
    #[test]
    fn a_stalling_curve_is_left_to_kurbo() {
        let seg = PathSeg::Cubic(CubicBez::new((0., 0.), (200., 2.), (200., -2.), (0., 1.)));
        let meter = Meter::new(seg);
        assert!(meter.speed.is_none());
        let exact = seg.arclen(1e-12);
        assert!((meter.len() - exact).abs() < 1e-5);
        for k in 1..20 {
            let s = meter.len() * f64::from(k) / 20.0;
            let back = seg.subsegment(0.0..meter.param(s)).arclen(1e-12);
            assert!((back - s).abs() < 1e-5, "{s} came back as {back}");
        }
    }

    fn dashed(path: &BezPath, offset: f64, pattern: &[f64]) -> (Vec<PathEl>, Vec<PathEl>) {
        let (mut stash, mut spans) = (Vec::new(), Vec::new());
        let ours = dash(
            path.iter(),
            offset,
            pattern,
            &mut stash,
            Some(&mut spans),
            None,
        )
        .collect();
        let theirs = kurbo::dash(path.iter(), offset, pattern).collect();
        (ours, theirs)
    }

    fn polylines() -> Vec<BezPath> {
        let mut open = BezPath::new();
        open.move_to((0.0, 0.0));
        for (i, p) in [(40.0, 3.0), (55.0, 40.0), (20.0, 70.0), (90.0, 71.5)]
            .into_iter()
            .enumerate()
        {
            open.line_to((p.0 + i as f64 * 0.1, p.1));
        }
        let mut closed = open.clone();
        closed.close_path();
        let mut square = BezPath::new();
        square.move_to((10.0, 10.0));
        square.line_to((50.0, 10.0));
        square.line_to((50.0, 50.0));
        square.line_to((10.0, 50.0));
        square.line_to((10.0, 10.0));
        square.close_path();
        let mut two = open.clone();
        two.extend(closed.iter());
        alloc::vec![open, closed, square, two]
    }

    const PATTERNS: [&[f64]; 6] = [
        &[12.0, 6.0],
        &[5.0],
        &[7.0, 0.0, 3.0, 2.0],
        &[0.0, 9.0],
        &[1000.0, 3.0],
        &[10.0, 10.0, 0.5],
    ];

    /// The dashes in a stream of elements, each from its `MoveTo`, as this
    /// dasher and `kurbo::dash` agree on them.
    ///
    /// Since kurbo 0.13.2 the two differ in what covers no distance, which
    /// the dash pipeline drops or draws for itself (see `crate::dash`), and
    /// that is left out here:
    ///
    /// - a dash that ends exactly where the offset or a segment does. This
    ///   dasher keeps kurbo 0.13.1's rule that it is still on there, and
    ///   gives a piece of no length for it. kurbo no longer does;
    /// - a zero-length dash, which is a degenerate piece here and a
    ///   `LineTo` its own point in kurbo. Where the pattern has such dashes
    ///   (`dots`), each is kept as its `MoveTo` alone, and otherwise a dash
    ///   with nothing drawn is left out;
    /// - an element kurbo could not place, `NaN` in both.
    ///
    /// And one that is a fault of kurbo's this dasher does not copy: the
    /// `ClosePath` of a dash that went all the way round comes before its
    /// last piece there. It is put after.
    fn dashes_of(els: &[PathEl], dots: bool) -> Vec<Vec<PathEl>> {
        let mut dashes: Vec<Vec<PathEl>> = Vec::new();
        let mut last = Point::ORIGIN;
        for &el in els {
            let drawn = match el {
                PathEl::MoveTo(p) => {
                    dashes.push(alloc::vec![el]);
                    last = p;
                    continue;
                }
                PathEl::ClosePath => true,
                // kurbo's zero-length dash is a `LineTo` the point it
                // found again, an ulp from its `MoveTo` on a curve.
                _ => el.is_finite() && points(&el).iter().any(|p| (*p - last).hypot() > 1e-9),
            };
            if drawn {
                dashes
                    .last_mut()
                    .expect("a dash starts with a MoveTo")
                    .push(el);
            }
            if el.is_finite() {
                last = el.end_point().unwrap_or(last);
            }
        }
        for dash in &mut dashes {
            if let Some(at) = dash.iter().position(|el| *el == PathEl::ClosePath) {
                dash.remove(at);
                dash.push(PathEl::ClosePath);
            }
        }
        dashes.retain(|dash| dash.len() > 1 || dots);
        dashes
    }

    /// Whether a pattern has zero-length dashes, which are dots.
    fn has_dots(pattern: &[f64]) -> bool {
        pattern
            .iter()
            .enumerate()
            .any(|(i, d)| *d == 0.0 && (i % 2 == 0 || pattern.len() % 2 == 1))
    }

    /// A polyline is cut with kurbo's own arithmetic, so its dashes come
    /// out as `kurbo::dash` cuts them, to the bit, whatever the pattern and
    /// offset.
    #[test]
    fn polyline_dashes_are_kurbos_to_the_bit() {
        for (i, path) in polylines().iter().enumerate() {
            for pattern in PATTERNS {
                for offset in [0.0, 3.7, 12.0, -41.3, 1e4 + 0.25] {
                    let (ours, theirs) = dashed(path, offset, pattern);
                    let dots = has_dots(pattern);
                    let (ours, theirs) = (dashes_of(&ours, dots), dashes_of(&theirs, dots));
                    assert_eq!(ours, theirs, "path {i} {pattern:?} {offset}");
                }
            }
        }
    }

    /// On curves the dashes are kurbo's to within the accuracy kurbo cuts
    /// with: the same elements in the same order, a hair apart.
    #[test]
    fn curve_dashes_follow_kurbos() {
        let mut wave = BezPath::new();
        wave.move_to((0.0, 50.0));
        for i in 0..6 {
            let x = f64::from(i) * 40.0;
            let y = if i % 2 == 0 { 0.0 } else { 100.0 };
            wave.curve_to((x + 13.0, y), (x + 27.0, y), (x + 40.0, 50.0));
        }
        let mut closed_wave = wave.clone();
        closed_wave.close_path();
        let mut mixed = BezPath::new();
        mixed.move_to((0.0, 0.0));
        mixed.line_to((30.0, 0.0));
        mixed.quad_to((60.0, 0.0), (60.0, 30.0));
        mixed.curve_to((60.0, 70.0), (20.0, 70.0), (0.0, 40.0));
        mixed.close_path();
        let circle = Circle::new((50.0, 50.0), 40.0).to_path(1e-3);
        for (i, path) in [wave, closed_wave, mixed, circle].iter().enumerate() {
            for pattern in PATTERNS {
                for offset in [0.0, 3.7, -41.3] {
                    let (ours, theirs) = dashed(path, offset, pattern);
                    let dots = has_dots(pattern);
                    let (ours, theirs) = (dashes_of(&ours, dots), dashes_of(&theirs, dots));
                    let case = alloc::format!("path {i} {pattern:?} {offset}");
                    assert_eq!(ours.len(), theirs.len(), "{case}");
                    for (ours, theirs) in ours.iter().zip(&theirs) {
                        assert_eq!(ours.len(), theirs.len(), "{case}");
                        for (a, b) in ours.iter().zip(theirs) {
                            assert_eq!(
                                core::mem::discriminant(a),
                                core::mem::discriminant(b),
                                "{case}"
                            );
                            for (p, q) in points(a).iter().zip(&points(b)) {
                                assert!((*p - *q).hypot() < 2e-5, "{case}: {a:?} against {b:?}");
                            }
                        }
                    }
                }
            }
        }
    }

    /// A dash that goes all the way round a closed subpath comes out as
    /// the subpath, closed after its last piece. `kurbo::dash` closes it
    /// before, which reads as a line in place of the last segment and
    /// another dash after it: a circle in one dash had a chord for its
    /// last quarter, in 0.2.2 and 0.3.0.
    #[test]
    fn a_dash_all_the_way_round_closes_after_its_last_piece() {
        let circle = Circle::new((50.0, 50.0), 40.0).to_path(0.1);
        let mut square = BezPath::new();
        square.move_to((10.0, 10.0));
        square.line_to((50.0, 10.0));
        square.line_to((50.0, 50.0));
        square.line_to((10.0, 50.0));
        square.close_path();
        for (path, sides) in [(&circle, 4), (&square, 4)] {
            for offset in [0.0, 7.3] {
                let (mut stash, mut spans) = (Vec::new(), Vec::new());
                let ours: Vec<PathEl> = dash(
                    path.iter(),
                    offset,
                    &[1000.0, 10.0],
                    &mut stash,
                    Some(&mut spans),
                    None,
                )
                .collect();
                assert_eq!(ours.len(), sides + 2, "{ours:?}");
                assert!(matches!(ours[0], PathEl::MoveTo(_)));
                assert_eq!(ours[sides + 1], PathEl::ClosePath);
                let drawn = &ours[1..=sides];
                assert!(
                    drawn
                        .iter()
                        .all(|el| !matches!(el, PathEl::MoveTo(_) | PathEl::ClosePath))
                );
                // The same pieces as the path's own, in order.
                let own: Vec<Point> = kurbo::segments(path.iter()).map(|seg| seg.end()).collect();
                let got: Vec<Point> = drawn.iter().filter_map(PathEl::end_point).collect();
                assert_eq!(got.len(), own.len());
                for (p, q) in got.iter().zip(&own) {
                    assert!((*p - *q).hypot() < 1e-9, "{p:?} against {q:?}");
                }
            }
        }
    }

    /// [`goes_round`] says a dash is a ring exactly where [`dash`] makes one.
    #[test]
    fn a_dash_goes_round_where_the_dasher_closes_it() {
        let mut paths = polylines();
        paths.push(Circle::new((50.0, 50.0), 30.0).to_path(1e-3));
        let (mut rings, mut cut) = (0, 0);
        for path in &paths {
            let subpaths: Vec<_> = crate::normalize::subpaths(path.elements()).collect();
            for els in subpaths {
                if !crate::normalize::is_closed(els) {
                    continue;
                }
                let len: f64 = kurbo::segments(els.iter().copied())
                    .map(|seg| arclen(&seg))
                    .sum();
                for share in [0.3, 0.6, 0.99, 1.01, 1.6, 4.0] {
                    for pattern in [
                        &[share * len, 7.0][..],
                        &[share * len],
                        &[3.0, 5.0, share * len, 2.0],
                    ] {
                        for offset in [0.0, 3.0, 8.0, 11.0, 0.5 * len, -4.0] {
                            let mut stash = Vec::new();
                            let out: Vec<PathEl> =
                                dash(els.iter().copied(), offset, pattern, &mut stash, None, None)
                                    .collect();
                            let ring = matches!(out.last(), Some(PathEl::ClosePath));
                            assert_eq!(
                                goes_round(els.iter().copied(), offset, pattern, 0.0),
                                ring,
                                "{pattern:?} from {offset} on {els:?}"
                            );
                            if ring { rings += 1 } else { cut += 1 }
                        }
                    }
                }
            }
        }
        assert!(rings > 20 && cut > 20, "{rings} rings, {cut} cut");
    }

    fn points(el: &PathEl) -> Vec<Point> {
        match *el {
            PathEl::MoveTo(p) | PathEl::LineTo(p) => alloc::vec![p],
            PathEl::QuadTo(p1, p2) => alloc::vec![p1, p2],
            PathEl::CurveTo(p1, p2, p3) => alloc::vec![p1, p2, p3],
            PathEl::ClosePath => Vec::new(),
        }
    }
}
