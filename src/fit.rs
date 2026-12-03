// Copyright 2026 the kurbo-se Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Offsets of whole segments, fitted once and cut for every dash.
//!
//! A dash on a curve is a piece of that curve, and the band offsets each
//! piece on its own: `offset_cubic` fits a cubic to the piece's offset and
//! measures the fit at eight places, for every dash, on both sides. On a
//! gently curved segment the offset of the whole segment takes one such
//! fit, or two, however many dashes lie on it, and a dash's stretch of it
//! is a cut at either end.
//!
//! The cut for a dash edge lies where the fitted offset crosses the normal
//! to the segment at that edge, which is the line the edge is drawn along.
//! So the two sides' cuts and the point on the path stay in line, and the
//! edge is as square as it was. What changes is where along that normal
//! the boundary lies: on the fitted offset of the whole segment, which is
//! within the tolerance of the true one and is the boundary the solid
//! stroke has, where the piece's own fit was nearer the true offset than
//! that.
//!
//! Only gentle segments are fitted whole (see [`gentle`]). A segment that
//! turns far, or whose offset has a cusp, takes many pieces to fit and a
//! search to find its way about, and its dashes are short and easy by
//! comparison: on a path of tight S-curves the whole offsets cost more
//! than twice what the dashes' own did. Those are offset piece by piece
//! as before.

use alloc::vec::Vec;

use kurbo::{BezPath, CubicBez, ParamCurve, ParamCurveDeriv, PathEl, PathSeg, Point, Vec2};

use crate::dasher::Meter;
use crate::expand::{COLLAPSE, Draw, collapsed_offset, flat_line};
use crate::math;

/// What a dash piece is a piece of: the index of its segment in the
/// subpath, and the parameters it runs between. No segment is
/// [`NO_SEGMENT`].
pub(crate) type From = (u32, f64, f64);

/// The segment index of a dash piece that is not placed on a segment.
pub(crate) const NO_SEGMENT: u32 = u32::MAX;

/// How far a cut may lie from the true offset point of its dash edge, in
/// tolerances. The fit keeps to one, measured at eight places.
const CUT_REACH: f64 = 2.0;

/// One side's fitted offset of one segment.
#[derive(Copy, Clone, Debug, Default)]
struct Fit {
    state: State,
    /// Its cubics in `Fits::pieces`, and the parameters of the segment
    /// where they meet in `Fits::ts`, one more than the cubics.
    first: u32,
    len: u32,
    ts: u32,
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
enum State {
    #[default]
    Unknown,
    Ready,
    /// Not fitted whole: its dashes are offset piece by piece.
    Unfit,
}

/// A handle on a ready fit.
#[derive(Copy, Clone, Debug)]
pub(crate) struct Fitted {
    first: usize,
    len: usize,
    ts: usize,
}

/// The fitted offsets of the segments of the subpaths lately stroked, on
/// both sides, made as dashes ask for them. All of them lie in the same
/// few vectors, one subpath after another, so that a fresh context pays
/// for a handful of allocations and not for some for every subpath: a
/// plate with 64 round holes lost more to those than whole fits gave it.
#[derive(Debug, Default)]
pub(crate) struct Fits {
    segs: Vec<PathSeg>,
    entries: Vec<[Fit; 2]>,
    pieces: Vec<CubicBez>,
    ts: Vec<f64>,
    /// The subpath in hand: where its segments start, and how many.
    base: usize,
    n: usize,
    /// How long a segment has to be to be fitted whole; see [`LEAST`].
    least: f64,
}

impl Fits {
    /// The segments of the subpath in hand.
    pub(crate) fn segs(&self) -> &[PathSeg] {
        &self.segs[self.base..self.base + self.n]
    }

    /// Hold `segs` alone, as the subpath in hand.
    #[cfg(test)]
    fn hold(&mut self, segs: &[PathSeg]) {
        *self = Fits::default();
        self.segs.extend_from_slice(segs);
        self.entries.resize(segs.len(), [Fit::default(); 2]);
        self.n = segs.len();
    }

    /// The fitted offset of segment `j` on the left (`side` 0) or the
    /// right (1), at signed distance `d` along kurbo's normal, if the
    /// segment is one to fit whole.
    #[inline]
    pub(crate) fn side(
        &mut self,
        j: usize,
        side: usize,
        d: f64,
        tolerance: f64,
        scratch: &mut BezPath,
    ) -> Option<Fitted> {
        if j >= self.n {
            return None;
        }
        let mut fit = self.entries[self.base + j][side];
        if fit.state == State::Unknown {
            fit = self.make(j, side, d, tolerance, scratch);
        }
        (fit.state == State::Ready).then_some(Fitted {
            first: fit.first as usize,
            len: fit.len as usize,
            ts: fit.ts as usize,
        })
    }

    /// Fit one side of segment `j`, or mark it as not fitted whole.
    #[inline(never)]
    fn make(
        &mut self,
        j: usize,
        side: usize,
        d: f64,
        tolerance: f64,
        scratch: &mut BezPath,
    ) -> Fit {
        let whole = match self.segs[self.base + j] {
            PathSeg::Cubic(c) => Some(c),
            PathSeg::Quad(q) => Some(q.raise()),
            PathSeg::Line(_) => None,
        };
        let fit = whole
            .and_then(|c| self.fit(&c, d, tolerance, scratch))
            .unwrap_or(Fit {
                state: State::Unfit,
                ..Fit::default()
            });
        self.entries[self.base + j][side] = fit;
        fit
    }

    /// Fit the offset of `c` by `d`, and find where its pieces meet.
    fn fit(&mut self, c: &CubicBez, d: f64, tolerance: f64, scratch: &mut BezPath) -> Option<Fit> {
        if polygon(c) < self.least
            || !gentle(c, d)
            || flat_line(c, tolerance).is_some()
            || collapsed_offset(c, d, COLLAPSE * tolerance).is_some()
        {
            return None;
        }
        crate::expand::offset_piece(*c, d, tolerance, scratch);
        let els = scratch.elements();
        let Some(PathEl::MoveTo(mut p0)) = els.first().copied() else {
            return None;
        };
        let (first, ts) = (self.pieces.len(), self.ts.len());
        let undo = |fits: &mut Fits| {
            fits.pieces.truncate(first);
            fits.ts.truncate(ts);
            None
        };
        for el in &els[1..] {
            let PathEl::CurveTo(p1, p2, p3) = *el else {
                return undo(self);
            };
            self.pieces.push(CubicBez::new(p0, p1, p2, p3));
            p0 = p3;
        }
        let len = self.pieces.len() - first;
        if len == 0 {
            return undo(self);
        }
        // Each piece ends at the true offset of some point of the segment.
        // `offset_cubic` does not say which, so it is found again: the
        // point of the segment that the piece's end stands over.
        self.ts.push(0.0);
        for i in 1..len {
            let from = self.ts[self.ts.len() - 1];
            match foot(c, d, self.pieces[first + i - 1].p3, from) {
                Some(t) => self.ts.push(t),
                None => return undo(self),
            }
        }
        self.ts.push(1.0);
        Some(Fit {
            state: State::Ready,
            first: u32::try_from(first).ok()?,
            len: u32::try_from(len).ok()?,
            ts: u32::try_from(ts).ok()?,
        })
    }

    fn pieces(&self, fit: Fitted) -> (&[CubicBez], &[f64]) {
        (
            &self.pieces[fit.first..fit.first + fit.len],
            &self.ts[fit.ts..=fit.ts + fit.len],
        )
    }

    /// Where `fit` crosses the normal to its segment at parameter `t`,
    /// where the segment is at `p` heading along `tan`: the piece and its
    /// parameter there. `None` if no crossing lies near the true offset
    /// point, `d` along that normal.
    pub(crate) fn cut(
        &self,
        fit: Fitted,
        t: f64,
        p: Point,
        tan: Vec2,
        d: f64,
        tolerance: f64,
    ) -> Option<(usize, f64)> {
        let (pieces, ts) = self.pieces(fit);
        let h2 = tan.hypot2();
        if h2 == 0.0 || !h2.is_finite() {
            return None;
        }
        let h = math::sqrt(h2);
        let exact = p + tan.turn_90() * (d / h);
        let reach = CUT_REACH * tolerance;
        // How far off the normal a cut may be: nothing that shows, and
        // far more than the steps below leave.
        let off = 1e-9 * (1.0 + p.to_vec2().hypot()) * h;
        let settled = 1e-3 * off;
        let on = |i: usize, guess: f64| -> Option<f64> {
            let f = &pieces[i];
            let df = f.deriv();
            let mut u = guess;
            let mut at = f.eval(u);
            // A step of Newton's about squares the miss, so three or four
            // bring it under `settled`, a thousandth of what is allowed.
            for _ in 0..12 {
                let along = (at - p).dot(tan);
                if math::abs(along) <= settled {
                    break;
                }
                let slope = df.eval(u).to_vec2().dot(tan);
                if slope == 0.0 || !slope.is_finite() {
                    return None;
                }
                let next = (u - along / slope).clamp(0.0, 1.0);
                if next == u {
                    break;
                }
                u = next;
                at = f.eval(u);
            }
            let near = (at - exact).hypot2() <= reach * reach;
            (near && math::abs((at - p).dot(tan)) <= off).then_some(u)
        };
        let mut i = 0;
        while i + 1 < pieces.len() && t >= ts[i + 1] {
            i += 1;
        }
        let span = ts[i + 1] - ts[i];
        let guess = if span > 0.0 {
            ((t - ts[i]) / span).clamp(0.0, 1.0)
        } else {
            0.0
        };
        if let Some(u) = on(i, guess) {
            return Some((i, u));
        }
        // Beside the joint of two pieces the cut may fall to the other.
        if i + 1 < pieces.len() {
            if let Some(u) = on(i + 1, 0.0) {
                return Some((i + 1, u));
            }
        }
        if i > 0 {
            if let Some(u) = on(i - 1, 1.0) {
                return Some((i - 1, u));
            }
        }
        None
    }

    /// Where `fit` starts and ends, as cuts.
    pub(crate) fn ends(&self, fit: Fitted) -> ((usize, f64), (usize, f64)) {
        ((0, 0.0), (fit.len - 1, 1.0))
    }

    /// Write the stretch of `fit` from cut `a` to cut `b` to `out`, as a
    /// run led by its `MoveTo`. An empty stretch is the `MoveTo` alone.
    pub(crate) fn write(&self, fit: Fitted, a: (usize, f64), b: (usize, f64), out: &mut BezPath) {
        let (pieces, _) = self.pieces(fit);
        let part = |c: &CubicBez, u0: f64, u1: f64| {
            if u0 <= 0.0 && u1 >= 1.0 {
                *c
            } else {
                c.subsegment(u0..u1)
            }
        };
        let curve = |out: &mut BezPath, c: CubicBez| out.curve(c.p1, c.p2, c.p3);
        out.truncate(0);
        if a.0 == b.0 {
            let c = part(&pieces[a.0], a.1, b.1.max(a.1));
            out.start_at(c.p0);
            if b.1 > a.1 {
                curve(out, c);
            }
            return;
        }
        let head = part(&pieces[a.0], a.1, 1.0);
        out.start_at(head.p0);
        if a.1 < 1.0 {
            curve(out, head);
        }
        for c in &pieces[a.0 + 1..b.0] {
            curve(out, *c);
        }
        if b.1 > 0.0 {
            curve(out, part(&pieces[b.0], 0.0, b.1));
        }
    }
}

/// The measures of the curves of the subpaths lately stroked, which the
/// dasher asks for, laid out like [`Fits`].
#[derive(Debug, Default)]
pub(crate) struct Meters {
    /// For each kept segment, where its measure is in `all`, if it has
    /// been made.
    of: Vec<u32>,
    all: Vec<Meter>,
    base: usize,
    n: usize,
}

/// No measure yet.
const UNMEASURED: u32 = u32::MAX;

impl Meters {
    /// Where the measure of `seg`, segment `ix` of the subpath in hand,
    /// is kept: made now if it has not been. The dasher reads it there:
    /// a measure is some 400 bytes, and handing each one out as a copy
    /// cost a fresh context more than keeping them saved.
    pub(crate) fn place(&mut self, ix: usize, seg: PathSeg) -> Option<usize> {
        if ix >= self.n {
            return None;
        }
        let slot = self.base + ix;
        let at = self.of[slot] as usize;
        if self.all.get(at).is_some_and(|meter| meter.is_for(&seg)) {
            return Some(at);
        }
        let at = u32::try_from(self.all.len()).ok()?;
        self.of[slot] = at;
        self.all.push(Meter::new(seg));
        Some(at as usize)
    }

    /// The measure kept at `at`.
    pub(crate) fn at(&self, at: usize) -> &Meter {
        &self.all[at]
    }
}

/// One kept subpath: its segments' place in the vectors, and the
/// distances and tolerance its fits are for.
#[derive(Copy, Clone, Debug)]
struct Slot {
    base: usize,
    n: usize,
    key: [f64; 4],
    /// A scramble of the subpath's ends and length, to tell slots apart
    /// without reading their segments: a fresh context looks through all
    /// it has for every subpath of its first stroke.
    tag: u64,
    /// Whether the subpath has come a second time. Measures are kept from
    /// then on: they change nothing in the outline, and a context that
    /// strokes once would only pay for the keeping.
    back: bool,
}

/// The most segments, fitted pieces and measures kept, and the most
/// subpaths. Past any of them everything is dropped and kept afresh.
const MOST_SEGS: usize = 1 << 15;
const MOST_PIECES: usize = 1 << 16;
const MOST_METERS: usize = 1 << 12;
const MOST_SLOTS: usize = 1 << 10;

/// What is kept from stroke to stroke for the subpaths lately stroked,
/// found by their segments: the fitted offsets of their curves and those
/// curves' measures.
///
/// A dash offset is animated by stroking the same path again with another
/// offset, and nothing here depends on the offset. So the second frame
/// finds every curve measured and every offset fitted.
#[derive(Debug, Default)]
pub(crate) struct Kept {
    fits: Fits,
    meters: Meters,
    slots: Vec<Slot>,
    /// The slot found last. Subpaths come in the same order every stroke,
    /// so the next one's is looked at first.
    last: usize,
}

impl Kept {
    /// What is kept for the subpath with segments `segs`, ready for
    /// offsets of `d_left` and `d_right` at `tolerance`.
    pub(crate) fn subpath(
        &mut self,
        segs: &[PathSeg],
        d_left: f64,
        d_right: f64,
        tolerance: f64,
        least: f64,
    ) -> (&mut Fits, &mut Meters) {
        let key = [d_left, d_right, tolerance, least];
        let tag = match (segs.first(), segs.last()) {
            (Some(first), Some(last)) => {
                let (p, q) = (first.start(), last.end());
                (segs.len() as u64)
                    ^ p.x.to_bits().rotate_left(11)
                    ^ p.y.to_bits().rotate_left(23)
                    ^ q.x.to_bits().rotate_left(37)
                    ^ q.y.to_bits().rotate_left(51)
            }
            _ => 0,
        };
        let holds = |slot: &Slot| {
            slot.tag == tag
                && slot.n == segs.len()
                && self.fits.segs[slot.base..][..slot.n] == *segs
        };
        let next = if self.last + 1 < self.slots.len() {
            self.last + 1
        } else {
            0
        };
        let found = if self.slots.get(next).is_some_and(holds) {
            Some(next)
        } else {
            self.slots.iter().position(holds)
        };
        let known = found.is_some();
        let ix = found.unwrap_or_else(|| {
            if self.fits.segs.len() + segs.len() > MOST_SEGS
                || self.fits.pieces.len() > MOST_PIECES
                || self.meters.all.len() > MOST_METERS
                || self.slots.len() >= MOST_SLOTS
            {
                self.slots.clear();
                self.fits = Fits {
                    segs: core::mem::take(&mut self.fits.segs),
                    entries: core::mem::take(&mut self.fits.entries),
                    pieces: core::mem::take(&mut self.fits.pieces),
                    ts: core::mem::take(&mut self.fits.ts),
                    base: 0,
                    n: 0,
                    least: 0.0,
                };
                self.fits.segs.clear();
                self.fits.entries.clear();
                self.fits.pieces.clear();
                self.fits.ts.clear();
                self.meters.of.clear();
                self.meters.all.clear();
            }
            let base = self.fits.segs.len();
            self.fits.segs.extend_from_slice(segs);
            self.fits
                .entries
                .resize(base + segs.len(), [Fit::default(); 2]);
            self.meters.of.resize(base + segs.len(), UNMEASURED);
            self.slots.push(Slot {
                base,
                n: segs.len(),
                key,
                tag,
                back: false,
            });
            self.slots.len() - 1
        });
        self.last = ix;
        let slot = &mut self.slots[ix];
        if slot.key != key {
            // Another width or tolerance: its fits are for the old one.
            // Their pieces stay where they are until everything is dropped.
            slot.key = key;
            self.fits.entries[slot.base..slot.base + slot.n].fill([Fit::default(); 2]);
        }
        if known && !slot.back {
            slot.back = true;
            let curves = segs.iter().filter(|seg| !matches!(seg, PathSeg::Line(_)));
            self.meters.all.reserve(curves.count());
        }
        let measured = if slot.back { slot.n } else { 0 };
        (self.fits.base, self.fits.n) = (slot.base, slot.n);
        self.fits.least = least;
        (self.meters.base, self.meters.n) = (slot.base, measured);
        (&mut self.fits, &mut self.meters)
    }
}

/// How many periods of the dash pattern a segment has to be long, by its
/// control polygon, to be fitted whole.
///
/// The fit of a whole segment costs what two or three of its dashes' own
/// fits do, a dash's piece being short and nearly an arc, and each dash
/// edge on the segment then costs a cut, a third of a fit. So a whole fit
/// pays on a segment several dashes lie on, and loses on one that few do,
/// unless it is kept from a stroke before. On 400 gentle cubics stroked 4
/// wide and centered, against offsetting every piece:
///
/// | segment, in periods | fresh context | kept context |
/// |---|---|---|
/// | 10.9 | 12% faster | 22% faster |
/// | 5.4 | 7% faster | 27% faster |
/// | 2.7 | 3% slower | 31% faster |
/// | 1.4 | 8% slower | 43% faster |
/// | 0.6 | 19% slower | 52% faster |
///
/// A kept context always gains, and most where a fresh one loses most.
/// But whether a segment is fitted whole cannot hang on what the context
/// has seen: the outline would then differ by it, within the tolerance,
/// and a kept context is promised the same outline as a fresh one. Nor on
/// the dash offset, or a boundary would step from one fit to the other as
/// the offset moves. The segment's length against the pattern's is
/// neither, and at four periods a fresh context does not lose.
pub(crate) const LEAST: f64 = 4.0;

/// [`LEAST`] for a band with one edge on the path. Only the other edge is
/// an offset, so a whole fit saves half as much, against the same cuts and
/// bookkeeping: at 5.4 periods a fresh context came out 5% slower, and at
/// 10.9 4% faster.
pub(crate) const LEAST_ONE_SIDED: f64 = 8.0;

/// Whether `c` turns one way and by less than 150°, by its control
/// polygon: the part of [`gentle`] that does not ask how far the offset
/// is.
fn turns_gently(c: &CubicBez) -> bool {
    let (d0, d1, d2) = (c.p1 - c.p0, c.p2 - c.p1, c.p3 - c.p2);
    if d0.cross(d1) * d1.cross(d2) < 0.0 || d0.dot(d1) <= 0.0 || d1.dot(d2) <= 0.0 {
        return false;
    }
    let (h0, h2) = (d0.hypot2(), d2.hypot2());
    if h0 == 0.0 || h2 == 0.0 || !(h0 * h2).is_finite() {
        return false;
    }
    // Under 150° from end to end: `cos 150°` squared is three quarters.
    let dot = d0.dot(d2);
    !(dot < 0.0 && dot * dot > 0.75 * h0 * h2)
}

/// Whether `c` could be fitted whole on either side, for a pattern that
/// wants segments `least` long: long enough, and turning gently. A
/// subpath with no such curve has nothing set up for it.
pub(crate) fn candidate(c: &CubicBez, least: f64) -> bool {
    polygon(c) >= least && turns_gently(c)
}

/// The length of `c`'s control polygon, which is at least `c`'s own.
pub(crate) fn polygon(c: &CubicBez) -> f64 {
    let leg = |v: Vec2| math::hypot(v.x, v.y);
    leg(c.p1 - c.p0) + leg(c.p2 - c.p1) + leg(c.p3 - c.p2)
}

/// Whether the offset of `c` by `d` is one to fit whole: `c` turns one way
/// and by less than 150°, and its offset keeps well clear of a cusp.
///
/// The offset moves `1 − κ·d` times as fast as the curve, for the curve's
/// curvature `κ`, and has a cusp where that is zero. It is looked at where
/// the curve starts, at its middle and where it ends, and has to stay
/// above a quarter. That is no proof for the stretches between, and needs
/// none: the fit of an offset that does have a cusp is still a fit, only
/// dearer than its dashes' own, and this is here to keep those few.
///
/// All of it comes from the control polygon's three legs, with a square
/// root for each place. A segment is asked once a side, by the first dash
/// to lie on it, and where every dash lies on a segment of its own the
/// asking has to cost next to nothing.
fn gentle(c: &CubicBez, d: f64) -> bool {
    if !turns_gently(c) {
        return false;
    }
    let (d0, d1, d2) = (c.p1 - c.p0, c.p2 - c.p1, c.p3 - c.p2);
    // With velocity `v` and acceleration `a`, `κ = v × a / |v|³`, so the
    // test is `0.75·|v|³ >= d·(v × a)`. At the ends `v` is three times a
    // leg and `a` six times the difference of two; at the middle they are
    // `0.75·(d0 + 2·d1 + d2)` and `3·(d2 − d0)`.
    let clear = |v: Vec2, a: Vec2| {
        let s2 = v.hypot2();
        let s3 = s2 * math::sqrt(s2);
        s3 > 0.0 && 0.75 * s3 >= d * v.cross(a)
    };
    clear(3.0 * d0, 6.0 * (d1 - d0))
        && clear(0.75 * (d0 + 2.0 * d1 + d2), 3.0 * (d2 - d0))
        && clear(3.0 * d2, 6.0 * (d2 - d1))
}

/// The parameter past `from` at which `c`, offset by `d`, is at `q`, if it
/// is there at all.
///
/// The offset of a point stands straight over it, so the parameter is that
/// of the foot of `q` on `c`: where the way to `q` is square to the curve.
/// Between a place `q` is ahead of and one it is behind, a Newton step is
/// taken wherever it stays between the two, and the middle otherwise.
fn foot(c: &CubicBez, d: f64, q: Point, from: f64) -> Option<f64> {
    let (dc, ddc) = (c.deriv(), c.deriv().deriv());
    let ahead = |t: f64| (q - c.eval(t)).dot(dc.eval(t).to_vec2());
    let (mut lo, mut hi) = (from, 1.0);
    let (at_lo, at_hi) = (ahead(lo), ahead(hi));
    if at_lo.is_nan() || at_hi.is_nan() || at_lo <= 0.0 || at_hi >= 0.0 {
        return None;
    }
    let mut t = lo + (hi - lo) * at_lo / (at_lo - at_hi);
    for _ in 0..48 {
        let v = dc.eval(t).to_vec2();
        let to = q - c.eval(t);
        let g = to.dot(v);
        if g > 0.0 {
            lo = t;
        } else {
            hi = t;
        }
        let slope = to.dot(ddc.eval(t).to_vec2()) - v.hypot2();
        let mut next = t - g / slope;
        if next.is_nan() || next <= lo || next >= hi {
            next = 0.5 * (lo + hi);
        }
        let moved = math::abs(next - t);
        t = next;
        if moved <= 1e-15 {
            break;
        }
    }
    let v = dc.eval(t).to_vec2();
    let h = v.hypot();
    if h == 0.0 || h.is_nan() {
        return None;
    }
    let over = c.eval(t) + v.turn_90() * (d / h);
    ((over - q).hypot() <= 1e-7 * (1.0 + q.to_vec2().hypot())).then_some(t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use kurbo::{Circle, Shape};

    fn cubics(path: &BezPath) -> Vec<PathSeg> {
        path.segments().collect()
    }

    /// A circle's arcs are gentle on both sides at any width short of its
    /// radius, and each cut lies on the normal it was asked for, within
    /// the tolerance of the true offset point.
    #[test]
    fn cuts_lie_on_the_normal_near_the_true_offset() {
        let segs = cubics(&Circle::new((50.0, 40.0), 30.0).to_path(1e-3));
        let mut fits = Fits::default();
        let mut scratch = BezPath::new();
        for (d, tolerance) in [(4.0, 0.25), (-4.0, 0.25), (12.0, 0.01), (-25.0, 0.001)] {
            fits.hold(&segs);
            for (j, seg) in segs.iter().enumerate() {
                let fit = fits
                    .side(j, 1, d, tolerance, &mut scratch)
                    .expect("an arc is fitted whole");
                for k in 1..40 {
                    let t = f64::from(k) / 40.0;
                    let PathSeg::Cubic(c) = *seg else {
                        unreachable!()
                    };
                    let (p, tan) = (c.eval(t), c.deriv().eval(t).to_vec2());
                    let (i, u) = fits.cut(fit, t, p, tan, d, tolerance).expect("a cut");
                    let at = fits.pieces(fit).0[i].eval(u);
                    let exact = p + tan.turn_90() * (d / tan.hypot());
                    assert!((at - exact).hypot() <= tolerance, "d {d}, t {t}");
                    let off = (at - p).dot(tan) / tan.hypot();
                    assert!(off.abs() <= 1e-9, "off the normal by {off}");
                }
            }
        }
    }

    /// The stretch between two cuts starts and ends at them, and the whole
    /// of a fit is its pieces as they are.
    #[test]
    fn a_stretch_runs_from_cut_to_cut() {
        let segs = cubics(&Circle::new((0.0, 0.0), 30.0).to_path(1e-3));
        let mut fits = Fits::default();
        let mut scratch = BezPath::new();
        let mut out = BezPath::new();
        fits.hold(&segs);
        let fit = fits.side(0, 0, -5.0, 1e-4, &mut scratch).unwrap();
        let PathSeg::Cubic(c) = segs[0] else {
            unreachable!()
        };
        let cut = |t: f64| {
            let (p, tan) = (c.eval(t), c.deriv().eval(t).to_vec2());
            fits.cut(fit, t, p, tan, -5.0, 1e-4).unwrap()
        };
        let (a, b) = (cut(0.2), cut(0.9));
        fits.write(fit, a, b, &mut out);
        let (pieces, _) = fits.pieces(fit);
        assert_eq!(out.elements()[0], PathEl::MoveTo(pieces[a.0].eval(a.1)));
        let end = out.elements().last().and_then(|el| el.end_point()).unwrap();
        assert!((end - pieces[b.0].eval(b.1)).hypot() <= 1e-12);
        let (a, b) = fits.ends(fit);
        fits.write(fit, a, b, &mut out);
        assert_eq!(out.elements().len(), pieces.len() + 1);
        assert_eq!(out.elements()[0], PathEl::MoveTo(pieces[0].p0));
    }

    /// Where a fit takes several pieces, the parameters they meet at are
    /// found again: the true offset there is the pieces' common end.
    #[test]
    fn the_joints_of_a_fit_are_found_on_the_curve() {
        // A lopsided bend, far from an arc, fitted finely.
        let c = CubicBez::new((0.0, 0.0), (10.0, 180.0), (140.0, 260.0), (400.0, 270.0));
        let segs = [PathSeg::Cubic(c)];
        let mut fits = Fits::default();
        let mut scratch = BezPath::new();
        let mut joints = 0;
        for d in [40.0_f64, -40.0, 90.0, -15.0] {
            fits.hold(&segs);
            let side = usize::from(d > 0.0);
            let Some(fit) = fits.side(0, side, d, 1e-5, &mut scratch) else {
                continue;
            };
            let (pieces, ts) = fits.pieces(fit);
            assert_eq!(ts.len(), pieces.len() + 1);
            for (i, &t) in ts.iter().enumerate().skip(1).take(pieces.len() - 1) {
                let tan = c.deriv().eval(t).to_vec2();
                let exact = c.eval(t) + tan.turn_90() * (d / tan.hypot());
                assert!((exact - pieces[i - 1].p3).hypot() <= 1e-6);
                assert!(t > ts[i - 1] && t < 1.0);
                joints += 1;
            }
            // And a cut is found on every piece.
            for k in 1..100 {
                let t = f64::from(k) / 100.0;
                let (p, tan) = (c.eval(t), c.deriv().eval(t).to_vec2());
                let (i, u) = fits.cut(fit, t, p, tan, d, 1e-5).expect("a cut");
                let exact = p + tan.turn_90() * (d / tan.hypot());
                assert!((pieces[i].eval(u) - exact).hypot() <= 1e-4, "d {d}, t {t}");
            }
        }
        assert!(joints > 0, "no fit here took more than one piece");
    }

    /// Tight curves, and offsets with a cusp, are left to be offset piece
    /// by piece.
    #[test]
    fn tight_curves_are_not_fitted_whole() {
        let s_curve = CubicBez::new((0.0, 0.0), (3.0, 15.0), (7.0, -15.0), (10.0, 0.0));
        assert!(!gentle(&s_curve, 2.0));
        assert!(!gentle(&s_curve, -2.0));
        let PathSeg::Cubic(arc) = cubics(&Circle::new((0.0, 0.0), 10.0).to_path(1e-3))[0] else {
            unreachable!()
        };
        // Towards the centre by more than three quarters of the radius
        // the offset is too near its cusp; away from it, never.
        let outward = if gentle(&arc, 9.0) { 9.0 } else { -9.0 };
        assert!(gentle(&arc, outward));
        assert!(!gentle(&arc, -outward));
        assert!(gentle(&arc, 5.0) && gentle(&arc, -5.0));
    }

    /// The same subpath at the same width finds its fits and measures
    /// again, and another width has its own made.
    #[test]
    fn fits_stay_for_the_same_path() {
        let ring = cubics(&Circle::new((0.0, 0.0), 30.0).to_path(1e-3));
        let other = cubics(&Circle::new((90.0, 0.0), 12.0).to_path(1e-3));
        let mut kept = Kept::default();
        let mut scratch = BezPath::new();
        for round in 0..3 {
            for segs in [&ring, &other] {
                let (fits, meters) = kept.subpath(segs, 4.0, 4.0, 0.25, 0.0);
                assert_eq!(fits.segs(), &segs[..]);
                fits.side(0, 0, -4.0, 0.25, &mut scratch).unwrap();
                // Measures are kept from a subpath's second stroke on.
                assert_eq!(meters.place(1, segs[1]).is_some(), round > 0);
            }
        }
        assert_eq!(kept.slots.len(), 2);
        assert_eq!(kept.fits.pieces.len(), 2);
        assert_eq!(kept.meters.all.len(), 2);
        let (fits, _) = kept.subpath(&ring, 4.0, 5.0, 0.25, 0.0);
        fits.side(0, 0, -4.0, 0.25, &mut scratch).unwrap();
        assert_eq!(kept.fits.pieces.len(), 3);
        assert_eq!(kept.slots.len(), 2);
    }

    /// Past what is kept at most, everything is dropped and kept afresh.
    #[test]
    fn what_is_kept_is_bounded() {
        let mut kept = Kept::default();
        for k in 0..3 * MOST_SLOTS {
            let segs = cubics(&Circle::new((k as f64, 0.0), 30.0).to_path(1e-3));
            let (fits, _) = kept.subpath(&segs, 4.0, 4.0, 0.25, 0.0);
            assert_eq!(fits.segs(), &segs[..]);
        }
        assert!(kept.slots.len() <= MOST_SLOTS);
        assert!(kept.fits.segs.len() <= MOST_SEGS);
    }
}
