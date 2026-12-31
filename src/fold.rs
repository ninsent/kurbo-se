// Copyright 2026 the kurbo-se Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Bands wider than their path's radius of curvature.
//!
//! The band on one side of a curve is swept by the curve's normal, from the
//! path out to the band's width. Where the curve turns towards that side
//! with a radius under the width, the normals meet before they end, at the
//! center of curvature, and run on past it. There the offset edge goes
//! backwards, and the stretch between the center and the edge is swept the
//! other way round. Its winding is `−1`, which paints by itself but cancels
//! the band's own `+1` wherever the two lie over each other. A dash of 371
//! on a circle of radius 60 stroked 110 wide inside left all but a rim of
//! the disc unpainted.
//!
//! No reading of that outline can bring the paint back: a point swept once
//! each way and a point not swept at all both have winding 0. So the band
//! is not put together that way. Its edge goes along the centers of
//! curvature where the normals reach past them, and the stretch beyond is
//! an outline of its own, wound as the band is. Both are swept one way
//! only, so their windings add, and what the normals cover is painted.
//!
//! [`Folds::find`] notes which elements of a curve's offset run backwards,
//! as the band draws it, and [`Folds::unfold`] takes them out of the
//! finished edge.

use alloc::vec::Vec;
use core::f64::consts::PI;
use core::ops::Range;

use kurbo::{
    BezPath, CubicBez, ParamCurve, ParamCurveDeriv, ParamCurveNearest, PathEl, PathSeg, Point,
    QuadBez, Vec2,
};

use crate::expand::{
    COLLAPSE, Draw, continue_past_rounding, extend_reversed, seg_el, seg_from, tangents,
};
use crate::math;

/// The stretches of a band's offset edge that run backwards, in order, with
/// working storage. `AlignedStrokeCtx` keeps it for the next band.
#[derive(Default, Debug)]
pub(crate) struct Folds {
    folds: Vec<Fold>,
    centers: Vec<Center>,
    runs: Vec<Run>,
}

/// One such stretch.
#[derive(Clone, Debug)]
struct Fold {
    /// Its elements in the edge.
    els: Range<usize>,
    /// Its centers of curvature in `Folds::centers`: where it starts, where
    /// it ends, and between them those its edge has to go by.
    centers: Range<usize>,
}

/// A center of curvature, and the point of the offset edge that is offset
/// from the same place on the curve.
#[derive(Copy, Clone, Debug)]
struct Center {
    at: Point,
    edge: Point,
}

/// A stretch of a curve between two parameters, and whether its offset runs
/// backwards there.
type Run = (f64, f64, bool);

/// How an offset runs over a stretch of its curve, as far as [`judge`] can
/// tell.
#[derive(Copy, Clone, PartialEq, Eq)]
enum Runs {
    Forwards,
    Backwards,
    Unclear,
}

/// Whether an offset runs forwards or backwards all along a stretch of its
/// curve, by bounds.
///
/// The offset by `d` moves `1 − κ·d` times as fast as the curve. The
/// curve's velocity is three times a quadratic, controlled by the legs of
/// its polygon: `v`. And `κ·|v|³` is two thirds of the quadratic that
/// `v0×v1`, `v0×v2 / 2` and `v1×v2` control. A quadratic stays between the
/// least and the greatest of its controls. `k` is `2/3·d`, and over a
/// stretch of the curve, with `v` cut to it, that over its share of the
/// parameters.
#[inline]
fn judge(v: &[Vec2; 3], k: f64) -> Runs {
    let [v0, v1, v2] = *v;
    let (a, b, c) = (k * v0.cross(v1), 0.5 * k * v0.cross(v2), k * v1.cross(v2));
    let most = a.max(b).max(c);
    if most <= 0.0 {
        return Runs::Forwards;
    }
    // The speed is at least what it is along the chord.
    let chord = v0 + v1 + v2;
    let slowest = v0.dot(chord).min(v1.dot(chord)).min(v2.dot(chord));
    let len2 = chord.hypot2();
    if slowest > 0.0 && most * len2 * math::sqrt(len2) < slowest * slowest * slowest {
        return Runs::Forwards;
    }
    let fastest2 = v0.hypot2().max(v1.hypot2()).max(v2.hypot2());
    if a.min(b).min(c) > fastest2 * math::sqrt(fastest2) {
        return Runs::Backwards;
    }
    Runs::Unclear
}

/// How far it is from direction `a` round to `b` towards the side that `d`
/// is on: all the way round rather than backwards.
fn turn(a: Vec2, b: Vec2, d: f64) -> f64 {
    let angle = math::atan2(a.cross(b) * d.signum(), a.dot(b));
    if angle < -1e-6 {
        angle + 2.0 * PI
    } else {
        angle
    }
}

/// The legs of `c`'s polygon.
#[inline]
fn legs(c: &CubicBez) -> [Vec2; 3] {
    [c.p1 - c.p0, c.p2 - c.p1, c.p3 - c.p2]
}

/// Whether the offset of `c` by `d`, signed along kurbo's normal, may run
/// backwards somewhere. Most curves are cleared by this at the cost of a
/// few products.
#[inline]
pub(crate) fn may_fold(c: &CubicBez, d: f64) -> bool {
    judge(&legs(c), 2.0 / 3.0 * d) != Runs::Forwards
}

impl Folds {
    pub(crate) fn is_empty(&self) -> bool {
        self.folds.is_empty()
    }

    pub(crate) fn clear(&mut self) {
        self.folds.clear();
        self.centers.clear();
    }

    /// Whether the offset of `c` by `d` runs backwards anywhere.
    #[inline]
    pub(crate) fn has(&mut self, c: &CubicBez, d: f64) -> bool {
        may_fold(c, d) && {
            self.runs.clear();
            Speed { v: legs(c), d }.runs(&mut self.runs);
            self.runs.iter().any(|run| run.2)
        }
    }

    /// Note the stretches of `offset`, the offset of `c` by `d`, that run
    /// backwards. It is the end of the band's edge, or will be: its first
    /// drawing element is the edge's element `first`.
    ///
    /// A stretch no more than `tolerance` past the centers of curvature is
    /// let be: what it cancels is no wider than that.
    ///
    /// The offset is cut where it turns back, as a rule: kurbo cuts it
    /// there unless one piece will do for both ways. Such a piece is cut
    /// here.
    #[inline(never)]
    pub(crate) fn find(
        &mut self,
        c: &CubicBez,
        d: f64,
        tolerance: f64,
        offset: &mut BezPath,
        first: usize,
    ) {
        let speed = Speed { v: legs(c), d };
        self.runs.clear();
        speed.runs(&mut self.runs);
        // The joint of the offset looked for last, counted from its start.
        let mut joint = 0;
        for &(t0, t1, backwards) in &self.runs {
            if !backwards {
                continue;
            }
            let centers = &mut self.centers;
            let from = centers.len();
            let (start, end) = (speed.center(c, t0), speed.center(c, t1));
            centers.push(start);
            let (start, end) = ((t0, start), (t1, end));
            let past = if let Some(t) = speed.half_turn(t0, t1) {
                let mid = (t, speed.center(c, t));
                let before = speed.cut(c, tolerance, start, mid, 0, centers);
                centers.push(mid.1);
                before.max(speed.cut(c, tolerance, mid, end, 0, centers))
            } else {
                speed.cut(c, tolerance, start, end, 0, centers)
            };
            let (start, end) = (start.1, end.1);
            centers.push(end);
            if t0 > 0.0 {
                joint = joint_at(offset, joint, start.edge, tolerance);
            }
            let from_joint = joint;
            joint = if t1 < 1.0 {
                joint_at(offset, joint, end.edge, tolerance)
            } else {
                offset.elements().len() - 1
            };
            if past > tolerance && from_joint < joint {
                self.folds.push(Fold {
                    els: first + from_joint..first + joint,
                    centers: from..centers.len(),
                });
            } else {
                centers.truncate(from);
            }
        }
    }

    /// Follow the elements of the edge as it is cut: `gone` were taken out,
    /// and those after them moved by `shift`.
    pub(crate) fn follow(&mut self, gone: Range<usize>, shift: isize) {
        self.folds.retain_mut(|Fold { els, .. }| {
            if els.start >= gone.end {
                els.start = els.start.saturating_add_signed(shift);
            } else if els.start >= gone.start {
                els.start = gone.end.saturating_add_signed(shift);
            }
            if els.end > gone.end {
                els.end = els.end.saturating_add_signed(shift);
            } else if els.end > gone.start {
                els.end = gone.start;
            }
            els.start < els.end
        });
    }

    /// Take the folds out of the offset edge `side`, which lies `d` off the
    /// path along kurbo's normal. The edge then goes along the centers of
    /// curvature instead, and each run of folds is appended to `loops` as an
    /// outline, wound as the band is.
    ///
    /// Where the edge starts or ends in a fold, the dash's own edge there is
    /// the normal from the path to the edge's end. A `butt` one now stops at
    /// the center of curvature. Any other keeps its end, for the cap to sit
    /// on.
    #[inline(never)]
    pub(crate) fn unfold(
        &mut self,
        side: &mut BezPath,
        d: f64,
        tolerance: f64,
        butt: [bool; 2],
        scratch: &mut BezPath,
        loops: &mut BezPath,
    ) {
        let els = side.elements();
        let n = els.len();
        let point = |i: usize| els[i].end_point().unwrap_or(Point::ORIGIN);
        // Where the edge's element `i` starts or ends, the way from there to
        // the path, and the center of curvature that way: `known`, if the
        // edge does start or end where that is the center for. Where the edge
        // was cut back since, at a corner, it is read from the edge's own
        // curvature.
        let end_of = |i: usize, start: bool, known: Center| {
            let edge = point(if start { i - 1 } else { i });
            let seg = seg_from(point(i - 1), els[i])?;
            let (tan0, tan1) = tangents(&seg);
            // The edge runs backwards here.
            let to_path = if start { tan0 } else { tan1 }.turn_90() * d.signum();
            if (known.edge - edge).hypot2() <= tolerance * tolerance {
                return Some((known.at, to_path));
            }
            let velocity = seg.to_cubic().deriv();
            let t = if start { 0.0 } else { 1.0 };
            let (v, a) = (
                velocity.eval(t).to_vec2(),
                velocity.deriv().eval(t).to_vec2(),
            );
            let (speed, turn) = (math::hypot(v.x, v.y), math::abs(v.cross(a)));
            let r = (speed * speed * speed / turn).min(math::abs(d));
            let len = math::hypot(to_path.x, to_path.y);
            Some(if r > 0.0 && len > 0.0 {
                (edge + to_path * (r / len), to_path)
            } else {
                (edge, to_path)
            })
        };
        scratch.truncate(0);
        scratch.start_at(point(0));
        let mut done = 1;
        let mut rest = &self.folds[..];
        let same = COLLAPSE * tolerance;
        while let Some(first) = rest.first() {
            // The folds that follow one another without a break.
            let len = 1 + rest
                .windows(2)
                .take_while(|w| w[0].els.end == w[1].els.start)
                .count();
            let (run, after) = rest.split_at(len);
            rest = after;
            let (from, to) = (first.els.start, run[len - 1].els.end);
            // The edge without them.
            scratch.extend(els[done..from].iter().copied());
            let mut starts = from == 1 && butt[0];
            let mut line = scratch.elements().len();
            for fold in run {
                let mut go = |p: Point| {
                    if core::mem::replace(&mut starts, false) {
                        scratch.truncate(0);
                        scratch.start_at(p);
                        line = 0;
                        return;
                    }
                    // Along an arc all the centers are one.
                    let last = scratch.elements().last().and_then(|el| el.end_point());
                    if last.is_none_or(|last| (p - last).hypot2() > same * same) {
                        scratch.line(p);
                    }
                };
                let centers = &self.centers[fold.centers.clone()];
                let [first, between @ .., last] = centers else {
                    continue;
                };
                let (Some((start, from)), Some((end, to))) = (
                    end_of(fold.els.start, true, *first),
                    end_of(fold.els.end - 1, false, *last),
                ) else {
                    continue;
                };
                go(start);
                // An edge that was cut back has lost the centers past the cut.
                let whole = start == first.at && end == last.at;
                for center in between {
                    let to_path = center.at - center.edge;
                    if whole || turn(from, to_path, d) <= turn(from, to, d) {
                        go(center.at);
                    }
                }
                go(end);
            }
            let line = line..scratch.elements().len();
            if !(to == n && butt[1]) {
                continue_past_rounding(scratch, point(to - 1));
            }
            done = to;
            // And what lies past the centers.
            let along = scratch.elements()[line]
                .iter()
                .filter_map(|el| el.end_point());
            if d > 0.0 {
                loops.start_at(point(from - 1));
                loops.extend(els[from..to].iter().copied());
                along.rev().for_each(|p| continue_past_rounding(loops, p));
            } else {
                loops.start_at(point(to - 1));
                extend_reversed(loops, &els[from - 1..to]);
                along.for_each(|p| continue_past_rounding(loops, p));
            }
            loops.close();
        }
        scratch.extend(els[done..].iter().copied());
        core::mem::swap(side, scratch);
        self.clear();
    }
}

/// The joint of `offset` at `p`, from joint `from` on, counted from its
/// start. Where none is within `tolerance`, the element passing nearest is
/// cut there.
fn joint_at(offset: &mut BezPath, from: usize, p: Point, tolerance: f64) -> usize {
    let els = offset.elements();
    let point = |i: usize| els[i].end_point().unwrap_or(Point::ORIGIN);
    let off = |i: usize| (point(i) - p).hypot2();
    let near = (from..els.len()).min_by(|&i, &j| off(i).total_cmp(&off(j)));
    let Some(near) = near else {
        return from;
    };
    if off(near) <= tolerance * tolerance {
        return near;
    }
    let nearest = (from + 1..els.len())
        .filter_map(|i| {
            let seg = seg_from(point(i - 1), els[i])?;
            let at = seg.nearest(p, 1e-3 * tolerance);
            Some((i, seg, at.t, at.distance_sq))
        })
        .min_by(|a, b| a.3.total_cmp(&b.3));
    let Some((i, seg, t, _)) = nearest else {
        return near;
    };
    if t <= 0.0 || t >= 1.0 {
        return if t <= 0.0 { i - 1 } else { i };
    }
    let rest: Vec<PathEl> = offset.elements()[i + 1..].to_vec();
    offset.truncate(i);
    offset.put(seg_el(&seg.subsegment(0.0..t)));
    offset.put(seg_el(&seg.subsegment(t..1.0)));
    offset.extend(rest);
    i
}

/// A curve's velocity, and the distance its offset is taken at.
struct Speed {
    v: [Vec2; 3],
    d: f64,
}

impl Speed {
    /// A third of the curve's velocity at `t`.
    #[inline]
    fn at(&self, t: f64) -> Vec2 {
        let s = 1.0 - t;
        s * s * self.v[0] + 2.0 * s * t * self.v[1] + t * t * self.v[2]
    }

    /// The cube of the curve's speed at `t`, and that times its curvature
    /// towards the offset, times the width.
    ///
    /// Where the curve rests at an end, both are nothing there, and right
    /// beside it the curve may turn as tightly as can be. So the ends are
    /// read from a hair inside.
    #[inline]
    fn bend(&self, t: f64) -> (f64, f64) {
        let t = t.clamp(1e-6, 1.0 - 1e-6);
        let [v0, v1, v2] = self.v;
        let s = 1.0 - t;
        let turn = s * s * v0.cross(v1) + s * t * v0.cross(v2) + t * t * v1.cross(v2);
        let v2 = self.at(t).hypot2();
        (v2 * math::sqrt(v2), 2.0 / 3.0 * turn * self.d)
    }

    /// The radius of curvature at `t` where the curve turns towards the
    /// offset, as far as the band is wide.
    #[inline]
    fn radius(&self, t: f64) -> f64 {
        let (cube, bend) = self.bend(t);
        let width = math::abs(self.d);
        if bend > cube {
            cube / bend * width
        } else {
            width
        }
    }

    /// How fast the offset goes forwards at `t`, and how fast the curve
    /// goes, both times the square of the latter, which leaves them smooth.
    #[inline]
    fn forwards(&self, t: f64) -> (f64, f64) {
        let (cube, bend) = self.bend(t);
        (cube - bend, cube)
    }

    fn runs_backwards(&self, t: f64) -> bool {
        self.forwards(t).0 < 0.0
    }

    /// Where the offset turns back, between `a` and `b` at which it runs
    /// opposite ways: by the secant, with the value at an end that stays put
    /// halved each time so that it does not stay for long, and by halves
    /// every fourth step, since a curve that starts from rest is too far from
    /// straight for the secant alone.
    fn turns_back(&self, mut a: f64, mut b: f64) -> f64 {
        let (mut fa, mut fb) = (self.forwards(a).0, self.forwards(b).0);
        let mut t = a;
        let mut stays = None;
        for i in 1..=40 {
            t = if i % 4 != 0 {
                (a * fb - b * fa) / (fb - fa)
            } else {
                0.5 * (a + b)
            };
            let (f, cube) = self.forwards(t);
            // Here the offset hardly moves, and any place will do.
            if math::abs(f) <= 1e-5 * cube {
                break;
            }
            if (f < 0.0) == (fa < 0.0) {
                (a, fa) = (t, f);
                if stays == Some(true) {
                    fb *= 0.5;
                }
                stays = Some(true);
            } else {
                (b, fb) = (t, f);
                if stays == Some(false) {
                    fa *= 0.5;
                }
                stays = Some(false);
            }
        }
        t
    }

    /// Which way the offset runs all along the curve, in order.
    ///
    /// Next to a cusp the curve turns half a turn all but on the spot, and
    /// it can do so away from the band with both ways into the tip turning
    /// towards it. The offset then runs forwards round the tip, over a
    /// stretch of the curve too short to come upon, so it is looked for
    /// from there.
    fn runs(&self, out: &mut Vec<Run>) {
        let [v0, v1, v2] = self.v;
        if judge(&self.v, 2.0 / 3.0 * self.d) == Runs::Backwards {
            return out.push((0.0, 1.0, true));
        }
        let Some(t) = self.tip() else {
            self.find(self.v, (0.0, 1.0), 0, None, out);
            return;
        };
        let (a, b) = (v0.lerp(v1, t), v1.lerp(v2, t));
        let m = a.lerp(b, t);
        let end = self.find([v0, a, m], (0.0, t), 0, None, out);
        self.find([m, b, v2], (t, 1.0), 0, Some(end), out);
    }

    /// Where the curve slows down between its ends to under a hundredth of
    /// its greatest speed, if it does.
    fn tip(&self) -> Option<f64> {
        let [v0, v1, v2] = self.v;
        let fastest2 = v0.hypot2().max(v1.hypot2()).max(v2.hypot2());
        // The velocity stays among the three. Where nothing lies among them
        // either, by a hundredth, because one side of the triangle they
        // make is between, it does not come near to nothing.
        let (a, b, c) = (v0.cross(v1), v1.cross(v2), v2.cross(v0));
        let round = a + b + c;
        let clear = |cross: f64, side: Vec2| {
            cross * round < 0.0 && cross * cross > 1e-4 * fastest2 * side.hypot2()
        };
        if clear(a, v1 - v0) || clear(b, v2 - v1) || clear(c, v0 - v2) {
            return None;
        }
        let velocity = QuadBez::new(v0.to_point(), v1.to_point(), v2.to_point());
        let slowest = velocity.nearest(Point::ORIGIN, 1e-9);
        (slowest.t > 0.0 && slowest.t < 1.0 && slowest.distance_sq < 1e-4 * fastest2)
            .then_some(slowest.t)
    }

    /// The center of curvature at `t`, where the offset runs backwards.
    fn center(&self, c: &CubicBez, t: f64) -> Center {
        let on = c.eval(t);
        // An end may have no speed, and has a direction all the same.
        let v = if t == 0.0 {
            tangents(&PathSeg::Cubic(*c)).0
        } else if t == 1.0 {
            tangents(&PathSeg::Cubic(*c)).1
        } else {
            self.at(t)
        };
        let speed = math::sqrt(v.hypot2());
        if speed == 0.0 {
            return Center { at: on, edge: on };
        }
        let n = v.turn_90() * (self.d.signum() / speed);
        let width = math::abs(self.d);
        Center {
            at: on + self.radius(t) * n,
            edge: on + width * n,
        }
    }

    /// Where between `t0` and `t1`, over which the velocity is `v`, the
    /// offset runs which way, in order. `start` is whether it runs backwards
    /// at `t0`, if that is known, and what is returned whether it does at
    /// `t1`.
    fn find(
        &self,
        v: [Vec2; 3],
        (t0, t1): (f64, f64),
        depth: u32,
        start: Option<bool>,
        out: &mut Vec<Run>,
    ) -> bool {
        let mut put = |t1: f64, backwards: bool| match out.last_mut() {
            Some(last) if last.2 == backwards => last.1 = t1,
            last => {
                let t0 = last.map_or(0.0, |last| last.1);
                out.push((t0, t1, backwards));
            }
        };
        // Looked at in quarters. Over one the offset turns back once at
        // most, if its ends run opposite ways.
        if depth >= 2 {
            let start = start.unwrap_or_else(|| self.runs_backwards(t0));
            let end = self.runs_backwards(t1);
            if start != end {
                put(self.turns_back(t0, t1), start);
                put(t1, end);
                return end;
            }
            match judge(&v, 2.0 / 3.0 * self.d / (t1 - t0)) {
                Runs::Unclear if depth < 10 => {}
                _ => {
                    put(t1, start);
                    return end;
                }
            }
        }
        let mid = 0.5 * (t0 + t1);
        let (a, b) = (v[0].lerp(v[1], 0.5), v[1].lerp(v[2], 0.5));
        let m = a.lerp(b, 0.5);
        let middle = self.find([v[0], a, m], (t0, mid), depth + 1, start, out);
        self.find([m, b, v[2]], (mid, t1), depth + 1, Some(middle), out)
    }

    /// Add the centers of curvature that the band's edge has to go by
    /// between two places on the curve, where the offset runs backwards.
    /// Returns how far past them the band reaches.
    ///
    /// The curve turns by no more than half a turn between them. The edge
    /// goes straight from one center to the next, as long as the radius
    /// changes one way. The centers there lie on an arc beside the line.
    /// What is between the two is painted though no normal reaches it, and
    /// is no further from the curve than the band is wide, since each
    /// circle of curvature lies within the ones before. It is kept to a
    /// twentieth of the width all the same. Across a least or greatest
    /// radius the centers turn back, and the line would leave out what they
    /// go round, so the edge goes by there.
    fn cut(
        &self,
        c: &CubicBez,
        tolerance: f64,
        (t0, start): (f64, Center),
        (t1, end): (f64, Center),
        depth: u32,
        out: &mut Vec<Center>,
    ) -> f64 {
        const N: usize = 4;
        let width = math::abs(self.d);
        let step = (t1 - t0) / N as f64;
        let at = |i: usize| t0 + step * i as f64;
        let mut r = [0.0; N + 1];
        for (i, r) in r.iter_mut().enumerate() {
            *r = self.radius(at(i));
        }
        let past = width - r.iter().fold(width, |a: f64, &b| a.min(b));
        if past <= tolerance || depth == 6 {
            return past;
        }
        // The radius's turn, if it has one here.
        let ends = (r[0].min(r[N]) - tolerance, r[0].max(r[N]) + tolerance);
        let extreme = (1..N).find(|&i| {
            (r[i] < ends.0 && r[i] <= r[i - 1] && r[i] <= r[i + 1])
                || (r[i] > ends.1 && r[i] >= r[i - 1] && r[i] >= r[i + 1])
        });
        let mid = if let Some(i) = extreme {
            // The vertex of the parabola through it and its neighbours.
            let (a, b) = (r[i] - r[i - 1], r[i] - r[i + 1]);
            let off = if a + b == 0.0 {
                0.0
            } else {
                0.5 * (a - b) / (a + b)
            };
            Some(at(i) + off.clamp(-0.5, 0.5) * step)
        } else {
            let line = end.at - start.at;
            let p = self.center(c, at(N / 2)).at - start.at;
            let len2 = line.hypot2();
            let along = if len2 > 0.0 { p.dot(line) / len2 } else { 0.0 };
            let bulge2 = (p - along.clamp(0.0, 1.0) * line).hypot2();
            let close = tolerance.max(0.05 * width);
            (bulge2 > close * close).then_some(at(N / 2))
        };
        let Some(t) = mid else {
            return past;
        };
        let mid = (t, self.center(c, t));
        self.cut(c, tolerance, (t0, start), mid, depth + 1, out);
        out.push(mid.1);
        self.cut(c, tolerance, mid, (t1, end), depth + 1, out);
        past
    }

    /// Where half of the turn from `t0` to `t1` is behind, if the curve
    /// turns by more than half a turn there, towards the band's side. It
    /// turns by less than a whole one, as any cubic does that turns one way.
    fn half_turn(&self, t0: f64, t1: f64) -> Option<f64> {
        let (v0, v1) = (self.at(t0), self.at(t1));
        if v0.cross(v1) * self.d >= 0.0 {
            return None;
        }
        let turned = turn(v0, v1, self.d);
        if turned <= PI {
            return None;
        }
        let (mut a, mut b) = (t0, t1);
        for _ in 0..20 {
            let mid = 0.5 * (a + b);
            if turn(v0, self.at(mid), self.d) < 0.5 * turned {
                a = mid;
            } else {
                b = mid;
            }
        }
        Some(b)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn random() -> impl FnMut() -> f64 {
        let mut state = 0x853c_49e6_748f_ea9b_u64;
        move || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 11) as f64 / (1u64 << 53) as f64
        }
    }

    /// Which way an offset runs is found where close sampling finds it, for
    /// curves of all kinds: some start or end at rest, and some come near
    /// to a cusp.
    #[test]
    fn runs_agree_with_sampling() {
        let mut random = random();
        let (mut both, mut tips) = (0, 0);
        for k in 0..4000 {
            let mut p = || Point::new(200.0 * random(), 200.0 * random());
            let (p0, p1, p2, p3) = (p(), p(), p(), p());
            // A handle on its end is a hair off it by the time a curve gets
            // here; see `expand::eased`.
            let mut c = match k % 4 {
                0 => CubicBez::new(p0, p0 + 1e-9 * (p2 - p0), p2, p3),
                1 => CubicBez::new(p0, p1, p3 + 1e-9 * (p1 - p3), p3),
                _ => CubicBez::new(p0, p1, p2, p3),
            };
            if k % 8 == 7 {
                // Handles that cross, scaled to stop just short of a cusp.
                let near = 1.0 - 0.1 * random().powi(4);
                c = CubicBez::new(
                    p0,
                    p0 + Vec2::new(150.0, -150.0) * near,
                    p0 + Vec2::new(200.0 - 250.0 * near, -150.0 * near),
                    p0 + Vec2::new(200.0, 0.0),
                );
            }
            let d = (3.0 + 150.0 * random()) * if k % 3 == 0 { -1.0 } else { 1.0 };
            let speed = Speed { v: legs(&c), d };
            let mut runs = Vec::new();
            speed.runs(&mut runs);
            assert_eq!(runs.last().map(|run| run.1), Some(1.0), "{c:?}");
            assert!(
                runs.windows(2)
                    .all(|w| w[0].1 == w[1].0 && w[0].2 != w[1].2)
            );
            both += usize::from(runs.len() > 1);
            tips += usize::from(speed.tip().is_some());
            for i in 0..=1000 {
                let t = f64::from(i) / 1000.0;
                // Too near to a turn to say.
                let (f, cube) = speed.forwards(t);
                if f.abs() <= 1e-2 * cube {
                    continue;
                }
                let run = runs.iter().find(|run| t <= run.1).unwrap();
                assert_eq!(run.2, f < 0.0, "{c:?} by {d} at {t}: {runs:?}");
            }
        }
        assert!(both > 1000, "only {both} that turn back");
        assert!(tips > 100, "only {tips} near a cusp");
    }

    /// The elements noted are the ones that run backwards, and the edge
    /// that is left goes by the center where the curve is an arc.
    #[test]
    fn an_arc_folds_about_its_center() {
        // Half a circle of radius 60, clockwise, and its offset by 100.
        let circle = kurbo::Circle::new((0.0, 0.0), 60.0);
        let quarters = kurbo::Shape::to_path(&circle, 0.1);
        assert_eq!(quarters.segments().count(), 4);
        let mut folds = Folds::default();
        let mut edge = BezPath::new();
        for seg in quarters.segments().take(2) {
            let c = seg.to_cubic();
            let mut offset = BezPath::new();
            kurbo::offset::offset_cubic(c, 100.0, 1e-3, &mut offset);
            if edge.elements().is_empty() {
                edge.extend(offset.iter().take(1));
            }
            let first = edge.elements().len();
            folds.find(&c, 100.0, 1e-3, &mut offset, first);
            edge.extend(offset.iter().skip(1));
        }
        assert!(!folds.is_empty());
        let (mut scratch, mut loops) = (BezPath::new(), BezPath::new());
        folds.unfold(&mut edge, 100.0, 1e-3, [true; 2], &mut scratch, &mut loops);
        for el in edge.elements() {
            let p = el.end_point().unwrap();
            assert!(p.to_vec2().hypot() < 2.0, "{p:?} is not the center");
        }
        // Past the center the normals go on for 40, over the other half.
        let area = kurbo::Shape::area(&loops);
        assert!((area - 0.5 * PI * 1600.0).abs() < 10.0, "{area} past it");
        assert!(folds.is_empty());
    }
}
