// Copyright 2026 the kurbo-se Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! The outline of the fill, where the contours of a path are not it.
//!
//! The region construction and the dash mask read a contour as the edge
//! between fill and void. Most contours are: outer boundaries, holes, the
//! lobes of a figure-eight. But under the nonzero rule a contour can run
//! through the fill, with fill on both its sides:
//!
//! - one nested in another of the same direction, where the winding goes
//!   from 1 to 2;
//! - the stretch of a contour that lies inside another one it crosses, as
//!   the parts of a glyph drawn from overlapping shapes;
//! - the inner edges of a contour that crosses itself, as the pentagon in
//!   the middle of a pentagram.
//!
//! And two contours can share an edge, and count it twice.
//!
//! [`read`] finds such paths and gives the outline of their fill as loops
//! that are each an edge of it, once. The contours are cut where they meet,
//! each stretch between two cuts is kept if it has the fill on one side
//! only, and what is kept is joined end to end. The pieces are the path's
//! own segments, cut and not refitted.
//!
//! An edge inside the fill is still part of the path, and a point of the
//! fill near it is within reach of the path. So [`read`] also says which
//! contours have such a stretch. A stroke outside needs nothing of them:
//! the way from such an edge to a point outside the fill leads across the
//! outline, which is nearer. The one kind of edge a stroke outside needs
//! besides the outline has void on both sides: two contours running over
//! each other in opposite directions, that cancel.

use alloc::vec::Vec;
use core::cell::OnceCell;

use kurbo::{BezPath, ParamCurve, ParamCurveNearest, PathEl, PathSeg, Point, Rect, Shape, Vec2};

use crate::broad::{for_each_overlapping_pair, overlaps};
use crate::clip::control_box;
use crate::expand::Draw;
use crate::orient::Fill;
use crate::split::{self, T_EPS};

/// Two points are one where they lie this close, as a fraction of the
/// path's extent. Contours that share an edge give its ends exactly or to
/// within rounding.
const SAME: f64 = 1e-9;

/// How far beside an edge the fill is looked at, as a fraction of the
/// path's extent: past every edge that counts as the same one, and short of
/// any other. Edges that cross at a small angle stay close for long.
const BESIDE: f64 = 8.0 * SAME;

/// How far the ends of two pieces cut at one crossing can lie apart, as a
/// fraction of the path's extent. They hardly do, except where the crossing
/// is at so small an angle that it is not clear where it is.
const GAP: f64 = 1e-6;

/// One closed contour, as the path has it: the direction it runs in counts.
pub(crate) struct Contour<'a> {
    pub els: &'a [PathEl],
    /// The subpath it is of. The lobes of one subpath meet where the
    /// subpath crosses itself, and do not cross there.
    pub source: usize,
    /// Whether the fill was found on both sides of it somewhere.
    pub within: bool,
    /// Whether it is a lobe that may still cross its fellows, or itself.
    pub tangled: bool,
}

/// What [`read`] finds.
pub(crate) struct Outline {
    /// The outline of the fill, with the fill on the right of every loop.
    /// `None` where it did not come together.
    pub loops: Option<Vec<BezPath>>,
    /// Per contour, whether some of it has fill on both sides.
    pub within: Vec<bool>,
    /// Per contour, whether some of it has void on both sides.
    pub apart: Vec<bool>,
    /// Per contour, whether the fill is on its right in one place and on its
    /// left in another.
    pub turns: Vec<bool>,
}

/// Read `contours` against each other. `None` where each is an edge of the
/// fill all the way round, or shares an edge with a neighbour that lies on
/// its other side: the contours themselves are the outline then. That is
/// nearly every path, and is told from the boxes of its contours mostly.
/// With `strict` a shared edge is no exception.
pub(crate) fn read(contours: &[Contour<'_>], strict: bool) -> Option<Outline> {
    let boxes: Vec<Rect> = contours.iter().map(|c| bounds(c.els)).collect();
    let extent = boxes
        .iter()
        .copied()
        .reduce(|a, b| a.union(b))?
        .size()
        .max_side();
    let same = SAME * extent;
    if same.is_nan() || same <= 0.0 {
        return None;
    }
    if !contours.iter().any(|c| c.within || c.tangled) && !any_meet(contours, &boxes, strict, same)
    {
        return None;
    }
    let arrangement = Arrangement::new(contours, same);
    let stretches = arrangement.stretches(contours, BESIDE * extent);

    let mut within = alloc::vec![false; contours.len()];
    let mut apart = alloc::vec![false; contours.len()];
    let (mut on_left, mut on_right) = (apart.clone(), apart.clone());
    let mut sound = true;
    for s in &stretches {
        let (left, right) = (s.left != 0, s.right != 0);
        within[s.contour] |= left && right;
        apart[s.contour] |= !left && !right;
        on_left[s.contour] |= left && !right;
        on_right[s.contour] |= right && !left;
        // An edge of the fill, counted once; or one that two neighbours
        // share from either side, where the winding does not change.
        sound &= (left != right && (s.left - s.right).abs() == 1)
            || (!strict && left && s.left == s.right);
    }
    // Where two contours of opposite directions cross, each is an edge all
    // the way round, and has the fill now on one side and now on the other.
    let turns: Vec<bool> = on_left
        .iter()
        .zip(&on_right)
        .map(|(l, r)| *l && *r)
        .collect();
    if sound && !turns.contains(&true) {
        return None;
    }
    Some(Outline {
        loops: arrangement.outline(contours, &stretches, GAP * extent, same),
        within,
        apart,
        turns,
    })
}

/// The box of the control points of `els`.
fn bounds(els: &[PathEl]) -> Rect {
    kurbo::segments(els.iter().copied())
        .map(|seg| control_box(&seg))
        .reduce(|a, b| a.union(b))
        .unwrap_or(Rect::ZERO)
}

/// Whether contours of two different subpaths cross or touch anywhere.
///
/// Only the segments of one that reach into the box of the other are
/// looked at. A ring round a hole has none.
///
/// Two that lie side by side, box against box, have no point inside both, so
/// neither runs through the other's disk. Going round the same way they can
/// share an edge at most, each from its own side, which `read` lets pass
/// unless it is `strict`. A sheet of tiles is told from its boxes that way.
fn any_meet(contours: &[Contour<'_>], boxes: &[Rect], strict: bool, same: f64) -> bool {
    if contours.len() < 2 {
        return false;
    }
    let side_by_side = |a: Rect, b: Rect| {
        let thin = |a0: f64, a1: f64, b0: f64, b1: f64| {
            a1.min(b1) - a0.max(b0) <= same && a1 - a0 > 2.0 * same && b1 - b0 > 2.0 * same
        };
        thin(a.x0, a.x1, b.x0, b.x1) || thin(a.y0, a.y1, b.y0, b.y1)
    };
    let clockwise: Vec<OnceCell<bool>> = contours.iter().map(|_| OnceCell::new()).collect();
    let is_clockwise = |i: usize| *clockwise[i].get_or_init(|| contours[i].els.area() >= 0.0);
    let reaching = |c: &Contour<'_>, into: Rect| -> Vec<(PathSeg, Rect)> {
        kurbo::segments(c.els.iter().copied())
            .map(|seg| (seg, control_box(&seg)))
            .filter(|&(_, b)| overlaps(b, into, same))
            .collect()
    };
    let mut meet = false;
    for_each_overlapping_pair(
        contours.len(),
        |i| boxes[i],
        same,
        |i, j| {
            if meet || contours[i].source == contours[j].source {
                return;
            }
            if !strict && side_by_side(boxes[i], boxes[j]) && is_clockwise(i) == is_clockwise(j) {
                return;
            }
            // The one that lies inside the other reaches into it with all
            // it has, so the other is asked first.
            let (i, j) = if boxes[i].area() >= boxes[j].area() {
                (i, j)
            } else {
                (j, i)
            };
            let a = reaching(&contours[i], boxes[j]);
            if a.is_empty() {
                return;
            }
            let b = reaching(&contours[j], boxes[i]);
            meet = a.iter().any(|(sa, ba)| {
                b.iter().any(|(sb, bb)| {
                    overlaps(*ba, *bb, same)
                        && !split::are_apart(sa, sb, same)
                        && (!touches(sa, sb, *ba, *bb, same).is_empty()
                            || !split::segment_pair_params(sa, sb, false, false, same).is_empty())
                })
            });
        },
    );
    meet
}

/// Where an end of either segment lies on the other: the parameters on both.
fn touches(a: &PathSeg, b: &PathSeg, a_box: Rect, b_box: Rect, same: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    let on = |p: Point, seg: &PathSeg, bbox: Rect| -> Option<f64> {
        if !bbox.inflate(same, same).contains(p) {
            return None;
        }
        // An end first: a segment that starts there is asked most.
        for t in [0.0, 1.0] {
            if (seg.eval(t) - p).hypot2() <= same * same {
                return Some(t);
            }
        }
        let near = seg.nearest(p, 0.01 * same);
        (near.distance_sq <= same * same).then_some(near.t)
    };
    for t in [0.0, 1.0] {
        if let Some(tb) = on(a.eval(t), b, b_box) {
            out.push((t, tb));
        }
        if let Some(ta) = on(b.eval(t), a, a_box) {
            out.push((ta, t));
        }
    }
    out
}

/// Whether `a` and `b` run over each other between the first and the last
/// of the places where they touch.
fn coincide(a: &PathSeg, b: &PathSeg, touches: &[(f64, f64)], same: f64) -> bool {
    let first = touches.iter().map(|t| t.0).fold(f64::INFINITY, f64::min);
    let last = touches
        .iter()
        .map(|t| t.0)
        .fold(f64::NEG_INFINITY, f64::max);
    last - first > T_EPS
        && [0.25, 0.5, 0.75].iter().all(|k| {
            let p = a.eval(first + k * (last - first));
            b.nearest(p, 0.01 * same).distance_sq <= 16.0 * same * same
        })
}

/// The segments of all contours, and where they are cut.
struct Arrangement {
    segs: Vec<PathSeg>,
    /// Per contour, where its segments start; one more at the end.
    starts: Vec<usize>,
    cuts: Vec<Vec<f64>>,
    /// Per segment, whether something else passes through its end.
    stops: Vec<bool>,
}

/// A run of pieces of one contour with nothing crossing it on the way: the
/// same to either side of it all along.
struct Stretch {
    contour: usize,
    pieces: Vec<PathSeg>,
    /// Whether it is the contour all the way round.
    whole: bool,
    /// The winding of the path to either side.
    left: i32,
    right: i32,
}

impl Arrangement {
    /// Cut `contours` where they meet. Crossings are found as closely as
    /// points are told apart: two outlines of one circle drawn from
    /// different points cross time and again at next to no angle.
    fn new(contours: &[Contour<'_>], same: f64) -> Self {
        let mut segs = Vec::new();
        let mut starts = Vec::with_capacity(contours.len() + 1);
        let mut of = Vec::new();
        for (ix, c) in contours.iter().enumerate() {
            starts.push(segs.len());
            segs.extend(
                kurbo::segments(c.els.iter().copied())
                    .filter(|seg| !crate::math::is_degenerate(seg)),
            );
            of.resize(segs.len(), ix);
        }
        starts.push(segs.len());
        let boxes: Vec<Rect> = segs.iter().map(control_box).collect();
        let mut cuts: Vec<Vec<f64>> = segs
            .iter()
            .map(|seg| split::segment_self_intersection_params(seg, same))
            .collect();
        let mut stops = alloc::vec![false; segs.len()];
        // The segment before `i` on its contour.
        let before = |i: usize| {
            let c = of[i];
            if i == starts[c] {
                starts[c + 1] - 1
            } else {
                i - 1
            }
        };
        for_each_overlapping_pair(
            segs.len(),
            |i| boxes[i],
            same,
            |i, j| {
                let (a, b) = (&segs[i], &segs[j]);
                if split::are_apart(a, b, same) {
                    return;
                }
                let fellow = of[i] == of[j];
                let next = fellow && j == i + 1;
                let wrap = fellow && i == starts[of[i]] && j + 1 == starts[of[i] + 1];
                let mut hits = touches(a, b, boxes[i], boxes[j], same);
                // Two lines that touch at an end of one have nothing more to
                // find, whether they run on together or not.
                let lines = matches!((a, b), (PathSeg::Line(_), PathSeg::Line(_)));
                if !(lines && !hits.is_empty()) && !coincide(a, b, &hits, same) {
                    hits.extend(split::segment_pair_params(a, b, next, wrap, same));
                }
                for (ta, tb) in hits {
                    // Neighbours meet at the joint between them.
                    let joint = (next && ta > 1.0 - T_EPS && tb < T_EPS)
                        || (wrap && ta < T_EPS && tb > 1.0 - T_EPS);
                    if joint {
                        continue;
                    }
                    for (seg, t) in [(i, ta), (j, tb)] {
                        if t <= T_EPS {
                            stops[before(seg)] = true;
                        } else if t >= 1.0 - T_EPS {
                            stops[seg] = true;
                        } else {
                            cuts[seg].push(t);
                        }
                    }
                }
            },
        );
        for ts in &mut cuts {
            split::clean_cuts(ts);
        }
        Arrangement {
            segs,
            starts,
            cuts,
            stops,
        }
    }

    /// The contours as stretches, each with the winding beside it.
    fn stretches(&self, contours: &[Contour<'_>], beside: f64) -> Vec<Stretch> {
        let mut path = BezPath::new();
        for c in contours {
            path.extend(c.els.iter().copied());
        }
        let fill = Fill::new(&path);
        let mut out: Vec<Stretch> = Vec::new();
        let mut subs = Vec::new();
        for contour in 0..contours.len() {
            let ids = self.starts[contour]..self.starts[contour + 1];
            let mut runs: Vec<Vec<PathSeg>> = Vec::new();
            let mut run = Vec::new();
            for i in ids.clone() {
                subs.clear();
                split::subdivide_into(&self.segs[i], &self.cuts[i], &mut subs);
                let n = subs.len();
                for (k, piece) in subs.drain(..).enumerate() {
                    run.push(piece);
                    if k + 1 < n || self.stops[i] {
                        runs.push(core::mem::take(&mut run));
                    }
                }
            }
            // Nothing may cross at the start of the contour. What runs into
            // it then goes on in the first run.
            let whole = runs.is_empty();
            if !run.is_empty() {
                if let Some(first) = runs.first_mut() {
                    run.append(first);
                    *first = run;
                } else {
                    runs.push(run);
                }
            }
            out.extend(runs.into_iter().map(|pieces| {
                let (left, right) = beside_run(&pieces, &fill, beside);
                Stretch {
                    contour,
                    pieces,
                    whole,
                    left,
                    right,
                }
            }));
        }
        out
    }

    /// The stretches that are edges of the fill, joined into loops with the
    /// fill on their right. `None` where an end is left over.
    fn outline(
        &self,
        contours: &[Contour<'_>],
        stretches: &[Stretch],
        gap: f64,
        same: f64,
    ) -> Option<Vec<BezPath>> {
        let mut loops = Vec::new();
        let mut chains: Vec<Chain> = Vec::new();
        // Of the edges counted more than once, those taken already.
        let mut taken: Vec<PathSeg> = Vec::new();
        for s in stretches {
            if (s.left == 0) == (s.right == 0) {
                continue;
            }
            let forward = s.right != 0;
            let shared = (s.left - s.right).abs() > 1;
            if s.whole && !shared {
                let els = BezPath::from_vec(contours[s.contour].els.to_vec());
                loops.push(if forward { els } else { els.reverse_subpaths() });
                continue;
            }
            let mut chain: Option<Chain> = None;
            let n = s.pieces.len();
            for k in 0..n {
                let piece = if forward {
                    s.pieces[k]
                } else {
                    s.pieces[n - 1 - k].reverse()
                };
                if shared {
                    if taken.iter().any(|t| is_same(t, &piece, 4.0 * same)) {
                        chains.extend(chain.take());
                        continue;
                    }
                    taken.push(piece);
                }
                match &mut chain {
                    Some(chain) => chain.push(piece),
                    None => chain = Some(Chain::new(piece)),
                }
            }
            chains.extend(chain);
        }
        join(chains, gap, same, &mut loops)?;
        // Slivers between contours that nearly coincide paint nothing.
        loops.retain(|l| l.elements().area().abs() > gap * gap);
        Some(loops)
    }
}

/// Whether two pieces with the fill on the same side are the same edge.
fn is_same(a: &PathSeg, b: &PathSeg, same: f64) -> bool {
    let near = |p: Point, q: Point| (p - q).hypot2() <= same * same;
    near(a.start(), b.start())
        && near(a.end(), b.end())
        && b.nearest(a.eval(0.5), 0.01 * same).distance_sq <= same * same
}

/// The winding to the left and to the right of a run, looked at from the
/// middle of its longest piece. On a curve a second look settles it when it
/// agrees, and a third when it does not: a crossing at next to no angle can
/// be missed there.
fn beside_run(pieces: &[PathSeg], fill: &Fill<'_>, beside: f64) -> (i32, i32) {
    let chord = |seg: &PathSeg| {
        let b = control_box(seg);
        b.width().max(b.height())
    };
    let longest = pieces
        .iter()
        .max_by(|a, b| chord(a).total_cmp(&chord(b)))
        .expect("a run has a piece");
    let delta = beside.min(0.01 * chord(longest));
    let look = |t: f64| {
        let tan = split::deriv(longest, t);
        let tan = if tan.hypot2() > 0.0 {
            tan
        } else {
            longest.end() - longest.start()
        };
        let right = tan.turn_90() * (delta / tan.hypot());
        let p = longest.eval(t);
        (
            fill.winding_beside(p - right, tan),
            fill.winding_beside(p + right, tan),
        )
    };
    let first = look(0.5);
    if matches!(longest, PathSeg::Line(_)) {
        return first;
    }
    let second = look(0.37);
    if first == second {
        return first;
    }
    let third = look(0.71);
    if third == second { second } else { first }
}

/// Pieces of the outline joined end to end.
struct Chain {
    path: BezPath,
    start: Point,
    end: Point,
    /// The directions it sets out in and arrives in.
    out: Vec2,
    into: Vec2,
}

impl Chain {
    fn new(piece: PathSeg) -> Self {
        let (out, into) = crate::expand::tangents(&piece);
        let mut path = BezPath::new();
        split::append_seg(&mut path, piece);
        Chain {
            path,
            start: piece.start(),
            end: piece.end(),
            out,
            into,
        }
    }

    fn push(&mut self, piece: PathSeg) {
        split::append_seg(&mut self.path, piece);
        self.end = piece.end();
        self.into = crate::expand::tangents(&piece).1;
    }
}

/// Join `chains` into closed loops and append them to `loops`. `None` where
/// one ends with nothing to go on to.
///
/// Where several set out from the point one arrives at, two parts of the
/// fill touch there. The loop turns as far to the right as it can, which
/// keeps it round the part it was on: loops then touch and never cross.
fn join(chains: Vec<Chain>, gap: f64, same: f64, loops: &mut Vec<BezPath>) -> Option<()> {
    let mut order: Vec<usize> = (0..chains.len()).collect();
    order.sort_by(|&a, &b| chains[a].start.x.total_cmp(&chains[b].start.x));
    let xs: Vec<f64> = order.iter().map(|&i| chains[i].start.x).collect();
    let mut used = alloc::vec![false; chains.len()];
    for first in 0..chains.len() {
        if used[first] {
            continue;
        }
        let mut path = BezPath::new();
        path.start_at(chains[first].start);
        let mut cur = first;
        loop {
            used[cur] = true;
            path.extend(chains[cur].path.iter().skip(1));
            let (end, back) = (chains[cur].end, -chains[cur].into);
            let from = xs.partition_point(|&x| x < end.x - gap);
            let to = xs.partition_point(|&x| x <= end.x + gap);
            let open = order[from..to]
                .iter()
                .copied()
                .filter(|&k| !used[k] || k == first)
                .map(|k| (k, (chains[k].start - end).hypot()))
                .filter(|&(_, d)| d <= gap);
            let nearest = open.clone().map(|(_, d)| d).fold(f64::INFINITY, f64::min);
            // From the way it came, round through the fill on its right.
            let turn = |k: usize| {
                let out = chains[k].out;
                let angle = crate::math::atan2(out.cross(back), out.dot(back));
                if angle > 1e-9 {
                    angle
                } else {
                    angle + core::f64::consts::TAU
                }
            };
            let next = open
                .filter(|&(_, d)| d <= nearest + 16.0 * same)
                .map(|(k, _)| k)
                .min_by(|&a, &b| turn(a).total_cmp(&turn(b)))?;
            // The two were cut at the same place, to within rounding. A line
            // that long between them would be a segment to all that follows,
            // with a direction and a join.
            split::end_at(&mut path, chains[next].start);
            if next == first {
                break;
            }
            cur = next;
        }
        path.close();
        loops.push(path);
    }
    Some(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec;
    use kurbo::{Affine, Circle};

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> BezPath {
        Rect::new(x0, y0, x1, y1).to_path(0.1)
    }

    fn outline_of(paths: &[BezPath], strict: bool) -> Option<Outline> {
        let contours: Vec<Contour<'_>> = paths
            .iter()
            .enumerate()
            .map(|(source, p)| Contour {
                els: p.elements(),
                source,
                within: false,
                tangled: true,
            })
            .collect();
        read(&contours, strict)
    }

    /// The loops have the fill of `paths`, wound once.
    fn check(name: &str, paths: &[BezPath], loops: &[BezPath]) {
        let whole: BezPath = paths.iter().flat_map(|p| p.iter()).collect();
        let bbox = whole.control_box().inflate(3.0, 3.0);
        for i in 0..70 * 70 {
            let at = |k: usize| (k as f64 + 0.43) / 70.0;
            let p = Point::new(
                bbox.x0 + at(i % 70) * bbox.width(),
                bbox.y0 + at(i / 70) * bbox.height(),
            );
            if whole
                .segments()
                .any(|s| s.nearest(p, 1e-9).distance_sq < 1e-6)
            {
                continue;
            }
            let want = i32::from(crate::orient::winding(whole.elements(), p) != 0);
            let got: i32 = loops
                .iter()
                .map(|l| crate::orient::winding(l.elements(), p))
                .sum();
            assert_eq!(got, want, "{name} at {p:?}");
        }
    }

    #[test]
    fn contours_that_are_the_outline_are_left_alone() {
        let hole = rect(20.0, 20.0, 40.0, 40.0).reverse_subpaths();
        let cases = [
            vec![rect(0.0, 0.0, 60.0, 60.0), hole],
            vec![rect(0.0, 0.0, 10.0, 10.0), rect(30.0, 0.0, 40.0, 10.0)],
            // Tiles, edge to edge and shifted, and two corners that touch.
            vec![rect(0.0, 0.0, 50.0, 60.0), rect(50.0, 0.0, 90.0, 60.0)],
            vec![rect(0.0, 0.0, 50.0, 60.0), rect(50.0, 20.0, 90.0, 80.0)],
            vec![rect(0.0, 0.0, 50.0, 50.0), rect(50.0, 50.0, 90.0, 90.0)],
        ];
        for (i, paths) in cases.iter().enumerate() {
            assert!(outline_of(paths, false).is_none(), "case {i}");
        }
        // Tiles are told when asked for.
        let tiles = outline_of(&cases[2], true).expect("they share an edge");
        assert_eq!(tiles.within, [true, true]);
        let loops = tiles.loops.expect("it comes together");
        assert_eq!(loops.len(), 1);
        check("tiles", &cases[2], &loops);
    }

    #[test]
    fn the_outline_has_the_fill_and_winds_once() {
        let frame = || rect(0.0, 0.0, 104.0, 80.0);
        let coin = || Circle::new((52.0, 40.0), 17.0).to_path(1e-3);
        // How many loops, and which contours have fill on both sides, void
        // on both sides, and fill now on the one and now on the other.
        type Flags = &'static [bool];
        type Case = (&'static str, Vec<BezPath>, usize, Flags, Flags, Flags);
        let cases: [Case; 7] = [
            (
                "nested",
                vec![frame(), coin()],
                1,
                &[false, true],
                &[false; 2],
                &[false; 2],
            ),
            (
                "crossing",
                vec![frame(), rect(80.0, 50.0, 140.0, 120.0)],
                1,
                &[true, true],
                &[false; 2],
                &[false; 2],
            ),
            (
                "crossing, one reversed",
                vec![frame(), rect(80.0, 50.0, 140.0, 120.0).reverse_subpaths()],
                2,
                &[false; 2],
                &[false; 2],
                &[true, true],
            ),
            (
                "two edges shared",
                vec![frame(), rect(0.0, 0.0, 50.0, 40.0)],
                1,
                &[false, true],
                &[false; 2],
                &[false; 2],
            ),
            (
                "twice",
                vec![coin(), coin()],
                1,
                &[false; 2],
                &[false; 2],
                &[false; 2],
            ),
            (
                "there and back",
                vec![frame(), frame().reverse_subpaths()],
                0,
                &[false; 2],
                &[true, true],
                &[false; 2],
            ),
            (
                "a notch with an open mouth",
                vec![frame(), rect(0.0, 20.0, 50.0, 60.0).reverse_subpaths()],
                1,
                &[false; 2],
                &[true, true],
                &[false; 2],
            ),
        ];
        for (name, paths, n, within, apart, turns) in &cases {
            let outline = outline_of(paths, false).unwrap_or_else(|| panic!("{name}: left alone"));
            let loops = outline.loops.unwrap_or_else(|| panic!("{name}: torn"));
            assert_eq!(loops.len(), *n, "{name}");
            assert_eq!(outline.within, *within, "{name}: within");
            assert_eq!(outline.apart, *apart, "{name}: apart");
            assert_eq!(outline.turns, *turns, "{name}: turns");
            check(name, paths, &loops);
        }
        // Drawn from another point, the same circle is a ten-thousandth off
        // and crosses the first a dozen times. Which runs outside where is
        // as may be, but there is one outline.
        let turned = Affine::rotate_about(0.7, Point::new(52.0, 40.0)) * coin();
        let paths = [coin(), turned];
        let loops = outline_of(&paths, false).unwrap().loops.unwrap();
        assert_eq!(loops.len(), 1);
        check("turned", &paths, &loops);
    }

    /// Two parts of the fill that touch at a point stay loops of their own,
    /// and no loop closes with a segment as long as a rounding error.
    #[test]
    fn loops_touch_and_do_not_cross() {
        let star = |x: f64, y: f64, r: f64| {
            let mut p = BezPath::new();
            for k in 0..5 {
                let a = core::f64::consts::TAU * f64::from(2 * k) / 5.0;
                let at = Point::new(x + r * a.sin(), y - r * a.cos());
                p.push(if k == 0 {
                    PathEl::MoveTo(at)
                } else {
                    PathEl::LineTo(at)
                });
            }
            p.close_path();
            p
        };
        for paths in [
            vec![star(60.0, 60.0, 55.0)],
            vec![star(60.0, 60.0, 55.0), star(110.0, 70.0, 45.0)],
        ] {
            let loops = outline_of(&paths, false).unwrap().loops.unwrap();
            check("stars", &paths, &loops);
            for l in &loops {
                assert!(split::split_self_intersections(l.elements(), true, 1e-6, false).is_none());
                assert!(l.segments().all(|s| (s.end() - s.start()).hypot() > 1e-6));
            }
        }
    }
}
