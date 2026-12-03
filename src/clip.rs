// Copyright 2026 the kurbo-se Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Masking one-sided dash bands by the filled region.
//!
//! Solid one-sided strokes on closed contours are built set-theoretically
//! by [`crate::region`]. Dashed ones cannot use that construction, because
//! the band is cut into dashes first. Each dash is expanded directly and
//! then masked by the fill here, which is what Figma does and what the
//! crate documents:
//!
//! ```text
//! Inside(w)  = { p ∈ F : dist(p, dashes) ≤ w }
//! Outside(w) = { p ∉ F : dist(p, dashes) ≤ w }
//! ```
//!
//! Without the mask, a band that does not fit the local geometry escapes. A
//! band of width `w` starting at a star's tip sticks far outside the shape,
//! since the wedge there is thinner than `w`, and a band near a
//! self-intersection crosses into the neighbouring lobe's fill.
//!
//! The mask is a Boolean intersection for inside alignment, or a difference
//! for outside. One edge of a one-sided band is the source path exactly —
//! the crate's shared-boundary guarantee, and the classic degenerate case
//! for a Boolean. Those pieces are detected geometrically and treated as
//! boundary: never cut, always kept, and excluded from the spliced fill
//! boundary, so the coincidence never reaches the intersection search.

use alloc::vec::Vec;
use core::cell::Cell;

use kurbo::{
    BezPath, CubicBez, Line, ParamCurve, ParamCurveNearest, PathEl, PathSeg, Point, QuadBez, Rect,
    Shape, Vec2,
};

use crate::broad::overlaps;
use crate::expand::Draw;
use crate::region::SourceIndex;
use crate::split::{self, append_seg};

/// The filled region a dashed band is masked by.
///
/// `AlignedStrokeCtx` keeps one and rebuilds it for each dashed stroke, so
/// the storage is reused from call to call.
#[derive(Default, Debug)]
pub(crate) struct ClipSource {
    /// All the contours, in one path.
    fill: BezPath,
    /// Exact source segments, oriented so the fill winds `+1`. Pieces of
    /// them are spliced into clipped loops, which keeps the shared boundary
    /// exactly on the source path.
    segs: Vec<PathSeg>,
    bboxes: Vec<Rect>,
    index: SourceIndex,
    /// Radius within which a point counts as lying *on* the fill boundary.
    eps: f64,
    /// The tolerance the index was flattened at, or 0 before it is built.
    flat_tol: f64,
}

impl ClipSource {
    #[cfg(test)]
    pub(crate) fn new(contours: &[BezPath], flat_tol: f64) -> Self {
        let mut source = ClipSource::default();
        source.rebuild(contours, flat_tol);
        source
    }

    /// Mask by the fill of `contours`. They must be closed and wound so the
    /// fill is `+1`, as `ctx::normalize_orientation` leaves them.
    ///
    /// Asked for the fill it already holds, at the same tolerance, it keeps
    /// what it has. A stroke redrawn for every frame of a moving dash
    /// offset masks by the same fill each time, and for a ring flattening
    /// and indexing that fill was an eighth of the frame.
    pub(crate) fn rebuild(&mut self, contours: &[BezPath], flat_tol: f64) {
        let flat_tol = flat_tol.max(1e-9);
        let held = self.fill.elements();
        if flat_tol == self.flat_tol
            && contours.iter().map(|c| c.elements().len()).sum::<usize>() == held.len()
            && contours.iter().flat_map(|c| c.elements()).eq(held)
        {
            return;
        }
        self.flat_tol = flat_tol;
        self.fill.truncate(0);
        for c in contours {
            self.fill.extend(c.iter());
        }
        self.segs.clear();
        self.segs.extend(self.fill.segments());
        // Control-point boxes are looser than the true extrema box but
        // strictly conservative, and this is only a candidate filter.
        self.bboxes.clear();
        self.bboxes.extend(self.segs.iter().map(control_box));
        // The index is flattened, so a point exactly on the source curve can
        // read up to one flattening tolerance away from it. Twice that is
        // room enough, and no more is wanted: whatever lies within this
        // radius of the boundary along its length counts as boundary, and
        // is kept or dropped whole by a probe this far to its side. At
        // eight times the tolerance, as this was, the radius came to half
        // a unit for the usual accuracy. A round cap passing that near a
        // sharp tip counted as boundary, and the probe beside it stepped
        // out of the tip, so the cap's start came and went with the
        // offset: 1.8 units² on a tip of 45° stroked 4 wide.
        self.eps = flat_tol * 2.0;
        self.index.rebuild(&self.fill, flat_tol, self.eps);
    }

    fn filled(&self, p: Point) -> bool {
        self.index.winding(p) != 0
    }
}

/// A band piece whose middle tenth is shorter than this, relative to its
/// coordinates, has no direction to judge a side by; see `clip_loop`.
const SIDELESS: f64 = 1e-9;

/// Working storage for the mask. `AlignedStrokeCtx` keeps it, so every
/// dash of every stroke reuses the same buffers.
#[derive(Default, Debug)]
pub(crate) struct ClipWork {
    /// The boxes of one dash's loops, used to spot nested loops.
    boxes: Vec<Rect>,
    /// The loop being masked, closed and wound clockwise, and its segments.
    /// Then, per segment, whether it lies on the fill boundary, and if so,
    /// whether the band beside it is on the kept side. A segment off the
    /// boundary passes that second test.
    oriented: BezPath,
    lsegs: Vec<PathSeg>,
    on_bnd: Vec<bool>,
    on_bnd_ok: Vec<bool>,
    /// The fill's edges near the loop being masked, and working storage
    /// for finding them: see [`Nearby`].
    nearby: Vec<(Point, Point, bool)>,
    ids: Vec<u32>,
    /// What cutting a loop takes: the fill's segments near it, the loop
    /// split at the fill's vertices with the flags of its pieces, the cuts
    /// of each loop piece and of each fill segment, one segment's pieces,
    /// the loop pieces' boxes, the pieces that survive, and the chaining
    /// of those into loops.
    cand: Vec<usize>,
    split_segs: Vec<PathSeg>,
    split_bnd: Vec<bool>,
    split_ok: Vec<bool>,
    lcuts: Vec<Vec<f64>>,
    scuts: Vec<Vec<f64>>,
    subs: Vec<PathSeg>,
    lboxes: Vec<Rect>,
    pieces: Vec<PathSeg>,
    used: Vec<bool>,
    chain: BezPath,
}

/// `n` empty lists at the front of `lists`, which keeps what it holds.
fn emptied(lists: &mut Vec<Vec<f64>>, n: usize) -> &mut [Vec<f64>] {
    if lists.len() < n {
        lists.resize_with(n, Vec::new);
    }
    for list in &mut lists[..n] {
        list.clear();
    }
    &mut lists[..n]
}

/// The most edges a dash is judged against directly. A band among more
/// than these asks the index, which finds the few that matter to each
/// question.
const MOST_NEARBY: usize = 48;

/// The fill's edges that one dash band can meet, and a point among them
/// whose winding is known: all the mask needs to decide whether the band
/// wants clipping at all.
///
/// That decision asks, of some thirty points on the band's outline,
/// whether each lies in the fill and whether the fill's boundary is near.
/// Asked of the index, each question was a search of its own through the
/// whole outline's rows, though only the handful of edges under the band
/// can bear on any of them, and three dashes in four turn out to need no
/// clipping. They were 60% of what an animated one-sided dash cost.
///
/// So the edges whose boxes meet the band's box, grown by more than any
/// question reaches, are fetched once. Distances are measured against
/// them alone, with the index's own arithmetic. The winding at a point is
/// the winding at the known point plus the edges crossed on the straight
/// way there, which stays inside the box, where no other edge is.
///
/// The known point moves along with the questions. They follow the
/// band's outline, so the way from the last point asked about to the next
/// is short, and the boxes of nearly all the edges miss it: on a curve,
/// flattened into many edges, most of the work was crossing tests against
/// edges nowhere near. A point too close to an edge to have a side is
/// answered from where the known point stands, and does not become it.
struct Nearby<'a> {
    edges: &'a [(Point, Point, bool)],
    /// The known point and its winding.
    known: Cell<(Point, i32)>,
    /// Nearer to an edge than this, a point is not counted from.
    hair: f64,
}

impl Nearby<'_> {
    /// The nonzero winding of the fill's outline at `p`.
    fn winding(&self, p: Point) -> i32 {
        let (from, mut w) = self.known.get();
        let (x0, x1) = if from.x <= p.x {
            (from.x, p.x)
        } else {
            (p.x, from.x)
        };
        let (y0, y1) = if from.y <= p.y {
            (from.y, p.y)
        } else {
            (p.y, from.y)
        };
        let (x0, x1, y0, y1) = (
            x0 - self.hair,
            x1 + self.hair,
            y0 - self.hair,
            y1 + self.hair,
        );
        let mut clear = true;
        for &(a, b, _) in self.edges {
            if a.x.max(b.x) < x0 || a.x.min(b.x) > x1 || a.y.max(b.y) < y0 || a.y.min(b.y) > y1 {
                continue;
            }
            w += crossing(from, p, a, b);
            // Whether `p` is within a hair of this edge.
            let ab = b - a;
            let len2 = ab.hypot2();
            let t = if len2 > 0.0 {
                ((p - a).dot(ab) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            clear &= ((p - a) - t * ab).hypot2() > self.hair * self.hair;
        }
        if clear {
            self.known.set((p, w));
        }
        w
    }

    /// Whether an edge of the path lies within `sqrt(r_sq)` of `p`. This
    /// is `SourceIndex::is_clear_of` negated, test for test.
    fn within(&self, p: Point, r_sq: f64) -> bool {
        self.edges.iter().any(|&(a, b, real)| {
            if !real {
                return false;
            }
            let (x0, x1) = if a.x <= b.x { (a.x, b.x) } else { (b.x, a.x) };
            let dx = (x0 - p.x).max(p.x - x1).max(0.0);
            if dx * dx >= r_sq {
                return false;
            }
            let ab = b - a;
            let len2 = ab.hypot2();
            let t = if len2 > 0.0 {
                ((p - a).dot(ab) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            ((p - a) - t * ab).hypot2() < r_sq
        })
    }

    /// Whether any edge's box meets `r`.
    fn any_box_meets(&self, r: Rect) -> bool {
        self.edges.iter().any(|&(a, b, _)| {
            a.x.min(b.x) <= r.x1
                && a.x.max(b.x) >= r.x0
                && a.y.min(b.y) <= r.y1
                && a.y.max(b.y) >= r.y0
        })
    }
}

/// How the winding changes from `p` to `q` across the edge from `a` to
/// `b`: up by one where `q` is on the edge's left, as the index counts.
///
/// The edge's ends are told apart from each other, so a way that passes
/// through the joint of two edges crosses one of them.
#[inline]
fn crossing(p: Point, q: Point, a: Point, b: Point) -> i32 {
    let ab = b - a;
    let (side_p, side_q) = (ab.cross(p - a), ab.cross(q - a));
    if !((side_p < 0.0 && side_q > 0.0) || (side_p > 0.0 && side_q < 0.0)) {
        return 0;
    }
    let pq = q - p;
    if (pq.cross(a - p) > 0.0) == (pq.cross(b - p) > 0.0) {
        return 0;
    }
    if side_q > 0.0 { 1 } else { -1 }
}

/// What the mask asks of the fill about a band: answered from the edges
/// near the band where those were fetched, and by the index otherwise.
struct Probe<'a> {
    src: &'a ClipSource,
    nearby: Option<Nearby<'a>>,
}

impl<'a> Probe<'a> {
    /// A probe for a band inside `bounds`, asking nothing further than
    /// `reach` from it.
    fn new(
        src: &'a ClipSource,
        bounds: Rect,
        reach: f64,
        ids: &mut Vec<u32>,
        edges: &'a mut Vec<(Point, Point, bool)>,
    ) -> Self {
        let by_index = Probe { src, nearby: None };
        // Room for every point asked about, for the radius asked about
        // around it, and for what a box is grown by before it is compared
        // with the edges' boxes.
        let Some(slack) = src.index.box_slack(bounds, reach) else {
            return by_index;
        };
        let room = bounds.inflate(2.0 * slack, 2.0 * slack);
        src.index.edges_meeting(room, ids, edges);
        if edges.len() > MOST_NEARBY {
            return by_index;
        }
        // A point to count windings from: clear of every edge, so that
        // none of the ways from it starts on one.
        let centre = bounds.center();
        let clear = |p: Point| {
            edges.iter().all(|&(a, b, _)| {
                let ab = b - a;
                let len2 = ab.hypot2();
                let t = if len2 > 0.0 {
                    ((p - a).dot(ab) / len2).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                ((p - a) - t * ab).hypot2() > 0.0625 * reach * reach
            })
        };
        let step = Vec2::new(0.31 * bounds.width(), 0.23 * bounds.height());
        let Some(from) = [centre, centre + step, centre - step]
            .into_iter()
            .find(|&p| clear(p))
        else {
            return by_index;
        };
        Probe {
            src,
            nearby: Some(Nearby {
                edges,
                known: Cell::new((from, src.index.winding(from))),
                hair: 1e-6 * reach,
            }),
        }
    }

    fn filled(&self, p: Point) -> bool {
        match &self.nearby {
            Some(nearby) => nearby.winding(p) != 0,
            None => self.src.filled(p),
        }
    }

    /// Whether the path comes within `sqrt(r_sq)` of `p`.
    fn within(&self, p: Point, r_sq: f64) -> bool {
        match &self.nearby {
            Some(nearby) => nearby.within(p, r_sq),
            None => !self.src.index.is_clear_of(p, r_sq, None),
        }
    }

    fn near_boundary(&self, p: Point) -> bool {
        self.within(p, self.src.eps * self.src.eps)
    }

    /// `SourceIndex::is_box_clear`.
    fn is_box_clear(&self, rect: Rect, margin: f64) -> bool {
        match (&self.nearby, self.src.index.box_slack(rect, margin)) {
            (_, None) => false,
            (Some(nearby), Some(slack)) => !nearby.any_box_meets(rect.inflate(slack, slack)),
            (None, Some(_)) => self.src.index.is_box_clear(rect, margin),
        }
    }
}

/// Mask the expansion of one dash (or dot) by the fill, appending to `out`.
pub(crate) fn clip_band(
    band: &BezPath,
    src: &ClipSource,
    keep_inside: bool,
    accuracy: f64,
    work: &mut ClipWork,
    out: &mut BezPath,
) {
    let loops = || crate::normalize::subpaths(band.elements());
    // Nested loops are a winding pair that only makes sense together: a
    // gap-free dash expands to a ring. Masking them independently would
    // break the pair, so such output passes through untouched.
    if loops().nth(1).is_some() {
        let boxes = &mut work.boxes;
        boxes.clear();
        boxes.extend(loops().map(|l| l.bounding_box()));
        let nested = (0..boxes.len())
            .any(|i| (0..boxes.len()).any(|j| i != j && boxes[i].intersect(boxes[j]).area() > 0.0));
        if nested {
            out.extend(band.iter());
            return;
        }
    }
    for els in loops() {
        clip_loop(els, src, keep_inside, accuracy, work, out);
    }
}

fn clip_loop(
    els: &[PathEl],
    src: &ClipSource,
    keep_inside: bool,
    accuracy: f64,
    work: &mut ClipWork,
    out: &mut BezPath,
) {
    let ClipWork {
        oriented: l,
        lsegs,
        on_bnd,
        on_bnd_ok,
        nearby,
        ids,
        cand,
        split_segs,
        split_bnd,
        split_ok,
        lcuts,
        scuts,
        subs,
        lboxes,
        pieces,
        used,
        chain,
        ..
    } = work;
    l.truncate(0);
    l.extend(els.iter().copied());
    if !matches!(l.elements().last(), Some(PathEl::ClosePath)) {
        l.close();
    }
    // The Boolean rules below assume the band and the fill wind the same
    // way. The fill is normalised to `+1`, so orient the band clockwise
    // too: positive area in Y-down.
    if l.elements().area() < 0.0 {
        *l = l.reverse_subpaths();
    }
    lsegs.clear();
    lsegs.extend(l.segments());
    if lsegs.is_empty() {
        return;
    }
    let (l, lsegs): (&BezPath, &[PathSeg]) = (l, lsegs);
    // Everything asked of the fill below is about a point of the band, or
    // one within the boundary's radius of it, and looks no further than
    // the accuracy from there.
    let bounds = lsegs
        .iter()
        .map(control_box)
        .reduce(|a, b| a.union(b))
        .unwrap_or(Rect::ZERO);
    let probe = Probe::new(src, bounds, accuracy.max(src.eps), ids, nearby);
    let probe = &probe;

    // Band pieces lying on the fill boundary: the shared edge of a
    // one-sided band. They are never intersected, since the coincidence
    // would flood the search with tangential hits. They are judged instead
    // by the side the band occupies next to them, which is not always the
    // masked side — a cap running along the source path past a
    // self-intersection sits on the boundary while the band beside it has
    // crossed into a wedge the fill does not cover.
    //
    // Test the midpoint first: it rejects the offset edge and the caps in
    // one query, so only a genuine boundary run pays for the endpoint
    // tests.
    let on_boundary = |s: &PathSeg| {
        probe.near_boundary(s.eval(0.5))
            && probe.near_boundary(s.eval(0.0))
            && probe.near_boundary(s.eval(1.0))
    };
    on_bnd.clear();
    on_bnd.extend(lsegs.iter().map(on_boundary));
    let on_bnd: &[bool] = on_bnd;
    // The band is wound clockwise, so its interior lies to the right of
    // travel (Y-down). Probe just inside it, far enough out to clear the
    // index's flattening error.
    //
    // A piece too short to have a direction has no side to probe, and
    // passes. A round cap comes back to the point its dash's outline
    // started from, worked out a second time, and the two differ by an ulp
    // as often as not. The loop then closes with a line that long, and
    // where the dash's first edge is the path, that line lies on the fill
    // boundary. Its direction is rounding noise. Probed beside it, the
    // band came out on the wrong side of the boundary whenever the noise
    // pointed that way, and the dash was clipped and lost its cap: on a
    // ring stroked inside with round-capped dashes, the painted area
    // jumped at more than half of the offsets across one period, by up to
    // 30 units² for a stroke 4 wide.
    let interior_masked = |s: &PathSeg| {
        const H: f64 = 0.05;
        let mid = s.eval(0.5);
        let tan = s.eval(0.5 + H) - s.eval(0.5 - H);
        let len = tan.hypot();
        if len <= SIDELESS * (1.0 + mid.to_vec2().hypot()) {
            return true;
        }
        let beside = mid + tan.turn_90() * (src.eps / len);
        probe.filled(beside) == keep_inside
    };
    on_bnd_ok.clear();
    on_bnd_ok.extend(
        lsegs
            .iter()
            .zip(on_bnd)
            .map(|(s, b)| !*b || interior_masked(s)),
    );
    let on_bnd_ok: &[bool] = on_bnd_ok;

    // Sub-tolerance excursions are not worth a Boolean. Region membership
    // is already documented as approximate within a tolerance of the
    // boundary, and on any convex curve every cap pokes out by a fraction
    // of the local sagitta; trimming that costs far more than it shows.
    // Clip only when the band leaves the mask by more than the accuracy
    // asked for. That keeps the animated-dash path fast at display
    // tolerances and still tightens up as the caller asks for precision.
    let needs_clip = !on_bnd_ok.iter().all(|ok| *ok)
        || lsegs
            .iter()
            .zip(on_bnd)
            .any(|(s, b)| !*b && leaves_mask(s, probe, keep_inside, accuracy));
    if !needs_clip {
        out.extend(l.iter());
        return;
    }

    // Only a band that gets cut needs its exact box. Computing it solves
    // for the extrema of every segment, so it waits until here.
    let lbb = l.bounding_box();
    cand.clear();
    cand.extend((0..src.segs.len()).filter(|&i| overlaps(src.bboxes[i], lbb, accuracy)));
    let cand: &[usize] = cand;

    // A band edge can lie on the fill boundary for part of its length and
    // then leave it: a square cap on a one-sided dash that ends just short
    // of a corner runs along the source edge to the vertex, and on past it.
    // Judged whole, such an edge is not boundary, so it is intersected. On
    // the stretch it shares with the fill boundary, though, neither its own
    // pieces nor the boundary's have a side to be judged by. Which of them
    // survived came down to rounding, and the clipped dash came and went as
    // the offset moved. Cut at the source vertices lying on it, the edge
    // falls into pieces wholly on the boundary or wholly off it, and the
    // ones on it are shared edge like any other.
    split_segs.clear();
    let (lsegs, on_bnd, on_bnd_ok): (&[PathSeg], &[bool], &[bool]) =
        if split_at_vertices(lsegs, src, cand, split_segs) {
            split_bnd.clear();
            split_bnd.extend(split_segs.iter().map(on_boundary));
            split_ok.clear();
            split_ok.extend(
                split_segs
                    .iter()
                    .zip(split_bnd.iter())
                    .map(|(s, b)| !*b || interior_masked(s)),
            );
            (split_segs, split_bnd, split_ok)
        } else {
            (lsegs, on_bnd, on_bnd_ok)
        };

    let lcuts = emptied(lcuts, lsegs.len());
    let scuts = emptied(scuts, cand.len());
    let mut crossed = false;
    for (li, ls) in lsegs.iter().enumerate() {
        if on_bnd[li] {
            continue;
        }
        let lb = control_box(ls);
        for (ci, &si) in cand.iter().enumerate() {
            if !overlaps(src.bboxes[si], lb, accuracy) {
                continue;
            }
            for (ta, tb) in split::segment_pair_params(ls, &src.segs[si], false, false, accuracy) {
                lcuts[li].push(ta);
                scuts[ci].push(tb);
                crossed = true;
            }
        }
    }

    if !crossed && on_bnd_ok.iter().all(|ok| *ok) {
        // The band meets the fill boundary only along its shared edge and
        // sits on the masked side of it, so it lies wholly inside the mask:
        // keep or drop it whole. A band swallowed by another contour's fill
        // has no crossings either, which is why this tests the side rather
        // than keeping unconditionally.
        let side_ok = lsegs
            .iter()
            .zip(on_bnd)
            .find(|(_, b)| !**b)
            .is_none_or(|(s, _)| src.filled(s.eval(0.5)) == keep_inside);
        if side_ok {
            out.extend(l.iter());
        }
        return;
    }

    // Cut the fill boundary at the ends of the band's shared edge too, so
    // every source piece is either wholly coincident with that edge or
    // wholly free of it. A piece straddling the transition would be dropped
    // as coincident and take the free stretch with it, stranding the shared
    // edge as its own loop: a sliver where a clipped dash should be.
    for (ls, _) in lsegs.iter().zip(on_bnd).filter(|(_, b)| **b) {
        for t in [0.0, 1.0] {
            let p = ls.eval(t);
            for (ci, &si) in cand.iter().enumerate() {
                let near = src.segs[si].nearest(p, 1e-9);
                if near.distance_sq <= src.eps * src.eps {
                    scuts[ci].push(near.t);
                }
            }
        }
    }

    // Also cut the band where it crosses itself, so that each piece is
    // either all band boundary or all inside the band: `band_boundary`
    // judges a piece by its middle. Only a band that folds over itself has
    // such crossings.
    let n = lsegs.len();
    lboxes.clear();
    lboxes.extend(lsegs.iter().map(control_box));
    for i in 0..n {
        if on_bnd[i] {
            continue;
        }
        lcuts[i].extend(split::segment_self_intersection_params(&lsegs[i], accuracy));
        for j in i + 1..n {
            if on_bnd[j] || !overlaps(lboxes[i], lboxes[j], accuracy) {
                continue;
            }
            let next = j == i + 1;
            let wrap = i == 0 && j == n - 1;
            for (ta, tb) in split::segment_pair_params(&lsegs[i], &lsegs[j], next, wrap, accuracy) {
                lcuts[i].push(ta);
                lcuts[j].push(tb);
            }
        }
    }

    // --- classify ---
    // How far beside a band piece to look for paint: far above rounding,
    // far below any band worth drawing.
    let beside = 1e-6 * lbb.size().max_side();
    pieces.clear();
    for (li, ls) in lsegs.iter().enumerate() {
        if on_bnd[li] {
            if on_bnd_ok[li] {
                pieces.push(*ls);
            }
            continue;
        }
        split::clean_cuts(&mut lcuts[li]);
        subs.clear();
        split::subdivide_into(ls, &lcuts[li], subs);
        for &piece in subs.iter() {
            if src.filled(piece.eval(0.5)) == keep_inside {
                pieces.extend(band_boundary(l.elements(), piece, beside));
            }
        }
    }
    // The fill boundary running through the band closes the clipped loop:
    // forwards for the intersection, backwards for the difference.
    for (ci, &si) in cand.iter().enumerate() {
        split::clean_cuts(&mut scuts[ci]);
        subs.clear();
        split::subdivide_into(&src.segs[si], &scuts[ci], subs);
        for &piece in subs.iter() {
            let m = piece.eval(0.5);
            if crate::orient::winding(l.elements(), m) == 0 {
                continue;
            }
            // Skip the stretch the band already carries as its shared edge.
            // Such a piece lies on that edge, so its middle is on it too,
            // far closer than the piece is long. The piece that runs on
            // from the end of the shared edge has its middle half its own
            // length from that end, and only counts as carried if that is
            // within the boundary's radius: judged by the radius alone, as
            // this was, any such piece under twice the radius was dropped.
            // At the usual accuracy that is a unit. Where a dash ended
            // less than that short of the point its far edge meets the
            // fill boundary, as on the way out of a sharp tip, the loop
            // lost that stretch and cut the corner: 3 or 4 units² gone for
            // as long as the dash end stayed there.
            let reach = src.eps.min(0.25 * (piece.end() - piece.start()).hypot());
            if lsegs
                .iter()
                .zip(on_bnd)
                .any(|(s, b)| *b && s.nearest(m, 1e-9).distance_sq <= reach * reach)
            {
                continue;
            }
            pieces.push(if keep_inside { piece } else { reverse(piece) });
        }
    }

    stitch(pieces, accuracy, used, chain, out);
}

/// Append `lsegs` to `out`, each cut at the vertices of the candidate fill
/// segments `cand` that lie on it, within the fill boundary's radius.
/// Returns whether any segment was cut; `out` is then the band to use.
fn split_at_vertices(
    lsegs: &[PathSeg],
    src: &ClipSource,
    cand: &[usize],
    out: &mut Vec<PathSeg>,
) -> bool {
    let eps = src.eps;
    let mut cut_any = false;
    let mut cuts: Vec<f64> = Vec::new();
    for ls in lsegs {
        let reach = control_box(ls).inflate(eps, eps);
        cuts.clear();
        for &si in cand {
            let seg = &src.segs[si];
            for v in [seg.start(), seg.end()] {
                if !reach.contains(v) {
                    continue;
                }
                let near = ls.nearest(v, 1e-9);
                if near.distance_sq <= eps * eps {
                    cuts.push(near.t);
                }
            }
        }
        split::clean_cuts(&mut cuts);
        if cuts.is_empty() {
            out.push(*ls);
        } else {
            cut_any = true;
            split::subdivide_into(ls, &cuts, out);
        }
    }
    cut_any
}

/// Whether band segment `s` strays by more than `accuracy` to the side of
/// the fill that the mask cuts away, judged at five samples along it.
///
/// The segment lies inside its control box. If no edge of the fill comes
/// within `accuracy` of that box, the box has one winding throughout and
/// lies at least `accuracy` from the fill boundary; see
/// [`SourceIndex::is_box_clear`]. Every sample then gets the same answer
/// as the first, so one sample gives the result of all five. Most of a
/// dash band, its offset edge away from corners, takes this path.
fn leaves_mask(s: &PathSeg, probe: &Probe<'_>, keep_inside: bool, accuracy: f64) -> bool {
    if probe.is_box_clear(control_box(s), accuracy) {
        return probe.filled(s.eval(0.0)) != keep_inside;
    }
    leaves_mask_sampled(s, probe, keep_inside, accuracy)
}

/// [`leaves_mask`] without the shortcut: tests all five samples.
fn leaves_mask_sampled(s: &PathSeg, probe: &Probe<'_>, keep_inside: bool, accuracy: f64) -> bool {
    const N: usize = 4;
    (0..=N).any(|i| {
        let p = s.eval(i as f64 / N as f64);
        probe.filled(p) != keep_inside && !probe.within(p, accuracy * accuracy)
    })
}

/// Conservative box of a segment's control points.
pub(crate) fn control_box(seg: &PathSeg) -> Rect {
    let pts: [Point; 4] = match seg {
        PathSeg::Line(l) => [l.p0, l.p1, l.p0, l.p1],
        PathSeg::Quad(q) => [q.p0, q.p1, q.p2, q.p2],
        PathSeg::Cubic(c) => [c.p0, c.p1, c.p2, c.p3],
    };
    let (mut x0, mut y0, mut x1, mut y1) = (pts[0].x, pts[0].y, pts[0].x, pts[0].y);
    for p in &pts[1..] {
        x0 = x0.min(p.x);
        y0 = y0.min(p.y);
        x1 = x1.max(p.x);
        y1 = y1.max(p.y);
    }
    Rect::new(x0, y0, x1, y1)
}

fn reverse(seg: PathSeg) -> PathSeg {
    match seg {
        PathSeg::Line(l) => PathSeg::Line(Line::new(l.p1, l.p0)),
        PathSeg::Quad(q) => PathSeg::Quad(QuadBez::new(q.p2, q.p1, q.p0)),
        PathSeg::Cubic(c) => PathSeg::Cubic(CubicBez::new(c.p3, c.p2, c.p1, c.p0)),
    }
}

/// `piece` of the band's outline, oriented with the band on its right, or
/// `None` where the band paints both sides of it.
///
/// A band wider than the shape it lines folds over itself: past the radius
/// of curvature, its offset edge turns back across the band. The part of
/// that edge inside the fill has band on both sides, with winding 1 on one
/// and 2 on the other, so it bounds nothing. If kept, it closes into a
/// sliver of opposite winding that leaves an unpainted line across a loop
/// the band should fill.
fn band_boundary(band: &[PathEl], piece: PathSeg, probe: f64) -> Option<PathSeg> {
    const H: f64 = 0.05;
    let tan = piece.eval(0.5 + H) - piece.eval(0.5 - H);
    let len = tan.hypot();
    if len <= 0.0 || probe <= 0.0 {
        return Some(piece);
    }
    // Winding steps up by one from the left of an edge to its right, so the
    // winding on the left tells both sides.
    let right = tan.turn_90() * (probe / len);
    match crate::orient::winding(band, piece.eval(0.5) - right) {
        0 => Some(piece),
        -1 => Some(reverse(piece)),
        _ => None,
    }
}

/// Chain surviving pieces into closed loops by endpoint matching.
///
/// A piece is followed by the piece that starts nearest to where it ends,
/// within sixteen times `accuracy`: the two cut points of a crossing agree
/// to within the intersection search's accuracy, and the band's shared
/// edge meets the fill boundary's pieces a little less exactly. The loop
/// closes once its own start is the nearest.
///
/// It used to take the first piece within that reach, and to close as
/// soon as the walk came within it of the start. At the usual accuracy of
/// a quarter unit the reach is 4, as wide as the dash being clipped, so
/// which piece came next, and whether the loop closed before its cap, was
/// decided by which side of 4 a distance fell. A round cap clipped at the
/// end of a letter's stem came and went as the offset moved, 5 units² at
/// a time. Loops under the reach squared were dropped as slivers as well,
/// 16 units²: a whole dash of a thin stroke.
///
/// `used` and `loop_path` are working storage.
fn stitch(
    pieces: &[PathSeg],
    accuracy: f64,
    used: &mut Vec<bool>,
    loop_path: &mut BezPath,
    out: &mut BezPath,
) {
    let reach = (accuracy * 16.0).max(1e-9);
    let n = pieces.len();
    used.clear();
    used.resize(n, false);
    while let Some(start) = (0..n).find(|&i| !used[i]) {
        loop_path.truncate(0);
        let first = pieces[start].start();
        loop_path.start_at(first);
        let mut cur = start;
        loop {
            used[cur] = true;
            append_seg(loop_path, pieces[cur]);
            let end = pieces[cur].end();
            let home = (end - first).hypot2();
            let mut next: Option<(usize, f64)> = None;
            for (k, piece) in pieces.iter().enumerate() {
                if used[k] {
                    continue;
                }
                let d2 = (piece.start() - end).hypot2();
                if d2 <= reach * reach && next.is_none_or(|(_, best)| d2 < best) {
                    next = Some((k, d2));
                }
            }
            match next {
                Some((k, d2)) if d2 < home => cur = k,
                _ => break,
            }
        }
        loop_path.close();
        // Sub-resolution slivers paint nothing but cost segments. Judge them
        // by area alone. A loop of a single curve can be real: a lobe cut
        // off at a crossing is often one cubic.
        if loop_path.elements().area().abs() > accuracy * accuracy {
            out.extend(loop_path.iter());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The one-sample shortcut in `leaves_mask` gives the same answer as
    /// sampling all five points. The segments are random, around a star's
    /// outline, and many lie within a few `accuracy` of it, where the
    /// shortcut turns off.
    #[test]
    fn one_sample_agrees_with_sampling() {
        let mut star = BezPath::new();
        for i in 0..10 {
            let r = if i % 2 == 0 { 100.0 } else { 40.0 };
            let a = core::f64::consts::PI * i as f64 / 5.0;
            let p = (150.0 + r * a.cos(), 150.0 + r * a.sin());
            if i == 0 {
                star.move_to(p);
            } else {
                star.line_to(p);
            }
        }
        star.close_path();
        let accuracy = 0.25;
        let src = ClipSource::new(core::slice::from_ref(&star), accuracy * 0.25);
        let mut state = 0x853c_49e6_748f_ea9b_u64;
        let mut rand = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 11) as f64 / (1u64 << 53) as f64
        };
        let (mut fast, mut total) = (0, 0);
        for k in 0..3000 {
            let p0 = Point::new(30.0 + rand() * 240.0, 30.0 + rand() * 240.0);
            // Short segments in two sizes, so many of them end near the
            // outline.
            let size = if k % 3 == 0 { 0.5 } else { 6.0 };
            let mut q = || p0 + kurbo::Vec2::new(rand() - 0.5, rand() - 0.5) * size;
            let seg = if k % 2 == 0 {
                PathSeg::Line(Line::new(p0, q()))
            } else {
                PathSeg::Cubic(CubicBez::new(p0, q(), q(), q()))
            };
            let probe = Probe {
                src: &src,
                nearby: None,
            };
            for keep_inside in [true, false] {
                total += 1;
                fast += usize::from(src.index.is_box_clear(control_box(&seg), accuracy));
                assert_eq!(
                    leaves_mask(&seg, &probe, keep_inside, accuracy),
                    leaves_mask_sampled(&seg, &probe, keep_inside, accuracy),
                    "{seg:?}"
                );
            }
        }
        // Both paths must be tested: the shortcut and the full sampling
        // each take over a tenth of the cases.
        assert!(
            fast > total / 10 && fast < total * 9 / 10,
            "{fast} of {total}"
        );
    }

    /// Asked from the edges near a band, every question the mask puts to
    /// the fill has the answer the index gives: whether a point is filled,
    /// whether the boundary is near it, and whether a box is clear. The
    /// bands are random segments about a star and about a ring, whose
    /// flattened outline has a few hundred edges.
    #[test]
    fn nearby_edges_answer_as_the_index_does() {
        let mut star = BezPath::new();
        for i in 0..10 {
            let r = if i % 2 == 0 { 100.0 } else { 40.0 };
            let a = core::f64::consts::PI * i as f64 / 5.0;
            let p = (150.0 + r * a.cos(), 150.0 + r * a.sin());
            if i == 0 {
                star.move_to(p);
            } else {
                star.line_to(p);
            }
        }
        star.close_path();
        let mut ring = kurbo::Circle::new((150.0, 150.0), 100.0).to_path(1e-3);
        let hole = kurbo::Circle::new((150.0, 150.0), 45.0).to_path(1e-3);
        ring.extend(hole.reverse_subpaths().iter());
        let accuracy = 0.25;
        let mut state = 0x9e37_79b9_7f4a_7c15_u64;
        let mut rand = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 11) as f64 / (1u64 << 53) as f64
        };
        for (name, shape) in [("star", star), ("ring", ring)] {
            let contours: Vec<BezPath> = crate::normalize::subpaths(shape.elements())
                .map(|els| els.iter().copied().collect())
                .collect();
            let src = ClipSource::new(&contours, accuracy * 0.25);
            let by_index = Probe {
                src: &src,
                nearby: None,
            };
            let (mut local, mut asked, mut inside, mut near) = (0, 0, 0, 0);
            for k in 0..4000 {
                // Every other band starts on the outline, as a dash's
                // cap and its end cut do.
                let p0 = if k % 2 == 0 {
                    let on = &src.segs[(rand() * src.segs.len() as f64) as usize % src.segs.len()];
                    on.eval(rand())
                } else {
                    Point::new(30.0 + rand() * 240.0, 30.0 + rand() * 240.0)
                };
                let size = [0.5, 6.0, 25.0][k % 3];
                let mut q = || p0 + Vec2::new(rand() - 0.5, rand() - 0.5) * size;
                let seg = PathSeg::Cubic(CubicBez::new(p0, q(), q(), q()));
                let (mut ids, mut edges) = (Vec::new(), Vec::new());
                let reach = accuracy.max(src.eps);
                let probe = Probe::new(&src, control_box(&seg), reach, &mut ids, &mut edges);
                if probe.nearby.is_none() {
                    continue;
                }
                local += 1;
                assert_eq!(
                    probe.is_box_clear(control_box(&seg), accuracy),
                    by_index.is_box_clear(control_box(&seg), accuracy),
                    "{name}: box of {seg:?}"
                );
                for i in 0..=8 {
                    let p = seg.eval(f64::from(i) / 8.0);
                    // A point within rounding of an edge is on neither
                    // side of it, and nothing asks for its side.
                    let on_edge = by_index.within(p, 1e-18);
                    asked += 1;
                    inside += usize::from(by_index.filled(p));
                    near += usize::from(by_index.near_boundary(p));
                    assert!(
                        on_edge || probe.filled(p) == by_index.filled(p),
                        "{name}: filled at {p:?}"
                    );
                    for r in [src.eps, accuracy] {
                        assert_eq!(
                            probe.within(p, r * r),
                            by_index.within(p, r * r),
                            "{name}: within {r} of {p:?}"
                        );
                    }
                    // The probe beside a boundary piece.
                    let beside = p + Vec2::new(src.eps, 0.0);
                    assert_eq!(
                        probe.filled(beside),
                        by_index.filled(beside),
                        "{name}: filled beside {p:?}"
                    );
                }
            }
            // The comparison has to have had something to compare: bands
            // judged from nearby edges, points on both sides of the
            // boundary and points near it.
            assert!(local > 2000, "{name}: only {local} bands judged locally");
            assert!(
                inside > asked / 10 && inside < asked * 9 / 10,
                "{name}: {inside} of {asked} points inside"
            );
            assert!(
                near > asked / 50,
                "{name}: only {near} of {asked} points near"
            );
        }
    }
}
