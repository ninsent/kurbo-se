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
//! boundary: kept or dropped by the side the band is on, each stretch of the
//! boundary once, and excluded from the spliced fill boundary, so the
//! coincidence never reaches the intersection search.

use alloc::vec::Vec;
use core::cell::{Cell, OnceCell};

use kurbo::{
    BezPath, CubicBez, Line, ParamCurve, ParamCurveNearest, PathEl, PathSeg, Point, QuadBez, Rect,
    Shape, Size, Vec2,
};

use crate::broad::overlaps;
use crate::expand::Draw;
use crate::orient::BandWinding;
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
    /// Each curve in eighths with their boxes, once asked for. A long curve's
    /// own box holds much that the curve goes nowhere near.
    eighths: Vec<OnceCell<[(PathSeg, Rect); 8]>>,
    /// Each contour's box, and a point on it.
    contours: Vec<(Rect, Point)>,
    /// The width of the narrowest contour and the height of the lowest: a
    /// band smaller than that goes over none of them.
    least: Size,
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
        self.eighths.clear();
        self.eighths.resize_with(self.segs.len(), OnceCell::new);
        self.contours.clear();
        self.contours.extend(
            contours
                .iter()
                .map(|c| (c.control_box(), crate::normalize::start_point(c.elements()))),
        );
        self.least = self
            .contours
            .iter()
            .map(|(bbox, _)| bbox.size())
            .reduce(|a, b| Size::new(a.width.min(b.width), a.height.min(b.height)))
            .unwrap_or_default();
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

    /// Segment `i` in eighths. A line is not cut up: its box and its ends
    /// say all there is to know.
    fn eighths(&self, i: usize) -> Option<&[(PathSeg, Rect); 8]> {
        let seg = &self.segs[i];
        if let PathSeg::Line(_) = seg {
            return None;
        }
        Some(self.eighths[i].get_or_init(|| {
            core::array::from_fn(|k| {
                let piece = seg.subsegment(k as f64 / 8.0..(k + 1) as f64 / 8.0);
                (piece, control_box(&piece))
            })
        }))
    }

    /// Whether segment `i`, whose box meets `rect`, comes near it itself.
    fn comes_near(&self, i: usize, rect: Rect, accuracy: f64) -> bool {
        self.eighths(i).is_none_or(|eighths| {
            eighths
                .iter()
                .any(|(_, b)| overlaps(*b, rect, 2.0 * accuracy.max(self.eps)))
        })
    }

    /// Where `s`, with the control box `bounds`, crosses segment `i`: the
    /// parameters on both, to `out`. The search starts from the eighths of
    /// the segment that `s` can cross at all.
    fn crossings(
        &self,
        s: &PathSeg,
        bounds: Rect,
        i: usize,
        accuracy: f64,
        out: &mut Vec<(f64, f64)>,
    ) {
        out.clear();
        let search = |b: &PathSeg| split::segment_pair_params(s, b, false, false, accuracy);
        let Some(eighths) = self.eighths(i) else {
            out.extend(search(&self.segs[i]));
            return;
        };
        for (k, (piece, b)) in eighths.iter().enumerate() {
            if overlaps(*b, bounds, accuracy) && !split::are_apart(s, piece, self.eps) {
                out.extend(
                    search(piece)
                        .into_iter()
                        .map(|(ta, tb)| (ta, (k as f64 + tb) / 8.0)),
                );
            }
        }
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
    /// of each loop piece and of each fill segment, the points where the two
    /// cross, one segment's pieces, the loop pieces' boxes, the pieces that
    /// survive, those of them that are the band's shared edge, and the
    /// chaining into loops.
    cand: Vec<usize>,
    split_segs: Vec<PathSeg>,
    split_bnd: Vec<bool>,
    split_ok: Vec<bool>,
    lcuts: Vec<Vec<f64>>,
    scuts: Vec<Vec<f64>>,
    hits: Vec<Point>,
    subs: Vec<PathSeg>,
    lboxes: Vec<Rect>,
    pieces: Vec<PathSeg>,
    shared: Vec<PathSeg>,
    used: Vec<bool>,
    chain: BezPath,
    order: Vec<(f64, u32)>,
    /// The winding of the loop, which every piece is asked about.
    turns: BandWinding,
    /// Where one of its pieces crosses one segment of the fill.
    found: Vec<(f64, f64)>,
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

/// How closely a band is looked at.
#[derive(Copy, Clone, PartialEq, Eq)]
pub(crate) enum Look {
    /// A band on one side of the path, with the path for an edge. Samples
    /// tell whether it leaves the fill at all, and most do not.
    Quick,
    /// A band that may lie on both sides of the path, or on a path whose
    /// contours are not the outline of the fill. The boundary runs through
    /// it as a rule, or thin parts of the fill do.
    Close,
    /// The band to both sides of a contour all the way round, as
    /// [`clip_ring`] takes it.
    Ring,
}

/// Mask the expansion of one dash by the fill, appending to `out`.
pub(crate) fn clip_band(
    band: &BezPath,
    look: Look,
    src: &ClipSource,
    keep_inside: bool,
    accuracy: f64,
    work: &mut ClipWork,
    out: &mut BezPath,
) {
    let loops = || crate::normalize::subpaths(band.elements());
    // Nested loops are a winding pair that only makes sense together: a
    // dash all the way round a contour expands to a ring, where it is not
    // given the solid construction (see `ctx`). Masking them independently
    // would break the pair, so such output passes through untouched.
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
    clip_each(band, look, src, keep_inside, accuracy, work, out);
}

/// Mask loops that have nothing to do with each other by the fill, each by
/// itself, appending to `out`: the dots of a stroke, which may overlap.
pub(crate) fn clip_each(
    loops: &BezPath,
    look: Look,
    src: &ClipSource,
    keep_inside: bool,
    accuracy: f64,
    work: &mut ClipWork,
    out: &mut BezPath,
) {
    for els in crate::normalize::subpaths(loops.elements()) {
        clip_loop(els, look, src, keep_inside, accuracy, work, out);
    }
}

/// Mask a contour's whole band by the fill, appending to `out`.
///
/// `ring` is the band to both sides of the contour, as the region
/// construction gives it: loops that do not cross and that together wind
/// once round what the band covers. They are masked as one, so a hole in
/// the band stays a hole. The contour itself runs inside the band and is
/// where the mask cuts it, whether or not a loop crosses the fill boundary
/// anywhere.
pub(crate) fn clip_ring(
    ring: &BezPath,
    src: &ClipSource,
    keep_inside: bool,
    accuracy: f64,
    work: &mut ClipWork,
    out: &mut BezPath,
) {
    if !ring.elements().is_empty() {
        clip_loop(
            ring.elements(),
            Look::Ring,
            src,
            keep_inside,
            accuracy,
            work,
            out,
        );
    }
}

/// Mask the band outlined by `els`: one loop, which may fold over itself,
/// or the loops of a ring, which do not cross.
fn clip_loop(
    els: &[PathEl],
    look: Look,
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
        hits,
        subs,
        lboxes,
        pieces,
        shared,
        used,
        chain,
        order,
        turns,
        found,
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
    // A band to both sides of an edge inside the fill has none of the
    // boundary near it as a rule: all of it is in or out.
    if look != Look::Quick && probe.is_box_clear(bounds, accuracy) {
        if probe.filled(bounds.center()) == keep_inside {
            out.extend(l.iter());
        }
        return;
    }
    // A straight dash to both sides of the path is convex, and most of them
    // have one straight edge of the fill in reach, their own, or none.
    let convex = look == Look::Close && is_convex(lsegs);
    if convex {
        cand.clear();
        cand.extend((0..src.segs.len()).filter(|&i| overlaps(src.bboxes[i], bounds, accuracy)));
        if cut_by_line(
            l,
            lsegs,
            bounds,
            src,
            cand,
            keep_inside,
            accuracy,
            pieces,
            out,
        ) {
            return;
        }
    }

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
    //
    // A contour that lies wholly within the band is not met by its edge at
    // all: a hole near the outline, under a band wide enough to go over it.
    // A ring always goes over its own.
    let swallows = look == Look::Ring
        || (src.contours.len() > 1 || look == Look::Close)
            && bounds.width() >= src.least.width
            && bounds.height() >= src.least.height
            && src.contours.iter().any(|&(bbox, p)| {
                bounds.contains_rect(bbox)
                    && crate::orient::winding(l.elements(), p) != 0
                    && !lsegs.iter().any(|s| meets_at(s, p, src.eps).is_some())
            });
    // The samples taken here can step over a part of the fill, or a gap in it,
    // that is thinner than they lie apart, which a close look does not leave
    // to them.
    let needs_clip = swallows
        || look == Look::Close
        || !on_bnd_ok.iter().all(|ok| *ok)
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
    if convex {
        cand.retain(|&i| overlaps(src.bboxes[i], lbb, accuracy));
    } else {
        cand.clear();
        cand.extend((0..src.segs.len()).filter(|&i| overlaps(src.bboxes[i], lbb, accuracy)));
    }
    if look != Look::Quick {
        cand.retain(|&i| src.comes_near(i, lbb, accuracy));
    }
    let cand: &[usize] = cand;
    turns.rebuild(lsegs);
    let turns: &BandWinding = turns;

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
    // A close look is taken at every band, near a crossing or not, and most
    // of the pairs whose boxes overlap are nowhere near each other.
    let apart = |a: &PathSeg, b: &PathSeg| look != Look::Quick && split::are_apart(a, b, src.eps);
    hits.clear();
    for (li, ls) in lsegs.iter().enumerate() {
        if on_bnd[li] {
            continue;
        }
        let lb = control_box(ls);
        for (ci, &si) in cand.iter().enumerate() {
            if !overlaps(src.bboxes[si], lb, accuracy) || apart(ls, &src.segs[si]) {
                continue;
            }
            let mut meet = |ta: f64, tb: f64| {
                lcuts[li].push(ta);
                scuts[ci].push(tb);
                hits.push(src.segs[si].eval(tb));
                // A round cap ends on the path, and touches it there. That
                // is no crossing unless the boundary goes on into the band,
                // which is looked at below.
                let touch =
                    look == Look::Close && !(split::T_EPS..=1.0 - split::T_EPS).contains(&ta);
                crossed |= !touch;
            };
            let direct = match &src.segs[si] {
                PathSeg::Line(edge) if convex => meets_line(ls, edge),
                _ => None,
            };
            if let Some(hit) = direct {
                if let Some((ta, tb)) = hit {
                    meet(ta, tb);
                }
                continue;
            }
            if look == Look::Quick {
                for (ta, tb) in
                    split::segment_pair_params(ls, &src.segs[si], false, false, accuracy)
                {
                    meet(ta, tb);
                }
            } else {
                src.crossings(ls, lb, si, accuracy, found);
                for &(ta, tb) in found.iter() {
                    meet(ta, tb);
                }
            }
        }
    }

    if !crossed && look == Look::Close {
        crossed = scuts.iter_mut().enumerate().any(|(ci, ts)| {
            if ts.is_empty() {
                return false;
            }
            split::clean_cuts(ts);
            subs.clear();
            split::subdivide_into(&src.segs[cand[ci]], ts, subs);
            subs.iter().any(|piece| {
                let m = piece.eval(0.5);
                lbb.contains(m)
                    && turns.at(m) != 0
                    && !lsegs
                        .iter()
                        .zip(on_bnd)
                        .any(|(s, b)| *b && meets_at(s, m, src.eps).is_some())
            })
        });
    }

    if !crossed && !swallows && on_bnd_ok.iter().all(|ok| *ok) {
        // The band meets the fill boundary only along its shared edge and
        // sits on the masked side of it, so it lies wholly inside the mask:
        // keep or drop it whole. A band swallowed by another contour's fill
        // has no crossings either, which is why this tests the side rather
        // than keeping unconditionally.
        let mut sides = lsegs
            .iter()
            .zip(on_bnd)
            .filter(|(_, b)| !**b)
            .map(|(s, _)| src.filled(s.eval(0.5)) == keep_inside);
        let side_ok = sides.next().unwrap_or(true);
        if look != Look::Close || sides.all(|ok| ok == side_ok) {
            if side_ok {
                out.extend(l.iter());
            }
            return;
        }
    }

    // A band that is cut by less than half the accuracy is left as it is,
    // close look or not. Beside a curve that bends towards it a round cap goes over
    // the path by a hair as a rule. Between its crossings each piece of the
    // outline is on one side, which its middle tells, and it strays furthest
    // there or at a corner of the band, where it ends. The boundary inside
    // the band is looked at the same way, since a gap in the fill can be
    // wider in there than where it comes in.
    //
    // Straight edges are not grazed, only crossed.
    let bent = || {
        cand.iter()
            .any(|&i| !matches!(src.segs[i], PathSeg::Line(_)))
    };
    if look == Look::Close && !swallows && on_bnd_ok.iter().all(|ok| *ok) && bent() {
        type Test<'t> = &'t dyn Fn(Point) -> bool;
        let mut trifling = |ts: &mut Vec<f64>, seg: &PathSeg, fits: Test<'_>, near: Test<'_>| {
            split::clean_cuts(ts);
            subs.clear();
            split::subdivide_into(seg, ts, subs);
            subs.iter().all(|piece| {
                fits(piece.eval(0.5)) || [0.5, 0.0, 1.0].iter().all(|&t| near(piece.eval(t)))
            })
        };
        let kept = |m: Point| src.filled(m) == keep_inside;
        let hair = 0.5 * accuracy;
        let by_boundary = |p: Point| probe.within(p, hair * hair);
        let off_band = |m: Point| !lbb.contains(m) || turns.at(m) == 0;
        let by_outline = |p: Point| lsegs.iter().any(|s| meets_at(s, p, hair).is_some());
        if lsegs
            .iter()
            .enumerate()
            .all(|(li, s)| on_bnd[li] || trifling(&mut lcuts[li], s, &kept, &by_boundary))
            && cand
                .iter()
                .enumerate()
                .all(|(ci, &si)| trifling(&mut scuts[ci], &src.segs[si], &off_band, &by_outline))
        {
            out.extend(l.iter());
            return;
        }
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
                if let Some(t) = meets_at(&src.segs[si], p, src.eps) {
                    scuts[ci].push(t);
                }
            }
        }
    }

    // Also cut the band where it crosses itself, so that each piece is
    // either all band boundary or all inside the band: `band_boundary`
    // judges a piece by its middle. Only a band that folds over itself has
    // such crossings, and neither a ring nor a convex band does.
    let close = look == Look::Close;
    let n = if look == Look::Ring || convex {
        0
    } else {
        lsegs.len()
    };
    lboxes.clear();
    lboxes.extend(lsegs.iter().map(control_box));
    for i in 0..n {
        if on_bnd[i] && !close {
            continue;
        }
        lcuts[i].extend(split::segment_self_intersection_params(&lsegs[i], accuracy));
        for j in i + 1..n {
            if (on_bnd[j] && !close) || !overlaps(lboxes[i], lboxes[j], accuracy) {
                continue;
            }
            let next = j == i + 1;
            let wrap = i == 0 && j == n - 1;
            if !next && !wrap && apart(&lsegs[i], &lsegs[j]) {
                continue;
            }
            for (ta, tb) in split::segment_pair_params(&lsegs[i], &lsegs[j], next, wrap, accuracy) {
                lcuts[i].push(ta);
                lcuts[j].push(tb);
            }
        }
    }

    // --- classify ---
    shared.clear();
    // How far beside a band piece to look for paint: far above rounding,
    // far below any band worth drawing.
    let beside = 1e-6 * lbb.size().max_side();
    // Nor does a convex band paint both sides of its outline anywhere.
    let outline_piece = |piece: PathSeg| {
        if convex {
            Some(piece)
        } else {
            band_boundary(turns, piece, beside)
        }
    };
    pieces.clear();
    // A band to both sides of the path has edges along it only where it
    // folds: on the inside of a corner its outline goes by the vertex, along
    // the path, and is wound twice there. Such a fold is no edge of the
    // band, and what runs along it is the fill boundary's own to close. Past
    // the end of the band the same line can be an edge. So these are cut
    // like the others, and judged a piece at a time.
    let mut edges: Vec<PathSeg> = Vec::new();
    if close {
        for (li, ls) in lsegs.iter().enumerate().filter(|&(li, _)| on_bnd[li]) {
            split::clean_cuts(&mut lcuts[li]);
            subs.clear();
            split::subdivide_into(ls, &lcuts[li], subs);
            for piece in subs.iter() {
                for t in [0.0, 1.0] {
                    let p = piece.eval(t);
                    for (ci, &si) in cand.iter().enumerate() {
                        if let Some(t) = meets_at(&src.segs[si], p, src.eps) {
                            scuts[ci].push(t);
                        }
                    }
                }
                if let Some(edge) = outline_piece(*piece) {
                    edges.push(edge);
                    if interior_masked(&edge) {
                        pieces.push(edge);
                    }
                }
            }
        }
    }
    // The band is not beside its shared edge all the way where the rest of
    // its outline crosses that edge. At a sharp corner the inner edge leaves
    // the fill across one side and comes back across it, and between the two
    // there is no band along that side. Kept whole, the side carried the
    // chaining past both crossings, and the dash filled what lies outside
    // the corner's far side.
    let mut strays = false;
    for (li, ls) in lsegs.iter().enumerate() {
        if on_bnd[li] && on_bnd_ok[li] {
            let reach = lboxes[li].inflate(src.eps, src.eps);
            for &p in hits.iter().filter(|&&p| reach.contains(p)) {
                let at_end = (p - ls.start()).hypot().min((p - ls.end()).hypot()) <= src.eps;
                if at_end {
                    continue;
                }
                if let Some(t) = meets_at(ls, p, src.eps) {
                    lcuts[li].push(t);
                    strays = true;
                }
            }
        }
    }
    // Whether any of the band's outline on the fill boundary was not kept.
    let mut turned_down = false;
    for (li, ls) in lsegs.iter().enumerate() {
        if on_bnd[li] {
            if close {
                continue;
            }
            if !on_bnd_ok[li] {
                turned_down = true;
                continue;
            }
            // The band can also run along one stretch of the boundary twice.
            // Past a corner whose next side is shorter than the band is
            // wide, its inner edge goes back to the corner, and where it
            // does so along the first side it follows the path a second
            // time, the same way round. The mask has one edge there. With
            // both copies kept, the chaining found two pieces to follow
            // one, and joined the ends of the dash straight across the
            // outside of the fill.
            let copies = || {
                (0..n)
                    .filter(|&j| j != li && on_bnd[j] && on_bnd_ok[j])
                    .filter(|&j| overlaps(lboxes[li], lboxes[j], src.eps))
                    .map(|j| &lsegs[j])
            };
            let cuts = &mut lcuts[li];
            for p in copies().flat_map(|s| [s.start(), s.end()]) {
                cuts.extend(meets_at(ls, p, src.eps));
            }
            split::clean_cuts(cuts);
            subs.clear();
            split::subdivide_into(ls, cuts, subs);
            let copied = |sub: &PathSeg| copies().any(|s| runs_along(sub, s, src.eps));
            if !strays && !subs.iter().any(copied) {
                shared.push(*ls);
                pieces.push(*ls);
                continue;
            }
            // So keep each stretch that has the band on its right, once.
            // Which copy goes and which stays is for the band's winding to
            // say, since a band that has folded over itself can wind the
            // other way beside a part of one.
            let whole = subs.len();
            subs.retain(|sub| {
                if shared.iter().any(|s| runs_along(sub, s, src.eps)) {
                    return false;
                }
                let beside_band = turns.at(off_middle(sub, beside)) != 0;
                turned_down |= !beside_band;
                beside_band
            });
            if subs.len() == whole {
                shared.push(*ls);
                pieces.push(*ls);
            } else {
                shared.extend_from_slice(subs);
                pieces.extend_from_slice(subs);
            }
            continue;
        }
        split::clean_cuts(&mut lcuts[li]);
        subs.clear();
        split::subdivide_into(ls, &lcuts[li], subs);
        for &piece in subs.iter() {
            if src.filled(piece.eval(0.5)) == keep_inside {
                pieces.extend(outline_piece(piece));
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
            let in_band = lbb.inflate(accuracy, accuracy).contains(m) && turns.at(m) != 0;
            if !in_band && !turned_down {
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
            let on = |s: &PathSeg| meets_at(s, m, reach).is_some();
            if shared.iter().chain(&edges).any(on) {
                continue;
            }
            // A piece of the band's outline that lies here and was turned
            // down carries nothing: beside it, the band is on the side the
            // mask cuts away. It can be on the other side as well, and then
            // this is where the mask cuts it. A square cap past a
            // self-crossing does that, one side of it running on along the
            // path while the rest of the band goes over it. The middle is
            // on the band's outline here, so ask beside it. An edge with
            // fill on both sides, as where a contour overlaps itself, cuts
            // nothing.
            let on_outline = turned_down && lsegs.iter().zip(on_bnd).any(|(s, b)| *b && on(s));
            let wanted = if on_outline {
                let (void, fill) = (off_middle(&piece, -src.eps), off_middle(&piece, src.eps));
                let kept = if keep_inside { fill } else { void };
                !src.filled(void) && turns.at(kept) != 0
            } else {
                in_band
            };
            if !wanted {
                continue;
            }
            pieces.push(if keep_inside { piece } else { reverse(piece) });
        }
    }

    stitch(pieces, accuracy, used, order, chain, out);
}

/// The control points of `seg` after its first, repeated to fill up.
fn legs(seg: &PathSeg) -> [Point; 3] {
    match *seg {
        PathSeg::Line(l) => [l.p1; 3],
        PathSeg::Quad(q) => [q.p1, q.p2, q.p2],
        PathSeg::Cubic(c) => [c.p1, c.p2, c.p3],
    }
}

/// Whether the closed loop `segs`, wound clockwise, is convex: its control
/// polygon only ever turns right, and goes round once. Turns to the left by
/// rounding do not count, nor do legs too short to have a direction.
fn is_convex(segs: &[PathSeg]) -> bool {
    let Some(first) = segs.first() else {
        return false;
    };
    let mut at = first.start();
    let (mut before, mut start): (Option<Vec2>, Option<Vec2>) = (None, None);
    let mut turns_back = 0;
    let mut follows = |a: Vec2, b: Vec2| {
        turns_back += u32::from((a.x < 0.0) != (b.x < 0.0));
        a.cross(b) >= -SIDELESS * a.hypot() * b.hypot() && (a.cross(b) > 0.0 || a.dot(b) > 0.0)
    };
    for p in segs.iter().flat_map(legs) {
        let leg = p - at;
        if leg.hypot() <= SIDELESS * (1.0 + at.to_vec2().hypot()) {
            continue;
        }
        if before.is_some_and(|b| !follows(b, leg)) {
            return false;
        }
        (before, at) = (Some(leg), p);
        start = start.or(before);
    }
    match (before, start) {
        // Once round turns back twice in `x`, and more often is more rounds.
        (Some(last), Some(start)) => follows(last, start) && turns_back == 2,
        _ => false,
    }
}

/// Mask a convex band that no edge of the fill comes near, or one straight
/// one that goes all the way across, appending to `out`. `cand` are the
/// fill's segments near `bounds`. Returns `false`, with nothing done, where
/// the band does not lie like that.
///
/// The fill is then one thing all along either side of that edge, and a
/// point of the band on each side tells what. What is left of the band is
/// its half on one side of a line, and none of the searches the mask takes
/// in general are needed for that. They were three quarters of what a dashed
/// pentagram cost, whose edges have the fill on both sides in the middle, so
/// that all its dashes reach to both sides of the path.
#[allow(clippy::too_many_arguments)]
fn cut_by_line(
    l: &BezPath,
    lsegs: &[PathSeg],
    bounds: Rect,
    src: &ClipSource,
    cand: &[usize],
    keep_inside: bool,
    accuracy: f64,
    pieces: &mut Vec<PathSeg>,
    out: &mut BezPath,
) -> bool {
    let mut edge = None;
    for seg in cand.iter().map(|&i| &src.segs[i]) {
        if goes_by(seg, lsegs, accuracy) {
            continue;
        }
        match *seg {
            PathSeg::Line(line) if edge.is_none() => edge = Some(line),
            _ => return false,
        }
    }
    let Some(edge) = edge else {
        // A point of the outline does for all of the band.
        if src.filled(lsegs[0].start()) == keep_inside {
            out.extend(l.iter());
        }
        return true;
    };
    let len = edge.length();
    if len <= 0.0 {
        return false;
    }
    let along = (edge.p1 - edge.p0) / len;
    let right = along.turn_90();
    let off = |p: Point| right.dot(p - edge.p0);
    // A round cap is two arcs as a rule, which meet on the path to within
    // rounding, and so on this edge.
    let noise = SIDELESS * (1.0 + bounds.size().max_side() + edge.p0.to_vec2().hypot());
    let snapped = |p: Point| if off(p).abs() <= noise { 0.0 } else { off(p) };

    // The outline goes over to the right of the edge once and back once. In
    // `pieces`, cut there, those are the indices each run starts at, with
    // the corner farthest from the edge on its side.
    pieces.clear();
    let mut runs: [Option<usize>; 2] = [None, None];
    let mut far = [(0.0, Point::ZERO); 2];
    let (mut first, mut last) = (None, None);
    let mut push = |seg: PathSeg, on_right: bool| {
        let side = usize::from(!on_right);
        if last.is_some_and(|was| was != side) && runs[side].replace(pieces.len()).is_some() {
            return false;
        }
        for p in [seg.start(), seg.end()] {
            if off(p).abs() > far[side].0 {
                far[side] = (off(p).abs(), p);
            }
        }
        (first, last) = (first.or(Some(side)), Some(side));
        pieces.push(seg);
        true
    };
    for seg in lsegs {
        let start = snapped(seg.start());
        let (mut lo, mut hi) = (start, start);
        for p in legs(seg) {
            (lo, hi) = (lo.min(snapped(p)), hi.max(snapped(p)));
        }
        let end = snapped(seg.end());
        let done = if lo >= 0.0 && hi > 0.0 {
            push(*seg, true)
        } else if hi <= 0.0 && lo < 0.0 {
            push(*seg, false)
        } else if start * end < 0.0 {
            let t = goes_over(seg, off, start, end);
            push(seg.subsegment(0.0..t), start > 0.0) && push(seg.subsegment(t..1.0), end > 0.0)
        } else {
            false
        };
        if !done {
            return false;
        }
    }
    // The run the outline sets out on, if it comes back to it, starts later
    // on, and otherwise at the start.
    if first != last {
        if let Some(side) = first {
            if runs[side].replace(0).is_some() {
                return false;
            }
        }
    }
    let [Some(to_right), Some(to_left)] = runs else {
        return false;
    };
    // The band is on the right of its outline, so the outline comes over to
    // the right further along the edge than it goes back. The edge has to
    // reach past both.
    let on_edge = |p: Point| p - off(p) * right;
    let (over, back) = (
        on_edge(pieces[to_right].start()),
        on_edge(pieces[to_left].start()),
    );
    let (t0, t1) = (
        along.dot(back - edge.p0) / len,
        along.dot(over - edge.p0) / len,
    );
    if !(0.0 < t0 && t0 < t1 && t1 < 1.0) || far.iter().any(|(d, _)| *d <= 4.0 * src.eps) {
        return false;
    }

    let kept = far.map(|(_, p)| {
        let inside = (over.to_vec2() + back.to_vec2() + p.to_vec2()) / 3.0;
        src.filled(inside.to_point()) == keep_inside
    });
    let (from, to, start, end) = match kept {
        // An edge with the same on both sides is no edge of the fill.
        [true, true] => {
            out.extend(l.iter());
            return true;
        }
        [false, false] => return true,
        [true, false] => (to_right, to_left, over, back),
        [false, true] => (to_left, to_right, back, over),
    };
    out.move_to(start);
    let n = pieces.len();
    let count = (to + n - from) % n;
    for k in 0..count {
        split::append_seg(out, pieces[(from + k) % n]);
    }
    split::end_at(out, end);
    out.close_path();
    true
}

/// Where a segment of a convex band goes over a line, given how far from it
/// a point is, and that for the segment's two ends, which lie on different
/// sides. Being convex the band goes over it nowhere else in the segment.
fn goes_over(seg: &PathSeg, off: impl Fn(Point) -> f64, start: f64, end: f64) -> f64 {
    if let PathSeg::Line(_) = seg {
        return start / (start - end);
    }
    let sign = end.signum();
    let f = |t: f64| sign * off(seg.eval(t));
    kurbo::common::solve_itp(f, 0.0, 1.0, 1e-12, 1, 0.2, sign * start, sign * end)
}

/// Where a segment of a convex band and a straight edge of the fill meet,
/// as parameters on each: `Some(None)` where they do not, and `None` where
/// the ends of the segment do not tell, as for an arc over the edge and
/// back.
fn meets_line(seg: &PathSeg, edge: &Line) -> Option<Option<(f64, f64)>> {
    let len = edge.length();
    if len <= 0.0 {
        return None;
    }
    let along = (edge.p1 - edge.p0) / len;
    let off = |p: Point| along.cross(p - edge.p0);
    let noise = SIDELESS * (1.0 + len + edge.p0.to_vec2().hypot());
    let (start, end) = (off(seg.start()), off(seg.end()));
    let on = [start.abs() <= noise, end.abs() <= noise];
    let t = if on[0] || on[1] {
        // Between an end on the edge and the other it keeps to one side.
        let other = if on[0] { end } else { start };
        let strays = |p: Point| off(p) * other.signum() < -noise;
        if (on[0] && on[1]) || legs(seg).into_iter().any(strays) {
            return None;
        }
        if on[0] { 0.0 } else { 1.0 }
    } else if (start < 0.0) != (end < 0.0) {
        goes_over(seg, off, start, end)
    } else if legs(seg).into_iter().all(|p| off(p) * start > 0.0) {
        return Some(None);
    } else {
        return None;
    };
    let u = along.dot(seg.eval(t) - edge.p0) / len;
    // Close to an end of the edge, how close decides, which the search has
    // its own measure for.
    let near_end = noise.max(split::T_EPS * len) / len;
    if u.abs() <= near_end || (u - 1.0).abs() <= near_end {
        return None;
    }
    Some((0.0..=1.0).contains(&u).then_some((t, u)))
}

/// Whether some line has `seg` on one side and the whole band `lsegs` on
/// the other, at least `gap` apart. The lines tried are those along `seg`
/// and along the straight edges of the band.
fn goes_by(seg: &PathSeg, lsegs: &[PathSeg], gap: f64) -> bool {
    let apart = |chord: Vec2| {
        let span = |segs: &[PathSeg]| {
            segs.iter()
                .flat_map(|s| {
                    let [a, b, c] = legs(s);
                    [s.start(), a, b, c]
                })
                .map(|p| chord.cross(p.to_vec2()))
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| {
                    (lo.min(x), hi.max(x))
                })
        };
        let (a, b) = (span(core::slice::from_ref(seg)), span(lsegs));
        (b.0 - a.1).max(a.0 - b.1) > gap * chord.hypot()
    };
    apart(seg.end() - seg.start())
        || lsegs.iter().any(|s| match s {
            PathSeg::Line(line) => apart(line.p1 - line.p0),
            _ => false,
        })
}

/// Whether `piece` lies along `s`, the same way round, to within `eps`.
fn runs_along(piece: &PathSeg, s: &PathSeg, eps: f64) -> bool {
    const H: f64 = 0.05;
    let near = s.nearest(piece.eval(0.5), 1e-9);
    // On it, and not merely near one of its ends, as a short piece running
    // on from it is.
    let reach = eps.min(0.25 * (piece.end() - piece.start()).hypot());
    let (t0, t1) = ((near.t - H).max(0.0), (near.t + H).min(1.0));
    let tan = piece.eval(0.5 + H) - piece.eval(0.5 - H);
    near.distance_sq <= reach * reach && tan.dot(s.eval(t1) - s.eval(t0)) > 0.0
}

/// The point `d` to the right of the middle of `piece`, or to its left if
/// `d` is negative. For a piece with no direction, its middle.
fn off_middle(piece: &PathSeg, d: f64) -> Point {
    const H: f64 = 0.05;
    let tan = piece.eval(0.5 + H) - piece.eval(0.5 - H);
    let len = tan.hypot();
    let mid = piece.eval(0.5);
    if len <= 0.0 {
        return mid;
    }
    mid + tan.turn_90() * (d / len)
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
                if reach.contains(v) {
                    cuts.extend(meets_at(ls, v, eps));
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

/// Where on `seg` the point `p` lies, to within `gap`, if it does. Most points
/// asked about are nowhere near, which the control points tell.
fn meets_at(seg: &PathSeg, p: Point, gap: f64) -> Option<f64> {
    if !control_box(seg).inflate(gap, gap).contains(p) || is_off_curve(seg, p, gap) {
        return None;
    }
    let near = seg.nearest(p, 1e-9);
    (near.distance_sq <= gap * gap).then_some(near.t)
}

/// Whether `p` is more than `gap` beyond the control points of `seg`, to
/// either side of its chord, and so off the segment itself. On a line, whose
/// nearest point costs no more, it is not looked into.
fn is_off_curve(seg: &PathSeg, p: Point, gap: f64) -> bool {
    if let PathSeg::Line(_) = seg {
        return false;
    }
    let chord = seg.end() - seg.start();
    let off = |p: Point| chord.cross(p - seg.start());
    let (lo, hi) = legs(seg)
        .into_iter()
        .map(off)
        .fold((0.0_f64, 0.0_f64), |(lo, hi), x| (lo.min(x), hi.max(x)));
    (off(p) - hi).max(lo - off(p)) > gap * chord.hypot()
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
fn band_boundary(band: &BandWinding, piece: PathSeg, probe: f64) -> Option<PathSeg> {
    const H: f64 = 0.05;
    let tan = piece.eval(0.5 + H) - piece.eval(0.5 - H);
    let len = tan.hypot();
    if len <= 0.0 || probe <= 0.0 {
        return Some(piece);
    }
    // Winding steps up by one from the left of an edge to its right, so the
    // winding on the left tells both sides.
    let right = tan.turn_90() * (probe / len);
    match band.at(piece.eval(0.5) - right) {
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
/// Many pieces are listed by where they start, from left to right, so that
/// each step looks at those in reach and not at all of them.
///
/// `used`, `order` and `loop_path` are working storage.
fn stitch(
    pieces: &[PathSeg],
    accuracy: f64,
    used: &mut Vec<bool>,
    order: &mut Vec<(f64, u32)>,
    loop_path: &mut BezPath,
    out: &mut BezPath,
) {
    let reach = (accuracy * 16.0).max(1e-9);
    let n = pieces.len();
    used.clear();
    used.resize(n, false);
    const MANY: usize = 12;
    order.clear();
    if n > MANY {
        order.extend((0u32..).zip(pieces).map(|(k, s)| (s.start().x, k)));
        order.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    }
    let mut from = 0;
    while let Some(start) = (from..n).find(|&i| !used[i]) {
        from = start + 1;
        loop_path.truncate(0);
        let first = pieces[start].start();
        loop_path.start_at(first);
        let mut cur = start;
        loop {
            used[cur] = true;
            append_seg(loop_path, pieces[cur]);
            let end = pieces[cur].end();
            let home = (end - first).hypot2();
            // The nearest, and of equals the first.
            let mut next: Option<(usize, f64)> = None;
            let mut look_at = |k: usize| {
                if used[k] {
                    return;
                }
                let d2 = (pieces[k].start() - end).hypot2();
                if d2 <= reach * reach
                    && next.is_none_or(|(b, best)| d2 < best || (d2 == best && k < b))
                {
                    next = Some((k, d2));
                }
            };
            if n > MANY {
                let first = order.partition_point(|&(x, _)| x < end.x - reach);
                order[first..]
                    .iter()
                    .take_while(|&&(x, _)| x <= end.x + reach)
                    .for_each(|&(_, k)| look_at(k as usize));
            } else {
                (0..n).for_each(look_at);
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

    /// The band to both sides of a dash from `a` to `b`, clockwise: a box,
    /// or with `round` a pill.
    fn dash_band(a: Point, b: Point, half: f64, round: bool) -> BezPath {
        let fwd = (b - a).normalize() * half;
        let side = fwd.turn_90();
        let mut p = BezPath::new();
        p.move_to(a - side);
        p.line_to(b - side);
        if round {
            let k = 0.551_915;
            p.curve_to(b - side + k * fwd, b + fwd - k * side, b + fwd);
            p.curve_to(b + fwd + k * side, b + side + k * fwd, b + side);
            p.line_to(a + side);
            p.curve_to(a + side - k * fwd, a - fwd + k * side, a - fwd);
            p.curve_to(a - fwd - k * side, a - side - k * fwd, a - side);
        } else {
            p.line_to(b + side);
            p.line_to(a + side);
        }
        p.close_path();
        p
    }

    #[test]
    fn convex_is_turning_right_once_round() {
        let convex = |svg: &str| {
            let segs: Vec<PathSeg> = BezPath::from_svg(svg).unwrap().segments().collect();
            is_convex(&segs)
        };
        let (a, b) = (Point::new(3.0, 5.0), Point::new(40.0, 31.0));
        for round in [false, true] {
            let band = dash_band(a, b, 8.0, round);
            assert!(is_convex(&band.segments().collect::<Vec<_>>()));
            let back = band.reverse_subpaths();
            assert!(!is_convex(&back.segments().collect::<Vec<_>>()));
        }
        // A corner in the middle of a side, and one drawn twice.
        assert!(convex("M0,0 H5 H10 V10 H0 Z"));
        assert!(convex("M0,0 H10 V10 V10 H0 Z"));
        // An L, a bowtie, a pentagram, which only turns right but goes round
        // twice, a side bent in, and there and back.
        assert!(!convex("M0,0 H10 V10 H5 V5 H0 Z"));
        assert!(!convex("M0,0 L10,10 V0 L0,10 Z"));
        assert!(!convex("M5,0 L8,10 L0,4 H10 L2,10 Z"));
        assert!(!convex("M0,0 Q5,3 10,0 V10 H0 Z"));
        assert!(!convex("M0,0 H10 Z"));
    }

    /// Where the ends of a cap's arc tell where it meets an edge, the search
    /// finds the same.
    #[test]
    fn an_arc_meets_an_edge_where_the_search_says() {
        let edge = Line::new((10.0, 20.0), (90.0, 65.0));
        let (mut told, mut met) = (0, 0);
        for k in 0..4000 {
            let r = |n: u32| (f64::from(k) * (0.618_034 + f64::from(n) * 0.324_718)).fract();
            // Every other dash lies on the edge's line, as dashes do.
            let (a, b) = if k % 2 == 0 {
                (edge.eval(r(1) * 1.2 - 0.1), edge.eval(r(2) * 1.2 - 0.1))
            } else {
                (
                    Point::new(r(1) * 100.0, r(2) * 85.0),
                    Point::new(r(3) * 100.0, r(4) * 85.0),
                )
            };
            for seg in dash_band(a, b, 6.0, k % 4 < 2).segments() {
                let Some(hit) = meets_line(&seg, &edge) else {
                    continue;
                };
                let pair = PathSeg::Line(edge);
                let mut hits = split::segment_pair_params(&seg, &pair, false, false, 1e-3);
                hits.dedup_by(|x, y| (x.0 - y.0).abs() < 1e-6);
                told += 1;
                met += usize::from(hit.is_some());
                assert_eq!(
                    hits.len(),
                    usize::from(hit.is_some()),
                    "{seg:?} {hit:?} {hits:?}"
                );
                for (x, y) in hits.iter().zip(&hit) {
                    let gap = (x.0 - y.0).abs().max((x.1 - y.1).abs());
                    assert!(gap < 1e-6, "{seg:?} {hit:?} {hits:?}");
                }
            }
        }
        assert!(told > 2000 && met > 1000, "{met} of {told}");
    }

    /// A band cut by one straight edge paints what lies in it and in the
    /// fill, or out of it, like any other. Half the dashes here lie on an
    /// edge of the fill, and half anywhere.
    #[test]
    fn a_band_cut_by_a_line_is_what_lies_to_one_side() {
        let fill = BezPath::from_svg("M10,10 H150 V60 L90,75 L150,90 V140 H10 Z").unwrap();
        let edges: Vec<PathSeg> = fill.segments().collect();
        let src = ClipSource::new(core::slice::from_ref(&fill), 0.01);
        let (mut work, mut spare) = (ClipWork::default(), Vec::new());
        let (mut by_line, mut total) = (0, 0);
        for k in 0..600_u32 {
            let r = |n: u32| (f64::from(k) * (0.618_034 + f64::from(n) * 0.324_718)).fract();
            let (a, b) = if k % 2 == 0 {
                let edge = edges[k as usize / 2 % edges.len()];
                let t = r(1) * 0.8;
                (edge.eval(t), edge.eval(t + 0.05 + 0.15 * r(2)))
            } else {
                let a = Point::new(r(1) * 160.0, r(2) * 150.0);
                (a, a + 15.0 * Vec2::new(r(3) - 0.5, r(4) - 0.5))
            };
            let band = dash_band(a, b, 3.0 + 6.0 * r(5), k % 4 < 2);
            for keep_inside in [true, false] {
                let mut out = BezPath::new();
                clip_loop(
                    band.elements(),
                    Look::Close,
                    &src,
                    keep_inside,
                    0.04,
                    &mut work,
                    &mut out,
                );
                assert!(out.is_finite());
                let segs: Vec<PathSeg> = band.segments().collect();
                let all: Vec<usize> = (0..src.segs.len()).collect();
                total += 1;
                by_line += usize::from(cut_by_line(
                    &band,
                    &segs,
                    band.control_box(),
                    &src,
                    &all,
                    keep_inside,
                    0.04,
                    &mut spare,
                    &mut BezPath::new(),
                ));
                let bbox = band.bounding_box();
                for i in 0..400 {
                    let at = Vec2::new(f64::from(i % 20) + 0.47, f64::from(i / 20) + 0.53) / 20.0;
                    let p = bbox.origin() + Vec2::new(at.x * bbox.width(), at.y * bbox.height());
                    let near = |s: &PathSeg| s.nearest(p, 1e-9).distance_sq < 0.05 * 0.05;
                    if edges.iter().chain(&segs).any(near) {
                        continue;
                    }
                    let want = band.winding(p) != 0 && (fill.winding(p) != 0) == keep_inside;
                    assert_eq!(out.winding(p) != 0, want, "{k} {keep_inside} at {p:?}");
                }
            }
        }
        assert!(
            by_line > total / 2 && by_line < total,
            "{by_line} of {total}"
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
