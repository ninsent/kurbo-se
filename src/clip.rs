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

use kurbo::{
    BezPath, CubicBez, Line, ParamCurve, ParamCurveNearest, PathEl, PathSeg, Point, QuadBez, Rect,
    Shape,
};

use crate::broad::overlaps;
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
    pub(crate) fn rebuild(&mut self, contours: &[BezPath], flat_tol: f64) {
        let flat_tol = flat_tol.max(1e-9);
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
        // read up to one flattening tolerance away from it.
        self.eps = flat_tol * 8.0;
        self.index.rebuild(&self.fill, flat_tol, self.eps);
    }

    fn filled(&self, p: Point) -> bool {
        self.index.winding(p) != 0
    }

    fn near_boundary(&self, p: Point) -> bool {
        !self.index.is_clear_of(p, self.eps * self.eps, None)
    }
}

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
        ..
    } = work;
    l.truncate(0);
    l.extend(els.iter().copied());
    if !matches!(l.elements().last(), Some(PathEl::ClosePath)) {
        l.close_path();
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
        src.near_boundary(s.eval(0.5))
            && src.near_boundary(s.eval(0.0))
            && src.near_boundary(s.eval(1.0))
    };
    on_bnd.clear();
    on_bnd.extend(lsegs.iter().map(on_boundary));
    let on_bnd: &[bool] = on_bnd;
    // The band is wound clockwise, so its interior lies to the right of
    // travel (Y-down). Probe just inside it, far enough out to clear the
    // index's flattening error.
    let interior_masked = |s: &PathSeg| {
        const H: f64 = 0.05;
        let tan = s.eval(0.5 + H) - s.eval(0.5 - H);
        let len = tan.hypot();
        if len <= 0.0 {
            return true;
        }
        let probe = s.eval(0.5) + tan.turn_90() * (src.eps / len);
        src.filled(probe) == keep_inside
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
            .any(|(s, b)| !*b && leaves_mask(s, src, keep_inside, accuracy));
    if !needs_clip {
        out.extend(l.iter());
        return;
    }

    // Only a band that gets cut needs its exact box. Computing it solves
    // for the extrema of every segment, so it waits until here.
    let lbb = l.bounding_box();
    let cand: Vec<usize> = (0..src.segs.len())
        .filter(|&i| overlaps(src.bboxes[i], lbb, accuracy))
        .collect();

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
    let mut split_segs: Vec<PathSeg> = Vec::new();
    let (split_bnd, split_ok): (Vec<bool>, Vec<bool>);
    let (lsegs, on_bnd, on_bnd_ok): (&[PathSeg], &[bool], &[bool]) =
        if split_at_vertices(lsegs, src, &cand, &mut split_segs) {
            split_bnd = split_segs.iter().map(on_boundary).collect();
            split_ok = split_segs
                .iter()
                .zip(&split_bnd)
                .map(|(s, b)| !*b || interior_masked(s))
                .collect();
            (&split_segs, &split_bnd, &split_ok)
        } else {
            (lsegs, on_bnd, on_bnd_ok)
        };

    let mut lcuts: Vec<Vec<f64>> = alloc::vec![Vec::new(); lsegs.len()];
    let mut scuts: Vec<Vec<f64>> = alloc::vec![Vec::new(); cand.len()];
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
    let lboxes: Vec<Rect> = lsegs.iter().map(control_box).collect();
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
    let probe = 1e-6 * lbb.size().max_side();
    let mut pieces: Vec<PathSeg> = Vec::new();
    for (li, ls) in lsegs.iter().enumerate() {
        if on_bnd[li] {
            if on_bnd_ok[li] {
                pieces.push(*ls);
            }
            continue;
        }
        for piece in split::subdivide_at(ls, &mut lcuts[li]) {
            if src.filled(piece.eval(0.5)) == keep_inside {
                pieces.extend(band_boundary(l.elements(), piece, probe));
            }
        }
    }
    // The fill boundary running through the band closes the clipped loop:
    // forwards for the intersection, backwards for the difference.
    for (ci, &si) in cand.iter().enumerate() {
        for piece in split::subdivide_at(&src.segs[si], &mut scuts[ci]) {
            let m = piece.eval(0.5);
            if crate::orient::winding(l.elements(), m) == 0 {
                continue;
            }
            // Skip the stretch the band already carries as its shared edge.
            if lsegs
                .iter()
                .zip(on_bnd)
                .any(|(s, b)| *b && s.nearest(m, 1e-9).distance_sq <= src.eps * src.eps)
            {
                continue;
            }
            pieces.push(if keep_inside { piece } else { reverse(piece) });
        }
    }

    stitch(&pieces, (accuracy * 16.0).max(1e-9), out);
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
fn leaves_mask(s: &PathSeg, src: &ClipSource, keep_inside: bool, accuracy: f64) -> bool {
    if src.index.is_box_clear(control_box(s), accuracy) {
        return src.filled(s.eval(0.0)) != keep_inside;
    }
    leaves_mask_sampled(s, src, keep_inside, accuracy)
}

/// [`leaves_mask`] without the shortcut: tests all five samples.
fn leaves_mask_sampled(s: &PathSeg, src: &ClipSource, keep_inside: bool, accuracy: f64) -> bool {
    const N: usize = 4;
    (0..=N).any(|i| {
        let p = s.eval(i as f64 / N as f64);
        src.filled(p) != keep_inside && src.index.is_clear_of(p, accuracy * accuracy, None)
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
fn stitch(pieces: &[PathSeg], eps: f64, out: &mut BezPath) {
    let n = pieces.len();
    let mut used = alloc::vec![false; n];
    let mut loop_path = BezPath::new();
    while let Some(start) = (0..n).find(|&i| !used[i]) {
        loop_path.truncate(0);
        let first = pieces[start].start();
        loop_path.move_to(first);
        let mut cur = start;
        loop {
            used[cur] = true;
            append_seg(&mut loop_path, pieces[cur]);
            let end = pieces[cur].end();
            if (end - first).hypot() <= eps {
                break;
            }
            let Some(next) = (0..n).find(|&k| !used[k] && (pieces[k].start() - end).hypot() <= eps)
            else {
                break;
            };
            cur = next;
        }
        loop_path.close_path();
        // Sub-resolution slivers paint nothing but cost segments. Judge them
        // by area alone. A loop of a single curve can be real: a lobe cut
        // off at a crossing is often one cubic.
        if loop_path.elements().area().abs() > eps * eps {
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
            for keep_inside in [true, false] {
                total += 1;
                fast += usize::from(src.index.is_box_clear(control_box(&seg), accuracy));
                assert_eq!(
                    leaves_mask(&seg, &src, keep_inside, accuracy),
                    leaves_mask_sampled(&seg, &src, keep_inside, accuracy),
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
}
