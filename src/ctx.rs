// Copyright 2026 the kurbo-se Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Top-level orchestration: input gating, per-subpath side resolution,
//! solid/dashed dispatch, and the allocation-reusing context.

use alloc::vec::Vec;

use kurbo::{BezPath, Cap, Shape};

use crate::dash;
use crate::expand::{Band, BandParams};
use crate::normalize;
use crate::orient;
use crate::style::{StrokeAlignment, StrokeSide, StrokeStyle};

/// Reusable buffers for repeated stroke expansion. Mirrors kurbo's
/// [`StrokeCtx`](kurbo::StrokeCtx) pattern, which was made public for
/// exactly this purpose.
///
/// Reusing one context across calls lets its buffers keep their capacity.
/// That is the intended usage when animating
/// [`DashStyle::offset`](crate::DashStyle::offset). The supported model is
/// to expand the stroke again on every frame, and the README lists what
/// that costs.
///
/// The context holds the expansion buffers. It also holds the region
/// construction's working storage: the flattened source index, and the
/// offsets and pieces the construction cuts, prunes and stitches. For
/// dashes, it holds the fill they are masked by and each dash's band. A
/// call still allocates some buffers of its own, among them per subpath,
/// in the broad phase of the intersection searches, for the fill probe,
/// and where a dash is cut against the fill. So reuse saves many
/// allocations, not all.
#[derive(Default, Debug)]
pub struct AlignedStrokeCtx {
    input: BezPath,
    left: BezPath,
    right: BezPath,
    scratch: [BezPath; 2],
    sink: BezPath,
    output: BezPath,
    source: crate::region::SourceIndex,
    region: crate::region::RegionWork,
    mask: crate::clip::ClipSource,
    dash: dash::DashWork,
}

impl AlignedStrokeCtx {
    /// A fresh context.
    pub fn new() -> Self {
        Self::default()
    }

    /// The most recently produced fill outline.
    pub fn output(&self) -> &BezPath {
        &self.output
    }
}

/// Expand an aligned stroke into a fill outline.
///
/// Interpret the result with the nonzero winding rule. The crate docs give
/// the geometric conventions and alignment semantics.
///
/// `tolerance` controls the accuracy of curve offsets, joins, and caps. It
/// is also passed to `path`'s [`Shape::path_elements`] conversion. For
/// display purposes `0.25` works well; use smaller values if the result
/// will be scaled up.
///
/// Never panics on degenerate input. Zero width, empty paths, and
/// non-finite coordinates yield an empty path; non-finite parameters
/// additionally `debug_assert`.
pub fn stroke_aligned(path: impl Shape, style: &StrokeStyle, tolerance: f64) -> BezPath {
    let mut ctx = AlignedStrokeCtx::default();
    stroke_aligned_with(path, style, tolerance, &mut ctx);
    core::mem::take(&mut ctx.output)
}

/// Allocation-reusing variant of [`stroke_aligned`].
///
/// The returned reference borrows from `ctx`; the result also stays available
/// via [`AlignedStrokeCtx::output`] until the next call.
pub fn stroke_aligned_with<'a>(
    path: impl Shape,
    style: &StrokeStyle,
    tolerance: f64,
    ctx: &'a mut AlignedStrokeCtx,
) -> &'a BezPath {
    ctx.output.truncate(0);

    // Parameter gates: width == 0 is a valid empty result; negative
    // or non-finite width is a caller bug (debug_assert) but still empty.
    if style.width <= 0.0 || !style.width.is_finite() {
        debug_assert!(
            style.width == 0.0,
            "stroke width must be finite and >= 0, got {}",
            style.width
        );
        return &ctx.output;
    }
    let tolerance = if tolerance.is_finite() {
        tolerance.max(1e-9)
    } else {
        debug_assert!(false, "tolerance must be finite, got {tolerance}");
        1e-3
    };

    normalize::collect_canonical(path.path_elements(tolerance), &mut ctx.input);
    // Input gate: non-finite geometry would propagate NaN into the output.
    if !ctx.input.is_finite() || ctx.input.elements().is_empty() || !representable(&ctx.input) {
        return &ctx.output;
    }

    let probe_scale = ctx.input.control_box().size().max_side();
    let miter_limit = style.miter_limit();
    let width = style.width;
    // A pattern that cannot be used renders solid, and so does one that
    // would cut the path into more dashes than there may be.
    let sanitized_dash = style
        .dash
        .as_ref()
        .and_then(dash::sanitize)
        .filter(|d| dash::within_ceiling(d, ctx.input.elements()));
    // Cut positions only need to be accurate to within rendering tolerance;
    // asking for far more drives the subdivision search to full depth.
    let split_accuracy = tolerance.clamp(1e-4, 0.25);
    // Centered bands don't flip sides across self-intersections; overlaps
    // are winding-additive, kurbo semantics. Skip the splitting machinery.
    let needs_split = !matches!(
        (style.side, style.alignment),
        (Some(StrokeSide::Center), _) | (None, StrokeAlignment::Center)
    );

    let AlignedStrokeCtx {
        input,
        left,
        right,
        scratch,
        sink,
        output,
        source,
        region,
        mask,
        dash: dash_work,
    } = ctx;

    // ---- pass 1: decompose into pieces ----------------------------------
    // A piece is a whole simple subpath. When a subpath self-intersects it
    // is one lobe or strand of it, matching Figma: each lobe resolves its
    // side against the fill, and independent contours add winding instead
    // of cancelling. See `split`.
    struct Piece {
        els: BezPath,
        closed: bool,
        /// Whether its stroke is the solid one: there are no dashes, or one
        /// goes all the way round the closed subpath it is of.
        solid: bool,
        /// True endpoints (open, unsplit or boundary pieces): for cap
        /// assignment under dashing.
        true_start: Option<kurbo::Point>,
        true_end: Option<kurbo::Point>,
        /// Dash units with phase offsets; `None` = dash `els` directly.
        arcs: Option<Vec<crate::split::SplitArc>>,
        /// Crossing vertices of the source subpath (join suppression).
        crossings: alloc::rc::Rc<[kurbo::Point]>,
        /// Which subpath it is of, and whether its split was incomplete; see
        /// [`crate::outline::Contour`].
        source: usize,
        tangled: bool,
        side: StrokeSide,
        fill_side: Option<StrokeSide>,
        /// Whether the fill was found on both its sides.
        within: bool,
        /// Whether its dashes reach to both sides of it.
        two_sided: bool,
    }
    impl Piece {
        fn contour(&self) -> crate::outline::Contour<'_> {
            crate::outline::Contour {
                els: self.els.elements(),
                source: self.source,
                within: self.within,
                tangled: self.tangled,
            }
        }
        /// The closed piece as loops that do not cross themselves, each
        /// running round its own disk clockwise.
        fn disks(&self, accuracy: f64) -> Vec<BezPath> {
            let loops = if self.arcs.is_some() {
                crate::split::simple_loops(self.els.elements(), accuracy)
            } else {
                None
            };
            loops
                .unwrap_or_else(|| alloc::vec![self.els.clone()])
                .iter()
                .map(|l| normalize_orientation(l, orient::own_disk(l.elements())))
                .collect()
        }
    }
    let no_crossings: alloc::rc::Rc<[kurbo::Point]> = alloc::rc::Rc::from(&[][..]);
    let mut pieces: Vec<Piece> = Vec::new();

    for (subpath_ix, subpath) in normalize::subpaths(input.elements()).enumerate() {
        let closed = normalize::is_closed(subpath);

        if normalize::is_zero_length(subpath) {
            // Zero-length subpath: a dot, and only for Center alignment
            // with Round caps on both ends. There is no tangent, so there
            // is no side and no orientation for a square.
            let center = matches!(
                (style.side, style.alignment),
                (Some(StrokeSide::Center), _) | (None, StrokeAlignment::Center)
            );
            if center && style.start_cap == Cap::Round && style.end_cap == Cap::Round {
                let pt = normalize::start_point(subpath);
                output.extend(kurbo::Circle::new(pt, 0.5 * width).path_elements(tolerance));
            }
            continue;
        }

        let solid = sanitized_dash
            .as_ref()
            .is_none_or(|d| closed && dash::goes_round(d, subpath));
        let true_start = (!closed).then(|| normalize::start_point(subpath));
        let true_end = (!closed).then(|| normalize::end_point(subpath));
        let split = if needs_split {
            crate::split::split_self_intersections(
                subpath,
                closed,
                split_accuracy,
                sanitized_dash.is_some(),
            )
        } else {
            None
        };
        match split {
            Some(mut res) => {
                // Distribute arcs to their pieces for dashing.
                let mut arcs_by_piece: Vec<Vec<crate::split::SplitArc>> =
                    (0..res.pieces.len()).map(|_| Vec::new()).collect();
                for arc in res.arcs.drain(..) {
                    if arc.piece_ix < arcs_by_piece.len() {
                        arcs_by_piece[arc.piece_ix].push(arc);
                    }
                }
                let crossings: alloc::rc::Rc<[kurbo::Point]> =
                    alloc::rc::Rc::from(res.crossing_points.as_slice());
                for (piece, arcs) in res.pieces.into_iter().zip(arcs_by_piece) {
                    pieces.push(Piece {
                        closed: piece.closed,
                        solid,
                        els: piece.els,
                        true_start,
                        true_end,
                        arcs: Some(arcs),
                        crossings: crossings.clone(),
                        source: subpath_ix,
                        tangled: res.tangled,
                        side: StrokeSide::Center,
                        fill_side: None,
                        within: false,
                        two_sided: false,
                    });
                }
            }
            None => pieces.push(Piece {
                els: BezPath::from_vec(subpath.to_vec()),
                closed,
                solid,
                true_start,
                true_end,
                arcs: None,
                crossings: no_crossings.clone(),
                source: subpath_ix,
                tangled: false,
                side: StrokeSide::Center,
                fill_side: None,
                within: false,
                two_sided: false,
            }),
        }
    }

    // ---- pass 2: resolve sides ------------------------------------------
    let whole = orient::Fill::new(input);
    // A path that is one closed contour, not crossing itself, fills its
    // own disk: nothing to probe.
    let lone = pieces.len() == 1 && pieces[0].closed && pieces[0].arcs.is_none();
    for piece in &mut pieces {
        let resolved = orient::resolve(
            style.alignment,
            style.side,
            piece.els.elements(),
            piece.closed,
            &whole,
            probe_scale,
            lone,
        );
        piece.side = resolved.side;
        piece.fill_side = resolved.fill_side;
        piece.within = resolved.within;
    }
    // ---- pass 3: expand --------------------------------------------------
    // Closed contours with a one-sided band are built set-theoretically:
    // `Inside(w) = F \ E`, `Outside(w) = D \ F` (Figma's model), where E
    // and D are the erosion and dilation of the fill by w. The emission is
    // therefore the source contours plus the eroded or dilated boundary,
    // wound the other way. Past the local thickness the erosion vanishes
    // and the stroke saturates: it fills the shape instead of folding over
    // itself. See `region`.
    //
    // The winding arithmetic needs the fill expressed with winding +1, so
    // the contours are normalised: outer-like boundaries clockwise, holes
    // counter-clockwise. The filled set is unchanged.
    let mut region_ix: Vec<usize> = pieces
        .iter()
        .enumerate()
        .filter(|(_, p)| p.closed && p.side != StrokeSide::Center)
        .map(|(i, _)| i)
        .collect();
    let mut region_done = alloc::vec![false; pieces.len()];
    // How far from a contour another can lie and still matter to its
    // region at distance `d`: that distance, or as far as its longest
    // miter reaches, and a little for the approximations. Contours whose
    // boxes stay further apart than both reaches are built apart.
    let reach_of = |contour: &BezPath, d: f64| {
        d * longest_miter(contour, style.join, miter_limit) + 2.0 * tolerance
    };
    // A dilation reaches the width out from each contour. An erosion only
    // reads the path within the width of a contour's own fill: half the
    // width from each.
    let apart_by = |into_fill: bool| if into_fill { 0.5 * width } else { width };
    let mut build = RegionBuilder {
        style,
        miter_limit,
        tolerance,
        accuracy: split_accuracy,
        source,
        region,
        left,
        right,
        scratch,
        sink,
    };
    let mut band = BezPath::new();
    // A band has to be wider than what the mask counts as the boundary
    // itself.
    let band_accuracy = split_accuracy.min(0.25 * width);

    // All of that holds for contours that are edges of the fill all the way
    // round. Where they nest in the same direction, cross or coincide, the
    // outline of the fill is worked out first, and the stroke is what lies
    // within reach of the contours on its side of that outline. See
    // `outline`. The lobes of an open subpath are not part of the fill that
    // the closed ones have.
    let (closed_ix, lobe_ix): (Vec<usize>, Vec<usize>) = region_ix
        .iter()
        .partition(|&&i| pieces[i].true_start.is_none());
    // Neighbours that share an edge do no harm to the fill's arithmetic. They
    // do where each contour is taken by itself, and where the stroke is so
    // thin that the offsets of two neighbours cannot be told from the edge
    // between them.
    let thin = width < 4.0 * tolerance;
    let all_solid = region_ix.iter().all(|&i| pieces[i].solid);
    let any_solid = region_ix.iter().any(|&i| pieces[i].solid);
    let outline = if lone {
        None
    } else {
        let strict = thin || style.side.is_some() || (any_solid && !all_solid);
        let contours: Vec<_> = closed_ix.iter().map(|&i| pieces[i].contour()).collect();
        crate::outline::read(&contours, strict)
            // Without its loops the contours have to do.
            .filter(|outline| outline.loops.is_some())
    };
    let mut outline_loops = Vec::new();
    let mut mask_accuracy = split_accuracy;
    let mut mask_look = crate::clip::Look::Quick;
    match (outline, style.side) {
        (None, _) => {}
        // A raw side is a side of each contour, whatever the others do.
        (Some(_), Some(_)) => {
            for &i in closed_ix.iter().filter(|&&i| pieces[i].solid) {
                let disk_side = orient::own_disk(pieces[i].els.elements());
                for disk in pieces[i].disks(split_accuracy) {
                    let inward = disk_side == pieces[i].side;
                    build.one_side(core::slice::from_ref(&disk), inward, width, output);
                }
                region_done[i] = true;
            }
            region_ix.retain(|&i| !region_done[i]);
        }
        (Some(outline), None) => {
            let inside = style.alignment == StrokeAlignment::Inside;
            let mut loops = outline.loops.unwrap_or_default();
            if all_solid {
                let mut ids: Vec<usize> = (0..loops.len()).collect();
                let d = apart_by(inside);
                for group in group_apart(&mut loops, &mut ids, |c| reach_of(c, d)) {
                    build.one_side(&loops[group], inside, width, output);
                }
            }
            // What the outline leaves out: edges with the fill on both
            // sides, for a stroke inside, and with void on both for one
            // outside. Contours that have some are stroked to both sides
            // and masked by the fill, which adds nothing along the edges
            // that are in the outline.
            let mut mask_built = false;
            for (k, &i) in closed_ix.iter().enumerate() {
                let more = if inside {
                    outline.within[k]
                } else {
                    outline.apart[k]
                };
                if !pieces[i].solid {
                    pieces[i].two_sided = more || outline.turns[k];
                    continue;
                }
                region_done[i] = true;
                if (all_solid && !more) || (inside && loops.is_empty()) {
                    continue;
                }
                if !mask_built {
                    mask.rebuild(&loops, band_accuracy * 0.25);
                    mask_built = true;
                }
                for disk in pieces[i].disks(split_accuracy) {
                    band.truncate(0);
                    build.both_sides(core::slice::from_ref(&disk), width, &mut band);
                    if loops.is_empty() {
                        output.extend(band.iter());
                    } else {
                        dash_work.mask_ring(&band, mask, inside, band_accuracy, output);
                    }
                }
            }
            outline_loops = loops;
            mask_accuracy = band_accuracy;
            mask_look = crate::clip::Look::Close;
            region_ix = lobe_ix;
        }
    }

    // The set formulation needs every one-sided closed band to face the
    // fill the same way. Inside/Outside always do. A raw `side` override on
    // a compound path can disagree; each contour then keeps the direct band
    // construction.
    let uniform_fill_side = region_ix
        .iter()
        .filter_map(|&i| pieces[i].fill_side.map(|f| f == pieces[i].side))
        .collect::<Vec<_>>();
    let region_mode = region_ix.iter().any(|&i| pieces[i].solid)
        && uniform_fill_side.len() == region_ix.len()
        && uniform_fill_side.iter().all(|v| *v == uniform_fill_side[0]);

    // The filled region, as closed contours re-wound so the fill is `+1`.
    // Both the solid region construction and the dash mask work from it.
    let mut normalized: Vec<BezPath> = region_ix
        .iter()
        .map(|&i| normalize_orientation(&pieces[i].els, pieces[i].fill_side.unwrap()))
        .collect();

    if region_mode {
        let into_fill = uniform_fill_side[0];
        let mut ids = region_ix.clone();
        let d = apart_by(into_fill);
        let groups = group_apart(&mut normalized, &mut ids, |c| reach_of(c, d));
        let mut mask_built = false;
        for group in groups {
            let members = &ids[group.clone()];
            if members.iter().all(|&i| pieces[i].solid) {
                build.one_side(&normalized[group.clone()], into_fill, width, output);
                for &i in members {
                    region_done[i] = true;
                }
                continue;
            }
            // Some contours here are cut into dashes and some are not. The
            // construction strokes every contour of the fill it is given. So
            // one with a dash all the way round is stroked to both sides by
            // itself, and that is masked by the fill as the dashes beside it
            // are.
            for k in group.filter(|&k| pieces[ids[k]].solid) {
                let own = &normalized[k];
                let own = normalize_orientation(own, orient::own_disk(own.elements()));
                band.truncate(0);
                if !build.both_sides(core::slice::from_ref(&own), width, &mut band) {
                    continue;
                }
                if !mask_built {
                    mask.rebuild(&normalized, band_accuracy * 0.25);
                    mask_built = true;
                }
                dash_work.mask_ring(&band, mask, into_fill, band_accuracy, output);
                region_done[ids[k]] = true;
            }
        }
    }

    // ---- centered set construction ---------------------------------------
    // A centered band's inner boundary inverts once w/2 exceeds the local
    // thickness, and its winding then cancels interior coverage: a circle
    // stroked wider than its diameter grew a hole in the middle. Solid
    // centered bands on closed simple contours are therefore built
    // set-theoretically too. Center(w) = D_{w/2} \ E_{w/2}, the fill
    // dilated minus the fill eroded, which is { p : dist(p, path) ≤ w/2 }
    // exactly. Self-intersecting contours keep kurbo's winding-additive
    // band (a documented limitation). Open subpaths have no fill to erode
    // and keep the direct band as well.
    let center_ix: Vec<usize> = pieces
        .iter()
        .enumerate()
        .filter(|(i, p)| {
            p.solid
                && !region_done[*i]
                && p.closed
                && p.side == StrokeSide::Center
                && crate::split::split_self_intersections(
                    p.els.elements(),
                    true,
                    split_accuracy,
                    false,
                )
                .is_none()
        })
        .map(|(i, _)| i)
        .collect();
    if !center_ix.is_empty() {
        let half = 0.5 * width;
        // The construction reads its contours as a whole fill, of which each
        // is an edge. Where some are not, and where the outline of a hole
        // may be cut into dashes, each is built by itself: what a centered
        // stroke covers does not depend on the other contours.
        let mut by_itself = sanitized_dash.is_some();
        let mut fill_sides: Vec<StrokeSide> = Vec::new();
        if !lone && !by_itself {
            for &i in &center_ix {
                let piece = &mut pieces[i];
                let (side, within) = orient::fill_beside(piece.els.elements(), &whole, probe_scale);
                fill_sides.push(side);
                piece.within = within;
            }
            let contours: Vec<_> = center_ix.iter().map(|&i| pieces[i].contour()).collect();
            by_itself = crate::outline::read(&contours, thin).is_some();
        }
        let mut normalized_c: Vec<BezPath> = center_ix
            .iter()
            .enumerate()
            .map(|(k, &i)| {
                let fill = if lone || by_itself {
                    orient::own_disk(pieces[i].els.elements())
                } else {
                    fill_sides[k]
                };
                normalize_orientation(&pieces[i].els, fill)
            })
            .collect();
        let mut ids = center_ix.clone();
        let groups = if by_itself {
            (0..ids.len()).map(|k| k..k + 1).collect()
        } else {
            group_apart(&mut normalized_c, &mut ids, |c| reach_of(c, half))
        };
        for group in groups {
            let done = &ids[group.clone()];
            // Where there is nothing to emit, fall through to the direct band
            // rather than vanish.
            if !build.both_sides(&normalized_c[group], half, output) {
                continue;
            }
            for &i in done {
                region_done[i] = true;
            }
        }
    }

    // Dashed one-sided bands cannot use the region construction, because
    // the band is cut into dashes first. Each dash is expanded directly and
    // masked by the fill instead; without the mask, a band that does not
    // fit the local geometry escapes it. See `clip`.
    let dashes_left = sanitized_dash.is_some()
        && (0..pieces.len()).any(|i| pieces[i].fill_side.is_some() && !region_done[i]);
    normalized.append(&mut outline_loops);
    let clip_source = dashes_left.then(|| {
        // The mask only has to resolve the fill to within the accuracy the
        // clip itself works at; flattening finer just costs edges.
        mask.rebuild(&normalized, mask_accuracy * 0.25);
        &*mask
    });

    for (ix, piece) in pieces.iter().enumerate() {
        if region_done[ix] {
            continue;
        }
        // Only closed contours have a fill relationship to mask against;
        // an open subpath's side is a convention, not a region.
        let clip = match (clip_source, piece.fill_side) {
            (Some(source), Some(fill_side)) if piece.closed => Some(dash::DashClip {
                source,
                keep_inside: fill_side == piece.side,
                accuracy: mask_accuracy,
                look: mask_look,
            }),
            _ => None,
        };
        let (d_left, d_right) = if piece.two_sided {
            (width, width)
        } else {
            orient::side_distances(piece.side, width)
        };
        let params = BandParams {
            d_left,
            d_right,
            join: style.join,
            miter_limit,
            start_cap: style.start_cap,
            end_cap: style.end_cap,
            tolerance,
            join_thresh: 2.0 * tolerance / (d_left + d_right),
            crossings: &piece.crossings,
            crossing_eps: split_accuracy * 8.0,
            raw_offset: false,
        };

        match (&sanitized_dash, &piece.arcs) {
            (Some(d), None) => dash::expand_dashed_subpath(
                piece.els.elements(),
                piece.closed,
                d,
                params,
                dash::Phase::default(),
                piece.true_start,
                piece.true_end,
                clip,
                dash_work,
                left,
                right,
                scratch,
                output,
            ),
            (Some(d), Some(arcs)) => {
                // Dash split pieces arc by arc, so the pattern phase stays
                // continuous along the original path. Dash caps appear at
                // crossings; the original endpoints keep their real caps.
                for arc in arcs {
                    dash::expand_dashed_subpath(
                        arc.els.elements(),
                        false,
                        d,
                        params,
                        dash::Phase {
                            s0: arc.s0,
                            seam: arc.seam,
                            shares_end: arc.shares_end,
                        },
                        piece.true_start,
                        piece.true_end,
                        clip,
                        dash_work,
                        left,
                        right,
                        scratch,
                        output,
                    );
                }
            }
            (None, _) => {
                let mut band = Band::new(params, left, right, scratch, output);
                if !piece.closed {
                    band.unfold_with(&mut dash_work.folds);
                }
                band.run(piece.els.iter());
            }
        }
    }

    &ctx.output
}

/// Whether the geometry is small enough to compute with.
///
/// This pipeline squares coordinates everywhere — segment lengths, cross
/// products, signed areas, every distance predicate — so a coordinate whose
/// square overflows makes all of them meaningless, and the result would be
/// a confident answer derived from infinities. kurbo's own solvers do not
/// survive it either: measuring an arc length across such a span panics
/// inside its root finder rather than returning. The cutoff is where `x * x`
/// stops being finite, a little over `1e154`, which is far outside any real
/// coordinate system. Paths beyond it are treated like non-finite input and
/// produce an empty outline.
fn representable(path: &BezPath) -> bool {
    let cb = path.control_box();
    [cb.x0, cb.y0, cb.x1, cb.y1]
        .iter()
        .all(|v| (v * v).is_finite())
}

/// Shared setup for the set-theoretic region construction over `normalized`
/// contours, whose fill is re-wound to `+1`. It returns per-contour specs
/// and raw-offset band parameters at offset distance `w`, and rebuilds
/// `index` as the flattened source behind the distance and winding
/// predicates.
///
/// The predicates must see only the participating contours: an open subpath
/// is banded separately (its one-sided band is not a distance set), so its
/// proximity must not prune the region boundary, and its implicit closing
/// chord must not shape the fill. For all-closed paths this equals the whole
/// input (up to orientation, which neither predicate observes). The source
/// is flattened once, finely enough not to eat into the pruning slack.
///
/// `join_thresh` is passed in rather than derived: the two call sites
/// compute it from different quantities (full width vs half).
fn region_setup<'a>(
    normalized: &'a [BezPath],
    w: f64,
    join_thresh: f64,
    style: &StrokeStyle,
    miter_limit: f64,
    tolerance: f64,
) -> (
    Vec<crate::region::ContourSpec<'a>>,
    BandParams<'static>,
    crate::region::IndexPlan<'a>,
) {
    let specs = normalized
        .iter()
        .map(|els| crate::region::ContourSpec {
            els: els.elements(),
            // Normalisation put the fill to the right of travel for every
            // contour, outer boundaries and holes alike.
            fill_side: StrokeSide::Right,
        })
        .collect();
    let plan = crate::region::IndexPlan {
        contours: normalized,
        flat_tol: (w * 1e-3).max(tolerance * 0.1),
        join: style.join,
        miter_limit,
        join_thresh,
        reach: w,
    };
    let base = BandParams {
        d_left: 0.0,
        d_right: 0.0,
        join: style.join,
        miter_limit,
        start_cap: style.start_cap,
        end_cap: style.end_cap,
        tolerance,
        join_thresh,
        crossings: &[],
        crossing_eps: 0.0,
        raw_offset: true,
    };
    (specs, base, plan)
}

/// The region construction with what it takes: the style, and the storage of
/// the context. See [`crate::region`].
struct RegionBuilder<'a> {
    style: &'a StrokeStyle,
    miter_limit: f64,
    tolerance: f64,
    accuracy: f64,
    source: &'a mut crate::region::SourceIndex,
    region: &'a mut crate::region::RegionWork,
    left: &'a mut BezPath,
    right: &'a mut BezPath,
    scratch: &'a mut [BezPath; 2],
    sink: &'a mut BezPath,
}

impl RegionBuilder<'_> {
    /// Append to `out` what lies within `width` of `contours` on one side:
    /// in their fill, or out of it. They are the outline of that fill and
    /// have it on their right.
    fn one_side(&mut self, contours: &[BezPath], into_fill: bool, width: f64, out: &mut BezPath) {
        let kind = if into_fill {
            crate::region::RegionKind::Erosion
        } else {
            crate::region::RegionKind::Dilation
        };
        let loops = self.loops(contours, kind, width, crate::region::Offsets::Own, true);
        if into_fill {
            // F minus the erosion.
            for els in contours {
                out.extend(els.iter());
            }
            for l in loops {
                out.extend(l.reverse_subpaths().iter());
            }
        } else if !loops.is_empty() {
            // The dilation minus F. Without a dilation boundary there is
            // no region at all — emitting bare reversed contours would
            // paint the shape itself.
            for l in loops {
                out.extend(l.iter());
            }
            for els in contours {
                out.extend(els.reverse_subpaths().iter());
            }
        }
    }

    /// Append to `out` what lies within `reach` of `contours` on both sides
    /// of them: their fill dilated less their fill eroded. Returns whether
    /// there was a dilation; if not, `out` is as it was.
    fn both_sides(&mut self, contours: &[BezPath], reach: f64, out: &mut BezPath) -> bool {
        // The dilation's raw offsets and the erosion's are the two sides of
        // one band, so the first call makes both and the second takes its
        // own from it.
        let dilation = self.loops(
            contours,
            crate::region::RegionKind::Dilation,
            reach,
            crate::region::Offsets::Both,
            true,
        );
        // The dilation of nondegenerate geometry always exists.
        if dilation.is_empty() {
            return false;
        }
        // Emit the dilation now: the erosion is built in the same storage.
        for l in dilation {
            out.extend(l.iter());
        }
        let erosion = self.loops(
            contours,
            crate::region::RegionKind::Erosion,
            reach,
            crate::region::Offsets::Kept,
            false,
        );
        for l in erosion {
            out.extend(l.reverse_subpaths().iter());
        }
        true
    }

    /// The boundary of the fill of `contours` eroded or dilated by `reach`.
    /// `fresh` says that the index is of other contours.
    fn loops(
        &mut self,
        contours: &[BezPath],
        kind: crate::region::RegionKind,
        reach: f64,
        offsets: crate::region::Offsets,
        fresh: bool,
    ) -> &[BezPath] {
        let (specs, base, plan) = region_setup(
            contours,
            reach,
            2.0 * self.tolerance / reach.max(1e-12),
            self.style,
            self.miter_limit,
            self.tolerance,
        );
        if fresh {
            // The index is built when the construction first has to cut.
            self.source.invalidate();
        }
        crate::region::region_loops(
            &specs,
            kind,
            self.source,
            &plan,
            reach,
            &base,
            self.accuracy,
            offsets,
            self.left,
            self.right,
            self.scratch,
            self.sink,
            self.region,
        )
    }
}

/// How far the longest miter of the closed `contour` reaches from its
/// corner, in widths: `1 / cos(θ/2)` for a turn of `θ` within the miter
/// limit, and 1 where nothing miters.
fn longest_miter(contour: &BezPath, join: kurbo::Join, miter_limit: f64) -> f64 {
    if join != kurbo::Join::Miter {
        return 1.0;
    }
    let tangents = || contour.segments().map(|seg| crate::expand::tangents(&seg));
    let Some((_, mut t_in)) = tangents().last() else {
        return 1.0;
    };
    let mut longest: f64 = 1.0;
    for (t_out, t_end) in tangents() {
        let (cross, dot) = (t_in.cross(t_out), t_in.dot(t_out));
        let hypot = crate::math::hypot(cross, dot);
        if hypot > 0.0 && 2.0 * hypot < (hypot + dot) * miter_limit * miter_limit {
            longest = longest.max(crate::math::sqrt(2.0 * hypot / (hypot + dot)));
        }
        t_in = t_end;
    }
    longest
}

/// Sort `contours` into groups that cannot touch one another, and `ids`
/// along with them, and return each group's range.
///
/// Two contours share a group if their control boxes, each grown by its
/// `reach`, overlap, directly or through others. Apart, their bands cannot
/// meet, and neither lies inside the other, so each group's region is its
/// own: an outline that needs cutting no longer puts every other shape in
/// the path through the cutting too.
fn group_apart(
    contours: &mut Vec<BezPath>,
    ids: &mut Vec<usize>,
    reach: impl Fn(&BezPath) -> f64,
) -> Vec<core::ops::Range<usize>> {
    let n = contours.len();
    if n < 2 {
        return alloc::vec![0..n];
    }
    let boxes: Vec<kurbo::Rect> = contours
        .iter()
        .map(|c| {
            let reach = reach(c);
            c.control_box().inflate(reach, reach)
        })
        .collect();
    // Merge by box, sweeping in `x`.
    fn find(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let mut parent: Vec<usize> = (0..n).collect();
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| boxes[a].x0.total_cmp(&boxes[b].x0));
    for (k, &i) in order.iter().enumerate() {
        for &j in &order[k + 1..] {
            if boxes[j].x0 > boxes[i].x1 {
                break;
            }
            if boxes[j].y0 <= boxes[i].y1 && boxes[i].y0 <= boxes[j].y1 {
                let (a, b) = (find(&mut parent, i), find(&mut parent, j));
                if a != b {
                    parent[a.max(b)] = a.min(b);
                }
            }
        }
    }
    // Each group in the order of its first contour, its members in theirs.
    let mut keyed: Vec<(usize, usize)> = (0..n).map(|i| (find(&mut parent, i), i)).collect();
    keyed.sort_unstable();
    if keyed[n - 1].0 == keyed[0].0 {
        return alloc::vec![0..n];
    }
    let sorted: Vec<BezPath> = keyed
        .iter()
        .map(|&(_, i)| core::mem::take(&mut contours[i]))
        .collect();
    *ids = keyed.iter().map(|&(_, i)| ids[i]).collect();
    *contours = sorted;
    let mut groups = Vec::new();
    let mut start = 0;
    for k in 1..=n {
        if k == n || keyed[k].0 != keyed[start].0 {
            groups.push(start..k);
            start = k;
        }
    }
    groups
}

/// Re-wind a closed contour so that the filled side lies to the right of
/// travel — i.e. clockwise for outer-like boundaries, counter-clockwise for
/// holes (Y-down). The filled set is unchanged; only the winding numbers are
/// normalised, which is what the region arithmetic needs.
fn normalize_orientation(els: &BezPath, fill_side: StrokeSide) -> BezPath {
    if fill_side == StrokeSide::Left {
        els.reverse_subpaths()
    } else {
        els.clone()
    }
}

/// How one subpath was interpreted by [`stroke_aligned`].
///
/// Returned by [`analyze_subpaths`]; useful for debugging tools and editors
/// that want to display the resolved side, orientation, or degeneracy of
/// each subpath without re-deriving the crate's conventions.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct SubpathInfo {
    /// Whether the subpath is closed (contains a `ClosePath`).
    pub closed: bool,
    /// Whether the subpath is degenerate (no band geometry; at most a dot).
    pub zero_length: bool,
    /// Signed area (positive = clockwise in Y-down); `0.0` for open subpaths.
    pub area: f64,
    /// The geometric side the band was placed on.
    pub side: StrokeSide,
    /// The subpath's start point.
    pub start: kurbo::Point,
}

/// Report how each subpath of `path` resolves under `style`.
///
/// Runs the same canonicalization and side-resolution logic as
/// [`stroke_aligned`] (winding probe included) without expanding anything.
///
/// Granularity: one entry per *input subpath*. A self-intersecting subpath
/// is reported once, with the side its unsplit contour resolves to;
/// [`stroke_aligned`] itself goes on to split such a subpath at its
/// crossings and re-resolve each lobe against the fill independently.
pub fn analyze_subpaths(
    path: impl Shape,
    style: &StrokeStyle,
    tolerance: f64,
) -> alloc::vec::Vec<SubpathInfo> {
    let tolerance = if tolerance.is_finite() {
        tolerance.max(1e-9)
    } else {
        1e-3
    };
    let mut input = BezPath::new();
    normalize::collect_canonical(path.path_elements(tolerance), &mut input);
    let mut infos = alloc::vec::Vec::new();
    if !input.is_finite() || !representable(&input) {
        return infos;
    }
    let probe_scale = input.control_box().size().max_side();
    let whole = orient::Fill::new(&input);
    for subpath in normalize::subpaths(input.elements()) {
        let closed = normalize::is_closed(subpath);
        let zero_length = normalize::is_zero_length(subpath);
        let area = if closed { subpath.area() } else { 0.0 };
        let side = orient::resolve_side(
            style.alignment,
            style.side,
            subpath,
            closed,
            &whole,
            probe_scale,
        );
        infos.push(SubpathInfo {
            closed,
            zero_length,
            area,
            side,
            start: normalize::start_point(subpath),
        });
    }
    infos
}

/// Blanket convenience so any [`Shape`] can be stroked directly:
/// `shape.stroke_aligned(&style, tolerance)`.
pub trait StrokeAlignExt: Shape {
    /// Expand this shape's aligned stroke into a fill outline
    /// (see [`stroke_aligned`]).
    fn stroke_aligned(&self, style: &StrokeStyle, tolerance: f64) -> BezPath
    where
        Self: Sized,
    {
        stroke_aligned(self, style, tolerance)
    }
}

impl<T: Shape> StrokeAlignExt for T {}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::style::{DashStyle, StrokeAlignment};
    use core::f64::consts::PI;
    use kurbo::{Circle, Join, Rect, Stroke, StrokeOpts, stroke};

    const TOL: f64 = 1e-4;

    fn circle() -> Circle {
        Circle::new((100.0, 100.0), 50.0)
    }

    /// Analytic ring areas for a circle: the strongest cheap oracle we have
    /// (no corners ⇒ no winding>1 pockets ⇒ raw signed area is meaningful).
    #[test]
    fn circle_ring_areas_analytic() {
        let c = circle();
        let (r, w) = (50.0, 10.0);
        for (alignment, expected) in [
            (StrokeAlignment::Inside, PI * (r * r - (r - w) * (r - w))),
            (StrokeAlignment::Outside, PI * ((r + w) * (r + w) - r * r)),
            (
                StrokeAlignment::Center,
                PI * ((r + w / 2.0) * (r + w / 2.0) - (r - w / 2.0) * (r - w / 2.0)),
            ),
        ] {
            let style = StrokeStyle::new(w).with_alignment(alignment);
            let out = stroke_aligned(c, &style, TOL);
            let area = out.area().abs();
            assert!(
                (area - expected).abs() < 2.0,
                "{alignment:?}: area {area:.3} vs analytic {expected:.3}"
            );
        }
    }

    /// Inside stroke never leaves the source circle; outside never enters.
    #[test]
    fn circle_containment_by_bbox() {
        let c = circle();
        let style = StrokeStyle::new(10.0).with_alignment(StrokeAlignment::Inside);
        let out = stroke_aligned(c, &style, TOL);
        let bb = out.bounding_box();
        let cb = c.bounding_box();
        assert!(
            cb.contains_rect(bb),
            "inside stroke bbox {bb:?} escapes source {cb:?}"
        );

        let style = StrokeStyle::new(10.0).with_alignment(StrokeAlignment::Outside);
        let out = stroke_aligned(c, &style, TOL);
        let bb = out.bounding_box();
        // The outside ring's inner boundary is the circle; its bbox is the
        // outset bbox.
        let expected = cb.inflate(10.0, 10.0);
        assert!((bb.x0 - expected.x0).abs() < 0.01 && (bb.x1 - expected.x1).abs() < 0.01);
    }

    /// Reversing winding must not change Inside/Outside output.
    #[test]
    fn reversal_invariance() {
        let path = circle().to_path(1e-9);
        let reversed = path.reverse_subpaths();
        for alignment in [StrokeAlignment::Inside, StrokeAlignment::Outside] {
            let style = StrokeStyle::new(10.0).with_alignment(alignment);
            let a = stroke_aligned(&path, &style, TOL);
            let b = stroke_aligned(&reversed, &style, TOL);
            assert!(
                (a.area().abs() - b.area().abs()).abs() < 1e-6,
                "{alignment:?}: area changed under reversal"
            );
            let (ba, bb) = (a.bounding_box(), b.bounding_box());
            assert!(
                (ba.x0 - bb.x0).abs() < 1e-6
                    && (ba.y0 - bb.y0).abs() < 1e-6
                    && (ba.x1 - bb.x1).abs() < 1e-6
                    && (ba.y1 - bb.y1).abs() < 1e-6
            );
        }
    }

    /// Center + solid agrees with `kurbo::stroke` by area on curves and lines.
    #[test]
    fn center_parity_with_kurbo() {
        let c = circle().to_path(1e-9);
        let style = StrokeStyle::new(8.0)
            .with_join(Join::Round)
            .with_caps(Cap::Round);
        let ours = stroke_aligned(&c, &style, TOL);
        let kurbo_stroke = Stroke::from(&style);
        let theirs = stroke(c.iter(), &kurbo_stroke, &StrokeOpts::default(), TOL);
        assert!(
            (ours.area().abs() - theirs.area().abs()).abs() < 1.0,
            "ours {} vs kurbo {}",
            ours.area().abs(),
            theirs.area().abs()
        );
    }

    /// Rect inside stroke stays inside; hole of a donut strokes into the ring.
    #[test]
    fn rect_and_donut_inside() {
        let rect = Rect::new(0.0, 0.0, 100.0, 60.0);
        let style = StrokeStyle::new(8.0).with_alignment(StrokeAlignment::Inside);
        let out = stroke_aligned(rect, &style, 0.1);
        assert!(!out.is_empty());
        assert!(rect.bounding_box().contains_rect(out.bounding_box()));

        // Donut: outer 100×60, hole 40×20 in the middle, opposite winding.
        let mut donut = rect.to_path(1e-9);
        let hole = Rect::new(30.0, 20.0, 70.0, 40.0)
            .to_path(1e-9)
            .reverse_subpaths();
        donut.extend(hole.iter());
        let out = stroke_aligned(&donut, &style, 0.1);
        // The hole's inside stroke goes outward from the hole: the outline
        // must extend beyond the hole rect but stay within the outer rect.
        let bb = out.bounding_box();
        assert!(rect.bounding_box().contains_rect(bb));
        // Points just outside the hole (in the ring, within 8px) are covered.
        for probe in [(25.0, 30.0), (75.0, 30.0), (50.0, 15.0), (50.0, 45.0)] {
            assert!(
                out.winding(probe.into()) != 0,
                "ring point {probe:?} not covered by the hole's inside stroke"
            );
        }
        // The hole interior is untouched.
        assert_eq!(out.winding((50.0, 30.0).into()), 0);
    }

    /// Degenerate inputs: no panics, empty or finite output.
    #[test]
    fn degenerate_inputs_no_panic() {
        let style = StrokeStyle::new(4.0);
        // Zero width.
        let z = StrokeStyle::new(0.0);
        assert!(stroke_aligned(circle(), &z, TOL).is_empty());
        // Empty path.
        assert!(stroke_aligned(BezPath::new(), &style, TOL).is_empty());
        // Non-finite coordinates.
        let mut bad = BezPath::new();
        bad.move_to((0.0, 0.0));
        bad.line_to((f64::NAN, 5.0));
        assert!(stroke_aligned(&bad, &style, TOL).is_empty());
        // Single point subpath, butt caps: nothing.
        let mut dot = BezPath::new();
        dot.move_to((5.0, 5.0));
        dot.line_to((5.0, 5.0));
        assert!(stroke_aligned(&dot, &style, TOL).is_empty());
        // Same, center + round caps: a dot.
        let dotted = StrokeStyle::new(4.0).with_caps(Cap::Round);
        let out = stroke_aligned(&dot, &dotted, TOL);
        assert!(
            (out.area().abs() - PI * 4.0).abs() < 0.01,
            "area {}",
            out.area()
        );
        // But not for one-sided alignment (no tangent ⇒ no side).
        let sided = dotted.clone().with_alignment(StrokeAlignment::Inside);
        assert!(stroke_aligned(&dot, &sided, TOL).is_empty());
    }

    /// Dashed inside stroke on a rect: stays inside, dashes are separate.
    #[test]
    fn dashed_inside_rect() {
        let rect = Rect::new(0.0, 0.0, 100.0, 60.0);
        let style = StrokeStyle::new(6.0)
            .with_alignment(StrokeAlignment::Inside)
            .with_dash(DashStyle::new(12.0, 8.0));
        let out = stroke_aligned(rect, &style, 0.1);
        assert!(!out.is_empty());
        assert!(rect.bounding_box().contains_rect(out.bounding_box()));
        // Unusable patterns fall back to solid.
        let solid_style = StrokeStyle::new(6.0).with_alignment(StrokeAlignment::Inside);
        let bad = solid_style
            .clone()
            .with_dash(DashStyle::from_pattern([0.0, 0.0]));
        let a = stroke_aligned(rect, &bad, 0.1);
        let b = stroke_aligned(rect, &solid_style, 0.1);
        assert_eq!(a.elements(), b.elements());
    }

    /// Zero-length dashes with round dash caps become dots.
    #[test]
    fn zero_dash_dots() {
        let mut line = BezPath::new();
        line.move_to((0.0, 0.0));
        line.line_to((30.0, 0.0));
        let style = StrokeStyle::new(4.0)
            .with_dash(DashStyle::from_pattern([0.0, 10.0]).with_cap(Cap::Round));
        let out = stroke_aligned(&line, &style, TOL);
        // Dots at s = 0, 10, 20, 30 ⇒ 4 circles of radius 2.
        let area = out.area().abs();
        assert!(
            (area - 4.0 * PI * 4.0).abs() < 0.05,
            "expected 4 dots, area {area}"
        );
    }
}
