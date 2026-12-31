# kurbo-se — stroke extensions for kurbo

The feature set of Figma's stroke panel on top of [kurbo]'s public API:
stroke alignment (inside / center / outside), independent start and end
caps, dash caps, and dashed aligned strokes. The output is a fill outline.

kurbo-se is not a fork. It depends on unmodified kurbo from crates.io and
re-exports it as `kurbo_se::kurbo`, so its `BezPath` is the same type your
renderer already consumes. With [vello], the output feeds `Scene::fill`
directly.

By [Nursultan Akim](https://github.com/ninsent) ·
[github.com/ninsent/kurbo-se](https://github.com/ninsent/kurbo-se)

```rust
use kurbo_se::{StrokeStyle, StrokeAlignment, stroke_aligned};
use kurbo_se::kurbo::{Rect, Shape};

let shape = Rect::new(0.0, 0.0, 100.0, 60.0);
let style = StrokeStyle::new(8.0).with_alignment(StrokeAlignment::Inside);
let outline = stroke_aligned(shape, &style, 0.1);
// Fill `outline` with the nonzero winding rule.
```

| | | |
|---|---|---|
| ![inside-aligned star](https://raw.githubusercontent.com/ninsent/kurbo-se/main/docs/sandbox-star-inside.png) | ![dashed outside donut](https://raw.githubusercontent.com/ninsent/kurbo-se/main/docs/sandbox-donut-dashed.png) | ![saturated star](https://raw.githubusercontent.com/ninsent/kurbo-se/main/docs/sandbox-star-saturated.png) |
| inside-aligned, miter | donut, outside + dashed, round dash caps | past the local thickness the inside stroke saturates |
| ![bowtie outside](https://raw.githubusercontent.com/ninsent/kurbo-se/main/docs/sandbox-bowtie-outside.png) | ![figure-eight outside](https://raw.githubusercontent.com/ninsent/kurbo-se/main/docs/sandbox-figure-eight-outside.png) | ![sharp wedge](https://raw.githubusercontent.com/ninsent/kurbo-se/main/docs/sandbox-wedge-clip.png) |
| self-intersecting: outside never enters the fill | crossing lobes merge into one outside band | a thin wedge fills solid |

## Feature scope (Figma's stroke panel)

| Parameter | Values | Notes |
|---|---|---|
| `width` | `f64 ≥ 0` | `0` yields an empty path; negative or non-finite yields empty and `debug_assert`s |
| `alignment` | `Center` \| `Inside` \| `Outside` | resolved per subpath, hole-aware (see below) |
| `side` | `Option<Left \| Center \| Right>` | raw geometric override; bypasses alignment |
| `join` | `kurbo::Join` (Miter/Bevel/Round) | reused, not redefined |
| `miter_angle` | `0..=180` degrees | corner angle at or below which miters bevel; `limit = 1/sin(angle/2)`; conversions are exported |
| `start_cap`/`end_cap` | `kurbo::Cap` (Butt/Round/Square) | independent per end, open subpaths |
| `dash.pattern` | arbitrary `&[f64]` | even indices are dashes, odd are gaps; odd-length lists read doubled (SVG); unusable patterns render solid instead of panicking, and so does one that would cut the path into more than `MAX_DASHES` (100,000) dashes |
| `dash.offset` | any finite `f64` | normalized like `stroke-dashoffset`; animating it is a supported use case |
| `dash.cap` | `kurbo::Cap` | for dash-created edges; true endpoints keep the start/end caps; zero-length dashes render as dots (Round/Square) |
| `tolerance` | `f64` | applied everywhere, including join and cap arcs; `0.25` suits display |

Width profiles are out of scope.

## Semantics

- Output contract: a fill outline for the nonzero winding rule. The outline
  self-overlaps by design (inner joins, cusps, 180° turns). Nonzero cancels
  the overlaps; even-odd shows artifacts.
- Conventions: Y-down coordinates. The unit normal `t̂.turn_90()` points
  right of travel. Positive signed area means clockwise, as in kurbo.
- Closed contours are set-defined, matching Figma:
  `Inside(w) = { p ∈ F : dist(p, path) ≤ w }` and
  `Outside(w) = { p ∉ F : dist(p, path) ≤ w }`, where `F` is the filled
  region of the whole path. An inside stroke never leaves the fill and an
  outside stroke never enters it, at any width. A width beyond the local
  thickness saturates: the shape fills completely instead of the band
  folding over itself.
- Holes and compounds: a donut's hole strokes into the ring, not into the
  void. Winding direction of the input never changes what `Inside` means.
- Centered strokes on closed simple contours are set-defined too:
  `Center(w) = { p : dist(p, path) ≤ w/2 }`, the fill dilated by `w/2`
  minus the fill eroded by `w/2`. Past the local thickness the band
  saturates instead of the inverted inner boundary punching a hole. A
  circle stroked wider than its diameter stays a solid disc.
- Joins: the definitions above describe round joins. Miter and bevel
  joins differ only near corners. A miter reaches past `w` into a corner,
  and a bevel cuts across it. So with bevel joins the band reaches less
  far into a concave corner, and a shape whose middle lies beyond its
  concave corners saturates at a larger width. For a star whose inner
  corners turn by 70°, bevel joins need about 1.22 times the width that
  round joins need.
- Self-intersecting contours (bowtie, figure-eight) are split at their
  crossings. Each lobe resolves against the fill on its own.
- Edges inside the fill are part of the path like any other: a contour
  nested in another of the same direction, the overlap of two shapes in one
  path, the pentagon in a pentagram. A centered stroke draws them, as SVG
  does. An inside stroke has fill on both sides of such an edge and goes `w`
  to each, and an outside stroke has nothing to do there. Dashes follow the
  same rule. So a letter drawn from overlapping parts shows the edges of
  its parts. To stroke only its outline, unite the parts first.
- Open subpaths: inside/outside is geometrically undefined there. kurbo-se
  maps `Inside` to the right of travel and `Outside` to the left, following
  the SVG Strokes draft, and `side` sets it explicitly. Open subpaths are
  banded independently of the closed contours' region construction. A
  nearby open subpath never carves into a closed contour's band; overlaps
  add under nonzero winding.
- Bands of dashes and of open subpaths, on one side: the band is what the
  path's normals cover on their way out to the width. Where the path curves
  more tightly than the band is wide, the normals cross at the center of
  curvature and go on past it, and the band has no hole there.
- Dashing order: the side is resolved from the undashed subpath. Dashes are
  cut from the original centerline, so their lengths do not change with
  alignment. Each dash is then expanded on its own and masked by the fill,
  so a dashed inside stroke stays inside and a dashed outside stroke stays
  outside even where the band is wider than the local geometry. Closed
  contours seam-merge: a dash across the seam stays one piece, and
  animating `dash.offset` never pops.
- Dash edges at corners: kurbo and SVG stroke each dash as a run of its
  own, so a corner's join appears whole the moment a dash reaches past the
  vertex, and the dash cap turns to the new direction at once. kurbo-se
  makes that continuous: near a corner, a dash edge is a straight cut
  across the stroke. The cut stays square to the path until its inner end
  reaches the corner's inner point, where the inner edges meet. It turns
  about that point, eased, with its outer end going round the join, and
  leaves square to the next segment. Where the inner edge is the path
  itself, as for an outside stroke at a convex corner, that point is the
  vertex: the dash's end on the path waits there while the cut turns, then
  catches up. The dash is always exactly a stretch of the solid stroke, so
  no gaps open and nothing leans out. A round cap on a turning cut is the
  half circle about the stroke's middle, turned with the cut, though a
  round end mostly turns no cut (see below). At needle-sharp corners,
  where the inner edges meet more than one and a half widths from the
  vertex, a dash stays the independent run, as does any dash with both
  edges outside every corner's window.
  Square dots turn with the path through a corner.
- Square dash caps are the stroke's own extension: a dash with square
  caps is the dash half a width longer at each end, butt. On a straight
  stretch that is the usual square cap. On a curve and round a corner the
  cap follows the stroke, where SVG's sticks straight out. Past the end of
  an open path it carries on straight. Zero-length dashes stay squares.
- Round dash caps: on a centered stroke the dash turns no cut at round
  joins and bevels, and its round ends follow the path through the
  corner. A cap within reach of a bevel stops at the bevel's edge. At a
  miter a round end goes into the corner: it keeps its shape and goes
  straight on, the miter's far edge cuts off what reaches past it until
  only the corner's point is left, and then the end comes out along the
  next segment, round again. The miter is whole for as long as a dash is
  on it. A one-sided stroke does the same where it lies on the outside
  of the turn, and on the inside of a turn between straight segments,
  where the point it fills is the path's own corner, whatever the join.
  At its other corners a one-sided round end pivots, with the half
  circle on the cut. The dash never reaches outside the solid stroke.
- Exact shared boundary: for one-sided strokes the boundary at distance 0
  is the source path, element for element.

## Performance

Measured on an Apple-silicon laptop at tolerance 0.25 (criterion,
release):

| Case | time |
|---|---|
| 10-point star (lines), inside, solid | 2.8 µs |
| circle (62 segs), center, solid | 18 µs (kurbo's native stroker: 4.6 µs) |
| circle (62 segs), inside, solid | 14 µs |
| circle, inside, dashed + round dash caps | 32 µs (26 µs with a reused context) |
| donut (124 segs, hole), inside, solid | 36 µs |
| 40-cubic wavy path, inside, solid | 59 µs |
| 40-cubic wavy path, inside, dashed | 61 µs |
| 750-tooth gear, inside, width 8 | 5.4 ms (round joins: 8.9 ms) |
| circle drawn as 4,000 tiny lines, inside, width 4 | 0.57 ms |
| raw freehand trace (2,000 points), inside, width 3 | 91 µs |
| organic blob (800 cubics), inside, width 8 | 157 µs |
| plate with 64 round holes, inside, width 4 | 448 µs |
| braid crossing itself 161 times (998 lines), outside, width 6 | 3.3 ms |

Run-to-run variation on a laptop is about 5%, so treat these as
magnitudes rather than exact figures. `cargo bench --bench workloads`
runs these cases and many more.

Solid centered strokes on closed contours use the same set construction as
one-sided ones; that is what keeps an over-wide circle solid. Its two
regions, the fill dilated and the fill eroded, take their offsets from one
run of a band over the contours, each curve offset on both sides at once.
Centered strokes on open subpaths and all dashed centered strokes keep the
direct band, which offsets both sides of a curve at once as well, as
kurbo's stroker has since 0.13.2. kurbo's stroker is still ahead there:
one and a half times as fast on the circle left open, and a tenth faster
on a wavy path of tight S-curves. One-sided strokes pay for the region
construction, but most outlines take a short way through it. The offsets
are cut at their inner corners where they cross, and when nothing else
crosses them — most outlines at ordinary widths — each offset loop is
settled whole against the contours themselves: no index, no cutting,
pruning or stitching. Contours too far apart to reach each other are
built apart. A rectangle takes 1.4 µs, a rounded rectangle 2.5, and 200
small shapes in a batch 0.51 ms, and the cost grows in step with the
number of corners: 0.2 µs each, for 250 or for 16,000. Degenerate widths
(an offset collapsing to a point at `w = r`, two offsets coinciding at
half a ring's thickness) are guarded, and cost tens of microseconds at
most. A rounded rectangle stroked by its corner radius, where every
corner's offset collapses, takes 3 µs. Dashed one-sided strokes also mask
each dash against the fill; the mask short-circuits wherever the band
leaves the fill by less than `tolerance`, so the usual cost is a per-dash
scan, not a Boolean. Dashes are cut by the crate's own dasher, which
measures each curve once and then places every dash edge on it exactly:
on curves that is several times faster than `kurbo::dash`, and on
polylines its dashes are `kurbo::dash`'s to the bit. A dash on a straight
stretch costs about 50 ns. One with an edge beside a corner is cut to
pivot round it, for about 0.4 µs more: a chart line of 1,000 points whose
dashes mostly end beside a corner takes 145 µs.

Re-expanding per frame (an animated `dash.offset`, for example) is the
supported model; there is no caching layer to manage. Use
[`stroke_aligned_with`] with a reused [`AlignedStrokeCtx`], like kurbo's
own `StrokeCtx`. It keeps the expansion buffers and the working storage of
the region construction and the dash mask, so animated and batched
strokes allocate little: 200 small shapes stroke 18% faster through one
context than through a new one each. From one stroke of a path to the
next it also keeps what does not depend on the dash offset: the flattened
fill, the measures of the path's curves, and the fitted offsets of its
long gentle curves. The outline is the same through a kept context as
through a new one.

## Renderer integration

kurbo-se expands strokes on the CPU. So does vello for every dashed stroke
(see *GPU-friendly Stroke Expansion*, §9.3). `examples/vello-demo` renders
inside/center/outside stars plus an animated dashed ring headlessly:

![vello demo](https://raw.githubusercontent.com/ninsent/kurbo-se/main/docs/vello-demo.png)

Measured there: over 120 frames at 900×620, scene build including all
stroke expansion averages 0.034 ms; the full GPU frame averages 1.6 ms.
For plain centered solid strokes at moderate widths you can skip kurbo-se
at render time: `kurbo::Stroke::from(&style)` converts. The conversion is
lossy — alignment and dash caps have no kurbo equivalent — and kurbo's
stroker folds over itself past the local thickness, which the centered set
construction here avoids. The impl documents the details.

## Relationship to kurbo

kurbo-se reuses kurbo's public machinery: `offset_cubic` (the
error-controlled, cusp-aware offsetter), `Join`/`Cap`, and the subpath
plumbing. It reimplements what is private: join and cap emission,
generalized from kurbo's symmetric stroker to independent per-side
distances, plus robust endpoint tangents and collinear-cubic handling. Two
public pieces are ported rather than called: `dash`, to measure curves
faster, and the cutting of circular arcs, so that the `libm` feature draws
the same arcs on every target. The geometry conventions match kurbo's
exactly. kurbo is dual-licensed Apache-2.0/MIT by the Kurbo Authors; this
crate follows both the license and, gratefully, the design.

## Known limitations

- Boundary band: classification within roughly one tolerance of
  `dist = w` is approximate. The offset curve, the flattened distance
  index, and the cut positions each carry tolerance-scale error. Region
  membership is exact everywhere else. A region component thinner than
  that band everywhere (the sliver annulus of a donut stroked at exactly
  half its ring thickness) collapses to clean saturation rather than
  rendering as sub-tolerance fuzz.
- Self-intersecting contours, centered: centered strokes keep kurbo's
  winding-additive band on self-intersecting contours, because splitting
  them would change moderate-width output away from kurbo/SVG parity. At
  extreme widths their inverted inner boundaries can still cancel.
- Dashes on interleaved self-intersections: a contour whose crossings nest
  irregularly (a pretzel) decomposes only partially into the pieces its
  dashes are cut on. They keep to their side of the fill.
- Dashed strokes at extreme widths: dashes are expanded as open bands and
  masked by the fill. A dash on one side paints all that its normals reach
  within the width, also past the path's center of curvature, so where the
  shape is thinner than the weight, or curves more tightly than it, the
  dash covers it. It does not saturate the way solid closed contours do:
  what lies past a dash's two ends stays unpainted, so neighbouring dashes
  do not merge into a solid fill.
- Centered dashes and centered open strokes at extreme widths: they keep
  the band kurbo's stroker makes, which past the path's radius of curvature
  cancels itself on the inside of the turn. A circle of radius 60 with one
  dash nearly all the way round, centered and 200 wide, lacks 6% of its
  paint, about the middle, as it does with kurbo.
- Dash masking is tolerance-driven: a dash band that leaves the fill by
  less than `tolerance` is left alone. On any convex curve every cap pokes
  out by a fraction of the local sagitta. A finer tolerance tightens the
  mask.
- Dashes much shorter than the stroke is wide, on tightly curved paths,
  can still flicker at corners as the offset moves: both edges of such a
  dash turn through the same corner at once.
- Dash phase restarts at each subpath (kurbo `stroke_with` semantics);
  browsers continue it across subpaths.
- Coordinate magnitude: this pipeline squares coordinates throughout, so a
  path whose coordinates do not survive squaring — beyond roughly `1e154` —
  is treated like non-finite input and yields an empty outline. Real
  coordinate systems are nowhere near that.
- Dashing cost is the path length divided by the pattern period, so a very
  long path with a very short pattern produces correspondingly many dashes.
  That work is real, not a defect, but it is worth knowing before dashing a
  path that spans millions of units with a ten-unit pattern.
- Raw `Shape::area` on stroke outlines over-counts self-overlap pockets.
  Measure regions by winding, not by summed signed area.

## Sandbox

`sandbox/` hosts an interactive wasm playground (Vite + plain SVG) with a
Figma-style panel, a gallery of pathological shapes, debug layers
(even-odd x-ray, direction and orientation badges, miter-fallback markers)
and a native-SVG overlay as a center-stroke oracle. See
[sandbox/README.md](sandbox/README.md).

## Features

- `std` (default): float functions from the standard library.
- `libm`: `no_std` support; an allocator is still required.
- `serde`: Serialize/Deserialize for the style types.

MSRV: Rust 1.85. No `unsafe`.

## Credits

Written by Nursultan Akim — <contact@nursultan.me> ·
<https://github.com/ninsent/kurbo-se>

Built on [kurbo] by Raph Levien and the Kurbo Authors. kurbo's offset
engine and path plumbing do the heavy lifting here, the dasher is a port of
kurbo's, and this crate follows kurbo's geometric conventions exactly.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or
  <http://www.apache.org/licenses/LICENSE-2.0>)
- MIT license ([LICENSE-MIT](LICENSE-MIT) or
  <http://opensource.org/licenses/MIT>)

at your option — the same dual licence as kurbo.

Unless you explicitly state otherwise, any contribution intentionally
submitted for inclusion in this crate by you, as defined in the Apache-2.0
licence, shall be dual licensed as above, without any additional terms or
conditions.

[kurbo]: https://github.com/linebender/kurbo
[vello]: https://github.com/linebender/vello
[`stroke_aligned_with`]: https://docs.rs/kurbo-se/latest/kurbo_se/fn.stroke_aligned_with.html
[`AlignedStrokeCtx`]: https://docs.rs/kurbo-se/latest/kurbo_se/struct.AlignedStrokeCtx.html
