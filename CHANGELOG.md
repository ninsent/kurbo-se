# Changelog

This changelog follows <https://keepachangelog.com/en/>.

## 0.3.2 (2026-12-31)

Strokes follow their definition on paths whose contours are not the
outline of their fill, and dashes do where the stroke is wide. The API is
unchanged. On paths where every contour is an edge of the fill, which is
nearly all of them, solid strokes of closed contours paint what they did,
nearly all of them to the bit. Dashes there, and open paths stroked on one
side, change where the fixes below say so.

Letters drawn from overlapping parts can look different. Inside and
centered strokes now show the edges of the parts within the letter, as in
Inter's `4`, where they were partly missing before. To stroke only a
letter's outline, unite its parts first.

### Fixed

- A contour nested in another of the same direction is stroked. The region
  construction knows a contour as the edge between fill and void, and this
  one has the fill on both sides. Centered it had no band at all, and
  inside and outside painted it solid: the coin in the middle of a banknote
  icon vanished. The same went for the stretch of a contour that lies
  inside another one it crosses, for the double-wound middle of a
  pentagram, and for contours that share an edge in the same direction or
  lie on top of each other. The outline of the fill is now worked out
  where contours meet, and strokes inside and outside are built from it.
  An edge inside the fill is part of the path still: a centered stroke
  draws it, as SVG does, and an inside stroke goes its width to either
  side. So a letter drawn from overlapping parts shows their edges, where
  they were partly missing before; unite the parts first to stroke only
  its outline. Over 45 shapes, most of them such, at three widths and three
  alignments, 177 of 405 strokes had points painted wrongly, and now 2
  have, by a sliver.
- Dashes go by the same outline. On an edge inside the fill an inside
  stroke's dashes reach to both sides, like the solid stroke, where they
  had one. A dash on a contour that crosses another keeps to its side of
  the fill beyond the crossing.
- `StrokeStyle::side` is a side of each contour, whatever the others do.
  On nested and crossing contours the path was stroked as if inside or
  outside were meant.
- Strokes thinner than twice the tolerance no longer fill two shapes that
  share part of an edge.
- Overlapping dots of a dash pattern with zero-length dashes are masked by
  the fill. Two dots that touched were taken for the two loops of a ring,
  which passed as it was.
- A dash that goes all the way round a closed contour stays on its side of
  the fill at any width. Such a dash is the last frame of a stroke drawing
  itself on. It was expanded as a ring of its own that nothing masked, so
  past the local thickness it left the fill on the far side: a circle of
  radius 40 stroked 100 wide inside had 6,200 units² painted outside it,
  and most of its own disk left empty. It now takes the solid stroke's
  construction, and is the solid stroke element for element where the path
  is a single contour. Where the path's other contours are still cut into
  dashes, as while a donut draws itself on, it is masked by the fill as
  they are. A dash that falls short of the contour's length by a rounding
  error counts as going round.
- A dash wide enough to go over a hole leaves the hole open. The mask looked
  at where the dash's edge meets the fill's, and an edge that passes the
  hole by does not meet it, so the hole was painted.
- A dash that covers most of a closed contour keeps its stroke when the
  stroke is wide. Both ends of such a dash can be going round the same
  corner. The cut that ends the dash there looked for its place along the
  whole outer edge of the dash, met the edge's first pass of that corner,
  where the dash starts, and cut off everything in between. A rectangle of
  160 by 100 stroked outside, with a dash 480 long, painted 10,700 units² at
  width 20 and 255 at width 30, and with round dash caps the scrap that was
  left could lie on the wrong side of the fill. These are the frames just
  before a stroke that draws itself on closes. A cut now only looks along
  the stretch of the edge in its own corner. Inside, outside and centered
  strokes all had the fault, but for round dash caps on a centered stroke,
  which turn no such cut. A short dash whose outline folds back past its
  own end, as at a corner between tight curves, lost paint the same way.
- A dash wider than its path's radius of curvature has no hole. Past the
  center of curvature the edge of the band turns inside out, and the
  winding of what lies beyond cancelled the band's own wherever a dash was
  long enough for the two to meet. A circle of radius 60 stroked 110 wide
  inside, with a dash 371 of its 377 round, painted 3,650 units² of the
  11,260 the dash covers, and 125 wide, where the mask cuts the band as
  well, 180. These are the frames just before a stroke that draws itself on
  closes. The stretch past the center now goes out as an outline of its
  own, wound the way the band is, and each is masked by itself. Inside a
  circle, an ellipse or a rounded rectangle a dash now paints all that it
  covers at any width, to the tolerance. It holds for dashes inside and
  outside, for strokes with a `side`, and for the solid one-sided stroke of
  an open path, which is the same band and had the same hole. Where nothing
  curves that tightly the outline is the same as before, to the bit.
  Centered strokes keep kurbo's band, as they do on purpose.
- A one-sided dash wider than a side of the shape stays on its side of the
  fill. Past a corner whose next side is shorter than the band is wide, the
  band's inner edge goes back to the corner. At a right angle that takes it
  along the first side, which is the fill's own edge, and the mask kept that
  stretch twice. With two pieces to follow one, the loops were joined up
  wrongly, straight across the outside of the fill: a dash of 198 on
  `M20,20H180V70H80V160H20Z`, stroked 70 wide inside, had 774 units² painted
  outside it, and 1,486 with square caps. Outside strokes did the same in a
  notch. Each stretch of the edge is now kept once, where the band is beside
  it. A dash on a bar thinner than its stroke gains the corner this cut off:
  9.5 units² on a bar 3.8 thick stroked 4 wide.
- A square dash cap that runs on past a crossing of the path with itself is
  cut along the fill's edge. One side of such a cap lies on that edge with
  the cap on the wrong side of it, so the mask turned it down, but it still
  counted as covering the edge, and the edge was left out as well. The dash
  closed straight across the tip of the lobe beside it: 146 units² inside
  the fill for a bowtie stroked 25 wide outside. The same gap cost narrow
  dashes a sliver at sharp corners, under a unit² on a 24-pointed star.
- An inside dash round a sharp corner between a side and a curve, or
  between two curves, stays in the fill. Its inner edge leaves the fill
  across one side of such a corner and comes back across it, and between the
  two the band is not beside that side, but the mask kept the side whole. A
  dash of 380 round the curved side of
  `M20,20H180V180H20C100,150 100,50 20,20Z`, stroked 5 wide, painted 2,460
  units² on the far side of the curve. The band's shared edge is now cut
  where the rest of its outline crosses it.
- A stroke on one side of the path covers the inside of a corner beside a
  curve. The band's inner edge was cut where the two sides' offsets would
  cross if they went on straight, which is right between straight sides. A
  curve leaves its tangent, and beside it the cut left a strip of the other
  side unpainted: 300 units² for a dash of 380 round that same curved side,
  stroked 15 wide inside. The corner is now where the offsets themselves
  cross. Open paths stroked on one side, solid or dashed, had the same gap.
  A curve that turns more tightly than the stroke is wide keeps the old cut.

### Performance

- Finding out whether contours meet costs a path of several contours up to
  5%: a donut inside takes 6.5 µs where it took 6.2, and a hundred tiles
  edge to edge 199 where they took 192. A path of one contour takes what it
  did.
- Shapes that were stroked wrongly take what the right stroke takes, which
  has more edges to draw. A coin in a frame takes 7.2 µs inside and not 4.5,
  Inter's `4` 40 and not 16, and sixty lines crossing each other hundreds of
  times 4.4 ms and not 1.6. Outside and centered strokes got cheaper as
  often: two crossing bars centered take 6.8 µs and not 13.6.
- Dashes inside such shapes take up to about three times what they did, since
  a dash astride an edge of the fill has to be cut by it. A pentagram stroked
  8 wide in dashes of 12 and gaps of 6 with round caps takes 67 µs inside
  where it took 37, and two crossing bars 43 where they took 15.
- A one-sided band round a turn tighter than it is wide, dashed or on an
  open path, takes longer, and its outline is about twice as long: 40 tight
  waves stroked 8 wide inside take 51 µs where they took 34, and dashed 71
  where they took 59. Dashes that turn less tightly than they are wide take
  what they did, to within 5%.

## 0.3.1 (2026-12-22)

Built for kurbo 0.13.2, and requires it. The API is unchanged.

kurbo 0.13.2 came out on 17 December with a new algorithm behind
`offset_cubic`, which every curved edge here is made with, and new rules
for where `dash` breaks. It meets 0.3.0's requirement of 0.13.1, so a
build of 0.3.0 without a lockfile has used it since. Under it 0.3.0 fills
the loop of a curve stroked inside at a coarse tolerance, draws outlines
on curves that are not the ones it was tested with, and fails four of its
own tests. The first and third fixes below are for that. The second is
for a fault that 0.2.2 has as well, found on the way.

### Fixed

- The inside stroke of a curve's loop keeps its inner edge. That edge is
  the loop drawn in by the stroke's width, which crosses itself at the
  foot of the loop and is kept from there round. Since 0.13.2 kurbo can
  give it as one cubic, crossing itself between its own ends, and
  everything here that looks for the crossings of an outline looks
  between its pieces: nothing saw that the edge closes, it was dropped
  whole, and the loop came out filled. `M20,150 C200,20 0,20 180,150`
  stroked 1 wide inside at a tolerance of 0.25 did this under 0.13.2, and
  0.05 wide under 0.13.1 as well, in 0.3.0. An offset that comes back as
  a cubic crossing itself is now cut in two between the two places where
  it does, which is the same curve with its crossing between pieces.
- A closed path in one dash is its solid stroke. A dash longer than the
  path goes all the way round, which is what the last frame of a stroke
  drawing itself on looks like. `kurbo::dash` closes such a dash before
  its last piece, 0.13.2 included, and the crate's own dasher copied
  that, so the dash read as closed by a straight line in place of its
  last segment, with another dash after it. In 0.3.0, and in 0.2.2
  before it, a rectangle in one dash had no outline at all outside and
  was filled inside and centered, and a circle had a chord for its last
  quarter. The dasher now closes the dash after its last piece, and it
  is expanded as the ring it is: the solid stroke, for a circle to the
  bit. The ring is still not masked by the fill, as `DashStyle::cap`
  says.
- A dash over an exact cusp caps the tip as the solid stroke does. At a
  cusp a curve stops and turns back, and which way an offset swings
  round the point is not in the curve: with its handles a hair longer it
  is a loop and the offset on one side goes over the tip, a hair shorter
  and the other side's does. kurbo decides by the sign of a quantity that
  is zero there. For a whole cubic with round coordinates it reads a
  loop. For a piece of it, which is what a dash is, it is rounding either
  way, and not the same way in 0.13.1 and 0.13.2. Over the cusp of
  `M50,200 C200,50 0,50 250,200` the solid stroke has a cap round the tip
  inside and none outside. Under 0.13.1 a dash there had the cap on both
  sides, and under 0.13.2 on the outside only. A cubic at rest between
  its ends now has its handles made a thousand millionth longer before
  it is offset, whole or in pieces, so it is read as kurbo reads the
  whole: the dash has the cap inside and none outside.

### Changed

- kurbo 0.13.2 is the least kurbo this builds with. One version of the
  crate should draw one outline, and the outlines it is tested against
  are now 0.13.2's. `COMPATIBILITY.md` has the table.
- Outlines on curves move, within the tolerance, because kurbo's offsets
  did. Of the 5,221 outlines of the regression corpus, against 0.3.0 on
  kurbo 0.13.1, 3,116 are identical, 1,971 differ within the tolerance
  and 134 by more. Of the 134, 52 are closed paths in one dash, put right
  as above, and 69 of the rest are within two and a half tolerances:
  mostly strokes 1 wide at a tolerance of 0.25, where each kurbo's offset
  is within the tolerance of the true one on its own side of it. The
  thirteen left are the loops and cusps fixed above, three centered
  strokes that painted a little outside their reach under 0.13.1 and no
  longer do, one that moves by 0.003, and four that differ by a sliver
  of no area. Tested against what a stroke is, where that can be said,
  none of the 134 is further from it than before except two rings on
  shapes that cross themselves, which are not masked.
- The dasher keeps the rules it had where kurbo 0.13.2 changed
  `dash`'s, so no dash moves. A dash that ends exactly where the offset
  or a segment does is still on there, for a piece of no length that the
  dash pipeline drops, where kurbo no longer gives one. Two dashes that
  meet exactly at the start point of a closed path are still joined, as
  one that runs through it is, where kurbo now keeps them apart: they
  paint the same, with a join at a corner and not two caps. And a dash
  all the way round is closed after its last piece, as above. In dashes
  that have length, a polyline's are still `kurbo::dash`'s to the bit.

### Performance

- Curves are faster, because kurbo's new offset is. Measured turn about
  on one machine, 0.3.0 on kurbo 0.13.1 against this: a wavy path of 40
  cubics stroked inside 76 µs to 37, and dashed 75 to 48; 400 cubics in
  dashes of 12 and gaps of 6, inside, 644 to 411; a circle centered 28 to
  23, before the changes below, and inside 17.0 to 14.5; a donut inside
  44 to 39; a blob of 200 cubics inside 52 to 45, and of 800, 203 to 168.
  Polylines take what they did. kurbo's own stroker gained more, 13.3 µs
  to 4.9 on the circle, because it now offsets both sides of a curve in
  one pass (`offset_cubic_pair`).
- A centered stroke offsets both sides of a curve in one pass too, with
  the same `offset_cubic_pair`, where it made a pass for each. On an open
  path, on a closed one that crosses itself and in every dash, those are
  the two sides of the centered band. A solid centered stroke on a closed
  contour is the fill dilated less the fill eroded, and the offsets those
  two are built from are now the two sides of one band, made in one run
  over the contours where there was a run for each. The outlines are the
  same to the bit: kurbo decides for each side as it does for one alone,
  and works out once what it has from the curve and not from the side.
  Measured turn about against a pass for each side: a wavy path of 40
  cubics stroked 4 wide, 49 µs to 41, and in dashes of 12 and gaps of 6,
  58 to 52; 400 cubics in those dashes, 577 to 511, and 200 in dashes and
  gaps of 0.5, 1.27 ms to 1.12; 40 gentle arcs, 8.1 to 5.6, and dashed,
  44 to 38; the circle left open, 10.1 to 7.5, closed and dashed, 15.4 to
  13.1, and closed and solid, the 23 above to 19.5; a donut, 61 to 53; a
  blob of 200 cubics, 74 to 65; a rounded rectangle 1 wide, 3.8 to 3.4.
  Closed polylines take what they did.
- An offset loop that nothing crosses is judged by three of its pieces,
  and those are now taken by their place in it, where the loop was
  walked twice with kurbo's `segments` to find them. Its chords are
  summed straight off its elements, where two more walks made its pieces
  first. Measured turn about, with kurbo's own stroker timed alongside
  to tell the machine's drift from the change, a circle centered takes
  2% less for it, and inside 1%; a blob of 800 cubics inside, 2%. A
  rectangle takes what it did. The machine ran quicker in that run than
  in the ones above, kurbo's stroker taking 4.5 µs on the circle where
  it took 4.9, so its figures are lower: the centered circle's 23 and
  19.5 above are 21.6 and 18.1 in it, and 17.7 after this change.

## 0.3.0 (2026-12-03)

The API is as it was in 0.2.2, with one constant added, `MAX_DASHES`. The
outlines are not, which is why this is 0.3: dashes are cut by the crate's
own dasher and go round corners and along curves differently, and solid
outlines of closed contours come out with fewer points. Solid outlines
paint the same region to within the tolerance, apart from the fixes
below. Dashed ones change as Changed and Fixed describe. A test that
compares outlines element for element will see all of it.

### Performance

- Solid strokes on closed contours take a short way wherever the offsets
  of the outline do not run into each other, which is most outlines at
  ordinary widths. Before, any corner on the inside of the offset sent the
  whole outline through the general construction: the raw offsets cross
  beside such a corner, and one crossing was enough. Now:
  - an inner corner is cut where its two offsets cross, when they cross
    once and turn the way the path does; where the result has no other
    crossing, each loop is settled as a whole by a few points tested
    against the contours themselves, and no index is built. An outline
    that still crosses goes through the general construction as before,
    untouched;
  - contours too far apart to reach each other are built apart, so one
    that needs cutting no longer drags the rest of the path with it;
  - the searches for crossings skip neighbouring segments that both run
    one way, which cannot meet again, and take the boxes of control
    points in place of exact ones;
  - a path that is a single simple contour is not probed for its fill.
- Outlines that do need cutting go through the general construction
  faster:
  - a stretch of an offset between two crossings is settled together.
    Validity only changes at a crossing, so the middle of each piece is
    asked, and where they all agree that is the answer for the stretch.
    Each piece used to be tested alone at two or three points. Where the
    pieces disagree, a crossing was missed, and each is tested as before;
  - putting the surviving pieces back into loops follows such a stretch
    piece to piece, and its lookup grids are only built when the walk
    first comes to a crossing or a gap;
  - the search made with the corners cut stops at the first crossing it
    finds, since the outline then goes through the general construction
    whatever else there is.
- Cutting inner corners is linear in their number. Each cut used to move
  the rest of the loop down. A star with teeth 10 apart, stroked 1 wide
  inside, takes 0.2 µs a corner at any size: 47 µs for 250 corners, down
  from 187, and 3.5 ms for 16,000, down from 26.
- An arc offset towards its centre by its own radius is drawn as the
  point it is. The radius of a cubic arc wavers by a millionth or so, so
  that offset is a speck with cusps all along it, which was fitted with
  hundreds of pieces and then cut against itself. A rounded rectangle
  stroked inside by its corner radius, or centered at twice that, met it
  at every corner: 120 by 40 with corners of 8, stroked 8 inside, took
  2.9 ms and came out as 1,238 elements, against 5 µs and 43 elements a
  hair below that width. It now takes 3 µs and 27 elements. A pill of
  radius 30 went from 13 ms to 3 µs, and a circle of radius 70 flattened
  finely from 1.0 ms to 3 µs.
- Dashes are cut by the crate's own dasher, a port of `kurbo::dash` that
  measures curves another way. kurbo finds where a dash ends on a curve
  by a root search over arc lengths, cutting the rest of the curve at
  each trial and measuring the piece afresh, ten times or more for every
  dash edge. Here a curve is measured once: its speed is integrated by
  Gauss–Legendre quadrature over a few spans of its parameter, as many as
  it takes for the sum to settle, and a dash edge is then a Newton step
  or three inside one span. A curve that all but stops, at a cusp or a
  hairpin, is still left to kurbo. On a path of 400 tight cubics dashed
  12 on, 6 off, cutting the dashes was over half of the stroke's cost and
  is now a tenth: 1.22 ms to 0.61 inside, 1.30 to 0.97 centered, where
  what is left is offsetting the pieces. Dashes half a unit long on 200
  cubics went from 3.8 ms to 1.25 inside and from 4.1 to 1.7 centered. A
  dashed circle with a moving offset takes 14 µs centered, down from 29,
  and 18 inside, down from 34.
- Dash edges on curves are exact to rounding, where kurbo's are within
  its accuracy of a millionth of a unit, and are found from the start of
  their segment and not from the edge before, so nothing adds up along a
  segment. The dashes of a polyline are `kurbo::dash`'s to the bit.
- A square-capped dash is found on its curve by a few steps on the curve
  from the nearest of nine points, without kurbo's nearest-point search,
  which solves a quintic.
- The fill mask of one-sided dashes decides from the edges under each
  dash whether the dash needs clipping at all. That takes some thirty
  questions about points of the dash's outline: is this one in the fill,
  is the fill's boundary near it. Each was a search of its own through
  the index of the whole outline, though only the few edges under the
  dash bear on any of them, and three dashes in four need no clipping.
  Those edges are now fetched once for each dash and the questions
  answered against them, with the index's own arithmetic, so the outline
  that comes out is the same to the bit. A ring animated inside goes from
  37 µs to 27, a five-pointed star outside with round caps from 46 to 37,
  a pentagram inside from 89 to 65, a plate with 64 holes from 416 to
  356. Clipping itself reuses its working storage, and the winding of a
  curve at a point wholly to one side of it is read off the curve's ends.
- A reused `AlignedStrokeCtx` keeps the mask's flattened fill and its
  index from one stroke to the next for as long as the path and the
  tolerance stay the same, as they do while a dash offset is animated. A
  dashed circle then takes 30 µs against 36 with a fresh context.
- Outline elements are appended without a call. kurbo's `BezPath::push`,
  and `move_to`, `line_to` and the rest with it, is compiled in kurbo and
  called from here, once for every element of every outline. Its `Extend`
  is generic, so it is compiled here and the element is written in place.
  A freehand trace of 2,000 points stroked 3 wide goes from 87 µs to 76
  centered and from 104 to 94 inside, and a line 20,000 long in dashes of
  1 from 654 µs to 556.
- A dash on a straight stretch costs what it did in 0.2.0, and a little
  less. The corner work of 0.2.1 and 0.2.2 had added a dozen small steps
  to every dash, near a corner or not: 73 ns a dash on a long line
  against 56. A dash of one piece is no longer checked for slivers at its
  ends, the lengths of the pieces beside a join are only worked out at a
  join that asks, a dash without a pivot skips the pivoting step and its
  bookkeeping, and the dasher's arithmetic on a line is written out where
  it called into kurbo twice. With the item above, the line 20,000 long
  takes 0.52 ms, 52 ns a dash.
- A dash that pivots round a corner costs less: 0.4 µs or so, from 0.6.
  - A dash is no longer looked for on the path (see Fixed), and whether
    either of its edges is in a corner's window is two comparisons on the
    segment it lies on.
  - A corner's window takes no angle to work out: `tan(θ/2)` comes from
    the cross and dot products the corner already has. The index of
    segments by position, which only the search for a dash used, is built
    if that search is ever made.
  - Between straight segments a pivot's three turning angles are one,
    its run's pieces are points on lines, and it is written where the
    band reads it and not handed back through two copies.
  - In the band, the cut's direction and the way its cap faces come from
    one sine and cosine, lines an ulp long are told apart from the rest
    without a square root, and a cut crossing a straight edge is worked
    out in place.

  A chart line of 1,000 points stroked 2 wide and dashed 12 on, 6 off,
  where two dashes in three end beside a corner, goes from 207 µs to 145.
  0.2.0, whose dashes did not pivot, took 60. Square-capped dashes on a
  circle take 14 µs, down from 19, and on 40 cubics 108, down from 147.
- A winding number is counted over the edges on one side of the point
  only, whichever side has fewer. The index lists the edges that pass a
  point's height in order of their left ends, so those wholly to its left
  and those wholly to its right are runs at either end of the list. The
  winding is the count of the ones to the right that cross that height,
  up as one and down as minus one, and since the edges make closed loops
  the ones to the left count to minus that. Every edge passing the height
  was looked at before, on either side. An edge near enough to be on
  either side is put to the same test in both counts, so the number is
  the same to the bit.
- Building an index sorts its edges once. Each of its bands lists its
  edges by left end, and each band was sorted on its own after it was
  filled, so an edge was sorted again in every band it spans. The edges
  are now put in order first and handed to the bands in that order, which
  leaves every band listed exactly as it was.
- With these two, a braid that crosses itself 161 times goes from 7.4 ms
  to 3.3, one of 41 crossings from 2.6 ms to 1.5, and a plate with 64
  holes from 476 µs to 448.
- A question whether any edge of the source lies within the stroke's
  reach of a point is put first to the edge that answered the question
  before. The points come along a strand of an offset, a piece and a
  crossing at a time, and where an outline is cut to shreds most of them
  lie inside the band, beside one and the same edge. Any edge near enough
  answers, and the test it is put to is the search's own. On a gear of
  400 teeth eroded past its teeth, 56% of 41,600 such questions end
  there: 3.3 ms to 2.9, and 0.68 ms to 0.59 for 100 teeth.
- The dashes of a long gentle curve are cut from the curve's whole
  offset. A dash on a curve is a piece of it, and each piece was offset
  on its own: kurbo fits a cubic to the piece's offset and measures the
  fit at eight places, for every dash, on both sides. The offset of the
  whole segment is now fitted once, as the solid stroke fits it, and each
  dash edge cuts it where it crosses the edge's own line, the normal to
  the curve there, so the edge is as square as it was. A kept
  `AlignedStrokeCtx` keeps the fits, and the measures of the curves the
  dasher cuts by, from one stroke of a subpath to the next for as long as
  the subpath and the width stay the same, as they do while a dash offset
  moves. A circle of radius 80 with centered dashes takes 6.1 µs through
  a kept context, down from 8.7, and 400 gentle cubics five periods long
  0.50 ms, down from 0.67, or 0.63 through a fresh one.

  Only some curves are fitted whole. One has to turn one way, by less
  than 150°, with no cusp in its offset: a tight S-curve takes six pieces
  to fit, more than its dashes' own fits cost together. And it has to be
  at least four periods of the dash pattern long, or eight where the band
  has one edge on the path, because the fit of a whole segment costs two
  or three of a piece's. Where a segment holds a dash or two, fitting it
  whole made a fresh context up to a fifth slower, though a kept one up
  to twice as fast. The outline may not depend on what the context has
  seen, nor step as the dash offset moves, so the rule is the segment's
  length against the pattern's, set where a fresh context does not lose.
  Shorter curves are offset piece by piece as before.
- Measured at tolerance 0.25, against 0.2.2. Solid: a rectangle inside
  3.3 µs to 1.4, a rounded rectangle 5.8 to 2.4, a five-pointed star 8.5
  to 2.8, a 200-cubic blob 88 to 49, a plate with 16 holes 146 to 51 and
  with 64 holes 721 to 448, 200 small shapes in a batch 1.29 ms to 0.50,
  a braid crossing itself 161 times 10.4 ms to 3.3. A line of 39 glyphs
  at 64 px, stroked 2 wide and centered, takes 1.25 ms glyph by glyph,
  down from 2.5, and 1.3 ms as one path, down from 7.7. Dashed: a ring
  with a moving offset, inside, 67 µs to 25; a five-pointed star outside
  with round caps 44 to 22; a blob of 200 cubics, inside, 174 to 100; a
  plate with 64 holes, inside, 633 to 341; a line 20,000 long in dashes
  of 1, 738 to 505; a chart line of 1,000 points 216 to 146. Over the
  benchmark suite the geometric mean is 1.75 times faster for its 61
  solid cases, leaving out the collapsing circle, and 1.86 for its 18
  dashed ones. Nothing is slower by more than run-to-run variation, some
  5%. Against 0.2.0, the last release whose dashes did not pivot at
  corners, the means are 1.7 and 1.6, and one case is slower: the chart
  line, which took 56 µs there.
- Solid outlines of closed contours come out with fewer points, and the
  same region to within the tolerance, apart from the fixes below.

### Fixed

- An edge no longer bends towards a crossing it stops just short of. The
  walk that puts an outline back together looked for the next piece
  within a radius of where the last one ended, and took the first it
  found. Where the last piece before a crossing was shorter than that
  radius, it skipped the piece and drew the other strand from there. On a
  rectangle overlapped by a circle and stroked 12 wide inside, a 51-unit
  edge ended 1.3 units off its corner with the circle. Along a stretch
  between two crossings the walk now takes the piece that follows.
- A short piece of boundary is no longer dropped against its neighbours.
  Each piece was tested alone, at up to three points, and one could go
  against the stretch it belongs to: on a 16-pointed star with bulging
  sides, stroked 6 wide outside, a piece valid at its middle and not at
  its quarter points was dropped, and 6 units² of the stroke with it. It
  now stands or falls with the stretch between two crossings.
- Between them these two changes move ten outlines of the regression
  corpus by more than the tolerance. Nine move towards the set they
  should paint: besides the two above, Inter's `?` stroked 12 wide
  outside, by 3 units², and a random polygon stroked 50 wide, by 46. The
  tenth differs only within the boundary band.

- Dashes of one-sided strokes no longer flicker, or go missing, where
  the fill masks them. Five things in the mask did it, all of them in
  0.2.2.
  - A round cap comes back to the point its dash's outline started from,
    worked out a second time, and the two differ by an ulp as often as
    not, so the outline closes with a line that long. Where the dash's
    first edge is the path, that line lies on the fill boundary, and the
    mask looked for the band's side beside it along a direction that was
    rounding noise. Half the time it sent a dash that needed no clipping
    to be clipped.
  - The pieces of a clipped dash were chained by taking the first piece
    within 16 times the accuracy of where the last one ended, and the
    loop closed as soon as it came that near its start. At the usual
    accuracy of a quarter unit that is 4 units, as wide as the dash, so a
    cap was in the loop or out of it by which side of 4 a distance fell.
    A piece is now followed by the nearest, and the loop closes when its
    own start is the nearest.
  - A loop under that reach squared, 16 units², was dropped as a sliver.
    A whole dash of a thin stroke is smaller than that. On a bow tie
    stroked 2 wide and dashed 9 on, 7 off, the dash running into a corner
    was missing. Only loops under the accuracy squared are dropped now.
  - The stretch of the fill's boundary that runs on from the end of a
    dash's own edge, to where the dash's far edge meets the boundary, was
    taken for part of that edge whenever it was under a unit long, and
    left out, so the clipped dash cut the corner. On the way out of a tip
    of 45°, a dash 4 wide lost 3 or 4 units² for as long as its end stood
    within a unit of that point.
  - Whatever lay within half a unit of the fill's boundary along its
    length counted as boundary, and was kept or dropped whole by a probe
    half a unit to its side: eight times the tolerance the boundary is
    flattened to, where twice is enough. A round cap passing that near a
    sharp tip was kept or dropped by a probe that had stepped out of the
    tip, 1.8 units² at a time.

  Together, counting the offsets across one period at which the painted
  area jumps: on a ring stroked 4 wide inside with round-capped dashes,
  167 of 400, a cap's worth or several at a time, and now none; on a
  rectangle 34, by up to 36 units², and now none; on a five-pointed star
  with tips of 45°, 224 of 2,000, and now 4, all where the path starts
  and one dash becomes two. A stroke as wide as the shape it is on still
  jumps: on a bar 3.8 thick stroked 4 inside, about half as often as it
  did, and on a hash of such bars less often for most patterns but more
  often with round caps on dashes of 20.

- A centered stroke much thinner than the tolerance no longer fills the
  whole shape. On a ring stroked 0.05 wide at tolerance 0.25, the pruning
  slack swallowed the width, the inner boundary was dropped, and
  everything within the outline was painted.

- Round dash caps no longer lean out of the stroke at miter and bevel
  corners. A round cap on a dash edge going round a corner was a half
  ellipse stretched over the whole slanted cut. Its bulge crossed the
  stroke's edge, and at a sharp corner the dash looked like a kite with
  blobs on it. On a star stroked 11 wide and dashed 20/23, a centered dash
  near a tip put up to 24 units² outside the stroke with miter joins and
  6.5 with bevels, and an outside-aligned one 28 with bevels. A round cap
  on a cut is now the half circle about the stroke's middle, as wide as
  the stroke, and the rest of a slanted cut is butt. At most pointed
  corners a round end turns no cut at all any more (see Changed).
- A round cap near a bevel, or near a miter past its limit, stops at the
  bevel's edge. A half circle about a point within half a width of such a
  corner reaches past that edge, which bounds the stroke.

- Dashes no longer flash at corners between curves. Three things made a
  dash drop its pivoting cut for a single position of the offset, or a
  few, and take it up again at the next. All three are in how a dash is
  placed on curves, so corners between straight segments never showed
  them.
  - A dash is found on the path by where its pieces lie, and for a piece
    of a curve that used kurbo's nearest-point search. The distance it
    reports is to quadratics fitted to the curve: 3e-7 for a point on a
    cubic 230 long, more than the match allows. The dash was not found
    and kept the independent run: 5 to 11 units² on an inside stroke 8
    wide, 13 with square caps on a centered one. The match is now
    settled on the curve itself.
  - A dash edge exactly on the vertex of a symmetric corner has its cut
    run straight through the vertex, where two pieces of the stroke's
    outer edge meet. Each put the crossing a rounding error past its own
    end, so the cut met nothing and the dash ran on to the end of the
    corner's window: 27 units² on an inside stroke. A cut through such a
    joint now meets it.
  - kurbo finds where a line crosses a curve in closed form, as a cubic
    in the curve's parameter. On a short piece of a gentle curve, and on
    a quadratic curve, that cubic's leading terms are rounding noise, and
    the crossing was lost: 43 units² on an inside stroke with square
    caps. The crossing is now closed in on between the turning points of
    the curve's distance from the line.

- A dash is placed on the path by the dasher's own account of where it
  cut it: the segment it starts on, how far in, and where it ends. It was
  looked for afterwards, by where its pieces lie, and that search could
  be wrong where the path is not the only thing there.
  - On a path that doubles back on itself, a dash on the way out lies on
    the way back as well, and could be taken for one there. Beside a
    corner of the way back it then pivoted round a corner it was nowhere
    near along the path: on a polyline with two such turns, stroked 4
    wide with square-capped dashes, half of one dash was drawn on the
    wrong side of the path.
  - At a cusp the search could settle on the other branch. A
    square-capped dash starting just before the cusp of a cubic was
    drawn with a disc as wide as the stroke about the cusp, 49 units² of
    it outside the solid stroke.
  - A square cap near a round join far wider than the path's features
    put a corner out past the join's arc.

  Centered dashes on polygons also flicker less for it. Counting the
  offsets in a period at which the painted area jumps, a five-pointed
  star stroked 8 wide with butt dashes went from 235 of 2,000 to 12, with
  square caps from 36 to none, and a hash of bars from 177 to 16.
- A dash edge pivots through a corner whose window has a whole segment
  to itself. A window gets no more of a segment than there is, and with
  no other window on the segment its share was worked out as
  `len · want / want`, which rounds to a hair more than `len` as often as
  not. The window then started before the segment did. At the start of
  an open path, and of every piece of a path that crosses itself, the
  run that covers the window was then not found, and every dash near
  that corner kept its square cut, or none did, by the last bit of the
  segment's length. Where the path's first segment is shorter than the
  stroke is wide, dashes a width long came and went, 60 units² at a time
  on a stroke 20 wide. Over 480 animations of such a path, one-sided, the
  painted area jumped by more than 20 units² at 5,292 offsets in 0.2.2
  and at none now; what is left is under 10.
- Between them these two move eleven dashed outlines of the regression
  corpus by more than the tolerance: six placed anew, on the doubled-back
  polyline, the cusp and one random path, and five random paths that
  cross themselves, whose pieces start with a short segment. The four
  looked at closely, the doubled-back polyline, the cusp and two of the
  random paths, are right where they were wrong.
- A dashed stroke far wider than the path's features no longer panics.
  Both edges of a dash can lie in corners' windows while the band's
  inner boundary, folded over itself, is a few points long. Cutting the
  end edge back then took the start edge's window with it, and the start
  edge's cut read the boundary past its end: `range end index 4 out of
  range for slice of length 3`. A random run of 200,000 paths and styles
  hit it four times, three of them in 0.2.2 as well, all under a stroke
  300 wide on a path 200 across. Such an edge now keeps its place and
  its usual cap.
- Strokes of a curve whose first or last handle lies on its own end
  point come out finite. Such a curve has no speed at that end, and
  kurbo's offset of a piece of it up to the end is sometimes not a
  number: one piece in eighty of a cubic the same run turned up. A dash
  that ends where the curve does is such a piece, and its outline went
  out with `NaN` in it, in 0.2.2 too. A solid inside stroke 300 wide of
  another such curve took three seconds for the same reason. The handle
  is now moved a thousand millionth of the curve's size off its end
  before the curve is offset.
- A dash pattern far too short for its path no longer takes all the
  memory there is. Nothing bounded the number of dashes: a pattern
  `0.000001` long on a path 1,000 long asked for a thousand million of
  them, each an outline of a few hundred bytes, in 0.2.2 as well. A
  stroke that would be cut into more than `MAX_DASHES` dashes, 100,000,
  now renders solid, as one with an unusable pattern does. The dashes
  are counted before any is made, as Skia counts them for its own
  ceiling: the length of the whole path over the length the pattern
  repeats at, times the dashes in one repeat, zero-length ones included.
  The offset does not enter into it, so a stroke does not turn solid and
  back as its dashes move. At the ceiling a stroke takes 8 to 50 ms and
  30 to 75 MB (line, rectangle and circle, every alignment and dash
  cap). `MAX_DASHES` is exported.

### Changed

- On a gentle curve at least four periods of the dash pattern long, or
  eight for a stroke on one side, a dash's long edges are stretches of
  the offset fitted to the whole curve, which is the solid stroke's own
  boundary there and within the tolerance of the true offset. They were
  fitted to each dash's own piece of the curve, which is shorter and so
  came out nearer the true offset than the tolerance asks. Dashes on such
  curves move by up to the tolerance for it: 61 dashed outlines of the
  regression corpus, by 0.85 of it at most. A cap on such a dash sits on
  the ends the boundaries really have. Nothing steps as the dash offset
  moves: the long edges stay where they are and only the cuts travel.
- Centered strokes with round dash caps go round bevels the way they
  always went round round joins: the dash turns no cut, and its round
  ends follow the path. A cap within reach of a bevel stops at the
  bevel's edge. That keeps such dashes continuous at needle-sharp
  corners, where a dash with butt or square caps still keeps the
  independent run: stroked 8 wide with miter joins, a round-capped dash
  ending at a 16° tip, which a miter join bevels, used to jump by 21
  units².
- At a miter, a round dash end goes into the corner instead of turning
  in it. It keeps the shape it has on a straight stretch and goes
  straight on past the vertex, and the miter's far edge cuts off what
  reaches past it, until the corner's point is all that is left of the
  round end: a pill pushed into the corner until it fills it. Then the
  end comes out along the next segment, round again, with the miter
  whole behind it. A dash's start leaves the corner the same way, the
  other way round. So a miter is either not there yet or the solid
  stroke's own point, and what is seen in between is a round end going
  in or coming out, not a corner changing shape. On a centered stroke
  the end runs ahead of its place to get there: from `(w/2)·tan(θ/2)`
  before the vertex, for a turn of `θ`, it moves at twice the dash's
  speed, and the tip is in just as it reaches the vertex. Any miter the
  limit allows goes this way, however sharp.
- A one-sided stroke with round dash caps does the same where it lies on
  the outside of the turn: an outside stroke at a convex corner, an
  inside one at a reflex corner. Its band has a corner of its own past
  the vertex, where its middle line turns, so the round end first goes
  straight on off the path, then into the tip, and comes out along the
  next segment's line. With round or bevel joins there is no miter to go
  into at such a corner, and a round end still pivots there, with the
  half circle on the cut.
- Where a one-sided stroke lies on the inside of the turn, the point a
  round dash end goes into is the path's own corner, whatever the join:
  an inside stroke at a star's tips, an outside one at its inner
  corners. The band's corner is short of the vertex there, so the end
  goes in at the dash's own speed, is in as it reaches the vertex, and
  comes out along the next segment at half that speed until it is back
  at its place. This takes straight segments on both sides of the
  corner, with room for it: twice `(w/2)·tan(θ/2)` of each, for a stroke
  `w` wide and a turn of `θ`. The window of a pivoting corner at a
  segment's other end makes do with what that leaves. A corner between
  curves, or between segments shorter than that, pivots as before. A tip
  sharper than 67° on a one-sided stroke was too sharp to pivot through,
  and a dash of any cap kept the independent run there and jumped. With
  round caps it goes through continuously now.
- Square dash caps follow the stroke everywhere, not only near corners. A
  dash with square caps is now always the dash half a width longer at
  each end, butt. On a straight stretch that paints what the square cap
  did. On a curve the cap bends with the stroke, and at a corner too
  sharp to pivot through it turns the corner with the path, where it
  used to stick straight out of the stroke. Before, a square cap was the
  stroke's extension only inside a corner's window and the straight cap
  elsewhere, so on a curved segment the outline stepped by the sliver
  between the two as a dash edge entered or left a window: 1 to 3 units²
  on a stroke 8 wide. Past the end of an open path the extension carries
  on straight. The start and end caps of the path itself, and square dots
  from zero-length dashes, are as they were.
- Dashed output changes with round dash caps near miter and bevel
  corners, and with square dash caps on curves and at needle-sharp
  corners, in outline and in region. Square-capped dashes on straight
  segments paint the same region with fewer points. Butt dash caps change
  only where one of the fixes above applies.
- Dashes on curves move by up to a hundred thousandth of a unit, since
  their edges are now exact. One-sided dashes that the fill clips keep
  pieces they used to lose (see Fixed), so they paint more than before
  near corners, crossings and wherever a stroke is thin.
- Every square-capped dash is placed on its source path, by the dasher's
  own account of where it cut it, so that costs next to nothing. Against
  0.2.2, with a moving offset, a stroke 8 wide and a kept context: a
  dashed circle with square caps takes 9.8 µs centered, down from 25, and
  a 40-cubic wavy path 90 µs, down from 157, where butt caps take 50,
  down from 155. On a five-pointed star, centered, square caps take
  9.9 µs, down from 13.3, butt caps 7.9, down from 11.6, and round caps
  6.8, down from 14.2.

### Sandbox

- Every stroke goes through one `AlignedStrokeCtx`, kept for the life of
  the page, where each call made its own. Dragging a slider or animating
  a dash offset strokes the same path again and again, and the context
  keeps what does not change between two such strokes. A dashed circle
  with a moving offset, inside-aligned, takes 46 µs a call, down from 65,
  and 85 with round dash caps, down from 104, path parsing and SVG output
  included.

## 0.2.2 (2026-11-29)

### Changed

- Dashes now go round corners as a window onto the solid stroke, instead
  of drawing part of the join. 0.2.1 stopped dashes flashing at corners,
  but its partly drawn join left a wedge of the corner empty, and a dash
  edge seemed to stop at the vertex before it turned. Now, near a corner,
  a dash edge is a straight cut from the stroke's inner edge to its outer
  edge. The cut stays square to the path until its inner end reaches the
  inner corner, where the two inner edges meet. It then turns about that
  point until it is square to the outgoing segment, its outer end going
  round the join, and moves on. The turn is eased: the outer end keeps the
  speed it came with at both ends of the turn and goes faster in between.
  The dash is therefore always exactly a stretch of the solid stroke. No
  gaps open, nothing leans out, and the corner keeps the join's own shape.
- The inner corner lies `d·tan(θ/2)` from the vertex, for a turn of `θ`
  with the inner edge `d` off the path. A centered stroke therefore turns
  a right angle over half a width either side of the vertex, and sharper
  corners turn over longer stretches. Where the inner edge is the path
  itself, as for an outside stroke at a convex corner or an inside stroke
  at a reflex one, the turning point is the vertex. There the dash's end
  on the path stops at the vertex for `d_out·tan(θ/2)` while the cut
  sweeps round the join, then catches up over twice that. The dash looks
  shorter while it waits. Two corners share a segment between them by what
  each needs.
- At needle-sharp corners, where the inner edges meet more than one and a
  half widths from the vertex, or where the segments are too short to
  reach that point, a dash keeps the 0.2.0 behaviour. Turning about so
  distant a point would draw every dash near the corner as a long sliver.
  Centered strokes reach that limit at a turn of about 143°, a 37° point.
  One-sided strokes reach it at about 113° when the band is on the inside
  of the turn. Where the inner edge is the path, the wait at the vertex is
  at most one and a half widths.
- Square dash caps at corners are the band's own extension: a
  square-capped dash is the butt dash half a width longer at each end, so
  near a corner its cap follows the stroke too, and no longer sticks out.
  Round dash caps on a turning edge are the usual half circle, turned with
  the cut. Centered strokes with round joins and round dash caps were
  already continuous and are unchanged.
- Inside and outside dashes turn the same way. Their edge on the path
  stays on the path, with or without a fill mask.
- Dashed output changes near corners, in outline and in region. Solid
  strokes are unchanged.
- Cost: a dash with an edge near a corner now expands over the whole
  corner. A dashed star with a 12/7 pattern, where most dashes are near a
  corner, takes 13 µs per stroke centered, up from 2.8, and 76 µs inside,
  up from 68. Paths without corners cost within 3% of before.

### Fixed

- Outside dashes with bevel joins: at a reflex corner, the dash end jumped
  (by 5.7 units² on a star) as it crossed the point where the band's inner
  side could be clipped exactly. That point now lies inside the corner's
  window, where the run always covers the whole corner. Present since
  0.2.0.
- A dash that starts or ends exactly on a corner no longer draws a stray
  cap or join. kurbo can begin such a dash an ulp before the vertex, and
  the band capped it across that sliver, whose direction is rounding
  noise. Pieces that short are now dropped from the ends of a dash.

## 0.2.1 (2026-11-28)

### Fixed

- Dashed strokes no longer flash at corners while the dash offset moves.
  Each dash was stroked as a run of its own, the way kurbo strokes dashes:
  a corner's join appeared whole as soon as a dash reached past the vertex
  and vanished as soon as it stopped short, and the dash cap turned to the
  new direction at once. On a star stroked 8 wide with round joins and
  butt dash caps, moving a dash end 0.05 past a tip added 15 units² at
  once, where the move itself sweeps 0.4. Miter joins jumped by up to 46,
  one-sided strokes by up to 150, and a square dot turned 141° in one
  step. Now a dash edge swings about the vertex over the first half width
  past a corner, or to the end of the next segment if that is shorter. The
  join is drawn as far as the edge has swung, a round or square dash cap
  swings with it, and a square cap at the dash's end grows in. Square dots
  turn with the path over a quarter width either side of a vertex. A dash
  whose edges are more than half a width from every corner is unchanged,
  and so are solid strokes.
- A dash with a piece shorter than half the width next to a bevel or round
  join no longer cuts a notch into the piece on the other side. The inner
  side of the join ran straight between the two strips, and the short one
  could not cover the triangle that left out; it now routes through the
  vertex, as miters already did.
- One-sided dashes with square caps no longer flicker near corners. Where
  the band lies on the inside of the turn, a square cap on a dash that
  ends just short of the vertex runs along the source edge to it and on
  past it. The fill mask could not tell which side the shared stretch
  belonged to, and dropped most of the dash or kept it depending on
  rounding. An inside dash at a star tip measured 70.7, 5.7, 70.0 and
  4.9 units² at offsets 0.25 apart. The mask now cuts band edges at the
  source vertices lying on them, so the shared stretch is boundary like
  any other.

### Changed

- With the `libm` feature, every float function kurbo-se computes with
  itself now comes from `libm`, even when `std` is enabled as well. Before,
  `std` won wherever both were on, and `std`'s sine, cosine and arctangent
  are the platform's, which can differ in the last bit from one target to
  the next. Round joins and round caps were drawn through kurbo's `Arc`,
  which uses kurbo's float functions, so they now go through a port of
  the same arc code. On `std` alone the port draws kurbo's arc to the bit,
  so `std`-only builds are unaffected. Builds with both features can
  differ from 0.2.0 in the last bits. kurbo's own computations, such as
  its curve offsetting and the circles behind round dots, still use
  whichever functions kurbo itself was built with.

## 0.2.0 (2026-10-22)

### Fixed

- Strokes with bevel or miter joins no longer tear apart when the width
  gets close to the spacing of the corners. The stroker drops the parts of
  an offset outline that fall inside the stroke, and it measured that as
  if every corner were round. A bevel's straight edge sits closer to the
  corner than the width, so it got dropped, while parts inside a miter's
  tip were kept. A star stroked centered at width 32 came out with holes
  in its arms, and a 24-tooth gear with bevels filled solid when stroked
  inside from width 7.5 on. The check now uses the real shape of each
  join: a triangle for a bevel, a kite for a miter, a disc for a round
  join.
- Dashed strokes on one side of a path that crosses itself now put their
  dashes where kurbo does. Such a stroke cuts the path at its crossings
  and dashes each piece on its own, so every piece has to pick up the
  pattern where the whole path has it. That offset went the wrong way, it
  was guessed rather than measured inside curves, and on closed paths it
  carried on past the start point, where kurbo starts the pattern again.
  On a bowtie, a figure-eight or a looping curve, the dashes after the
  first crossing ended up in the wrong place. Centered strokes, and paths
  that don't cross themselves, were not affected.
- Dashed strokes no longer draw stray dots. A zero-length dash that
  landed exactly on a crossing was drawn by both pieces that meet there.
  Rounding added more where pattern boundaries fall on corners or on the
  start point, which is common on shapes with whole-number edge lengths:
  a dash about `1e-14` long still got round caps and drew a disc. The
  stroker now allows for rounding at those points and drops dashes too
  short to matter.
- Dashed strokes no longer produce `NaN` coordinates. kurbo's `dash`
  returns `NaN` when a zero-length entry of the pattern lands exactly on
  the end of a segment, and the corrected dash positions made that
  common enough to hit 31 of 48,000 random dashed strokes. Those elements
  are now dropped.
- A dash that runs to the end of an open path keeps the path's end cap
  again. kurbo can end such a dash a hair short, at `x = 7.299999999999999`
  on a line ending at 7.3, and the stroker then gave it the dash cap
  instead. Endpoints now match within the distance the stroker resolves.
- One-sided strokes now go on the right side of the loop in a curve that
  crosses itself. The stroker decides which side is filled by testing a
  point just inside the loop, and kurbo's winding count missed both
  crossings there. On the sandbox's looping cubic the loop was taken for
  empty, so outside strokes went into it. The stroker now counts the
  crossings itself, along a line that cuts across the curve, and makes
  sure the point it tests is not sitting on the curve.
- Dashed inside strokes now line the loop of a self-crossing curve instead
  of filling it. After a dash is trimmed to the fill, outlines made of a
  single curve were thrown away as slivers, but a loop cut off at a
  crossing is often just one curve. Outlines are now judged by their area.
- Dashed inside and outside strokes no longer leave unpainted gaps where
  they are wider than the shape. There the inner edge of a dash folds back
  across the dash, and the part inside the fill was kept although it
  bounds nothing. That left an unpainted line across the sandbox's loop at
  width 10. A dash is now also cut where it crosses itself, and an edge is
  kept only where the dash covers just one side of it.
- Inside and outside strokes no longer switch sides when the fill test
  lands on a curve. The stroker tests a point just below the highest
  points of a contour, and it counted the points where a curve reaches
  furthest left or right among them. Below such a point the test lands on
  the curve itself. A 12-point star with inward-curved edges was stroked
  on the wrong side at every width. Only a curve's highest and lowest
  points count now.
- Paths are now cut where they actually cross. The crossing search ends
  by crossing straight approximations, which can land well off the real
  crossing when a curve has a control point bunched at one end: 11 units
  off on a notch of Impact's `w`. Cut there, a shape could be stroked on
  the wrong side, or dashed from the wrong place. A few Newton steps now
  move each crossing onto both curves. On 1,344 curved stars the strokes
  with wrong points went from 89 to 5, and on spiky polygons from 8 to 2.
- Inside and centered strokes on very spiky shapes no longer fill solid or
  paint the middle at large widths. Near the width where the inside of
  such a shape disappears, what's left is a small ring of short arcs. The
  stroker closed a loop as soon as it came back near its start, so each
  arc became its own loop and was dropped as a sliver. Each arc also ran a
  little past its neighbours, by less than the trimming margin, and those
  overshoots made extra loops in the middle. A loop now closes only if it
  bounds more than a sliver, and at a crossing the piece that heads into
  the other stroke is dropped, with a few exceptions glyphs needed.

Gears show the last fix well. A 24-tooth gear stroked inside at widths 60
to 80 used to fill solid, and so did a 750-tooth gear at widths 8 to 30.
Both now keep their middle. On text the changes are neutral: letters,
digits and `&@$%#?` from Inter and 15 macOS fonts, stroked at widths 2 and
12 with every alignment and compared point by point against what the
stroke should cover, went from 7,117 wrong points to 7,064 over 15,504
cases.

### Changed

- Inside strokes with bevel joins now fill a shape solid at a larger width
  than round joins. A bevel cuts across a concave corner, so it reaches
  less far. The test star now fills solid from about width 48.7 with
  bevels, against 40 with round joins. Before, it filled solid from
  about 25.
- Large and detailed paths stroke much faster. Finding crossings no
  longer tests every pair of segments, distance checks read only nearby
  edges, and stitching, fill tests and the dash mask skip work whose
  answer is already known. Against the fixed code before these speedups,
  a circle drawn as 4,000 tiny lines strokes in 0.7–0.9 ms instead of
  12–16 ms, a braid that crosses itself 161 times in 11 ms instead of 87,
  a plate with 64 holes 20–26% faster, and the 750-tooth gear in 5.9 ms
  instead of 9.4. A rounded rectangle stroked centered as wide as its
  corners, where the inner offset collapses, takes 9.5 ms instead of 16.
  Most small shapes got faster too, but a few are still slower: a rounded
  rectangle takes 5.9 µs instead of 5.5, a 25-tooth gear 278 µs instead
  of 254, a five-point star stroked inside at width 500 10.1 µs instead
  of 9.3, and a five-point polyline 0.59 µs instead of 0.49. The output is
  the same, bit for bit, on about 5,200 test cases.
- A reused `AlignedStrokeCtx` now also keeps the working storage of the
  region construction and the dash mask, so animated and batched strokes
  allocate far less. 200 small shapes stroke 19% faster through one
  context than before, and an animated dashed star 14% faster.
- Shapes with many corners got slower because of the new join check and
  the refined crossings: the 10-point star's inside stroke went from 7.4
  to 9.3 µs, and with the speedups above it is at 8.8 µs. Curved shapes
  and dashed strokes are within noise of 0.1.2 or faster. The 0.1.1
  figure for a 1500-segment gear, 254 ms down to 28 ms, may have been
  measured on a wrong result: that gear's inside stroke used to fill
  solid.
- `tests/golden.txt` is regenerated. 21 of its 82 cases change: the dashed
  one-sided cases on the bowtie, figure-eight and loop curve, the solid
  one-sided cases on the loop curve, and eleven where the refined
  crossings move the outline a little.

### Added

- Tests for each fix: bevel and miter joins on stars and a gear, dash
  positions and dots on self-crossing paths checked against
  `kurbo::dash`, the end cap, the loop's fill side, the spiky gears,
  Inter's `4`, a thin `#` and the curved stars. The `check_at` helper
  gained `check_side_at`, which checks one alignment.
- Benchmarks for a 750-tooth gear stroked inside at width 8, and
  `benches/workloads.rs`: 70 more, from UI shapes and long dashed paths to
  tiny segments and extreme widths.
- `tools/regress`, which strokes about 5,200 shapes and styles with a
  reference revision and with the working tree and checks that they paint
  the same, and `tests/context_reuse.rs`, which checks that a reused
  context gives the same output as a fresh one.

### Sandbox

- The native SVG reference now draws its dashes where the crate does. It
  passed the dash offset negated, so the red reference dashes sat away
  from the crate's. kurbo reads the offset exactly like SVG's
  `stroke-dashoffset`, so it now goes through unchanged.
- A new gallery entry, "Text (type your own)", strokes up to 32 characters
  of your own text in the bundled Inter Regular. Overlapping parts are
  merged first, so touching letters stroke as one outline. The text, its
  size and the merge switch go in the URL like the other settings.

## 0.1.2 (2026-10-11)

### Fixed

- Tiny segments no longer split a contour in two. Boolean operations often
  leave segments around `1e-13` long where two outlines met, and the
  self-intersection check saw their two ends as the same point, so it
  treated a simple contour as one that crosses itself. In practice a
  merged glyph like `$` lost the centered stroke around one of its holes,
  and inside strokes showed thin slivers. These segments are now dropped
  when the path is first read, using the same distance the
  self-intersection check uses.
- Holes with a slanted top are recognized as holes again. To decide which
  side of a contour is filled, the stroker probes a point just below its
  highest corners. For a hole whose top corner leans to one side, with a
  straight vertical edge under the next corner, every probe missed and the
  stroker assumed the hole was filled. The counter of the `4` in Lato and
  Poppins got painted solid by an inside stroke, and a centered stroke
  skipped its edge. When the usual probe misses, it now tries a point just
  beside the middle of an edge.
- Inside and outside strokes no longer draw long straight lines across a
  shape. After trimming, the stroker joins the remaining pieces back into
  loops, connecting a piece to whichever one starts within a small radius.
  That radius grew with the tolerance, so at coarse settings it was wider
  than the stroke itself and pieces got connected to the wrong neighbours.
  At fine settings it was too small to bridge a real gap, such as where
  the `$` bar crosses the S, and the loop was closed with a straight line
  down the bar. The radius is now capped at a quarter of the stroke width,
  and when nothing is close enough, the loop continues to the nearest
  remaining piece. That lookup goes through a grid, so it stays fast.

To check these on real text, every Latin letter, digit and some symbols
from 56 font files were set in lines, merged and stroked at width 2 with
round joins, then compared point by point against what the stroke should
cover. At tolerances 0.25, 0.0625 and 0.0156, the wrong points dropped
from 2.4M, 0.8M and 0.7M to 91k, 14k and 1.8k. Before, every font had at
least one line with noticeable errors; now 28 do. A few cases got worse:
64 out of 1887, and only 15 by a visible amount, mostly at the coarsest
tolerance. In those the loop still continues to the wrong nearby piece,
for example `æ` in Lato SemiBold Italic, `À` and `!` in Instrument Sans,
and `cdg` in Poppins Bold Italic.

### Changed

- Performance is within 2% of 0.1.1. The one exception is the 10-point
  star, which went from 7.19 to 7.41 µs because of the extra pass over the
  input. For comparison, kurbo's own stroke benchmark moved by −0.9% in the
  same run.

### Added

- Tests for each of the three fixes: a square with a tiny segment on its
  closing edge, a hole with a slanted top, and Inter's `$` with its S and
  bar merged by `linesweeper`, checked at three tolerances. The `check`
  and `check_center` helpers gained `check_at` and `check_center_at`,
  which take a tolerance.

## 0.1.1 (2026-08-22)

### Fixed

- Overflow-scale coordinates could hang the call outright. When every
  bounding box overlaps every other and no subdivision ever looks flat —
  what differences of `1e300` produce — the intersection search ran to its
  full depth down every branch, and 2^28 nodes never finishes. A
  four-segment path was enough. The search now carries a node budget, and
  paths whose coordinates do not survive squaring (beyond roughly `1e154`)
  are gated at the input like non-finite ones, since every predicate in the
  pipeline is meaningless there and kurbo's own arc-length solver panics on
  them.
- The flattening tolerance is now floored at a fraction of the geometry's
  own extent. `kurbo::flatten` emits segments in proportion to size over
  tolerance and nothing bounds that: a path spanning `1e300` flattened at
  `1e-3` asked for more segments than a `Vec` can hold and aborted the
  process on allocation.
- A bridge chord in the region stitcher is refused past a multiple of the
  stroke width. It exists to replace dropped join geometry, which is bounded
  by the join, but nothing stopped it spanning an arbitrary distance when
  pruning removed a long run of pieces — drawing a confident straight line
  through geometry that was never part of the boundary. The loop now ends
  there instead, which is visible rather than plausible.
- Region pieces are classified from three samples rather than one.
  A single midpoint sample assumes validity is constant along a piece, which
  holds only while the cut set is complete, and it deliberately is not:
  tangential touches are ignored, near-coincident hits are merged, and the
  subdivision search stops at a depth limit.
- The saturation test is now per-component. It compared a *net* signed area
  summed across every loop, so one component emitted with reversed winding
  could cancel a legitimate one and discard the whole region — a wide stroke
  silently filling solid, indistinguishable from intended saturation. The
  net test is kept for genuine cancel pairs (a donut at exactly half its
  ring thickness) but applies only once the loops are confirmed to run
  within the resolution of one another.
- The vertex-coincidence radius scales with the subpath's extent instead of
  being fixed at `1e-6` user units, so self-intersection splitting no longer
  depends on whether the caller works in pixels or in a normalized system.
- Hairline widths keep a working fold-over guard. Below roughly twice the
  tolerance, the approximation slack consumed the whole distance threshold
  and the guard switched itself off.

### Changed

- Region stitching uses a spatial grid for continuations and an ordered
  per-contour set for bridges, replacing two linear scans that made the walk
  quadratic in surviving pieces. A detailed contour stroked wider than its
  own feature spacing cuts into tens of thousands of pieces, and that
  dominated everything else: a 1500-segment gear at width 8 went from 254 ms
  to 28 ms. Output is unchanged, including the preference for the
  lowest-indexed candidate.
- The extra sampling costs the 10-point star, which goes 4.7 → 7.0 µs: a
  polyline of sharp reflex corners sends nearly every piece through the
  cut-and-prune path, which is where the samples are taken. Measured
  against the previous code on the same machine back to back, every other
  benchmark is unchanged or slightly faster, the 40-cubic wavy path by 4%,
  since the stitcher's grid replaces linear scans there.

### Added

- `hostile_coordinates_stay_finite`: 200 deterministic cases built from
  coordinates a fuzzer would reach for — exact zeros, values that underflow
  or overflow when squared, ULP-apart neighbours — at every alignment,
  dashed and solid, each under a watchdog. It found the hang and the
  allocation abort above.
- Tests for hairline widths at and below the tolerance, and for
  scale-invariant self-intersection splitting.

## 0.1.0 (2026-08-21)

Initial release, targeting kurbo 0.13.

### Added

- `StrokeStyle` / `StrokeAlignment` / `StrokeSide` / `DashStyle`: Figma's
  stroke panel as a style type. Alignment (inside/center/outside), raw side
  override, joins with a miter angle in degrees, independent start/end
  caps, dash pattern/offset/cap.
- `stroke_aligned` / `stroke_aligned_with`, plus `AlignedStrokeCtx` for
  allocation reuse: expand an aligned stroke into a nonzero-rule fill
  outline. One-sided bands keep the source path as their exact shared
  boundary. Sharp corners are clipped so inside strokes never leak outside
  the fill, and outside strokes never leak in.
- Hole-aware per-subpath side resolution via a winding probe. Holes stroke
  into the ring; reversing winding direction never changes the result.
- Dashing on the centerline, with seam-merge on closed contours (smooth
  `dash_offset` animation), pattern sanitization (empty, negative, or
  zero-sum patterns render solid instead of panicking or hanging), and
  zero-length dashes rendered as dots (round, or oriented square).
- `miter_angle_to_limit` / `miter_limit_to_angle` conversions.
- `From<&StrokeStyle> for kurbo::Stroke` escape hatch. Centered
  interpretation; the lossiness is documented on the impl.
- `analyze_subpaths` introspection for editors and debug tooling.
- `no_std` support (`libm` feature), a `serde` feature, no `unsafe`.
- Interactive wasm sandbox (`sandbox/`), headless vello example
  (`examples/vello-demo`), criterion benchmarks.
- Golden characterization tests (`tests/golden.rs` plus a repo-only
  fixture) that pin the exact outline of a 10-shape × 8-style matrix, as a
  net for behavior-preserving refactors.
- Package metadata: author, repository and homepage
  (<https://github.com/ninsent/kurbo-se>), plus `LICENSE-APACHE`,
  `LICENSE-MIT` and `AUTHORS` files.

The sections below record the pre-release development history of the
above. None of it was ever published.

### Changed (during development)

- Aligned strokes on closed contours became set-defined, matching Figma:
  `Inside(w) = { p ∈ F : dist(p, path) ≤ w }` and
  `Outside(w) = { p ∉ F : dist(p, path) ≤ w }`. An inside stroke never
  leaves the fill and an outside stroke never enters it, at any width. A
  width beyond the local thickness saturates: the shape fills solid
  instead of the band folding over itself and punching hollow pockets.
  Implemented by pruning the raw offset — cut at every intersection,
  discard pieces nearer than `w` or on the wrong side of the fill,
  restitch — replacing the earlier effective-width clamp.
- Self-intersecting contours are split at their crossings. Each lobe of a
  bowtie or figure-eight resolves its side against the fill independently,
  and overlapping bands add instead of cancelling.
- Faster predicates: the source is flattened once into a `y`-bucketed edge
  index, so distance and winding queries no longer run a per-curve solve.
  Line-involving intersections use kurbo's analytic
  `PathSeg::intersect_line`.
- One-sided expansion fast path: when the raw offsets have no mutual or
  self intersections — every smooth contour at moderate width — each
  offset loop is classified whole, and the cut/prune/stitch machinery is
  skipped. Adjacent segments are domain-trimmed before intersection, so
  smooth joints reject at the bounding-box level instead of recursing to
  flatness. Inside/outside strokes on circles and donuts got 2–5× faster,
  and one-sided cost no longer grows as tolerance shrinks.

### Fixed (during development)

- Centered strokes on closed contours grew holes at extreme weights. Past
  `w/2 >` the local thickness, the direct band's inner boundary inverts
  and its winding cancels interior coverage: a circle stroked wider than
  its diameter had a hole in the middle, and a donut's hole contour did
  the same from `w/2 >` the hole radius. Solid centered bands on closed
  simple contours are now built set-theoretically like the one-sided ones,
  `Center(w) = D_{w/2} \ E_{w/2}`, so they saturate instead. Centered
  strokes on open subpaths, dashed centered strokes, and self-intersecting
  contours (kurbo winding-additive parity, documented) keep the direct
  band. Solid centered closed contours now cost the region construction:
  about 50 µs for the 62-segment circle against 14 µs before.
- Dashing stopped partway along paths containing degenerate segments. A
  fully coincident `QuadTo` has a `NaN` arc length upstream
  (`QuadBez::arclen`), which poisoned the dash phase; everything past that
  element rendered as one uninterrupted band. Segments whose squared
  length vanishes are now dropped before dashing and before
  self-intersection splitting. That includes control deltas too small to
  square without underflowing, which are not point-coincident and used to
  make the whole output non-finite; runs of them also read as the path
  revisiting a vertex and split dashes for no reason. Arc-length reads are
  additionally guarded, so an unmeasurable overflow-scale segment cannot
  stall the phase. Reported upstream as
  [`upstream/04-quad-arclen-nan.md`](upstream/04-quad-arclen-nan.md).
- Solid strokes on paths with underflow-scale segments went non-finite. A
  delta of about 1e-300 passes an exact point-inequality check, but its
  squared length underflows to zero, so normalizing the tangent divided by
  zero. Only the dash and split stages had the guard. Degenerate segments
  are now dropped once at input canonicalization, which protects every
  construction. The synthesized closing chord, created after
  canonicalization, gets its own underflow-aware gate, and an
  all-subnormal subpath now renders like a coincident-point one: a dot at
  most. Measured cost: none.
- Square dash caps on curved contours shattered each dash into a wedge
  plus a sliver. The cap overshoots the fill on a convex curve, so the
  mask runs; a fill-boundary piece that straddled the end of the band's
  shared edge was discarded whole as coincident, stranding that edge as
  its own loop. The fill boundary is now also cut at the ends of the
  shared edge, so every piece is either wholly coincident with it or
  wholly free.
- Extreme inside weights on a star punched a hole in the middle of an
  otherwise saturated shape: weights around 79–95 failed while 60 and 100
  were fine. The distance prune exempted outer-side join geometry
  outright, so at large widths the join fans at the star's reflex corners
  survived inside the fill and stitched into a bogus erosion loop. The
  exemption is now bounded — a bevel chord may come within `cos(φ/2)·w` of
  its corner, round joins and miters not at all — and applies only to the
  dilation, where corner-cutting is the requested style and nothing folds
  inward. For the erosion the distance test is the saturation guard and
  stays strict. Dropping a bevel chord there costs nothing, because the
  stitcher bridges the gap with the same chord.
- Dashed inside/outside strokes are now masked by the fill. A dash is
  banded directly, since the region construction cannot be used once the
  contour is cut into dashes, so a band that did not fit the local
  geometry escaped: a dash starting at a star's tip sat mostly outside the
  shape, and dashes beside the bowtie's crossing reached into the
  neighbouring lobe's fill. Each dash and synthesized dot is now
  intersected with the fill, or subtracted from it for outside alignment.
  The mask is skipped where the excursion is below `tolerance`, so
  display-tolerance dashing keeps its speed. A dashed circle costs about
  55 µs against 31 µs before.
- Inside/outside strokes on paths mixing open and closed subpaths: the
  open subpaths' geometry took part in the region predicates (distance
  pruning and implicit-closure winding), so at larger widths a nearby open
  polyline carved chunks out of a closed contour's ring, and the stitcher
  bridged the holes with chords across the fill (sandbox "Multi-subpath
  mixed", outside weights above about 24). The region construction now
  sees only the closed contours that participate in it. Open subpaths are
  banded independently and add by winding where they overlap.
- The Boolean between overlapping one-sided bands of different contours is
  now join-aware. Cross-contour validity of a boundary piece used to be a
  distance test against the other sources, which is only correct for round
  joins: it under-pruned inside miter wedges (another contour's arc stubs
  survived inside a corner and stitched into strips across the fill) and
  over-pruned inside bevel notches (the union boundary lost its transition
  pieces and split into disjoint loops, exposing the fill). It is now a
  winding test against the actual raw offset loops, with a coincidence
  guard for loops closer than the resolution. The distance test remains as
  the self-fold guard, restricted to the piece's own contour. Outer-side
  join geometry — bevel chords, miter legs, round fans — is tagged at
  emission and exempt from it.
- Degenerate one-sided widths no longer blow up:
  - A collapsed offset (a circle stroked inside at exactly `w = r`) was
    shattered by cusp handling into thousands of segments and cut
    pairwise, over 120 ms per call. A resolution guard now drops loops
    smaller than the pruning fuzz before cutting: about 1 ms, correct
    saturation.
  - Two coincident offsets (a donut at exactly half its ring thickness)
    stitched about 1.4k fuzz segments into the output. A net-area gate now
    collapses region components thinner than the boundary band everywhere
    into clean saturation.
- Sandbox redesign: refreshed palette and panel styling; stats moved to a
  bottom bar so they no longer overlap the drawing; Figma-style navigation
  (two-finger scroll pans, pinch or ⌘/ctrl+scroll zooms toward the cursor,
  a zoom toolbar with fit, double-click to fit, a clamped zoom range); a
  shape Fill toggle with colour pickers for both the fill and the stroke
  result, all URL-shareable; and a pruned gallery. The kurbo #344 cubic
  and the collinear-cubics entries are gone, and the polyline spiral is
  now a smooth Hermite-fitted Archimedean spiral.
- Sandbox: the dev server's wasm now builds with `opt-level = 2`, and
  `npm run build` uses `wasm-pack --release`. Both were unoptimized
  `--dev` builds before, the dominant cause of sandbox lag.
- `no_std` (`libm`) build: the `y`-bucket lookups in the source index
  called the std-only `f64::floor`/`f64::ceil` inherent methods. They now
  go through the crate's float shims. Caught by the CI `no-std` job.

### Sandbox

- The dash controls take a full Figma-style pattern (`2, 4, 6, 8`) instead
  of a single dash/gap pair. Even entries are dash lengths, odd entries
  gaps, and odd-length lists read doubled — the semantics the crate always
  had in `DashStyle::from_pattern`, now reachable from the panel, from the
  shareable URL (`dashes=2,4,6,8`; the old `dash`/`gap` params still
  parse), and from the native-SVG reference overlay, whose
  `stroke-dasharray` shares the same semantics and so remains a valid
  oracle. Pinned crate-side by `tests/dash_pattern.rs`, including the
  byte-exact odd-doubling equivalence.

### Internal (during development)

- The two flattened edge indexes (source path and raw offset loops) now
  share one `y`-bucketed `EdgeIndex` with filter-parameterized winding and
  proximity predicates. The region-construction call sites share a common
  setup helper. Small geometry helpers (`append_seg`, `overlaps`,
  `start_point`) are single-sourced. The vestigial per-piece effective
  width, a leftover of the pre-region width clamp, is gone. No output or
  measured performance change (golden suite and benches).
- Documented limitation: a dash pattern whose single dash swallows an
  entire closed contour (dash ≥ perimeter, zero gap) expands as an
  unmasked ring and can cross the fill boundary at extreme widths. Use a
  solid stroke instead.
- The golden fixture records the OS it was generated on, and the test
  skips elsewhere: a different libm can flip a subdivision decision and
  change the segment count, which the per-coordinate slack cannot absorb.
  The CI matrix still enforces the fixture on a matching runner.
