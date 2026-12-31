# Upstream PR drafts for linebender/kurbo

Reading kurbo's internals turned up four small improvements worth
upstreaming. kurbo 0.13.2 has since made one of them, the third; the other
three still apply to it. None of them block kurbo-se: local copies ship
since 0.1.0 and can be deleted if these land. Filing requires a GitHub
account; each file below is a PR description with the change sketched
against kurbo v0.13.1, so check the line numbers before submitting.

1. [`01-expose-tangents.md`](01-expose-tangents.md) — make
   `PathSeg::tangents()` public.
2. [`02-join-cap-tolerance.md`](02-join-cap-tolerance.md) — pass the user
   tolerance into join/cap arc emission (resolves an existing
   `TODO: scale`).
3. [`03-dash-robustness.md`](03-dash-robustness.md) — obsolete, fixed in
   kurbo 0.13.2: guard `dash()` against empty and non-positive-sum
   patterns, which panicked or hung up to 0.13.1.
4. [`04-quad-arclen-nan.md`](04-quad-arclen-nan.md) — `QuadBez::arclen`
   returns `NaN` for coincident control points and at the under/overflow
   extremes, which silently turns dashed output solid downstream.

Suggested sequencing: file 1 and 4 immediately; they are tiny and
uncontroversial. Float 2 on Zulip `#kurbo` first, since it changes output
density for existing users. Mention kurbo-se as the motivating consumer,
the way #475 exposed `StrokeCtx` for external reuse.
