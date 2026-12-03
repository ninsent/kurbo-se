// Copyright 2026 the kurbo-se Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Float functions sourced from `std` or `libm`, depending on features.
//!
//! With the `libm` feature every one of them comes from `libm`, even beside
//! `std`, so the same inputs give the same bits on every target: `std`'s
//! transcendental functions are the platform's and differ in the last place.
//!
//! kurbo solves the same problem with its sealed `common::FloatFuncs`
//! trait, but that trait only exists when kurbo itself is built without
//! `std`, and feature unification by an unrelated dependency could flip
//! that from under us. A local shim keeps this crate's build
//! self-contained.

#[inline]
pub(crate) fn sin(x: f64) -> f64 {
    #[cfg(all(feature = "std", not(feature = "libm")))]
    {
        x.sin()
    }
    #[cfg(any(not(feature = "std"), feature = "libm"))]
    {
        libm::sin(x)
    }
}

#[inline]
pub(crate) fn cos(x: f64) -> f64 {
    #[cfg(all(feature = "std", not(feature = "libm")))]
    {
        x.cos()
    }
    #[cfg(any(not(feature = "std"), feature = "libm"))]
    {
        libm::cos(x)
    }
}

#[inline]
pub(crate) fn tan(x: f64) -> f64 {
    #[cfg(all(feature = "std", not(feature = "libm")))]
    {
        x.tan()
    }
    #[cfg(any(not(feature = "std"), feature = "libm"))]
    {
        libm::tan(x)
    }
}

#[inline]
pub(crate) fn powf(x: f64, y: f64) -> f64 {
    #[cfg(all(feature = "std", not(feature = "libm")))]
    {
        x.powf(y)
    }
    #[cfg(any(not(feature = "std"), feature = "libm"))]
    {
        libm::pow(x, y)
    }
}

#[inline]
pub(crate) fn asin(x: f64) -> f64 {
    #[cfg(all(feature = "std", not(feature = "libm")))]
    {
        x.asin()
    }
    #[cfg(any(not(feature = "std"), feature = "libm"))]
    {
        libm::asin(x)
    }
}

#[inline]
pub(crate) fn acos(x: f64) -> f64 {
    #[cfg(all(feature = "std", not(feature = "libm")))]
    {
        x.acos()
    }
    #[cfg(any(not(feature = "std"), feature = "libm"))]
    {
        libm::acos(x)
    }
}

#[inline]
pub(crate) fn atan2(y: f64, x: f64) -> f64 {
    #[cfg(all(feature = "std", not(feature = "libm")))]
    {
        y.atan2(x)
    }
    #[cfg(any(not(feature = "std"), feature = "libm"))]
    {
        libm::atan2(y, x)
    }
}

#[inline]
pub(crate) fn sqrt(x: f64) -> f64 {
    #[cfg(all(feature = "std", not(feature = "libm")))]
    {
        x.sqrt()
    }
    #[cfg(any(not(feature = "std"), feature = "libm"))]
    {
        libm::sqrt(x)
    }
}

#[inline]
pub(crate) fn abs(x: f64) -> f64 {
    #[cfg(all(feature = "std", not(feature = "libm")))]
    {
        x.abs()
    }
    #[cfg(any(not(feature = "std"), feature = "libm"))]
    {
        libm::fabs(x)
    }
}

#[inline]
pub(crate) fn ceil(x: f64) -> f64 {
    #[cfg(all(feature = "std", not(feature = "libm")))]
    {
        x.ceil()
    }
    #[cfg(any(not(feature = "std"), feature = "libm"))]
    {
        libm::ceil(x)
    }
}

#[inline]
pub(crate) fn floor(x: f64) -> f64 {
    #[cfg(all(feature = "std", not(feature = "libm")))]
    {
        x.floor()
    }
    #[cfg(any(not(feature = "std"), feature = "libm"))]
    {
        libm::floor(x)
    }
}

/// Euclidean modulo, giving a positive result for positive `rhs`.
///
/// `f64::rem_euclid` is std-only. This mirrors kurbo's internal fallback.
#[inline]
pub(crate) fn rem_euclid(x: f64, rhs: f64) -> f64 {
    let r = x % rhs;
    if r < 0.0 { r + abs(rhs) } else { r }
}

/// Whether a segment covers no distance.
///
/// The test is a vanishing squared length, not exact coincidence. Control
/// deltas small enough that their squared length underflows to zero are not
/// point-coincident, but they carry no usable direction either:
/// normalizing such a tangent divides by zero, and kurbo's closed-form quad
/// arc length returns `NaN` for them (see [`arclen`]). Both cases are
/// dropped together wherever segments are consumed — band expansion,
/// dashing, and self-intersection splitting, where a run of them would also
/// read as the path revisiting a vertex.
#[inline]
pub(crate) fn is_degenerate(seg: &kurbo::PathSeg) -> bool {
    match seg {
        kurbo::PathSeg::Line(l) => (l.p1 - l.p0).hypot2() == 0.0,
        kurbo::PathSeg::Quad(q) => (q.p1 - q.p0).hypot2() == 0.0 && (q.p2 - q.p1).hypot2() == 0.0,
        kurbo::PathSeg::Cubic(c) => {
            (c.p1 - c.p0).hypot2() == 0.0
                && (c.p2 - c.p1).hypot2() == 0.0
                && (c.p3 - c.p2).hypot2() == 0.0
        }
    }
}

/// Arc length of a path segment, guarded against non-finite results.
///
/// `QuadBez::arclen` has a closed form that divides by the squared
/// derivative magnitude, so it returns `NaN` whenever that quantity is not
/// a usable number: for coincident control points, for deltas small enough
/// to underflow, and for deltas large enough to overflow. One `NaN` poisons
/// every arc-length accumulator downstream. Dash phases go `NaN`, the
/// pattern stops advancing, and the rest of the path renders as one
/// uninterrupted dash.
///
/// Vanishing segments are dropped before they reach here; see
/// [`is_degenerate`]. This guard covers the overflow end, where the segment
/// has real length that cannot be measured. Substituting `0` keeps the
/// phase finite, so the rest of the path still dashes.
#[inline]
pub(crate) fn arclen(seg: &kurbo::PathSeg, accuracy: f64) -> f64 {
    let len = kurbo::ParamCurveArclen::arclen(seg, accuracy);
    if len.is_finite() { len } else { 0.0 }
}

/// `hypot` without the slow correctly-rounded library call.
///
/// kurbo avoids `f64::hypot` for speed, in its #448 and #451, and this
/// crate follows suit. Inputs in stroke geometry stay far from overflow.
#[inline]
pub(crate) fn hypot(x: f64, y: f64) -> f64 {
    sqrt(x * x + y * y)
}
