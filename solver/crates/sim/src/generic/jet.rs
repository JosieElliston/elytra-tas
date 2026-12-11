//! [`Jet`]: a first-order dual number over `f64` with its `N` partials in a plain array.
//!
//! why not num-dual's `DualSVec64<N>`? that holds its partials as an `Option` of an nalgebra vector (`None` for a
//! constant), so every operation matches on two options and goes through nalgebra's generic arithmetic; as of
//! 2026-12-10 a `ddp::step` on it took 7.6 times the `f64` step (M5). A `Jet` is `f64` plus `N` lanes of
//! straight-line arithmetic.
//!
//! A `Jet`'s value is exactly what the same code on `f64` computes (num-dual's division doesn't: it multiplies by the
//! reciprocal). why? a solver can then take a clearance or a state from an `f64` pass and the derivatives from a `Jet`
//! pass and know they're of the same point. The partials are num-dual's, term for term.

use std::ops::{Add, Div, Mul, Neg, Sub};

use super::Scalar;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Jet<const N: usize> {
    pub re: f64,
    pub eps: [f64; N],
}

impl<const N: usize> Jet<N> {
    /// A constant: no partials.
    #[inline]
    pub fn constant(re: f64) -> Self {
        Jet { re, eps: [0.0; N] }
    }

    /// Variable `i` of `N`, at `re`.
    #[inline]
    pub fn var(re: f64, i: usize) -> Self {
        let mut eps = [0.0; N];
        eps[i] = 1.0;
        Jet { re, eps }
    }

    /// `f(re)` with derivative `df` at `re`.
    #[inline]
    fn chain(self, f: f64, df: f64) -> Self {
        Jet {
            re: f,
            eps: self.eps.map(|e| e * df),
        }
    }
}

impl<const N: usize> Add for Jet<N> {
    type Output = Self;
    #[inline]
    fn add(self, o: Self) -> Self {
        Jet {
            re: self.re + o.re,
            eps: std::array::from_fn(|i| self.eps[i] + o.eps[i]),
        }
    }
}

impl<const N: usize> Sub for Jet<N> {
    type Output = Self;
    #[inline]
    fn sub(self, o: Self) -> Self {
        Jet {
            re: self.re - o.re,
            eps: std::array::from_fn(|i| self.eps[i] - o.eps[i]),
        }
    }
}

impl<const N: usize> Mul for Jet<N> {
    type Output = Self;
    #[inline]
    fn mul(self, o: Self) -> Self {
        Jet {
            re: self.re * o.re,
            eps: std::array::from_fn(|i| self.eps[i] * o.re + o.eps[i] * self.re),
        }
    }
}

impl<const N: usize> Div for Jet<N> {
    type Output = Self;
    #[inline]
    fn div(self, o: Self) -> Self {
        let inv = 1.0 / o.re;
        Jet {
            re: self.re / o.re,
            eps: std::array::from_fn(|i| (self.eps[i] * o.re - o.eps[i] * self.re) * inv * inv),
        }
    }
}

impl<const N: usize> Neg for Jet<N> {
    type Output = Self;
    #[inline]
    fn neg(self) -> Self {
        Jet {
            re: -self.re,
            eps: self.eps.map(|e| -e),
        }
    }
}

impl<const N: usize> Scalar for Jet<N> {
    #[inline]
    fn cst(x: f64) -> Self {
        Jet::constant(x)
    }
    #[inline]
    fn re(self) -> f64 {
        self.re
    }
    #[inline]
    fn sin_cos(self) -> (Self, Self) {
        let (s, c) = self.re.sin_cos();
        (self.chain(s, c), self.chain(c, -s))
    }
    #[inline]
    fn sqrt(self) -> Self {
        let s = self.re.sqrt();
        self.chain(s, s * self.re.recip() * 0.5)
    }
    #[inline]
    fn atan2(self, x: Self) -> Self {
        // num-dual's: atan's derivative at `self / x`, the value from `f64::atan2`
        let q = self / x;
        q.chain(self.re.atan2(x.re), (1.0 + q.re * q.re).recip())
    }
    #[inline]
    fn powf(self, k: f64) -> Self {
        // num-dual's special cases and arithmetic
        if k == 0.0 {
            return Jet::constant(1.0);
        }
        if k == 1.0 {
            return self;
        }
        if (k - 2.0).abs() < f64::EPSILON {
            return self * self;
        }
        let pow3 = self.re.powf(k - 3.0);
        self.chain(pow3 * self.re * self.re * self.re, pow3 * self.re * self.re * k)
    }
}
