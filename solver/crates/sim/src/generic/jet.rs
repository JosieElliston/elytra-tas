//! [`Jet`]: a first-order dual number over `f64` with its `N` partials in a plain array.
//!
//! A `Jet`'s value is exactly what the same code on `f64` computes, and its partials are num-dual's, term for term.

// num-dual's `DualSVec64` keeps its partials in an `Option` of an nalgebra vector, so every operation matches on two
// options and goes through nalgebra's generic arithmetic: a DDP tick's Jacobian on it took twice a `Jet`'s.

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
            // a true division, not num-dual's multiply by the reciprocal: an f64 pass and a Jet pass of the same code
            // then agree on the point, so a solver can mix them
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
