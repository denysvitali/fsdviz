//! Faster versions of functions WebAssembly has no instruction for. The ones
//! in compiler_builtins guard against overflow and signalling NaNs in steps
//! too large to inline. These take their place wherever Rust calls them, as
//! in `f32::min`, and wasm-opt inlines them. They are called by their C names.
//!
//! No function here may call the method it implements: that is itself.

macro_rules! provide {
    ($($name:ident($($arg:ident),*): $t:ty = $body:expr;)*) => {$(
        #[cfg_attr(target_arch = "wasm32", no_mangle)]
        pub extern "C" fn $name($($arg: $t),*) -> $t { $body }
    )*};
}

provide! {
    // Exact for all of f32. In f64 fine below 1e154.
    hypotf(x, y): f32 = (f64::from(x) * f64::from(x) + f64::from(y) * f64::from(y)).sqrt() as f32;
    hypot(x, y): f64 = (x * x + y * y).sqrt();
    // The other one if one is not a number.
    fminf(x, y): f32 = if x < y || y.is_nan() { x } else { y };
    fmaxf(x, y): f32 = if x > y || y.is_nan() { x } else { y };
    fmin(x, y): f64 = if x < y || y.is_nan() { x } else { y };
    fmax(x, y): f64 = if x > y || y.is_nan() { x } else { y };
    // Halves away from zero. The largest number under a half keeps what is
    // just short of one from rounding up twice.
    roundf(x): f32 = (x + 0.5_f32.next_down().copysign(x)).trunc();
    round(x): f64 = (x + 0.5_f64.next_down().copysign(x)).trunc();
}

#[cfg(test)]
mod tests {
    #[test]
    fn they_agree_with_the_standard_library() {
        let numbers = [
            0., -0., 1e-30, 0.25, 0.5_f64.next_down(), 0.5, 0.5_f64.next_up(), 1., 1.5, 2.5, 3.4999999, 127.5, 8388607.5, 8388609., 16777215.,
            4503599627370495.5, 4503599627370497., 9007199254740991., 1e20, f64::INFINITY, f64::NAN,
        ];
        let numbers: Vec<f64> = numbers.into_iter().flat_map(|v| [v, -v]).collect();
        let same = |a: f64, b: f64| a == b || a.is_nan() && b.is_nan();
        for &a in &numbers {
            let x = a as f32;
            assert!(same(super::round(a), a.round()), "{a}");
            assert!(same(super::roundf(x).into(), x.round().into()), "{x}");
            for &b in &numbers {
                let y = b as f32;
                assert!(same(super::fmin(a, b), a.min(b)) && same(super::fmax(a, b), a.max(b)), "{a} {b}");
                assert!(same(super::fminf(x, y).into(), x.min(y).into()) && same(super::fmaxf(x, y).into(), x.max(y).into()), "{x} {y}");
                // C puts infinity before NaN. Nothing here relies on it.
                if a.is_nan() || b.is_nan() { continue; }
                let close = |a: f64, b: f64, e: f64| a == b || (a - b).abs() <= b.abs() * 2. * e;
                assert!(close(super::hypot(a, b), a.hypot(b), f64::EPSILON), "{a} {b}");
                assert!(close(super::hypotf(x, y).into(), x.hypot(y).into(), f32::EPSILON.into()), "{x} {y}");
            }
        }
    }
}
