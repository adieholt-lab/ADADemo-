//! Bounded binary32 arithmetic translated from `Adaflight.Maths`.

#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::excessive_precision,
    clippy::float_cmp,
    clippy::items_after_statements,
    clippy::missing_panics_doc
)]

pub const SIGNAL_BOUND: f32 = 4_294_967_296.0;
pub const PI: f32 = 3.141_592_653_589_793_238_46_f32;
pub const RAD_PER_DEGREE: f32 = PI / 180.0;
pub const TWO_OVER_PI: f32 = 2.0 / PI;
pub const ANGLE_BOUND: f32 = 1.0e6;
pub const MAX_TAN_ARGUMENT: f32 = 1.51;
pub const MAX_TAN: f32 = 20.0;
pub const SMALLEST_SPAN: f32 = f32::from_bits(0x3580_0000);
pub const MAX_SAMPLES: u32 = 1 << 20;
pub const VARIANCE_BOUND: f32 = f32::from_bits(0x6b80_0000);

const SIN_C0: f32 = f32::from_bits(0x3fc9_0f8e);
const SIN_C1: f32 = f32::from_bits(0xbf25_4ba0);
const SIN_C2: f32 = f32::from_bits(0x3d9e_d94a);
const COS_D1: f32 = f32::from_bits(0xbf9d_e9ce);
const COS_D2: f32 = f32::from_bits(0x3e81_d800);
const COS_D3: f32 = f32::from_bits(0xbca7_2f76);

fn assert_finite(value: f32) {
    assert!(value.is_finite(), "value must be finite");
}

pub(crate) fn assert_signal(value: f32) {
    assert_finite(value);
    assert!(value.abs() <= SIGNAL_BOUND, "value exceeds Signal bounds");
}

fn assert_unit(value: f32) {
    assert_finite(value);
    assert!((0.0..=1.0).contains(&value), "value must be in [0, 1]");
}

fn sin_poly(r: f32, square: f32) -> f32 {
    r * ((SIN_C2 * square + SIN_C1) * square + SIN_C0)
}

fn cos_poly(square: f32) -> f32 {
    ((COS_D3 * square + COS_D2) * square + COS_D1) * square + 1.0
}

fn range_reduce(x: f32) -> (f32, i32) {
    let t = x * TWO_OVER_PI;
    let quadrant_float = round_half_even(t) as f32;
    let reduced = t - quadrant_float;
    (reduced, (quadrant_float as i32).rem_euclid(4))
}

/// Sine approximation used by the flight-control core.
#[must_use]
pub fn sin_approx(x: f32) -> f32 {
    assert_finite(x);
    assert!(x.abs() <= ANGLE_BOUND);
    let (reduced, quadrant) = range_reduce(x);
    let square = reduced * reduced;
    let mut value = if quadrant & 1 != 0 {
        cos_poly(square)
    } else {
        sin_poly(reduced, square)
    };
    if quadrant & 2 != 0 {
        value = -value;
    }
    value
}

/// Cosine approximation used by the flight-control core.
#[must_use]
pub fn cos_approx(x: f32) -> f32 {
    assert_finite(x);
    assert!(x.abs() <= ANGLE_BOUND);
    let (reduced, quadrant) = range_reduce(x);
    let square = reduced * reduced;
    let mut value = if quadrant & 1 != 0 {
        -sin_poly(reduced, square)
    } else {
        cos_poly(square)
    };
    if quadrant & 2 != 0 {
        value = -value;
    }
    value
}

/// Computes the paired sine/cosine approximation with one range reduction.
#[must_use]
pub fn sin_cos_approx(x: f32) -> (f32, f32) {
    assert_finite(x);
    assert!(x.abs() <= ANGLE_BOUND);
    let (reduced, quadrant) = range_reduce(x);
    let square = reduced * reduced;
    let sin_base = sin_poly(reduced, square);
    let cos_base = cos_poly(square);
    let (mut sin, mut cos) = if quadrant & 1 != 0 {
        (cos_base, -sin_base)
    } else {
        (sin_base, cos_base)
    };
    if quadrant & 2 != 0 {
        sin = -sin;
        cos = -cos;
    }
    (sin, cos)
}

#[must_use]
pub fn tan_approx(x: f32) -> f32 {
    assert_finite(x);
    assert!((0.0..=MAX_TAN_ARGUMENT).contains(&x));
    let t = x * TWO_OVER_PI;
    let quadrant_float = round_half_even(t) as f32;
    let reduced = t - quadrant_float;
    let square = reduced * reduced;
    let (sin, cos) = if quadrant_float == 1.0 {
        (cos_poly(square), -sin_poly(reduced, square))
    } else {
        (sin_poly(reduced, square), cos_poly(square))
    };
    MAX_TAN.min(sin / cos)
}

#[must_use]
pub fn atan2_approx(y: f32, x: f32) -> f32 {
    assert_finite(x);
    assert_finite(y);
    const P1: f32 = 3.145_516_7e-7;
    const P2: f32 = 0.999_973_6;
    const P3: f32 = 0.147_440_08;
    const P4: f32 = 0.309_981_44;
    const P5: f32 = 0.050_301_764;
    const P6: f32 = 0.147_103_92;
    const P7: f32 = 0.644_464_1;

    let abs_x = x.abs();
    let abs_y = y.abs();
    let max = abs_x.max(abs_y);
    let ratio = if max > 0.0 {
        abs_x.min(abs_y) / max
    } else {
        0.0
    };
    let t1 = P5 * ratio - P4;
    let t2 = t1 * ratio - P3;
    let t3 = t2 * ratio - P2;
    let t4 = t3 * ratio - P1;
    let numerator = -t4;
    let denominator = (P7 * ratio + P6) * ratio + 1.0;
    let result = numerator / denominator;
    let arc = if abs_y > abs_x {
        PI / 2.0 - result
    } else {
        result
    };
    let half = if x < 0.0 { PI - arc } else { arc };
    if y < 0.0 { -half } else { half }
}

#[must_use]
pub fn acos_approx(x: f32) -> f32 {
    assert_finite(x);
    assert!((-1.0..=1.0).contains(&x));
    let absolute = x.abs();
    let root = (1.0 - absolute).sqrt().min(1.0);
    let polynomial =
        1.570_728_8 + absolute * (-0.212_114_4 + absolute * (0.074_261 + -0.018_729_3 * absolute));
    let result = root * polynomial;
    if x < 0.0 { PI - result } else { result }
}

#[must_use]
pub fn asin_approx(x: f32) -> f32 {
    PI * 0.5 - acos_approx(x)
}

#[must_use]
pub fn sqrt_bounded(x: f32) -> f32 {
    assert_finite(x);
    assert!((0.0..=SIGNAL_BOUND).contains(&x));
    x.sqrt().min(65_536.0)
}

#[must_use]
pub fn sqrt_non_negative(x: f32) -> f32 {
    assert_finite(x);
    assert!(x >= 0.0);
    x.sqrt()
}

/// Rounds to the nearest integer and resolves half-way cases to an even result.
#[must_use]
pub fn round_half_even(x: f32) -> i32 {
    assert_finite(x);
    assert!(x.abs() <= 16_777_215.0);
    let mut rounded = x.round() as i32;
    if (x - rounded as f32).abs() == 0.5 && rounded % 2 != 0 {
        rounded -= if x > 0.0 { 1 } else { -1 };
    }
    rounded
}

#[must_use]
pub fn lerp(from: f32, to: f32, factor: f32) -> f32 {
    assert_signal(from);
    assert_signal(to);
    assert_unit(factor);
    (from + factor * (to - from)).clamp(-SIGNAL_BOUND, SIGNAL_BOUND)
}

#[must_use]
pub fn constrain(value: i32, low: i32, high: i32) -> i32 {
    assert!(low <= high);
    value.clamp(low, high)
}

#[must_use]
pub fn constrain_f(value: f32, low: f32, high: f32) -> f32 {
    assert_finite(value);
    assert_finite(low);
    assert_finite(high);
    assert!(low <= high);
    value.clamp(low, high)
}

#[must_use]
pub fn longitude_difference(to: i32, from: i32) -> i32 {
    let mut difference = i64::from(to) - i64::from(from);
    if difference > 1_800_000_000 {
        difference -= 3_600_000_000;
    } else if difference <= -1_800_000_000 {
        difference += 3_600_000_000;
    }
    i32::try_from(difference).expect("folded longitude fits i32")
}

#[must_use]
pub fn apply_deadband(value: i32, deadband: i32) -> i32 {
    assert!(value > i32::MIN);
    assert!(deadband >= 0);
    if value.abs() < deadband {
        0
    } else if value >= 0 {
        value - deadband
    } else {
        value + deadband
    }
}

#[must_use]
pub fn apply_deadband_f(value: f32, deadband: f32) -> f32 {
    assert_signal(value);
    assert_finite(deadband);
    assert!((0.0..=SIGNAL_BOUND).contains(&deadband));
    if value.abs() < deadband {
        0.0
    } else if value >= 0.0 {
        value - deadband
    } else {
        value + deadband
    }
}

#[must_use]
pub fn degrees_to_radians(degrees: i16) -> f32 {
    f32::from(degrees) * RAD_PER_DEGREE
}

#[must_use]
pub fn scale_range(value: i32, src_from: i32, src_to: i32, dest_from: i32, dest_to: i32) -> i32 {
    assert_ne!(src_from, src_to);
    let numerator =
        (i64::from(dest_to) - i64::from(dest_from)) * (i64::from(value) - i64::from(src_from));
    let denominator = i64::from(src_to) - i64::from(src_from);
    i32::try_from(numerator / denominator + i64::from(dest_from))
        .expect("mapped value must fit i32")
}

#[must_use]
pub fn scale_range_f(value: f32, src_from: f32, src_to: f32, dest_from: f32, dest_to: f32) -> f32 {
    for input in [value, src_from, src_to, dest_from, dest_to] {
        assert_signal(input);
    }
    assert!((src_to - src_from).abs() >= SMALLEST_SPAN);
    let numerator = (dest_to - dest_from) * (value - src_from);
    let denominator = src_to - src_from;
    numerator / denominator + dest_from
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ScaleMap {
    pub offset: f32,
    pub scale: f32,
}

impl ScaleMap {
    #[must_use]
    pub fn new(src_from: f32, src_to: f32, dest_from: f32, dest_to: f32) -> Self {
        for input in [src_from, src_to, dest_from, dest_to] {
            assert_signal(input);
        }
        let source_range = src_to - src_from;
        assert!(source_range.abs() >= SMALLEST_SPAN);
        let destination_range = dest_to - dest_from;
        let scale = destination_range / source_range;
        Self {
            offset: dest_from - src_from * scale,
            scale,
        }
    }

    #[must_use]
    pub fn apply(self, value: f32) -> f32 {
        assert_signal(value);
        value * self.scale + self.offset
    }
}

#[must_use]
pub fn gcd(mut numerator: i32, mut denominator: i32) -> i32 {
    assert!(numerator >= 0 && denominator >= 0);
    while denominator != 0 {
        let temporary = numerator % denominator;
        numerator = denominator;
        denominator = temporary;
    }
    numerator
}

fn order<T: PartialOrd + Copy>(values: &mut [T; 9], left: usize, right: usize) {
    if values[left] > values[right] {
        values.swap(left, right);
    }
}

fn median3<T: PartialOrd + Copy + Default>(input: [T; 3]) -> T {
    let mut values = [T::default(); 9];
    values[..3].copy_from_slice(&input);
    order(&mut values, 0, 1);
    order(&mut values, 1, 2);
    order(&mut values, 0, 1);
    values[1]
}

fn median5<T: PartialOrd + Copy + Default>(input: [T; 5]) -> T {
    let mut values = [T::default(); 9];
    values[..5].copy_from_slice(&input);
    for (left, right) in [(0, 1), (3, 4), (0, 3), (1, 4), (1, 2), (2, 3), (1, 2)] {
        order(&mut values, left, right);
    }
    values[2]
}

fn median7<T: PartialOrd + Copy + Default>(input: [T; 7]) -> T {
    let mut values = [T::default(); 9];
    values[..7].copy_from_slice(&input);
    for (left, right) in [
        (0, 5),
        (0, 3),
        (1, 6),
        (2, 4),
        (0, 1),
        (3, 5),
        (2, 6),
        (2, 3),
        (3, 6),
        (4, 5),
        (1, 4),
        (1, 3),
        (3, 4),
    ] {
        order(&mut values, left, right);
    }
    values[3]
}

fn median9<T: PartialOrd + Copy>(mut values: [T; 9]) -> T {
    for (left, right) in [
        (1, 2),
        (4, 5),
        (7, 8),
        (0, 1),
        (3, 4),
        (6, 7),
        (1, 2),
        (4, 5),
        (7, 8),
        (0, 3),
        (5, 8),
        (4, 7),
        (3, 6),
        (1, 4),
        (2, 5),
        (4, 7),
        (4, 2),
        (6, 4),
        (4, 2),
    ] {
        order(&mut values, left, right);
    }
    values[4]
}

#[must_use]
pub fn quick_median_3(values: [i32; 3]) -> i32 {
    median3(values)
}
#[must_use]
pub fn quick_median_5(values: [i32; 5]) -> i32 {
    median5(values)
}
#[must_use]
pub fn quick_median_7(values: [i32; 7]) -> i32 {
    median7(values)
}
#[must_use]
pub fn quick_median_9(values: [i32; 9]) -> i32 {
    median9(values)
}
#[must_use]
pub fn quick_median_3_f(values: [f32; 3]) -> f32 {
    median3(values)
}
#[must_use]
pub fn quick_median_5_f(values: [f32; 5]) -> f32 {
    median5(values)
}
#[must_use]
pub fn quick_median_7_f(values: [f32; 7]) -> f32 {
    median7(values)
}
#[must_use]
pub fn quick_median_9_f(values: [f32; 9]) -> f32 {
    median9(values)
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RunningStats {
    pub old_mean: f32,
    pub new_mean: f32,
    pub old_variance: f32,
    pub new_variance: f32,
    pub count: u32,
}

impl RunningStats {
    pub fn clear(&mut self) {
        *self = Self::default();
    }

    pub fn push(&mut self, value: f32) {
        assert_signal(value);
        assert!(self.count < MAX_SAMPLES);
        let count = self.count + 1;
        if count == 1 {
            *self = Self {
                old_mean: value,
                new_mean: value,
                old_variance: 0.0,
                new_variance: 0.0,
                count,
            };
        } else {
            let mean = (self.old_mean + (value - self.old_mean) / count as f32)
                .clamp(-SIGNAL_BOUND, SIGNAL_BOUND);
            let product = (value - self.old_mean) * (value - mean);
            let variance = (self.old_variance + product).clamp(0.0, VARIANCE_BOUND);
            *self = Self {
                old_mean: mean,
                new_mean: mean,
                old_variance: variance,
                new_variance: variance,
                count,
            };
        }
    }

    #[must_use]
    pub fn variance(self) -> f32 {
        if self.count > 1 {
            self.new_variance / (self.count - 1) as f32
        } else {
            0.0
        }
    }

    #[must_use]
    pub fn standard_deviation(self) -> f32 {
        self.variance().sqrt()
    }
}

fn shift_right_12(value: i32) -> i32 {
    (value - value.rem_euclid(4096)) / 4096
}

#[must_use]
pub fn q_percent(q: i32) -> i16 {
    assert!((-65_536..=65_536).contains(&q));
    i16::try_from(shift_right_12(100 * q)).expect("Q percent fits i16")
}

#[must_use]
pub fn q_multiply(q: i32, input: i16) -> i16 {
    assert!((-(4096 - 1)..=4096).contains(&q));
    i16::try_from(shift_right_12(i32::from(input) * q)).expect("Q product fits i16")
}

#[must_use]
pub fn q_construct(numerator: i16, denominator: i16) -> i32 {
    assert_ne!(denominator, 0);
    (i32::from(numerator) * 4096) / i32::from(denominator)
}

#[must_use]
pub fn smooth_step_up_transition(x: f32, center: f32, width: f32) -> f32 {
    assert_signal(x);
    assert_signal(center);
    assert_finite(width);
    assert!((SMALLEST_SPAN..=SIGNAL_BOUND).contains(&width));
    let half_width = width * 0.5;
    let left = center - half_width;
    let right = center + half_width;
    if x < left {
        0.0
    } else if x > right {
        1.0
    } else {
        let t = (x - left) / width;
        (t * t * (3.0 - 2.0 * t)).clamp(0.0, 1.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn half_even_rounding_handles_both_signs() {
        assert_eq!(round_half_even(2.5), 2);
        assert_eq!(round_half_even(3.5), 4);
        assert_eq!(round_half_even(-2.5), -2);
        assert_eq!(round_half_even(-3.5), -4);
    }

    #[test]
    fn longitude_folds_across_antimeridian() {
        assert_eq!(
            longitude_difference(-1_700_000_000, 1_700_000_000),
            200_000_000
        );
        assert_eq!(
            longitude_difference(1_700_000_000, -1_700_000_000),
            -200_000_000
        );
    }

    #[test]
    fn stats_empty_and_single_sample_have_zero_variance() {
        let mut stats = RunningStats::default();
        assert_eq!(stats.variance(), 0.0);
        stats.push(42.0);
        assert_eq!(stats.variance(), 0.0);
        assert_eq!(stats.new_mean, 42.0);
    }
}
