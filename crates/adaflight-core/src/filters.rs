//! Discrete-time filters translated from `Adaflight.Filters`.

#![allow(
    clippy::approx_constant,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::float_cmp,
    clippy::missing_panics_doc
)]

use crate::maths::{
    MAX_TAN_ARGUMENT, PI, RAD_PER_DEGREE, SIGNAL_BOUND, assert_signal, constrain_f, lerp,
    sin_approx, sqrt_bounded, tan_approx,
};

const TWO_PI: f32 = 2.0 * PI;
const CUTOFF_CORRECTION_PT2: f32 = 1.553_774;
const CUTOFF_CORRECTION_PT3: f32 = 1.961_459_2;
const MAX_FREQUENCY: f32 = 1_048_576.0;
const MAX_QUALITY: f32 = 1_048_576.0;
const MIN_QUALITY: f32 = 0.000_000_953_674_3;

fn assert_finite_range(value: f32, low: f32, high: f32) {
    assert!(value.is_finite());
    assert!((low..=high).contains(&value));
}

fn assert_frequency(value: f32) {
    assert_finite_range(value, 0.0, MAX_FREQUENCY);
}
fn assert_period(value: f32) {
    assert_finite_range(value, 0.0, MAX_FREQUENCY);
}
fn assert_unit(value: f32) {
    assert_finite_range(value, 0.0, 1.0);
}

fn gain_from_omega(omega: f32) -> f32 {
    (omega / (omega + 1.0)).min(1.0)
}

fn gain_from_delay(scaled_delay: f32, period: f32) -> f32 {
    if scaled_delay <= 0.0 {
        1.0
    } else {
        (period / (period + scaled_delay)).min(1.0)
    }
}

#[must_use]
pub fn pt1_gain(cutoff: f32, period: f32) -> f32 {
    assert_frequency(cutoff);
    assert_period(period);
    gain_from_omega(TWO_PI * cutoff * period)
}

#[must_use]
pub fn pt2_gain(cutoff: f32, period: f32) -> f32 {
    assert_frequency(cutoff);
    assert_period(period);
    gain_from_omega(TWO_PI * (cutoff * CUTOFF_CORRECTION_PT2) * period)
}

#[must_use]
pub fn pt3_gain(cutoff: f32, period: f32) -> f32 {
    assert_frequency(cutoff);
    assert_period(period);
    gain_from_omega(TWO_PI * (cutoff * CUTOFF_CORRECTION_PT3) * period)
}

#[must_use]
pub fn pt1_gain_from_delay(delay: f32, period: f32) -> f32 {
    assert_finite_range(delay, -MAX_FREQUENCY, MAX_FREQUENCY);
    assert_period(period);
    gain_from_delay(delay, period)
}

#[must_use]
pub fn pt2_gain_from_delay(delay: f32, period: f32) -> f32 {
    assert_finite_range(delay, -MAX_FREQUENCY, MAX_FREQUENCY);
    assert_period(period);
    if delay <= 0.0 {
        1.0
    } else {
        (period / (period + delay * CUTOFF_CORRECTION_PT2)).min(1.0)
    }
}

#[must_use]
pub fn pt3_gain_from_delay(delay: f32, period: f32) -> f32 {
    assert_finite_range(delay, -MAX_FREQUENCY, MAX_FREQUENCY);
    assert_period(period);
    if delay <= 0.0 {
        1.0
    } else {
        (period / (period + delay * CUTOFF_CORRECTION_PT3)).min(1.0)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pt1 {
    pub state: f32,
    pub gain: f32,
}

impl Pt1 {
    #[must_use]
    pub fn new(gain: f32) -> Self {
        assert_unit(gain);
        Self { state: 0.0, gain }
    }
    pub fn update_gain(&mut self, gain: f32) {
        assert_unit(gain);
        self.gain = gain;
    }
    pub fn apply(&mut self, input: f32) -> f32 {
        assert_signal(input);
        self.state = lerp(self.state, input, self.gain);
        self.state
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pt2 {
    pub state: f32,
    pub state1: f32,
    pub gain: f32,
}

impl Pt2 {
    #[must_use]
    pub fn new(gain: f32) -> Self {
        assert_unit(gain);
        Self {
            state: 0.0,
            state1: 0.0,
            gain,
        }
    }
    pub fn update_gain(&mut self, gain: f32) {
        assert_unit(gain);
        self.gain = gain;
    }
    pub fn apply(&mut self, input: f32) -> f32 {
        assert_signal(input);
        self.state1 = lerp(self.state1, input, self.gain);
        self.state = lerp(self.state, self.state1, self.gain);
        self.state
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pt3 {
    pub state: f32,
    pub state1: f32,
    pub state2: f32,
    pub gain: f32,
}

impl Pt3 {
    #[must_use]
    pub fn new(gain: f32) -> Self {
        assert_unit(gain);
        Self {
            state: 0.0,
            state1: 0.0,
            state2: 0.0,
            gain,
        }
    }
    pub fn update_gain(&mut self, gain: f32) {
        assert_unit(gain);
        self.gain = gain;
    }
    pub fn apply(&mut self, input: f32) -> f32 {
        assert_signal(input);
        self.state1 = lerp(self.state1, input, self.gain);
        self.state2 = lerp(self.state2, self.state1, self.gain);
        self.state = lerp(self.state, self.state2, self.gain);
        self.state
    }
}

#[must_use]
pub fn notch_quality(center: f32, cutoff: f32) -> f32 {
    assert_frequency(center);
    assert_frequency(cutoff);
    assert!(cutoff >= 1.0 && center >= cutoff + 1.0);
    let denominator = 1.0_f32.max(center * center - cutoff * cutoff);
    (center * cutoff / denominator).clamp(MIN_QUALITY, MAX_QUALITY)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SvfLowpass {
    pub frequency: f32,
    pub a1: f32,
    pub a2: f32,
    pub ic1: f32,
    pub ic2: f32,
}

impl Default for SvfLowpass {
    fn default() -> Self {
        Self {
            frequency: 0.0,
            a1: 1.0,
            a2: 0.0,
            ic1: 0.0,
            ic2: 0.0,
        }
    }
}

impl SvfLowpass {
    #[must_use]
    pub fn new(cutoff: f32, period: f32) -> Self {
        let mut value = Self::default();
        value.update(cutoff, period);
        value
    }
    pub fn update(&mut self, cutoff: f32, period: f32) {
        assert_frequency(cutoff);
        assert_period(period);
        let frequency = tan_approx(constrain_f(PI * cutoff * period, 0.0, MAX_TAN_ARGUMENT));
        let inverse = 1.0 / (1.0 + frequency * (frequency + 1.414_213_5));
        self.a1 = inverse;
        self.a2 = frequency * inverse;
        self.frequency = frequency;
    }
    pub fn apply(&mut self, input: f32) -> f32 {
        assert_signal(input);
        let v3 = input - self.ic2;
        let v1 = self.a1 * self.ic1 + self.a2 * v3;
        let v2 = self.ic2 + self.frequency * v1;
        self.ic1 = (2.0 * v1 - self.ic1).clamp(-SIGNAL_BOUND, SIGNAL_BOUND);
        self.ic2 = (2.0 * v2 - self.ic2).clamp(-SIGNAL_BOUND, SIGNAL_BOUND);
        v2.clamp(-SIGNAL_BOUND, SIGNAL_BOUND)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SvfNotch {
    pub a1: f32,
    pub a2q: f32,
    pub fq: f32,
    pub ic1q: f32,
    pub ic2: f32,
}

impl Default for SvfNotch {
    fn default() -> Self {
        Self {
            a1: 1.0,
            a2q: 0.0,
            fq: 0.0,
            ic1q: 0.0,
            ic2: 0.0,
        }
    }
}

impl SvfNotch {
    #[must_use]
    pub fn new(center: f32, period: f32, quality: f32) -> Self {
        let mut value = Self::default();
        value.update(center, period, quality);
        value
    }
    pub fn update(&mut self, center: f32, period: f32, quality: f32) {
        assert_frequency(center);
        assert_period(period);
        assert_finite_range(quality, MIN_QUALITY, MAX_QUALITY);
        let frequency = tan_approx(constrain_f(PI * center * period, 0.0, MAX_TAN_ARGUMENT));
        let inverse_quality = 1.0 / quality;
        let inverse = 1.0 / (1.0 + frequency * (frequency + inverse_quality));
        self.a1 = inverse;
        self.a2q = (frequency * inverse) * inverse_quality;
        self.fq = frequency * quality;
    }
    pub fn apply(&mut self, input: f32) -> f32 {
        assert_signal(input);
        let v3 = input - self.ic2;
        let v1q = self.a1 * self.ic1q + self.a2q * v3;
        let v2 = self.ic2 + self.fq * v1q;
        self.ic1q = (2.0 * v1q - self.ic1q).clamp(-SIGNAL_BOUND, SIGNAL_BOUND);
        self.ic2 = (2.0 * v2 - self.ic2).clamp(-SIGNAL_BOUND, SIGNAL_BOUND);
        (input - v1q).clamp(-SIGNAL_BOUND, SIGNAL_BOUND)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WeightedNotch {
    pub frequency: f32,
    pub a1: f32,
    pub a2: f32,
    pub weighted_inverse_quality: f32,
    pub ic1: [f32; 3],
    pub ic2: [f32; 3],
}

impl Default for WeightedNotch {
    fn default() -> Self {
        Self {
            frequency: 0.0,
            a1: 1.0,
            a2: 0.0,
            weighted_inverse_quality: 0.0,
            ic1: [0.0; 3],
            ic2: [0.0; 3],
        }
    }
}

impl WeightedNotch {
    #[must_use]
    pub fn new(center: f32, period: f32, quality: f32, weight: f32) -> Self {
        let mut value = Self::default();
        value.update(center, period, quality, weight);
        value
    }
    pub fn update(&mut self, center: f32, period: f32, quality: f32, weight: f32) {
        assert_frequency(center);
        assert_period(period);
        assert_finite_range(quality, MIN_QUALITY, MAX_QUALITY);
        assert_unit(weight);
        let frequency = tan_approx(constrain_f(PI * center * period, 0.0, MAX_TAN_ARGUMENT));
        let inverse_quality = 1.0 / quality;
        let a1 = 1.0 / (1.0 + frequency * (frequency + inverse_quality));
        self.frequency = frequency;
        self.a1 = a1;
        self.a2 = frequency * a1;
        self.weighted_inverse_quality = inverse_quality * weight;
    }
    pub fn apply(&mut self, values: &mut [f32; 3]) {
        for (axis, value) in values.iter_mut().enumerate() {
            assert_signal(*value);
            let v3 = *value - self.ic2[axis];
            let v1 = self.a1 * self.ic1[axis] + self.a2 * v3;
            let v2 = self.ic2[axis] + self.frequency * v1;
            self.ic1[axis] = (2.0 * v1 - self.ic1[axis]).clamp(-SIGNAL_BOUND, SIGNAL_BOUND);
            self.ic2[axis] = (2.0 * v2 - self.ic2[axis]).clamp(-SIGNAL_BOUND, SIGNAL_BOUND);
            *value =
                (*value - self.weighted_inverse_quality * v1).clamp(-SIGNAL_BOUND, SIGNAL_BOUND);
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhaseComp {
    pub b0: f32,
    pub b1: f32,
    pub a1: f32,
    pub x1: f32,
    pub y1: f32,
}

impl Default for PhaseComp {
    fn default() -> Self {
        Self {
            b0: 1.0,
            b1: 0.0,
            a1: 0.0,
            x1: 0.0,
            y1: 0.0,
        }
    }
}

impl PhaseComp {
    #[must_use]
    pub fn new(center: f32, phase: f32, loop_time_us: u32) -> Self {
        let mut value = Self::default();
        value.update(center, phase, loop_time_us);
        value
    }
    pub fn update(&mut self, center: f32, phase: f32, loop_time_us: u32) {
        assert_frequency(center);
        assert!(center >= 1.0);
        assert_finite_range(phase, -89.0, 89.0);
        assert!((1..=1_000_000).contains(&loop_time_us));
        assert!(center * loop_time_us as f32 <= 400_000.0);
        let omega = TWO_PI * center * loop_time_us as f32 * 1.0e-6;
        let sine = sin_approx(phase * RAD_PER_DEGREE);
        let gain = (1.0 + sine).max(0.0) / (1.0 - sine).max(1.0e-4);
        let root = sqrt_bounded(gain).max(1.0e-3);
        let alpha = (12.0 - omega * omega) / (6.0 * omega * root);
        let b0 = 1.0 + alpha * gain;
        let b1 = 2.0 - b0;
        let a1 = 1.0 - alpha;
        let a0 = 1.0 / (1.0 + alpha);
        let bound = 2.0_f32.powi(48);
        self.b0 = (b0 * a0).clamp(-bound, bound);
        self.b1 = (b1 * a0).clamp(-bound, bound);
        self.a1 = (a1 * a0).clamp(-bound, bound);
    }
    pub fn apply(&mut self, input: f32) -> f32 {
        assert_signal(input);
        let result = (self.b0 * input + self.b1 * self.x1 - self.a1 * self.y1)
            .clamp(-SIGNAL_BOUND, SIGNAL_BOUND);
        self.x1 = input;
        self.y1 = result;
        result
    }
    pub fn reset(&mut self) {
        self.x1 = 0.0;
        self.y1 = 0.0;
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SlewFilter {
    pub state: f32,
    pub slew_limit: f32,
    pub threshold: f32,
}

impl SlewFilter {
    #[must_use]
    pub fn new(slew_limit: f32, threshold: f32) -> Self {
        assert_finite_range(slew_limit, 0.0, SIGNAL_BOUND);
        assert_finite_range(threshold, 0.0, SIGNAL_BOUND);
        Self {
            state: 0.0,
            slew_limit,
            threshold,
        }
    }
    pub fn apply(&mut self, input: f32) -> f32 {
        assert_signal(input);
        if self.state >= self.threshold {
            if input >= self.state - self.slew_limit {
                self.state = input;
            }
        } else if self.state <= -self.threshold {
            if input <= self.state + self.slew_limit {
                self.state = input;
            }
        } else {
            self.state = input;
        }
        self.state
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MovingAverage {
    pub index: usize,
    pub size: usize,
    pub buffer: [f32; 32],
    pub primed: bool,
}

impl MovingAverage {
    #[must_use]
    pub fn new(size: usize) -> Self {
        assert!((1..=32).contains(&size));
        Self {
            index: 0,
            size,
            buffer: [0.0; 32],
            primed: false,
        }
    }
    pub fn update(&mut self, input: f32) -> f32 {
        assert_signal(input);
        self.buffer[self.index] = input;
        if self.index + 1 == self.size {
            self.index = 0;
            self.primed = true;
        } else {
            self.index += 1;
        }
        let denominator = if self.primed { self.size } else { self.index };
        let mut sum = 0.0;
        for value in &self.buffer[..denominator] {
            sum += *value;
        }
        (sum / denominator as f32).clamp(-SIGNAL_BOUND, SIGNAL_BOUND)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SimpleLowpass {
    pub fixed_point: i32,
    pub beta_scale: i32,
    pub input_scale: i32,
}

impl SimpleLowpass {
    #[must_use]
    pub fn new(beta_shift: u8, fixed_point_shift: u8) -> Self {
        assert!(beta_shift <= 15 && fixed_point_shift <= 15);
        Self {
            fixed_point: 0,
            beta_scale: 1_i32 << beta_shift,
            input_scale: 1_i32 << fixed_point_shift,
        }
    }
    pub fn update(&mut self, input: i32) -> i32 {
        assert!((-32_768..=32_768).contains(&input));
        let bound = 32_768_i64 * i64::from(self.input_scale);
        let wide = i64::from(self.fixed_point) * i64::from(self.beta_scale)
            - i64::from(self.fixed_point)
            + i64::from(input) * i64::from(self.input_scale);
        let next = floor_div(wide, i64::from(self.beta_scale));
        self.fixed_point =
            i32::try_from(next.clamp(-bound, bound)).expect("bounded accumulator fits i32");
        i32::try_from(floor_div(
            i64::from(self.fixed_point),
            i64::from(self.input_scale),
        ))
        .expect("bounded output fits i32")
    }
}

fn floor_div(value: i64, divisor: i64) -> i64 {
    (value - value.rem_euclid(divisor)) / divisor
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MeanAccumulator {
    pub sum: i32,
    pub count: u32,
}

impl MeanAccumulator {
    pub fn clear(&mut self) {
        *self = Self::default();
    }
    pub fn add(&mut self, value: i8) {
        assert!(self.count < 1_048_576);
        self.sum += i32::from(value);
        self.count += 1;
    }
    pub fn calculate(&mut self, default: i8) -> i8 {
        let result = if self.count > 0 {
            i8::try_from(self.sum / i32::try_from(self.count).expect("count fits i32"))
                .expect("mean fits i8")
        } else {
            default
        };
        self.clear();
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recursive_filter_state_saturates() {
        let mut filter = Pt1::new(1.0);
        assert_eq!(filter.apply(SIGNAL_BOUND), SIGNAL_BOUND);
        assert_eq!(filter.apply(-SIGNAL_BOUND), -SIGNAL_BOUND);
    }

    #[test]
    fn phase_reset_preserves_coefficients() {
        let mut filter = PhaseComp::new(100.0, 15.0, 1_000);
        let coefficients = (filter.b0, filter.b1, filter.a1);
        filter.apply(10.0);
        filter.reset();
        assert_eq!((filter.b0, filter.b1, filter.a1), coefficients);
        assert_eq!((filter.x1, filter.y1), (0.0, 0.0));
    }

    #[test]
    fn mean_returns_default_then_clears_samples() {
        let mut accumulator = MeanAccumulator::default();
        assert_eq!(accumulator.calculate(7), 7);
        accumulator.add(-3);
        accumulator.add(-4);
        assert_eq!(accumulator.calculate(0), -3);
        assert_eq!(accumulator, MeanAccumulator::default());
    }
}
