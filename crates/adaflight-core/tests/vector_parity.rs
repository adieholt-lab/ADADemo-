#![allow(
    clippy::many_single_char_names,
    clippy::similar_names,
    clippy::too_many_lines
)]

use adaflight_core::{filters::*, maths::*};

const MATHS_VECTORS: &str = include_str!("vectors/maths.csv");
const FILTER_VECTORS: &str = include_str!("vectors/filters.csv");

#[derive(Default)]
struct Reporter {
    cases: usize,
    failures: Vec<String>,
}

impl Reporter {
    fn float(&mut self, line: usize, name: &str, expected: u32, actual: f32, tolerance: i64) {
        self.cases += 1;
        let actual = actual.to_bits();
        let distance = (float_key(expected) - float_key(actual)).abs();
        if distance > tolerance {
            self.failures.push(format!(
                "line {line} {name}: expected {expected:08x}, got {actual:08x}, ULP {distance} (allowed {tolerance})"
            ));
        }
    }

    fn integer(&mut self, line: usize, name: &str, expected: i64, actual: i64) {
        self.cases += 1;
        if expected != actual {
            self.failures.push(format!(
                "line {line} {name}: expected {expected}, got {actual}"
            ));
        }
    }

    fn invalid(&mut self, line: usize, message: impl Into<String>) {
        self.failures
            .push(format!("line {line}: {}", message.into()));
    }

    fn finish(self, suite: &str) {
        assert!(self.cases > 0, "{suite}: no vectors were checked");
        if !self.failures.is_empty() {
            let shown = self
                .failures
                .iter()
                .take(20)
                .cloned()
                .collect::<Vec<_>>()
                .join("\n");
            panic!(
                "{suite}: {} mismatches across {} checks (first {}):\n{shown}",
                self.failures.len(),
                self.cases,
                self.failures.len().min(20)
            );
        }
    }
}

fn float_key(bits: u32) -> i64 {
    if bits & 0x8000_0000 != 0 {
        -i64::from(bits & 0x7fff_ffff)
    } else {
        i64::from(bits)
    }
}

fn bits(fields: &[&str], index: usize) -> u32 {
    u32::from_str_radix(fields[index], 16)
        .unwrap_or_else(|error| panic!("invalid hex float {}: {error}", fields[index]))
}

fn float(fields: &[&str], index: usize) -> f32 {
    f32::from_bits(bits(fields, index))
}

fn integer(fields: &[&str], index: usize) -> i64 {
    fields[index]
        .parse()
        .unwrap_or_else(|error| panic!("invalid integer {}: {error}", fields[index]))
}

fn int32(fields: &[&str], index: usize) -> i32 {
    i32::try_from(integer(fields, index)).expect("vector integer fits i32")
}

fn int16(fields: &[&str], index: usize) -> i16 {
    i16::try_from(integer(fields, index)).expect("vector integer fits i16")
}

#[test]
fn maths_vectors_match_upstream_binary32_results() {
    let mut reporter = Reporter::default();
    let mut sequence = None;
    let mut stats = RunningStats::default();

    for (offset, raw_line) in MATHS_VECTORS.lines().enumerate() {
        let line = offset + 1;
        let fields = raw_line.split(',').collect::<Vec<_>>();
        let Some(name) = fields.first().copied() else {
            reporter.invalid(line, "empty record");
            continue;
        };
        match name {
            "sin" => reporter.float(
                line,
                name,
                bits(&fields, 2),
                sin_approx(float(&fields, 1)),
                0,
            ),
            "cos" => reporter.float(
                line,
                name,
                bits(&fields, 2),
                cos_approx(float(&fields, 1)),
                0,
            ),
            "sincos" => {
                let (sin, cos) = sin_cos_approx(float(&fields, 1));
                reporter.float(line, "sincos.s", bits(&fields, 2), sin, 0);
                reporter.float(line, "sincos.c", bits(&fields, 3), cos, 0);
            }
            "tan" => reporter.float(
                line,
                name,
                bits(&fields, 2),
                tan_approx(float(&fields, 1)),
                0,
            ),
            "atan2" => reporter.float(
                line,
                name,
                bits(&fields, 3),
                atan2_approx(float(&fields, 1), float(&fields, 2)),
                0,
            ),
            "acos" => reporter.float(
                line,
                name,
                bits(&fields, 2),
                acos_approx(float(&fields, 1)),
                0,
            ),
            "asin" => reporter.float(
                line,
                name,
                bits(&fields, 2),
                asin_approx(float(&fields, 1)),
                0,
            ),
            "constrain" => reporter.integer(
                line,
                name,
                integer(&fields, 4),
                i64::from(constrain(
                    int32(&fields, 1),
                    int32(&fields, 2),
                    int32(&fields, 3),
                )),
            ),
            "constrainf" => reporter.float(
                line,
                name,
                bits(&fields, 4),
                constrain_f(float(&fields, 1), float(&fields, 2), float(&fields, 3)),
                0,
            ),
            "deadband" => reporter.integer(
                line,
                name,
                integer(&fields, 3),
                i64::from(apply_deadband(int32(&fields, 1), int32(&fields, 2))),
            ),
            "deadbandf" => reporter.float(
                line,
                name,
                bits(&fields, 3),
                apply_deadband_f(float(&fields, 1), float(&fields, 2)),
                0,
            ),
            "deg2rad" => reporter.float(
                line,
                name,
                bits(&fields, 2),
                degrees_to_radians(int16(&fields, 1)),
                0,
            ),
            "scalerange" => reporter.integer(
                line,
                name,
                integer(&fields, 6),
                i64::from(scale_range(
                    int32(&fields, 1),
                    int32(&fields, 2),
                    int32(&fields, 3),
                    int32(&fields, 4),
                    int32(&fields, 5),
                )),
            ),
            "scalerangef" => reporter.float(
                line,
                name,
                bits(&fields, 6),
                scale_range_f(
                    float(&fields, 1),
                    float(&fields, 2),
                    float(&fields, 3),
                    float(&fields, 4),
                    float(&fields, 5),
                ),
                0,
            ),
            "scalemap" => {
                let map = ScaleMap::new(
                    float(&fields, 1),
                    float(&fields, 2),
                    float(&fields, 3),
                    float(&fields, 4),
                );
                reporter.float(line, "scalemap.scale", bits(&fields, 5), map.scale, 0);
                reporter.float(line, "scalemap.offset", bits(&fields, 6), map.offset, 0);
                reporter.float(
                    line,
                    "scalemap.apply",
                    bits(&fields, 8),
                    map.apply(float(&fields, 7)),
                    0,
                );
            }
            "gcd" => reporter.integer(
                line,
                name,
                integer(&fields, 3),
                i64::from(gcd(int32(&fields, 1), int32(&fields, 2))),
            ),
            "median3" => reporter.integer(
                line,
                name,
                integer(&fields, 4),
                i64::from(quick_median_3([
                    int32(&fields, 1),
                    int32(&fields, 2),
                    int32(&fields, 3),
                ])),
            ),
            "median5" => reporter.integer(
                line,
                name,
                integer(&fields, 6),
                i64::from(quick_median_5(std::array::from_fn(|index| {
                    int32(&fields, index + 1)
                }))),
            ),
            "median7" => reporter.integer(
                line,
                name,
                integer(&fields, 8),
                i64::from(quick_median_7(std::array::from_fn(|index| {
                    int32(&fields, index + 1)
                }))),
            ),
            "median9" => reporter.integer(
                line,
                name,
                integer(&fields, 10),
                i64::from(quick_median_9(std::array::from_fn(|index| {
                    int32(&fields, index + 1)
                }))),
            ),
            "median3f" => reporter.float(
                line,
                name,
                bits(&fields, 4),
                quick_median_3_f(std::array::from_fn(|index| float(&fields, index + 1))),
                0,
            ),
            "median5f" => reporter.float(
                line,
                name,
                bits(&fields, 6),
                quick_median_5_f(std::array::from_fn(|index| float(&fields, index + 1))),
                0,
            ),
            "median7f" => reporter.float(
                line,
                name,
                bits(&fields, 8),
                quick_median_7_f(std::array::from_fn(|index| float(&fields, index + 1))),
                0,
            ),
            "median9f" => reporter.float(
                line,
                name,
                bits(&fields, 10),
                quick_median_9_f(std::array::from_fn(|index| float(&fields, index + 1))),
                0,
            ),
            "stats" => {
                let next_sequence = integer(&fields, 1);
                if sequence != Some(next_sequence) {
                    sequence = Some(next_sequence);
                    stats.clear();
                }
                stats.push(float(&fields, 2));
                reporter.float(line, "stats.mean", bits(&fields, 3), stats.new_mean, 0);
                reporter.float(
                    line,
                    "stats.variance",
                    bits(&fields, 4),
                    stats.variance(),
                    0,
                );
                reporter.float(
                    line,
                    "stats.stddev",
                    bits(&fields, 5),
                    stats.standard_deviation(),
                    0,
                );
            }
            "qpercent" => reporter.integer(
                line,
                name,
                integer(&fields, 2),
                i64::from(q_percent(int32(&fields, 1))),
            ),
            "qmultiply" => reporter.integer(
                line,
                name,
                integer(&fields, 3),
                i64::from(q_multiply(int32(&fields, 1), int16(&fields, 2))),
            ),
            "qconstruct" => reporter.integer(
                line,
                name,
                integer(&fields, 3),
                i64::from(q_construct(int16(&fields, 1), int16(&fields, 2))),
            ),
            "smoothstep" => reporter.float(
                line,
                name,
                bits(&fields, 4),
                smooth_step_up_transition(float(&fields, 1), float(&fields, 2), float(&fields, 3)),
                0,
            ),
            unknown => reporter.invalid(line, format!("unknown maths record {unknown}")),
        }
    }
    reporter.finish("maths vectors");
}

#[test]
fn filter_vectors_match_upstream_binary32_results() {
    let mut reporter = Reporter::default();
    let mut pt_sequence = None;
    let (mut pt1, mut pt2, mut pt3) = (Pt1::default(), Pt2::default(), Pt3::default());
    let mut lowpass = SvfLowpass::default();
    let mut notch = SvfNotch::default();
    let mut weighted_notch = WeightedNotch::default();
    let mut phase_comp = PhaseComp::default();
    let mut slew_sequence = None;
    let mut slew = SlewFilter::default();
    let mut average_sequence = None;
    let mut average = None;
    let mut simple_sequence = None;
    let mut simple = SimpleLowpass::default();
    let mut mean_sequence = None;
    let mut mean = MeanAccumulator::default();

    for (offset, raw_line) in FILTER_VECTORS.lines().enumerate() {
        let line = offset + 1;
        let fields = raw_line.split(',').collect::<Vec<_>>();
        let Some(name) = fields.first().copied() else {
            reporter.invalid(line, "empty record");
            continue;
        };
        match name {
            "pt1gain" => reporter.float(
                line,
                name,
                bits(&fields, 3),
                pt1_gain(float(&fields, 1), float(&fields, 2)),
                0,
            ),
            "pt2gain" => reporter.float(
                line,
                name,
                bits(&fields, 3),
                pt2_gain(float(&fields, 1), float(&fields, 2)),
                0,
            ),
            "pt3gain" => reporter.float(
                line,
                name,
                bits(&fields, 3),
                pt3_gain(float(&fields, 1), float(&fields, 2)),
                0,
            ),
            "pt1delay" => reporter.float(
                line,
                name,
                bits(&fields, 3),
                pt1_gain_from_delay(float(&fields, 1), float(&fields, 2)),
                0,
            ),
            "pt2delay" => reporter.float(
                line,
                name,
                bits(&fields, 3),
                pt2_gain_from_delay(float(&fields, 1), float(&fields, 2)),
                0,
            ),
            "pt3delay" => reporter.float(
                line,
                name,
                bits(&fields, 3),
                pt3_gain_from_delay(float(&fields, 1), float(&fields, 2)),
                0,
            ),
            "pt1" | "pt2" | "pt3" => {
                let next_sequence = integer(&fields, 1);
                if pt_sequence != Some(next_sequence) {
                    pt_sequence = Some(next_sequence);
                    let gain = float(&fields, 2);
                    pt1 = Pt1::new(gain);
                    pt2 = Pt2::new(gain);
                    pt3 = Pt3::new(gain);
                }
                let input = float(&fields, 3);
                let actual = match name {
                    "pt1" => pt1.apply(input),
                    "pt2" => pt2.apply(input),
                    _ => pt3.apply(input),
                };
                reporter.float(line, name, bits(&fields, 4), actual, 0);
            }
            "notchq" => reporter.float(
                line,
                name,
                bits(&fields, 3),
                notch_quality(float(&fields, 1), float(&fields, 2)),
                0,
            ),
            "svflpinit" => {
                lowpass = SvfLowpass::new(float(&fields, 2), float(&fields, 3));
                reporter.float(line, "svflpinit.f", bits(&fields, 4), lowpass.frequency, 0);
                reporter.float(line, "svflpinit.a1", bits(&fields, 5), lowpass.a1, 0);
                reporter.float(line, "svflpinit.a2", bits(&fields, 6), lowpass.a2, 0);
            }
            "svfnotchinit" => {
                notch = SvfNotch::new(float(&fields, 2), float(&fields, 3), float(&fields, 4));
                reporter.float(line, "svfnotchinit.a1", bits(&fields, 5), notch.a1, 0);
                reporter.float(line, "svfnotchinit.a2q", bits(&fields, 6), notch.a2q, 0);
                reporter.float(line, "svfnotchinit.fq", bits(&fields, 7), notch.fq, 0);
            }
            "rpmnotchinit" => {
                weighted_notch = WeightedNotch::new(
                    float(&fields, 2),
                    float(&fields, 3),
                    float(&fields, 4),
                    float(&fields, 5),
                );
                reporter.float(
                    line,
                    "rpmnotchinit.f",
                    bits(&fields, 6),
                    weighted_notch.frequency,
                    0,
                );
                reporter.float(
                    line,
                    "rpmnotchinit.a1",
                    bits(&fields, 7),
                    weighted_notch.a1,
                    0,
                );
                reporter.float(
                    line,
                    "rpmnotchinit.a2",
                    bits(&fields, 8),
                    weighted_notch.a2,
                    0,
                );
                reporter.float(
                    line,
                    "rpmnotchinit.wq",
                    bits(&fields, 9),
                    weighted_notch.weighted_inverse_quality,
                    0,
                );
            }
            "svflp" => reporter.float(
                line,
                name,
                bits(&fields, 3),
                lowpass.apply(float(&fields, 2)),
                0,
            ),
            "svfnotch" => reporter.float(
                line,
                name,
                bits(&fields, 3),
                notch.apply(float(&fields, 2)),
                0,
            ),
            "rpmnotch" => {
                let mut values = [float(&fields, 2), float(&fields, 3), float(&fields, 4)];
                weighted_notch.apply(&mut values);
                reporter.float(line, "rpmnotch.roll", bits(&fields, 5), values[0], 0);
                reporter.float(line, "rpmnotch.pitch", bits(&fields, 6), values[1], 0);
                reporter.float(line, "rpmnotch.yaw", bits(&fields, 7), values[2], 0);
            }
            "phasecompinit" => {
                phase_comp = PhaseComp::new(
                    float(&fields, 2),
                    float(&fields, 3),
                    u32::try_from(integer(&fields, 4)).expect("loop time fits u32"),
                );
                reporter.float(line, "phasecompinit.b0", bits(&fields, 5), phase_comp.b0, 0);
                reporter.float(line, "phasecompinit.b1", bits(&fields, 6), phase_comp.b1, 0);
                reporter.float(line, "phasecompinit.a1", bits(&fields, 7), phase_comp.a1, 0);
            }
            "phasecomp" => reporter.float(
                line,
                name,
                bits(&fields, 3),
                phase_comp.apply(float(&fields, 2)),
                0,
            ),
            "slew" => {
                let next_sequence = integer(&fields, 1);
                if slew_sequence != Some(next_sequence) {
                    slew_sequence = Some(next_sequence);
                    slew = SlewFilter::new(float(&fields, 2), float(&fields, 3));
                }
                reporter.float(
                    line,
                    name,
                    bits(&fields, 5),
                    slew.apply(float(&fields, 4)),
                    0,
                );
            }
            "movavg" => {
                let next_sequence = integer(&fields, 1);
                if average_sequence != Some(next_sequence) {
                    average_sequence = Some(next_sequence);
                    average = Some(MovingAverage::new(
                        usize::try_from(integer(&fields, 2)).expect("window size fits usize"),
                    ));
                }
                reporter.float(
                    line,
                    name,
                    bits(&fields, 4),
                    average
                        .as_mut()
                        .expect("sequence initializes moving average")
                        .update(float(&fields, 3)),
                    512,
                );
            }
            "simplelp" => {
                let next_sequence = integer(&fields, 1);
                if simple_sequence != Some(next_sequence) {
                    simple_sequence = Some(next_sequence);
                    simple = SimpleLowpass::new(
                        u8::try_from(integer(&fields, 2)).expect("beta shift fits u8"),
                        u8::try_from(integer(&fields, 3)).expect("FP shift fits u8"),
                    );
                }
                reporter.integer(
                    line,
                    name,
                    integer(&fields, 5),
                    i64::from(simple.update(int32(&fields, 4))),
                );
            }
            "meanadd" => {
                let next_sequence = integer(&fields, 1);
                if mean_sequence != Some(next_sequence) {
                    mean_sequence = Some(next_sequence);
                    mean.clear();
                }
                mean.add(i8::try_from(integer(&fields, 2)).expect("sample fits i8"));
            }
            "meancalc" => {
                let next_sequence = integer(&fields, 1);
                if mean_sequence != Some(next_sequence) {
                    mean_sequence = Some(next_sequence);
                    mean.clear();
                }
                let default = i8::try_from(integer(&fields, 2)).expect("default fits i8");
                reporter.integer(
                    line,
                    name,
                    integer(&fields, 3),
                    i64::from(mean.calculate(default)),
                );
            }
            unknown => reporter.invalid(line, format!("unknown filter record {unknown}")),
        }
    }
    reporter.finish("filter vectors");
}
