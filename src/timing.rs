//! Humanized reaction-delay and key-hold curve sampler.
//!
//! Pure `std`, allocation-free, deterministic PRNG (`SplitMix64` seeding
//! `Xoshiro256PlusPlus`) with Box-Muller standard normal sampling.
//!
//! Default curve parameters ([`TimingConfig::default`]):
//! - **Reaction delay:** Lognormal with median `220.0 ms` (`mu = ln(220.0)`),
//!   log-space `sigma = 0.45`; floor at `130.0 ms`; on `4%` of draws add
//!   uniform `[150.0, 450.0] ms`; cap at `600.0 ms`; round to `u32` in
//!   `130..=600`.
//! - **Key hold:** Independent Gaussian with mean `70.0 ms` and SD `12.0 ms`;
//!   round to integer milliseconds and clamp strictly to `45..=110`.

use std::f64::consts::TAU;

use crate::protocol::{MAX_HOLD_MS, MIN_HOLD_MS};

/// Scale factor `2^-53` mapping 53-bit integers into IEEE-754 `f64` unit intervals.
const INV_TWO_POW_53: f64 = 1.0 / ((1u64 << 53) as f64);

/// Reference median reaction delay in milliseconds (`exp(mu) = 220.0`).
pub const REACTION_MEDIAN_MS: f64 = 220.0;

/// Reference log-space standard deviation (`sigma`) for reaction delay.
pub const REACTION_SIGMA: f64 = 0.45;

/// Reference lower floor for reaction delay in milliseconds.
pub const REACTION_FLOOR_MS: f64 = 130.0;

/// Reference upper cap for reaction delay in milliseconds.
pub const REACTION_CAP_MS: f64 = 600.0;

/// Reference probability of adding an extra hesitation tail draw (`4%`).
pub const REACTION_TAIL_PROB: f64 = 0.04;

/// Reference lower bound of the additive hesitation tail in milliseconds.
pub const REACTION_TAIL_MIN_MS: f64 = 150.0;

/// Reference upper bound of the additive hesitation tail in milliseconds.
pub const REACTION_TAIL_MAX_MS: f64 = 450.0;

/// Minimum integer reaction delay returned by the default [`TimingConfig`].
pub const REACTION_MIN_MS: u32 = 130;

/// Maximum integer reaction delay returned by the default [`TimingConfig`].
pub const REACTION_MAX_MS: u32 = 600;

/// Reference Gaussian mean for key hold duration in milliseconds.
pub const HOLD_MEAN_MS: f64 = 70.0;

/// Reference Gaussian standard deviation for key hold duration in milliseconds.
pub const HOLD_SD_MS: f64 = 12.0;

/// Minimum integer key hold duration returned by the default [`TimingConfig`].
pub const HOLD_MIN_MS: u16 = 45;

/// Maximum integer key hold duration returned by the default [`TimingConfig`].
pub const HOLD_MAX_MS: u16 = 110;

/// Configurable parameters governing humanized reaction delays and key holds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimingConfig {
    /// Median of the base lognormal reaction delay distribution (ms).
    pub reaction_median_ms: f64,
    /// Log-space standard deviation (`sigma`) for the reaction delay distribution.
    pub reaction_sigma: f64,
    /// Minimum reaction delay floor (ms).
    pub reaction_floor_ms: f64,
    /// Maximum reaction delay cap (ms).
    pub reaction_cap_ms: f64,
    /// Probability in `[0.0, 1.0]` of adding an extra hesitation tail draw.
    pub reaction_tail_prob: f64,
    /// Lower bound of the additive hesitation tail (ms).
    pub reaction_tail_min_ms: f64,
    /// Upper bound of the additive hesitation tail (ms).
    pub reaction_tail_max_ms: f64,
    /// Gaussian mean for key hold duration (ms).
    pub hold_mean_ms: f64,
    /// Gaussian standard deviation for key hold duration (ms).
    pub hold_sd_ms: f64,
    /// Minimum clamped key hold duration (ms; clamped to Protocol 2 `1..=1000`).
    pub hold_min_ms: u16,
    /// Maximum clamped key hold duration (ms; clamped to Protocol 2 `1..=1000`).
    pub hold_max_ms: u16,
}

impl TimingConfig {
    /// Reference humanized timing curve defaults.
    #[must_use]
    pub const fn protocol2_default() -> Self {
        Self {
            reaction_median_ms: REACTION_MEDIAN_MS,
            reaction_sigma: REACTION_SIGMA,
            reaction_floor_ms: REACTION_FLOOR_MS,
            reaction_cap_ms: REACTION_CAP_MS,
            reaction_tail_prob: REACTION_TAIL_PROB,
            reaction_tail_min_ms: REACTION_TAIL_MIN_MS,
            reaction_tail_max_ms: REACTION_TAIL_MAX_MS,
            hold_mean_ms: HOLD_MEAN_MS,
            hold_sd_ms: HOLD_SD_MS,
            hold_min_ms: HOLD_MIN_MS,
            hold_max_ms: HOLD_MAX_MS,
        }
    }
}

impl Default for TimingConfig {
    fn default() -> Self {
        Self::protocol2_default()
    }
}

/// SplitMix64 state expander used to seed [`Xoshiro256PlusPlus`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct SplitMix64 {
    state: u64,
}

impl SplitMix64 {
    const fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
}

/// Deterministic, allocation-free `xoshiro256++` PRNG (Blackman & Vigna).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Xoshiro256PlusPlus {
    s: [u64; 4],
}

impl Xoshiro256PlusPlus {
    /// Seeds a generator from any 64-bit seed via `SplitMix64`.
    ///
    /// Because `SplitMix64` is a full-period bijection on `u64`, four
    /// consecutive outputs can never all be zero for any seed.
    #[must_use]
    pub fn from_seed(seed: u64) -> Self {
        let mut sm = SplitMix64::new(seed);
        let s = [sm.next_u64(), sm.next_u64(), sm.next_u64(), sm.next_u64()];
        Self { s }
    }

    /// Generates the next uniform 64-bit unsigned integer.
    pub fn next_u64(&mut self) -> u64 {
        let result = self.s[0]
            .wrapping_add(self.s[3])
            .rotate_left(23)
            .wrapping_add(self.s[0]);

        let t = self.s[1] << 17;

        self.s[2] ^= self.s[0];
        self.s[3] ^= self.s[1];
        self.s[1] ^= self.s[2];
        self.s[0] ^= self.s[3];

        self.s[2] ^= t;
        self.s[3] = self.s[3].rotate_left(45);

        result
    }

    /// Generates a uniform `f64` in the half-open interval `[0.0, 1.0)`.
    pub fn next_f64_unit(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) * INV_TWO_POW_53
    }

    /// Generates a uniform `f64` in the open-closed interval `(0.0, 1.0]`.
    ///
    /// Strictly positive, so `ln()` is always finite and never `-inf`.
    pub fn next_f64_open_closed(&mut self) -> f64 {
        (((self.next_u64() >> 11) + 1) as f64) * INV_TWO_POW_53
    }
}

/// One paired humanized timing draw for a single key dispatch.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct TimingSample {
    /// Pre-keystroke humanized reaction delay in milliseconds.
    pub reaction_ms: u32,
    /// Key press hold duration in milliseconds (`1..=1000`).
    pub hold_ms: u16,
}

/// Deterministic, allocation-free sampler for humanized reaction delays and key
/// hold durations.
#[derive(Debug, Clone)]
pub struct DelaySampler {
    rng: Xoshiro256PlusPlus,
    config: TimingConfig,
    reaction_mu: f64,
    reaction_floor_u32: u32,
    reaction_cap_u32: u32,
    spare_normal: Option<f64>,
}

impl DelaySampler {
    /// Creates a deterministic sampler initialized from `seed` using
    /// [`TimingConfig::default`].
    #[must_use]
    pub fn from_seed(seed: u64) -> Self {
        Self::from_config(seed, TimingConfig::default())
    }

    /// Creates a deterministic sampler initialized from `seed` and custom
    /// [`TimingConfig`] bounds.
    ///
    /// Hold bounds are clamped into Protocol 2's legal `1..=1000` ms range and
    /// non-finite parameters fall back to [`TimingConfig::default`].
    #[must_use]
    pub fn from_config(seed: u64, raw: TimingConfig) -> Self {
        let def = TimingConfig::default();
        let median = if raw.reaction_median_ms.is_finite() && raw.reaction_median_ms > 0.0 {
            raw.reaction_median_ms
        } else {
            def.reaction_median_ms
        };
        let sigma = if raw.reaction_sigma.is_finite() && raw.reaction_sigma >= 0.0 {
            raw.reaction_sigma
        } else {
            def.reaction_sigma
        };
        let floor = if raw.reaction_floor_ms.is_finite() && raw.reaction_floor_ms >= 0.0 {
            raw.reaction_floor_ms
        } else {
            def.reaction_floor_ms
        };
        let cap = if raw.reaction_cap_ms.is_finite() && raw.reaction_cap_ms >= floor {
            raw.reaction_cap_ms
        } else {
            floor.max(def.reaction_cap_ms)
        };
        let tail_prob = if raw.reaction_tail_prob.is_finite() {
            raw.reaction_tail_prob.clamp(0.0, 1.0)
        } else {
            def.reaction_tail_prob
        };
        let tail_min = if raw.reaction_tail_min_ms.is_finite() && raw.reaction_tail_min_ms >= 0.0 {
            raw.reaction_tail_min_ms
        } else {
            def.reaction_tail_min_ms
        };
        let tail_max =
            if raw.reaction_tail_max_ms.is_finite() && raw.reaction_tail_max_ms >= tail_min {
                raw.reaction_tail_max_ms
            } else {
                tail_min
            };
        let hold_mean = if raw.hold_mean_ms.is_finite() {
            raw.hold_mean_ms
        } else {
            def.hold_mean_ms
        };
        let hold_sd = if raw.hold_sd_ms.is_finite() && raw.hold_sd_ms >= 0.0 {
            raw.hold_sd_ms
        } else {
            def.hold_sd_ms
        };
        let hold_min = raw.hold_min_ms.clamp(MIN_HOLD_MS, MAX_HOLD_MS);
        let hold_max = raw.hold_max_ms.clamp(hold_min, MAX_HOLD_MS);

        let config = TimingConfig {
            reaction_median_ms: median,
            reaction_sigma: sigma,
            reaction_floor_ms: floor,
            reaction_cap_ms: cap,
            reaction_tail_prob: tail_prob,
            reaction_tail_min_ms: tail_min,
            reaction_tail_max_ms: tail_max,
            hold_mean_ms: hold_mean,
            hold_sd_ms: hold_sd,
            hold_min_ms: hold_min,
            hold_max_ms: hold_max,
        };

        let reaction_floor_u32 = floor.round().clamp(0.0, f64::from(u32::MAX)) as u32;
        let reaction_cap_u32 =
            (cap.round().clamp(0.0, f64::from(u32::MAX)) as u32).max(reaction_floor_u32);

        Self {
            rng: Xoshiro256PlusPlus::from_seed(seed),
            config,
            reaction_mu: median.ln(),
            reaction_floor_u32,
            reaction_cap_u32,
            spare_normal: None,
        }
    }

    /// Returns the sanitized [`TimingConfig`] active in this sampler.
    #[must_use]
    pub const fn config(&self) -> TimingConfig {
        self.config
    }

    /// Samples a standard normal variate `N(0, 1)` via the Box-Muller transform.
    ///
    /// Always returns a finite `f64` (never `NaN` or `±inf`).
    fn next_standard_normal(&mut self) -> f64 {
        if let Some(spare) = self.spare_normal.take() {
            return spare;
        }
        let u1 = self.rng.next_f64_open_closed();
        let u2 = self.rng.next_f64_unit();
        let radius = (-2.0 * u1.ln()).max(0.0).sqrt();
        let theta = TAU * u2;
        let (sin_t, cos_t) = theta.sin_cos();
        self.spare_normal = Some(radius * sin_t);
        radius * cos_t
    }

    /// Evaluates the continuous reaction delay curve before integer rounding.
    fn sample_reaction_f64(&mut self) -> f64 {
        let z = self.next_standard_normal();
        let mut ms = (self.reaction_mu + self.config.reaction_sigma * z).exp();
        if ms < self.config.reaction_floor_ms {
            ms = self.config.reaction_floor_ms;
        }
        if self.rng.next_f64_unit() < self.config.reaction_tail_prob {
            let tail = self.config.reaction_tail_min_ms
                + self.rng.next_f64_unit()
                    * (self.config.reaction_tail_max_ms - self.config.reaction_tail_min_ms);
            ms += tail;
        }
        ms.min(self.config.reaction_cap_ms)
    }

    /// Evaluates the continuous key-hold curve before integer rounding and clamping.
    fn sample_hold_f64(&mut self) -> f64 {
        let z = self.next_standard_normal();
        self.config.hold_mean_ms + self.config.hold_sd_ms * z
    }

    /// Samples one humanized reaction delay in milliseconds.
    ///
    /// With [`TimingConfig::default`], samples
    /// `Lognormal(mu = ln(220.0), sigma = 0.45)`, floored at `130.0 ms`, with
    /// an independent `4%` chance of adding `Uniform[150.0, 450.0] ms`, capped
    /// strictly at `600.0 ms`, and rounded to `u32`.
    pub fn sample_reaction_ms(&mut self) -> u32 {
        let rounded = self
            .sample_reaction_f64()
            .round()
            .clamp(self.config.reaction_floor_ms, self.config.reaction_cap_ms);
        (rounded as u32).clamp(self.reaction_floor_u32, self.reaction_cap_u32)
    }

    /// Samples one humanized key hold duration in milliseconds.
    ///
    /// With [`TimingConfig::default`], samples independent
    /// `Normal(mean = 70.0, sd = 12.0)`, rounded to integer milliseconds and
    /// clamped strictly to `45..=110`.
    pub fn sample_hold_ms(&mut self) -> u16 {
        let clamped = self.sample_hold_f64().round().clamp(
            f64::from(self.config.hold_min_ms),
            f64::from(self.config.hold_max_ms),
        );
        (clamped as u16).clamp(self.config.hold_min_ms, self.config.hold_max_ms)
    }

    /// Samples one independent `(reaction_ms, hold_ms)` pair.
    pub fn sample_pair(&mut self) -> TimingSample {
        TimingSample {
            reaction_ms: self.sample_reaction_ms(),
            hold_ms: self.sample_hold_ms(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE_COUNT: usize = 20_000;
    const FIXED_SEED: u64 = 0x574F_5742_4F54_0025;

    #[test]
    fn sampler_is_deterministic_for_same_seed() {
        let mut a = DelaySampler::from_seed(FIXED_SEED);
        let mut b = DelaySampler::from_seed(FIXED_SEED);
        for _ in 0..1_000 {
            assert_eq!(a.sample_pair(), b.sample_pair());
        }
    }

    #[test]
    fn continuous_draws_never_produce_nan_or_infinite_across_edge_seeds() {
        let seeds = [0u64, 1, 42, u64::MAX, 0xDEAD_BEEF_CAFE_BABE, FIXED_SEED];
        for seed in seeds {
            let mut sampler = DelaySampler::from_seed(seed);
            for _ in 0..2_000 {
                let reaction = sampler.sample_reaction_f64();
                assert!(
                    reaction.is_finite(),
                    "non-finite reaction draw for seed {seed}"
                );
                assert!(
                    (REACTION_FLOOR_MS..=REACTION_CAP_MS).contains(&reaction),
                    "reaction draw {reaction} out of [130, 600]"
                );

                let hold = sampler.sample_hold_f64();
                assert!(hold.is_finite(), "non-finite hold draw for seed {seed}");
            }
        }
    }

    #[test]
    fn reaction_curve_statistical_fidelity_20k_draws() {
        let mut sampler = DelaySampler::from_seed(FIXED_SEED);
        let mut samples = Vec::with_capacity(SAMPLE_COUNT);
        let mut above_370 = 0usize;
        let mut at_floor = 0usize;
        let mut at_cap = 0usize;

        for _ in 0..SAMPLE_COUNT {
            let ms = sampler.sample_reaction_ms();
            assert!(
                (REACTION_MIN_MS..=REACTION_MAX_MS).contains(&ms),
                "reaction sample {ms} violated [130, 600]"
            );
            if ms > 370 {
                above_370 += 1;
            }
            if ms == REACTION_MIN_MS {
                at_floor += 1;
            }
            if ms == REACTION_MAX_MS {
                at_cap += 1;
            }
            samples.push(ms);
        }

        samples.sort_unstable();
        let median = samples[SAMPLE_COUNT / 2];
        assert!(
            (205..=245).contains(&median),
            "reaction sample median {median} ms outside expected 205..=245 ms"
        );
        assert!(
            above_370 > 1_000,
            "expected substantial upper tail (>370 ms), observed only {above_370} / {SAMPLE_COUNT}"
        );
        assert!(
            at_floor > 1_000,
            "expected 130 ms floor hits, observed only {at_floor} / {SAMPLE_COUNT}"
        );
        assert!(
            at_cap > 200,
            "expected 600 ms cap hits from tail + upper lognormal, observed only {at_cap} / {SAMPLE_COUNT}"
        );
    }

    #[test]
    fn hold_curve_statistical_fidelity_20k_draws() {
        let mut sampler = DelaySampler::from_seed(FIXED_SEED ^ 0xA5A5_5A5A);
        let mut sum = 0.0_f64;
        let mut sum_sq = 0.0_f64;

        for _ in 0..SAMPLE_COUNT {
            let ms = sampler.sample_hold_ms();
            assert!(
                (HOLD_MIN_MS..=HOLD_MAX_MS).contains(&ms),
                "hold sample {ms} violated [45, 110]"
            );
            let v = f64::from(ms);
            sum += v;
            sum_sq += v * v;
        }

        let n = SAMPLE_COUNT as f64;
        let mean = sum / n;
        let variance = (sum_sq / n) - (mean * mean);
        assert!(variance.is_finite() && variance > 0.0);
        let sd = variance.sqrt();

        assert!(
            (mean - HOLD_MEAN_MS).abs() <= 1.5,
            "hold mean {mean:.3} ms outside 70.0 ± 1.5 ms"
        );
        assert!(
            (sd - HOLD_SD_MS).abs() <= 1.5,
            "hold SD {sd:.3} ms outside 12.0 ± 1.5 ms"
        );
    }

    #[test]
    fn reaction_and_hold_draws_are_statistically_independent() {
        let mut sampler = DelaySampler::from_seed(FIXED_SEED.wrapping_add(7));
        let mut sum_x = 0.0_f64;
        let mut sum_y = 0.0_f64;
        let mut sum_xx = 0.0_f64;
        let mut sum_yy = 0.0_f64;
        let mut sum_xy = 0.0_f64;

        for _ in 0..SAMPLE_COUNT {
            let pair = sampler.sample_pair();
            let x = f64::from(pair.reaction_ms);
            let y = f64::from(pair.hold_ms);
            sum_x += x;
            sum_y += y;
            sum_xx += x * x;
            sum_yy += y * y;
            sum_xy += x * y;
        }

        let n = SAMPLE_COUNT as f64;
        let cov = (sum_xy / n) - (sum_x / n) * (sum_y / n);
        let var_x = (sum_xx / n) - (sum_x / n).powi(2);
        let var_y = (sum_yy / n) - (sum_y / n).powi(2);
        let corr = cov / (var_x * var_y).sqrt();

        assert!(corr.is_finite(), "correlation must be finite");
        assert!(
            corr.abs() < 0.03,
            "reaction and hold correlation {corr:.4} unexpectedly high"
        );
    }

    #[test]
    fn custom_timing_config_clamps_to_protocol2_hold_bounds() {
        let cfg = TimingConfig {
            hold_min_ms: 0,
            hold_max_ms: 5_000,
            reaction_floor_ms: 50.0,
            reaction_cap_ms: 100.0,
            ..TimingConfig::default()
        };

        let mut sampler = DelaySampler::from_config(42, cfg);
        assert_eq!(sampler.config().hold_min_ms, MIN_HOLD_MS);
        assert_eq!(sampler.config().hold_max_ms, MAX_HOLD_MS);

        for _ in 0..500 {
            let sample = sampler.sample_pair();
            assert!((50..=100).contains(&sample.reaction_ms));
            assert!((MIN_HOLD_MS..=MAX_HOLD_MS).contains(&sample.hold_ms));
        }
    }
}
