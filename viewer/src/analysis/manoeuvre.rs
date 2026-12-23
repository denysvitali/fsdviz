//! Shuffling into or out of a space. The car still reports lanes there,
//! guesses that swing with it across gardens and through houses, so the
//! map must not follow them.
use crate::analysis::terrain::smoothstep;
use crate::log::Log;

/// Seconds around a reverse that belong to the manoeuvre, then fade.
const HOLD: [f64; 2] = [12., 20.];
/// Speed history the rolling live window needs for the same fade.
pub(crate) const HISTORY: f64 = HOLD[1];
/// km/h within a few seconds: driving on ends it.
const PACE: [f64; 2] = [10., 18.];
const PACE_SPAN: f64 = 3.;
const STEP: f64 = 0.25;
/// km/h backwards, clear of the noise at rest.
const BACKWARDS: f32 = -0.8;

/// 0 driving, 1 manoeuvring at `time`. A recording also knows the reverse
/// that comes next. Depends on the time only, so seeks match playback.
pub fn manoeuvring(log: &Log, time: f64) -> f32 {
    let steps = (HOLD[1] / STEP) as i32;
    let (mut nearest, mut pace) = (f64::INFINITY, 0f64);
    for i in -steps..=steps {
        let away = f64::from(i) * STEP;
        let at = time + away;
        if at < 0. || at > log.duration { continue; }
        let Some(&v) = log.speed.sample(at) else { continue };
        if v < BACKWARDS { nearest = nearest.min(away.abs()); }
        if away.abs() <= PACE_SPAN { pace = pace.max(f64::from(v.abs())); }
    }
    ((1. - smoothstep(nearest, HOLD[0], HOLD[1])) * (1. - smoothstep(pace, PACE[0], PACE[1]))) as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reversing_starts_before_and_outlasts_the_reverse_but_not_a_drive() {
        let mut log = Log { duration: 100., ..Log::default() };
        for i in 0..=1000 {
            let t = f64::from(i) * 0.1;
            log.speed.push(t, match i { 300..350 => -3., 600.. => 40., _ => 2. });
        }
        let at = |t| manoeuvring(&log, t);
        assert_eq!([at(5.), at(20.), at(32.), at(45.)], [0., 1., 1., 1.]);
        assert!((0.1..0.9).contains(&at(14.)) && (0.1..0.9).contains(&at(51.)));
        assert_eq!(at(60.), 0.);
        // A queue creeping forward still follows its lanes.
        log.speed = Default::default();
        (0..=1000).for_each(|i| log.speed.push(f64::from(i) * 0.1, 2.));
        assert_eq!(manoeuvring(&log, 32.), 0.);
    }
}
