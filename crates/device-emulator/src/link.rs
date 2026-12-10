//! the emulated link between the pc and the drone, as measured
//! (docs/hardware-notes.md, profile section [link]):
//!
//! ```text
//!   pc --usb--> controller ----radio----> drone
//!        0.3 ms reply           6-7 ms round trip, close packets lost
//! ```
//!
//! - packets for the controller are answered after controller_reply_time and
//!   never dropped for being close together
//! - a packet for the drone that comes less than min_packet_gap after the
//!   last ACCEPTED drone packet is lost, in both realism modes
//! - an accepted drone request is answered after drone_round_trip. Realistic
//!   mode jitters that by +-drone_round_trip_jitter and loses request_loss of
//!   the requests, from the per run seeded rng
//! - accepted commands reach the firmware after command_delay_share of the
//!   round trip
//!
//! radio conditions (the environment's `radio` group, Realistic mode and the
//! group enabled only; otherwise none of this runs and nothing is drawn):
//!
//! - extra_latency_ms each way plus a uniform +-jitter_ms per hop, on
//!   commands (kept in order, a radio doesn't reorder) and on both hops of a
//!   request
//! - loss: each packet that crosses the air is lost with that chance, the
//!   uplink (script and pilot packets) and the downlink (telemetry replies)
//!   on their own
//! - interference bursts: Poisson arrivals at bursts_per_minute, each
//!   burst_length_ms long, everything on the air is lost while one lasts
//! - lost signal: the controller talks to the drone at least every keep
//!   alive tick (the pilot clock, profile pilot.control_interval; the real
//!   radio rate is unknown). when nothing gets through for the drone's
//!   LostConnection times it centres the sticks, lands, then stops the
//!   motors (0 = that stage off). assumed until hardware check 10
//!
//! the conditions draw from their own stream, so the measured link's draws
//! are the same with or without them. times are durations since the
//! emulator started, so tests can use a virtual clock.

use sim_core::Realism;
use sim_core::environment::RadioConditions;
use sim_core::profile::LinkParams;
use sim_core::rng::Rng;
use std::collections::VecDeque;
use std::time::Duration;

/// how many recent round trips the link quality readout averages
const RECENT_ROUND_TRIPS: usize = 32;
const MS: f64 = 1000.0;
const SECONDS_PER_MINUTE: f64 = 60.0;
/// keeps the conditions' stream apart from the measured link's
const CONDITIONS_STREAM: u64 = 0x5241_4449_4f5f_4332;

/// counters for the HUD's link quality
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RadioCounters {
    /// drone packets that reached the radio (script and pilot)
    pub offered: u64,
    /// of those, not lost to the close packet rule
    pub accepted: u64,
    /// drone requests answered / lost (Realistic mode loses some)
    pub answered: u64,
    pub lost_replies: u64,
    /// accepted packets lost on the air to the radio conditions (loss or a
    /// burst), on the way to the drone
    pub air_lost: u64,
    /// times the drone went into its lost-signal behaviour (sticks centred)
    pub lost_signal: u64,
    /// of those, how many lasted long enough for it to land
    pub lost_signal_landings: u64,
}

/// what the drone does after the controller has gone quiet
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum LostSignal {
    Connected,
    /// past timeNeutral: sticks centred, it hovers
    Neutral,
    /// past timeLanding: it lands
    Landing,
    /// past timeStop: motors off
    Stopped,
}

/// a burst window, [start, end)
type Window = (Duration, Duration);

/// the radio hop to one drone
#[derive(Clone, Debug)]
pub struct RadioLink {
    p: LinkParams,
    realism: Realism,
    rng: Rng,
    last_accepted: Option<Duration>,
    counters: RadioCounters,
    recent: VecDeque<Duration>,
    radio: RadioConditions,
    /// the conditions' own stream
    air: Rng,
    /// the burst before `next` and the next (or current) one
    prev_burst: Option<Window>,
    next_burst: Option<Window>,
    /// latest command arrival so far (commands stay in order)
    last_arrival: Duration,
    last_heard: Option<Duration>,
    lost: LostSignal,
}

impl RadioLink {
    pub fn new(p: &LinkParams, realism: Realism, seed: u64) -> RadioLink {
        RadioLink {
            p: p.clone(),
            realism,
            rng: Rng::new(seed),
            last_accepted: None,
            counters: RadioCounters::default(),
            recent: VecDeque::new(),
            radio: RadioConditions::default(),
            air: Rng::new(seed ^ CONDITIONS_STREAM),
            prev_burst: None,
            next_burst: None,
            last_arrival: Duration::ZERO,
            last_heard: None,
            lost: LostSignal::Connected,
        }
    }

    /// the realism toggle changed mid run (the rng stream carries on)
    pub fn set_realism(&mut self, realism: Realism) {
        self.realism = realism;
    }

    pub fn realism(&self) -> Realism {
        self.realism
    }

    /// new radio conditions (from the environment). the burst schedule
    /// starts over from the next packet; the streams carry on
    pub fn set_radio(&mut self, radio: RadioConditions) {
        if radio != self.radio {
            self.radio = radio;
            self.prev_burst = None;
            self.next_burst = None;
        }
    }

    pub fn radio(&self) -> RadioConditions {
        self.radio
    }

    /// the radio conditions apply: Realistic mode with the group enabled
    pub fn conditions_active(&self) -> bool {
        self.realism == Realism::Realistic && self.radio.enabled
    }

    pub fn counters(&self) -> &RadioCounters {
        &self.counters
    }

    /// where the drone is in its lost-signal behaviour
    pub fn lost_signal(&self) -> LostSignal {
        self.lost
    }

    /// mean of the recent request round trips, None before the first
    pub fn recent_round_trip(&self) -> Option<Duration> {
        let n = u32::try_from(self.recent.len()).ok().filter(|n| *n > 0)?;
        Some(self.recent.iter().sum::<Duration>() / n)
    }

    /// a drone packet arrives at `now`. false = lost on the radio: too close
    /// to the previous accepted one, or (radio conditions) lost on the air.
    /// an accepted packet resets the gap timer even when the air loses it
    pub fn offer(&mut self, now: Duration) -> bool {
        self.offer_packet(now).is_ok()
    }

    /// like `offer`, Err(true) = lost to the close packet rule, Err(false) =
    /// lost on the air
    pub fn offer_packet(&mut self, now: Duration) -> Result<(), bool> {
        let gap = Duration::from_secs_f64(self.p.min_packet_gap);
        let too_close = self
            .last_accepted
            .is_some_and(|last| now.saturating_sub(last) < gap);
        self.counters.offered += 1;
        if too_close {
            return Err(true);
        }
        self.last_accepted = Some(now);
        self.counters.accepted += 1;
        if !self.crosses_air(now) {
            self.counters.air_lost += 1;
            return Err(false);
        }
        Ok(())
    }

    /// round trip for an accepted request that left at `now`, None if the
    /// reply never comes
    pub fn request_round_trip(&mut self, now: Duration) -> Option<Duration> {
        let rt = self.draw_round_trip().and_then(|base| {
            if !self.conditions_active() {
                return Some(base);
            }
            let rt = base + self.hop_delay() + self.hop_delay();
            self.crosses_air(now + rt).then_some(rt)
        });
        match rt {
            Some(d) => {
                self.counters.answered += 1;
                if self.recent.len() == RECENT_ROUND_TRIPS {
                    self.recent.pop_front();
                }
                self.recent.push_back(d);
            }
            None => self.counters.lost_replies += 1,
        }
        rt
    }

    fn draw_round_trip(&mut self) -> Option<Duration> {
        let base = self.p.drone_round_trip;
        match self.realism {
            Realism::Ideal => Some(Duration::from_secs_f64(base)),
            Realism::Realistic => {
                let jitter = (self.rng.next_f64() * 2.0 - 1.0) * self.p.drone_round_trip_jitter;
                let lost = self.rng.next_f64() < self.p.request_loss;
                (!lost).then(|| Duration::from_secs_f64(base + jitter))
            }
        }
    }

    /// how long an accepted command takes to reach the firmware, nominal
    /// (the radio conditions' extra latency included, not their jitter)
    pub fn command_delay(&self) -> Duration {
        let base = self.p.drone_round_trip * self.p.command_delay_share;
        let extra = if self.conditions_active() {
            self.radio.extra_latency_ms.max(0.0) / MS
        } else {
            0.0
        };
        Duration::from_secs_f64(base + extra)
    }

    /// when a command accepted at `now` reaches the firmware: the measured
    /// delay, plus the extra latency and jitter of the radio conditions,
    /// never before an earlier command
    pub fn command_arrival(&mut self, now: Duration) -> Duration {
        let base = Duration::from_secs_f64(self.p.drone_round_trip * self.p.command_delay_share);
        if !self.conditions_active() {
            return now + base;
        }
        let at = (now + base + self.hop_delay()).max(self.last_arrival);
        self.last_arrival = at;
        at
    }

    /// how long the controller takes to answer something addressed to it
    pub fn controller_reply_time(&self) -> Duration {
        Duration::from_secs_f64(self.p.controller_reply_time)
    }

    /// one keep-alive tick of the controller at `now`: does the drone hear
    /// it, and has the silence crossed one of its LostConnection times (ms,
    /// [neutral, landing, stop], 0 = off)? returns the new stage once, when
    /// the drone has to act on it
    pub fn keep_alive(&mut self, now: Duration, times_ms: [f64; 3]) -> Option<LostSignal> {
        if !self.conditions_active() || self.crosses_air(now) {
            self.last_heard = Some(now);
            self.lost = LostSignal::Connected;
            return None;
        }
        let quiet = now
            .saturating_sub(*self.last_heard.get_or_insert(now))
            .as_secs_f64()
            * MS;
        let stage = lost_signal_stage(quiet, times_ms);
        if stage <= self.lost {
            return None;
        }
        // each stage counts once per silence, even when the ticks skip one
        if self.lost < LostSignal::Neutral && stage >= LostSignal::Neutral {
            self.counters.lost_signal += 1;
        }
        if self.lost < LostSignal::Landing && stage >= LostSignal::Landing {
            self.counters.lost_signal_landings += 1;
        }
        self.lost = stage;
        Some(stage)
    }

    /// one hop's added delay: the extra latency plus a uniform jitter
    fn hop_delay(&mut self) -> Duration {
        let r = &self.radio;
        let jitter = (self.air.next_f64() * 2.0 - 1.0) * r.jitter_ms.max(0.0);
        Duration::from_secs_f64((r.extra_latency_ms.max(0.0) + jitter).max(0.0) / MS)
    }

    /// a packet on the air at `t` gets through (always, without conditions)
    fn crosses_air(&mut self, t: Duration) -> bool {
        if !self.conditions_active() {
            return true;
        }
        if self.in_burst(t) {
            return false;
        }
        let loss = self.radio.loss;
        if loss.is_nan() || loss <= 0.0 {
            return true;
        }
        self.air.next_f64() >= loss.min(1.0)
    }

    /// an interference burst covers `t`. the schedule runs forward from the
    /// first time asked; slightly earlier times (another thread's clock read)
    /// still see the burst before the current one
    fn in_burst(&mut self, t: Duration) -> bool {
        let r = self.radio;
        let len = r.burst_length_ms / MS;
        if !(r.bursts_per_minute > 0.0 && len > 0.0) || !len.is_finite() {
            return false;
        }
        let len = Duration::from_secs_f64(len);
        let mean_gap = SECONDS_PER_MINUTE / r.bursts_per_minute;
        let mut next = match self.next_burst {
            Some(w) => w,
            None => {
                let start = t + self.exponential(mean_gap);
                (start, start + len)
            }
        };
        while t >= next.1 {
            self.prev_burst = Some(next);
            let start = next.1 + self.exponential(mean_gap);
            next = (start, start + len);
        }
        self.next_burst = Some(next);
        let inside = |w: Option<Window>| w.is_some_and(|(a, b)| t >= a && t < b);
        inside(Some(next)) || inside(self.prev_burst)
    }

    /// an exponential gap with this mean, s
    fn exponential(&mut self, mean: f64) -> Duration {
        let u = self.air.next_f64();
        Duration::from_secs_f64(-(1.0 - u).ln() * mean)
    }
}

/// the lost-signal stage for `quiet_ms` of silence and the drone's
/// LostConnection times (ms, 0 = that stage off)
pub fn lost_signal_stage(quiet_ms: f64, times_ms: [f64; 3]) -> LostSignal {
    let past = |t: f64| t > 0.0 && quiet_ms >= t;
    if past(times_ms[2]) {
        LostSignal::Stopped
    } else if past(times_ms[1]) {
        LostSignal::Landing
    } else if past(times_ms[0]) {
        LostSignal::Neutral
    } else {
        LostSignal::Connected
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::Profile;

    fn link(realism: Realism) -> RadioLink {
        RadioLink::new(&Profile::cde_default().link, realism, 7)
    }

    fn ms(v: f64) -> Duration {
        Duration::from_secs_f64(v / 1000.0)
    }

    fn radio(extra: f64, jitter: f64, loss: f64, bursts: f64, len: f64) -> RadioConditions {
        RadioConditions {
            enabled: true,
            extra_latency_ms: extra,
            jitter_ms: jitter,
            loss,
            bursts_per_minute: bursts,
            burst_length_ms: len,
        }
    }

    fn with(realism: Realism, r: RadioConditions) -> RadioLink {
        let mut l = link(realism);
        l.set_radio(r);
        l
    }

    const TIMES: [f64; 3] = [1000.0, 3000.0, 6000.0];

    #[test]
    fn close_drone_packets_are_lost_after_the_last_accepted_one() {
        let mut l = link(Realism::Ideal);
        assert!(l.offer(ms(100.0)));
        // 0 and 2 ms gaps were lost on the real link
        assert!(!l.offer(ms(100.0)));
        assert!(!l.offer(ms(102.0)));
        // the gap counts from the last ACCEPTED packet, not the lost ones
        assert!(l.offer(ms(102.6)));
        assert!(!l.offer(ms(104.0)));
        // 5 ms was fine on the real link
        assert!(l.offer(ms(107.6)));
    }

    #[test]
    fn a_command_3_ms_after_a_control_gets_through() {
        // land() sends a zero Control, sleeps 3 ms, then Landing, on every
        // resend too. the real drone lands, so this must pass
        let mut l = link(Realism::Ideal);
        assert!(l.offer(ms(100.0)));
        assert!(l.offer(ms(103.0)));
    }

    #[test]
    fn ideal_mode_answers_every_request_after_the_measured_round_trip() {
        let mut l = link(Realism::Ideal);
        for i in 0..1000 {
            assert_eq!(l.request_round_trip(ms(f64::from(i))), Some(ms(6.5)));
        }
        assert_eq!(l.command_delay(), ms(3.25));
        assert_eq!(l.command_arrival(ms(10.0)), ms(13.25));
        assert_eq!(l.controller_reply_time(), ms(0.3));
    }

    #[test]
    fn realistic_mode_jitters_and_loses_about_one_request_in_eight() {
        let mut l = link(Realism::Realistic);
        let n = 20_000;
        let mut lost = 0;
        for i in 0..n {
            match l.request_round_trip(ms(f64::from(i))) {
                None => lost += 1,
                Some(rt) => assert!(rt >= ms(6.0) && rt <= ms(7.0), "{rt:?}"),
            }
        }
        let share = f64::from(lost) / f64::from(n);
        assert!((share - 0.125).abs() < 0.01, "lost {share}");
    }

    #[test]
    fn counters_and_recent_round_trip_follow_the_traffic() {
        let mut l = link(Realism::Ideal);
        assert_eq!(l.recent_round_trip(), None);
        assert!(l.offer(ms(0.0)));
        assert!(!l.offer(ms(1.0)));
        l.request_round_trip(ms(1.0));
        let c = l.counters();
        assert_eq!(
            (
                c.offered,
                c.accepted,
                c.answered,
                c.lost_replies,
                c.air_lost
            ),
            (2, 1, 1, 0, 0)
        );
        assert_eq!(l.recent_round_trip(), Some(ms(6.5)));
        l.set_realism(Realism::Realistic);
        assert_eq!(l.realism(), Realism::Realistic);
    }

    #[test]
    fn the_same_seed_loses_the_same_requests() {
        let draws = |seed| {
            let mut l = RadioLink::new(&Profile::cde_default().link, Realism::Realistic, seed);
            l.set_radio(radio(10.0, 5.0, 0.1, 6.0, 300.0));
            (0..2000)
                .map(|i| l.request_round_trip(ms(f64::from(i) * 7.0)))
                .collect::<Vec<_>>()
        };
        assert_eq!(draws(3), draws(3));
        assert_ne!(draws(3), draws(4));
    }

    #[test]
    fn conditions_do_nothing_in_ideal_mode_or_disabled_and_leave_the_measured_draws_alone() {
        let extreme = radio(200.0, 50.0, 0.9, 30.0, 1500.0);
        let run = |mut l: RadioLink| {
            (0..3000)
                .map(|i| {
                    let t = ms(f64::from(i) * 7.0);
                    (
                        l.offer_packet(t),
                        l.request_round_trip(t),
                        l.command_arrival(t),
                        l.keep_alive(t, TIMES),
                    )
                })
                .collect::<Vec<_>>()
        };
        for realism in [Realism::Ideal, Realism::Realistic] {
            let clean = run(link(realism));
            assert_eq!(
                run(with(
                    realism,
                    RadioConditions {
                        enabled: false,
                        ..extreme
                    }
                )),
                clean
            );
            if realism == Realism::Ideal {
                assert_eq!(run(with(realism, extreme)), clean);
            }
            // enabled but neutral: same packets, same answers, same times
            assert_eq!(run(with(realism, radio(0.0, 0.0, 0.0, 0.0, 0.0))), clean);
        }
    }

    #[test]
    fn extra_latency_and_jitter_delay_commands_and_both_hops_of_a_request() {
        let mut l = with(Realism::Realistic, radio(25.0, 5.0, 0.0, 0.0, 0.0));
        assert_eq!(l.command_delay(), ms(28.25));
        let mut last = Duration::ZERO;
        let mut lo = f64::MAX;
        let mut hi = 0.0f64;
        for i in 0..2000 {
            let now = ms(f64::from(i));
            let at = l.command_arrival(now);
            let d = (at - now).as_secs_f64() * 1000.0;
            // in order, within 25 +- 5 ms of the measured 3.25 (a later
            // command may wait for an earlier, slower one)
            assert!(at >= last);
            last = at;
            assert!((23.25 - 1e-9..=33.25 + 1e-9).contains(&d), "{d}");
            if let Some(rt) = l.request_round_trip(now) {
                let rt = rt.as_secs_f64() * 1000.0;
                lo = lo.min(rt);
                hi = hi.max(rt);
            }
        }
        // 6.5 +- 0.5 measured plus 2 x (25 +- 5)
        assert!((46.0 - 1e-9..48.0).contains(&lo), "{lo}");
        assert!(hi <= 67.0 + 1e-9 && hi > 64.0, "{hi}");
    }

    #[test]
    fn loss_hits_the_uplink_and_the_downlink_on_their_own() {
        let mut l = with(Realism::Realistic, radio(0.0, 0.0, 0.2, 0.0, 0.0));
        let n = 20_000;
        let (mut up, mut down) = (0, 0);
        for i in 0..n {
            let t = ms(f64::from(i) * 10.0);
            if l.offer_packet(t) == Err(false) {
                up += 1;
            }
            if l.request_round_trip(t).is_none() {
                down += 1;
            }
        }
        let up = f64::from(up) / f64::from(n);
        let down = f64::from(down) / f64::from(n);
        assert!((up - 0.2).abs() < 0.01, "{up}");
        // the measured 1 in 8 and the 20 % reply loss: 1 - 0.875 x 0.8
        assert!((down - 0.3).abs() < 0.012, "{down}");
        assert_eq!(l.counters().air_lost as f64 / f64::from(n), up);
    }

    #[test]
    fn bursts_come_at_their_rate_last_their_length_and_drop_everything() {
        // 6 a minute of 500 ms: 5 % of the time
        let mut l = with(Realism::Realistic, radio(0.0, 0.0, 0.0, 6.0, 500.0));
        let step = 5.0;
        let n = 200_000; // 1000 s
        let mut down = 0;
        let mut starts = 0;
        let mut run = 0.0f64;
        let mut runs = Vec::new();
        for i in 0..n {
            let t = ms(f64::from(i) * step);
            if l.in_burst(t) {
                if run == 0.0 {
                    starts += 1;
                }
                run += step;
                down += 1;
            } else if run > 0.0 {
                runs.push(run);
                run = 0.0;
            }
        }
        let share = f64::from(down) / f64::from(n);
        println!(
            "bursts: {starts} in 1000 s, {:.2} % of the time",
            share * 100.0
        );
        assert!((share - 0.05).abs() < 0.01, "{share}");
        assert!((starts as f64 - 100.0).abs() < 25.0, "{starts}");
        // each one 500 ms (to the 5 ms step)
        assert!(runs.iter().all(|r| (r - 500.0).abs() <= step), "{runs:?}");
        // a packet in a burst is lost
        let mut l = with(Realism::Realistic, radio(0.0, 0.0, 0.0, 6.0, 500.0));
        let mut t = ms(0.0);
        while !l.in_burst(t) {
            t += ms(1.0);
        }
        assert_eq!(l.offer_packet(t + ms(10.0)), Err(false));
        assert_eq!(l.request_round_trip(t + ms(20.0)), None);
        // a reply scheduled past its end moves the schedule on; slightly
        // earlier clock reads (another thread) still see the burst
        assert!(!l.in_burst(t + ms(600.0)));
        assert!(l.in_burst(t + ms(5.0)));
    }

    #[test]
    fn the_lost_signal_stages_follow_the_lostconnection_times() {
        assert_eq!(lost_signal_stage(999.0, TIMES), LostSignal::Connected);
        assert_eq!(lost_signal_stage(1000.0, TIMES), LostSignal::Neutral);
        assert_eq!(lost_signal_stage(3500.0, TIMES), LostSignal::Landing);
        assert_eq!(lost_signal_stage(6000.0, TIMES), LostSignal::Stopped);
        // 0 = that stage off
        assert_eq!(
            lost_signal_stage(5000.0, [0.0, 0.0, 6000.0]),
            LostSignal::Connected
        );
        assert_eq!(
            lost_signal_stage(5000.0, [1000.0, 0.0, 0.0]),
            LostSignal::Neutral
        );
    }

    #[test]
    fn a_long_burst_starves_the_link_and_the_drone_steps_through_its_stages() {
        // one 4 s burst about every 30 s, 20 ms keep alive ticks
        let mut l = with(Realism::Realistic, radio(0.0, 0.0, 0.0, 2.0, 4000.0));
        let mut events = Vec::new();
        for i in 0..(120 * 50) {
            let t = ms(f64::from(i) * 20.0);
            if let Some(s) = l.keep_alive(t, TIMES) {
                events.push((t, s));
            }
        }
        println!("{events:?}");
        assert!(!events.is_empty());
        // neutral then landing, a second apart and 2 s apart; never stopped
        // (the 4 s burst ends first)
        for pair in events.chunks(2) {
            assert_eq!(pair[0].1, LostSignal::Neutral);
            assert_eq!(pair[1].1, LostSignal::Landing);
            let gap = (pair[1].0 - pair[0].0).as_secs_f64();
            assert!((gap - 2.0).abs() < 0.03, "{gap}");
        }
        let c = l.counters();
        assert_eq!(c.lost_signal as usize, events.len() / 2);
        assert_eq!(c.lost_signal_landings, c.lost_signal);
        assert_eq!(l.lost_signal(), LostSignal::Connected);
        // total loss: the drone goes all the way to stopped, each stage once
        let mut l = with(Realism::Realistic, radio(0.0, 0.0, 1.0, 0.0, 0.0));
        let got: Vec<_> = (0..400)
            .filter_map(|i| l.keep_alive(ms(f64::from(i) * 20.0), TIMES))
            .collect();
        assert_eq!(
            got,
            [
                LostSignal::Neutral,
                LostSignal::Landing,
                LostSignal::Stopped
            ]
        );
        assert_eq!(l.lost_signal(), LostSignal::Stopped);
    }

    #[test]
    fn short_bursts_and_light_loss_never_trip_the_lost_signal_timers() {
        let mut l = with(Realism::Realistic, radio(30.0, 10.0, 0.3, 10.0, 800.0));
        for i in 0..(600 * 50) {
            assert_eq!(l.keep_alive(ms(f64::from(i) * 20.0), TIMES), None);
        }
        assert_eq!(l.counters().lost_signal, 0);
    }

    #[test]
    fn new_conditions_restart_the_burst_schedule() {
        let mut l = with(Realism::Realistic, radio(0.0, 0.0, 0.0, 60.0, 200.0));
        let _ = l.in_burst(ms(0.0));
        assert!(l.next_burst.is_some());
        l.set_radio(radio(0.0, 0.0, 0.0, 30.0, 200.0));
        assert!(l.next_burst.is_none() && l.prev_burst.is_none());
        // the same conditions again change nothing
        let _ = l.in_burst(ms(0.0));
        let before = l.next_burst;
        l.set_radio(l.radio());
        assert_eq!(l.next_burst, before);
    }
}
