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
//! times are durations since the emulator started, so tests can use a
//! virtual clock.

use sim_core::Realism;
use sim_core::profile::LinkParams;
use sim_core::rng::Rng;
use std::collections::VecDeque;
use std::time::Duration;

/// how many recent round trips the link quality readout averages
const RECENT_ROUND_TRIPS: usize = 32;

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
}

/// the radio hop to one drone
#[derive(Clone, Debug)]
pub struct RadioLink {
    p: LinkParams,
    realism: Realism,
    rng: Rng,
    last_accepted: Option<Duration>,
    counters: RadioCounters,
    recent: VecDeque<Duration>,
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
        }
    }

    /// the realism toggle changed mid run (the rng stream carries on)
    pub fn set_realism(&mut self, realism: Realism) {
        self.realism = realism;
    }

    pub fn realism(&self) -> Realism {
        self.realism
    }

    pub fn counters(&self) -> &RadioCounters {
        &self.counters
    }

    /// mean of the recent request round trips, None before the first
    pub fn recent_round_trip(&self) -> Option<Duration> {
        let n = u32::try_from(self.recent.len()).ok().filter(|n| *n > 0)?;
        Some(self.recent.iter().sum::<Duration>() / n)
    }

    /// a drone packet arrives at `now`. false = lost on the radio (too close
    /// to the previous accepted one). an accepted packet resets the gap timer
    pub fn offer(&mut self, now: Duration) -> bool {
        let gap = Duration::from_secs_f64(self.p.min_packet_gap);
        let too_close = self
            .last_accepted
            .is_some_and(|last| now.saturating_sub(last) < gap);
        self.counters.offered += 1;
        if !too_close {
            self.last_accepted = Some(now);
            self.counters.accepted += 1;
        }
        !too_close
    }

    /// round trip for an accepted request, None if the reply never comes
    pub fn request_round_trip(&mut self) -> Option<Duration> {
        let rt = self.draw_round_trip();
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

    /// how long an accepted command takes to reach the firmware
    pub fn command_delay(&self) -> Duration {
        Duration::from_secs_f64(self.p.drone_round_trip * self.p.command_delay_share)
    }

    /// how long the controller takes to answer something addressed to it
    pub fn controller_reply_time(&self) -> Duration {
        Duration::from_secs_f64(self.p.controller_reply_time)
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
        for _ in 0..1000 {
            assert_eq!(l.request_round_trip(), Some(ms(6.5)));
        }
        assert_eq!(l.command_delay(), ms(3.25));
        assert_eq!(l.controller_reply_time(), ms(0.3));
    }

    #[test]
    fn realistic_mode_jitters_and_loses_about_one_request_in_eight() {
        let mut l = link(Realism::Realistic);
        let n = 20_000;
        let mut lost = 0;
        for _ in 0..n {
            match l.request_round_trip() {
                None => lost += 1,
                Some(rt) => assert!(rt >= ms(6.0) && rt <= ms(7.0), "{rt:?}"),
            }
        }
        let share = lost as f64 / n as f64;
        assert!((share - 0.125).abs() < 0.01, "lost {share}");
    }

    #[test]
    fn counters_and_recent_round_trip_follow_the_traffic() {
        let mut l = link(Realism::Ideal);
        assert_eq!(l.recent_round_trip(), None);
        assert!(l.offer(ms(0.0)));
        assert!(!l.offer(ms(1.0)));
        l.request_round_trip();
        let c = l.counters();
        assert_eq!(
            (c.offered, c.accepted, c.answered, c.lost_replies),
            (2, 1, 1, 0)
        );
        assert_eq!(l.recent_round_trip(), Some(ms(6.5)));
        l.set_realism(Realism::Realistic);
        assert_eq!(l.realism(), Realism::Realistic);
    }

    #[test]
    fn the_same_seed_loses_the_same_requests() {
        let draws = |seed| {
            let mut l = RadioLink::new(&Profile::cde_default().link, Realism::Realistic, seed);
            (0..200).map(|_| l.request_round_trip()).collect::<Vec<_>>()
        };
        assert_eq!(draws(3), draws(3));
        assert_ne!(draws(3), draws(4));
    }
}
