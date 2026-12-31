//! Render cadence measured from actual viewer frames and elapsed wall time.
//! No simulation tick, physics timestep, transport, window or GPU is involved.
use std::time::Duration;

pub const FPS_SAMPLE_WINDOW: Duration = Duration::from_millis(500);

#[derive(Clone, Debug, Default)]
pub struct RenderFpsCounter {
    window_start: Option<Duration>,
    previous_frame: Option<Duration>,
    frames_since_start: u64,
    last_fps: Option<f64>,
}

impl RenderFpsCounter {
    pub fn new() -> Self {
        Self::default()
    }

    /// Call exactly once for each rendered viewer frame. `now` is elapsed real
    /// time from a monotonic clock, not simulation time. The first call provides
    /// a baseline; the next calls count frames over the measured interval.
    pub fn record_frame(&mut self, now: Duration) {
        if self.previous_frame.is_none_or(|previous| now < previous) {
            // A new or reset clock must not reuse an old sample's time origin.
            self.window_start = Some(now);
            self.previous_frame = Some(now);
            self.frames_since_start = 0;
            self.last_fps = None;
            return;
        }
        self.previous_frame = Some(now);
        // Equal clock readings can occur with a coarsely sampled clock. They
        // still represent real frame callbacks, but cannot trigger division by 0.
        self.frames_since_start = self.frames_since_start.saturating_add(1);
        let elapsed = now
            - self
                .window_start
                .expect("a previous frame establishes the window");
        if elapsed >= FPS_SAMPLE_WINDOW {
            self.last_fps = Some(self.frames_since_start as f64 / elapsed.as_secs_f64());
            self.window_start = Some(now);
            self.frames_since_start = 0;
        }
    }

    /// `None` until a real sampling window completes, or after clock rollback.
    pub fn last_fps(&self) -> Option<f64> {
        self.last_fps
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(actual: Option<f64>, expected: f64) {
        assert!((actual.expect("completed FPS sample") - expected).abs() < 1e-6);
    }

    #[test]
    fn initial_and_partial_windows_have_no_invented_fps() {
        let mut counter = RenderFpsCounter::new();
        assert_eq!(counter.last_fps(), None);
        counter.record_frame(Duration::ZERO);
        counter.record_frame(Duration::from_millis(499));
        assert_eq!(counter.last_fps(), None);
    }

    #[test]
    fn sixty_hz_and_thirty_hz_use_actual_frame_intervals() {
        for target in [60, 30] {
            let mut counter = RenderFpsCounter::new();
            for frame in 0..=target {
                counter.record_frame(Duration::from_secs_f64(
                    f64::from(frame) / f64::from(target),
                ));
            }
            close(counter.last_fps(), f64::from(target));
        }
    }

    #[test]
    fn sampling_uses_elapsed_time_instead_of_assuming_exactly_half_a_second() {
        let mut counter = RenderFpsCounter::new();
        counter.record_frame(Duration::from_secs(10));
        counter.record_frame(Duration::from_millis(10_250));
        counter.record_frame(Duration::from_millis(10_750));
        close(counter.last_fps(), 2. / 0.75);
    }

    #[test]
    fn render_cadence_can_change_while_physics_is_paused() {
        let mut counter = RenderFpsCounter::new();
        for frame in 0..=30 {
            counter.record_frame(Duration::from_secs_f64(f64::from(frame) / 60.));
        }
        close(counter.last_fps(), 60.);
        // Keep calling only the renderer counter while physics is paused. The
        // next sample follows the display cadence rather than a stored FPS/tick.
        for frame in 1..=15 {
            counter.record_frame(Duration::from_secs_f64(0.5 + f64::from(frame) / 30.));
        }
        close(counter.last_fps(), 30.);
    }

    #[test]
    fn repeated_timestamps_do_not_divide_by_zero_or_emit_premature_samples() {
        let mut counter = RenderFpsCounter::new();
        counter.record_frame(Duration::ZERO);
        counter.record_frame(Duration::ZERO);
        counter.record_frame(Duration::ZERO);
        assert_eq!(counter.last_fps(), None);
        counter.record_frame(Duration::from_millis(500));
        close(counter.last_fps(), 6.);
    }

    #[test]
    fn backwards_time_discards_the_window_and_waits_for_a_new_valid_sample() {
        let mut counter = RenderFpsCounter::new();
        for frame in 0..=30 {
            counter.record_frame(Duration::from_secs_f64(f64::from(frame) / 60.));
        }
        close(counter.last_fps(), 60.);
        counter.record_frame(Duration::from_millis(100));
        assert_eq!(counter.last_fps(), None);
        counter.record_frame(Duration::from_millis(600));
        close(counter.last_fps(), 2.);
    }
}
