//! r363: the button debounce. The firmware samples the four levels in a task
//! of its own, so a long screen draw cannot hide a press from it.

/// Equal samples that make a change (at 5 ms each: a level held for 10 ms).
const SAMPLES: u8 = 3;

/// One button: feed it its level at a steady rate.
#[derive(Clone, Copy, Debug)]
pub struct Debounce {
    stable: bool,
    differs: u8,
    /// Down at the start (BACK held through boot): neither that press nor its
    /// release is reported.
    muted: bool,
}

impl Debounce {
    pub const fn new(down: bool) -> Self {
        Self { stable: down, differs: 0, muted: down }
    }

    /// The new state when the level has settled on one: `Some(true)` = pressed.
    pub fn sample(&mut self, down: bool) -> Option<bool> {
        if down == self.stable {
            self.differs = 0;
            return None;
        }
        self.differs += 1;
        if self.differs < SAMPLES {
            return None;
        }
        self.differs = 0;
        self.stable = down;
        if self.muted {
            self.muted = false;
            return None;
        }
        Some(down)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(button: &mut Debounce, levels: &[u8]) -> Vec<bool> {
        levels.iter().filter_map(|&level| button.sample(level != 0)).collect()
    }

    #[test]
    fn a_short_press_gives_a_press_and_a_release() {
        let mut button = Debounce::new(false);
        assert_eq!(run(&mut button, &[0, 1, 1, 1, 0, 0, 0, 0]), [true, false]);
    }

    #[test]
    fn a_held_button_is_one_press() {
        let mut button = Debounce::new(false);
        assert_eq!(run(&mut button, &[1; 200]), [true]);
    }

    #[test]
    fn contact_bounce_is_not_a_second_press() {
        let mut button = Debounce::new(false);
        let levels = [1, 0, 1, 1, 0, 1, 1, 1, 1, 0, 1, 1, 0, 0, 1, 0, 0, 0, 0];
        assert_eq!(run(&mut button, &levels), [true, false]);
    }

    #[test]
    fn a_button_held_at_the_start_is_silent_until_released() {
        let mut button = Debounce::new(true);
        assert_eq!(run(&mut button, &[1, 1, 1, 1, 0, 0, 0, 0]), []);
        assert_eq!(run(&mut button, &[1, 1, 1, 0, 0, 0]), [true, false]);
    }
}
