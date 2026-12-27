//! r349: the PD SNIFFER screen's message history, already rendered to rows.
//! The library's log keeps the newest seven messages, exactly one screen; this
//! ring keeps [`KEPT`], so the screen can scroll back. Messages are addressed
//! by their number since the log began, so a view stays on its messages while
//! new ones arrive.

/// Messages kept (24 bytes each).
pub const KEPT: usize = 64;
/// Rows on the screen.
pub const SHOWN: usize = 7;

pub type Row = [u8; 24];

/// One screen of rows, copied out so that no lock is held while drawing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct View {
    /// The log it belongs to.
    pub log: u32,
    /// The first row's message (0 = the log's first).
    pub top: u32,
    /// Messages heard in this log.
    pub messages: u32,
    /// Oldest first; unused rows are zero.
    pub rows: [Row; SHOWN],
}

pub struct History {
    rows: [Row; KEPT],
    log: u32,
    /// The number the next message gets.
    end: u32,
    kept: u32,
}

impl History {
    pub const fn new() -> Self {
        Self { rows: [[0; 24]; KEPT], log: 0, end: 0, kept: 0 }
    }

    /// Take over what is new. `log` names the log (another one starts over),
    /// `messages` is its count, `newest` its last rows, oldest first. Rows
    /// that were missed altogether leave no hole: the history restarts behind
    /// them.
    pub fn publish(&mut self, log: u32, messages: u32, newest: &[Row]) {
        if log != self.log {
            self.log = log;
            self.end = 0;
            self.kept = 0;
        }
        let new = messages.saturating_sub(self.end) as usize;
        if new > newest.len() {
            self.kept = 0;
            self.end = messages - newest.len() as u32;
        }
        for row in &newest[newest.len() - new.min(newest.len())..] {
            self.rows[self.end as usize % KEPT] = *row;
            self.end += 1;
            self.kept = (self.kept + 1).min(KEPT as u32);
        }
    }

    pub fn log(&self) -> u32 {
        self.log
    }

    /// More messages than one screen shows.
    pub fn scrollable(&self) -> bool {
        self.kept as usize > SHOWN
    }

    /// The top row of the newest screen.
    pub fn newest(&self) -> u32 {
        self.end - self.kept.min(SHOWN as u32)
    }

    /// `top` moved by `by` rows (negative = older), inside what is kept.
    pub fn step(&self, top: u32, by: i32) -> u32 {
        top.saturating_add_signed(by).clamp(self.end - self.kept, self.newest())
    }

    /// The screen from `top` on (moved into what is kept), `None` = the newest.
    pub fn view(&self, top: Option<u32>) -> View {
        let top = top.map_or(self.newest(), |top| self.step(top, 0));
        let mut rows = [[0; 24]; SHOWN];
        for (number, row) in (top..self.end).zip(rows.iter_mut()) {
            *row = self.rows[number as usize % KEPT];
        }
        View { log: self.log, top, messages: self.end, rows }
    }
}

impl Default for History {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn row(number: u32) -> Row {
        let mut row = [b' '; 24];
        row[..4].copy_from_slice(&number.to_le_bytes());
        row
    }
    /// Messages `from..to` arrive one by one, the log keeping seven.
    fn hear(history: &mut History, log: u32, from: u32, to: u32) {
        for messages in from + 1..=to {
            let newest: Vec<Row> = (messages.saturating_sub(7)..messages).map(row).collect();
            history.publish(log, messages, &newest);
        }
    }
    fn shows(view: &View, from: u32) {
        assert_eq!(view.top, from);
        assert_eq!(view.rows.to_vec(), (from..from + 7).map(row).collect::<Vec<_>>());
    }

    #[test]
    fn one_screen_does_not_scroll() {
        let mut history = History::new();
        assert!(!history.scrollable());
        assert_eq!(history.view(None).rows, [[0; 24]; SHOWN]);
        hear(&mut history, 1, 0, 3);
        let view = history.view(None);
        assert_eq!((view.top, view.messages), (0, 3));
        assert_eq!(view.rows[2], row(2));
        assert_eq!(view.rows[3], [0; 24]);
        hear(&mut history, 1, 3, 7);
        assert!(!history.scrollable());
        assert_eq!(history.step(history.newest(), -1), 0);
        hear(&mut history, 1, 7, 8);
        assert!(history.scrollable());
        shows(&history.view(None), 1);
        assert_eq!(history.step(1, -1), 0);
    }

    #[test]
    fn a_view_stays_on_its_messages_until_they_fall_out() {
        let mut history = History::new();
        hear(&mut history, 1, 0, 30);
        let top = history.step(history.newest(), -5);
        shows(&history.view(Some(top)), 18);
        hear(&mut history, 1, 30, 18 + 64);
        shows(&history.view(Some(top)), 18);
        hear(&mut history, 1, 82, 84);
        shows(&history.view(Some(top)), 20);
        // Both ends hold.
        assert_eq!(history.step(top, -1_000), 20);
        assert_eq!(history.step(top, 1_000), 77);
        shows(&history.view(None), 77);
    }

    /// r348 and older stopped redrawing at 999 messages.
    #[test]
    fn it_goes_on_past_a_thousand_messages() {
        let mut history = History::new();
        hear(&mut history, 1, 0, 70_000);
        shows(&history.view(None), 69_993);
        shows(&history.view(Some(0)), 69_936);
    }

    #[test]
    fn another_log_starts_over_and_a_repeat_adds_nothing() {
        let mut history = History::new();
        hear(&mut history, 1, 0, 20);
        let newest: Vec<Row> = (13..20).map(row).collect();
        history.publish(1, 20, &newest);
        assert_eq!(history.view(None).messages, 20);
        shows(&history.view(None), 13);
        // As many messages as before, but others.
        history.publish(2, 2, &[row(100), row(101)]);
        assert_eq!(history.log(), 2);
        assert!(!history.scrollable());
        assert_eq!(history.view(Some(13)).rows[..3], [row(100), row(101), [0; 24]]);
        history.publish(3, 0, &[]);
        assert_eq!(history.view(None).messages, 0);
    }

    #[test]
    fn missed_messages_leave_no_hole() {
        let mut history = History::new();
        hear(&mut history, 1, 0, 10);
        let newest: Vec<Row> = (23..30).map(row).collect();
        history.publish(1, 30, &newest);
        assert!(!history.scrollable());
        shows(&history.view(Some(0)), 23);
    }
}
