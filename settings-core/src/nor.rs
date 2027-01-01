//! r370: the board flash (W25Q128) as the multi-sector stores see it, so they
//! can be tested against one that loses power at any step.

/// Erase unit in bytes.
pub const SECTOR: u32 = 4096;
/// A program or a read stays inside one page of this size.
pub const PAGE: usize = 256;

pub trait Nor {
    /// Read at most a page.
    fn read(&mut self, addr: u32, out: &mut [u8]) -> Result<(), ()>;
    /// Clear bits inside one page.
    fn program(&mut self, addr: u32, bytes: &[u8]) -> Result<(), ()>;
    fn erase(&mut self, sector: u32) -> Result<(), ()>;
}

pub fn word(flash: &mut impl Nor, addr: u32) -> Result<u32, ()> {
    let mut b = [0; 4];
    flash.read(addr, &mut b)?;
    Ok(u32::from_le_bytes(b))
}

/// A flash in memory for the host tests: programming only clears bits, and the
/// power can go after a number of programs and erases, in the middle of one.
#[cfg(any(test, feature = "sim"))]
pub mod sim {
    extern crate std;
    use super::{Nor, PAGE, SECTOR};
    use std::{collections::HashMap, rc::Rc};

    #[derive(Clone)]
    pub struct Sim {
        sectors: HashMap<u32, Rc<[u8; SECTOR as usize]>>,
        /// Programs and erases left before the power goes.
        pub left: u32,
        pub ops: u32,
        pub rng: u32,
    }

    impl Default for Sim {
        fn default() -> Self {
            Self { sectors: HashMap::new(), left: u32::MAX, ops: 0, rng: 0x1234_5678 }
        }
    }

    impl Sim {
        pub fn random(&mut self) -> u32 {
            self.rng ^= self.rng << 13;
            self.rng ^= self.rng >> 17;
            self.rng ^= self.rng << 5;
            self.rng
        }

        pub fn sector(&self, sector: u32) -> [u8; SECTOR as usize] {
            self.sectors.get(&sector).map_or([0xFF; SECTOR as usize], |s| **s)
        }

        pub fn set(&mut self, sector: u32, bytes: [u8; SECTOR as usize]) {
            self.sectors.insert(sector, Rc::new(bytes));
        }

        /// Sector `a` holds what `b` of `other` holds.
        pub fn same(&self, a: u32, other: &Self, b: u32) -> bool {
            match (self.sectors.get(&a), other.sectors.get(&b)) {
                (Some(a), Some(b)) => Rc::ptr_eq(a, b) || a == b,
                _ => self.sector(a) == other.sector(b),
            }
        }

        /// `Some(torn)`: do it, or half of it, or nothing.
        fn op(&mut self) -> Option<bool> {
            self.ops += 1;
            if self.left == 0 {
                return None;
            }
            self.left -= 1;
            Some(self.left == 0)
        }
    }

    impl Nor for Sim {
        fn read(&mut self, addr: u32, out: &mut [u8]) -> Result<(), ()> {
            if self.left == 0 {
                return Err(());
            }
            let at = (addr % SECTOR) as usize;
            assert!(addr as usize % PAGE + out.len() <= PAGE);
            match self.sectors.get(&(addr / SECTOR)) {
                Some(s) => out.copy_from_slice(&s[at..at + out.len()]),
                None => out.fill(0xFF),
            }
            Ok(())
        }

        fn program(&mut self, addr: u32, bytes: &[u8]) -> Result<(), ()> {
            assert!(!bytes.is_empty() && addr as usize % PAGE + bytes.len() <= PAGE);
            let Some(torn) = self.op() else { return Err(()) };
            let at = (addr % SECTOR) as usize;
            let mut s = self.sector(addr / SECTOR);
            for (i, &b) in bytes.iter().enumerate() {
                let keep = if torn { self.random() as u8 } else { 0 };
                s[at + i] &= b | keep;
            }
            self.set(addr / SECTOR, s);
            if torn { Err(()) } else { Ok(()) }
        }

        fn erase(&mut self, sector: u32) -> Result<(), ()> {
            let Some(torn) = self.op() else { return Err(()) };
            let mut s = self.sector(sector);
            let whole = self.random() % 3;
            for b in &mut s {
                // Cut short: nothing, some bits or nearly all of it erased.
                *b |= match (torn, whole) {
                    (false, _) => 0xFF,
                    (true, 0) => 0,
                    (true, 1) => self.random() as u8,
                    (true, _) => (self.random() | self.random() | self.random()) as u8,
                };
            }
            self.set(sector, s);
            if torn { Err(()) } else { Ok(()) }
        }
    }
}
