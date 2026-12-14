//! Driver for the onsemi CAT24C16 16 Kbit (2 KB) I2C EEPROM.
//!
//! Memory organisation:
//! - 2048 bytes, split into 8 blocks of 256 bytes
//! - The block number (address bits A10..A8) is part of the I2C device address:
//!   0x50 | block, so the chip answers on 0x50..=0x57. The A0..A2 pins are not used.
//! - The low 8 address bits are sent as a single word-address byte
//! - Writes are done in pages of 16 bytes. A page write that runs past the end of a page
//!   wraps to the start of the same page, so writes are split at page boundaries.
//! - After each write the chip runs an internal write cycle (tWR, max 5 ms) during which it
//!   does not acknowledge its address.

use embassy_time::Timer;
use embedded_hal_async::i2c::I2c;

use crate::{d_log::dlogger_common::DLogger, d_info};

#[derive(Debug, defmt::Format)]
pub enum CAT24C16Error<E> {
    /// Address range falls outside the 2 KB array
    OutOfBounds,
    /// Underlying I2C error
    Bus(E),
}

const PAGE_SIZE: usize = 16;

pub struct CAT24C16<I2C> {
    i2c: I2C,
    base_address: u8,
}

impl<I2C> CAT24C16<I2C> {
    pub const DEFAULT_I2C_ADDRESS: u8 = 0x50;
    pub const SIZE: usize = 2048;
    pub const PAGE_SIZE: usize = PAGE_SIZE;
    pub const BLOCK_SIZE: usize = 256;
    pub const WRITE_CYCLE_MS: u64 = 5; // tWR max
}

impl<I2C, E> CAT24C16<I2C>
where
    I2C: I2c<Error = E>,
{
    /// Create a driver. `base_address` defaults to 0x50.
    pub fn new_i2c<T: Into<Option<u8>>>(i2c: I2C, base_address: T) -> Self {
        let base_address = base_address.into().unwrap_or(Self::DEFAULT_I2C_ADDRESS);
        d_info!("Constructing new CAT24C16 EEPROM");
        Self { i2c, base_address }
    }

    /// I2C device address and word address for a memory address
    fn split_address(&self, address: usize) -> (u8, u8) {
        let block = ((address >> 8) & 0x07) as u8;
        (self.base_address | block, (address & 0xFF) as u8)
    }

    fn check_bounds(address: usize, len: usize) -> Result<(), CAT24C16Error<E>> {
        if address.checked_add(len).map_or(true, |end| end > Self::SIZE) {
            return Err(CAT24C16Error::OutOfBounds);
        }
        Ok(())
    }

    /// Check the chip responds by reading the first byte
    pub async fn probe(&mut self) -> Result<(), CAT24C16Error<E>> {
        let mut buf = [0u8; 1];
        self.read(0, &mut buf).await
    }

    /// Read `buf.len()` bytes starting at `address`.
    /// Reads are split at 256-byte block boundaries, since each block has its own I2C address.
    pub async fn read(&mut self, address: usize, buf: &mut [u8]) -> Result<(), CAT24C16Error<E>> {
        Self::check_bounds(address, buf.len())?;

        let mut done = 0;
        while done < buf.len() {
            let addr = address + done;
            let block_left = Self::BLOCK_SIZE - (addr % Self::BLOCK_SIZE);
            let chunk = block_left.min(buf.len() - done);

            let (dev, word) = self.split_address(addr);
            DLogger::hold();
            let result = self.i2c.write_read(dev, &[word], &mut buf[done..done + chunk]).await;
            DLogger::release();
            result.map_err(CAT24C16Error::Bus)?;

            done += chunk;
        }
        Ok(())
    }

    /// Write `data` starting at `address`.
    /// Writes are split at 16-byte page boundaries and wait out the internal write cycle
    /// after each page.
    pub async fn write(&mut self, address: usize, data: &[u8]) -> Result<(), CAT24C16Error<E>> {
        Self::check_bounds(address, data.len())?;

        let mut done = 0;
        while done < data.len() {
            let addr = address + done;
            let page_left = Self::PAGE_SIZE - (addr % Self::PAGE_SIZE);
            let chunk = page_left.min(data.len() - done);

            // Word address followed by up to one page of data
            let (dev, word) = self.split_address(addr);
            let mut frame = [0u8; 1 + PAGE_SIZE];
            frame[0] = word;
            frame[1..1 + chunk].copy_from_slice(&data[done..done + chunk]);

            DLogger::hold();
            let result = self.i2c.write(dev, &frame[..1 + chunk]).await;
            DLogger::release();
            result.map_err(CAT24C16Error::Bus)?;

            // Wait for the internal write cycle; the chip ignores the bus until it's done
            Timer::after_millis(Self::WRITE_CYCLE_MS).await;

            done += chunk;
        }
        Ok(())
    }
}
