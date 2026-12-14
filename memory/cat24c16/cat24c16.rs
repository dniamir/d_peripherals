//! Driver for the onsemi CAT24C16 16 Kbit (2 KB) I2C EEPROM.
//!
//! Memory organisation:
//! - 2048 bytes, split into 8 blocks of 256 bytes
//! - The block number (address bits A10..A8) is part of the I2C device address:
//!   0x50 | block, so the chip answers on 0x50..=0x57. The A0..A2 pins are not used.
//! - The low 8 address bits are sent as a single word-address byte (used as the "register")
//! - Writes are done in pages of 16 bytes. A page write that runs past the end of a page
//!   wraps to the start of the same page, so writes are split at page boundaries.
//! - After each write the chip runs an internal write cycle (tWR, max 5 ms) during which it
//!   does not acknowledge its address.
//!
//! There are no registers, so the chip uses the default NoFieldMap.

use embassy_time::Timer;

use crate::d_peripherals::chip::{Chip, CommProvider, ChipError};
use crate::d_peripherals::chip_implementations::Addressable;
use crate::{d_log::dlogger_common::DLogger, d_info};

#[derive(Debug)]
pub enum CAT24C16Error {
    NotFound,
    OutOfBounds,
    BusError(ChipError),
}

// Error conversion
impl From<ChipError> for CAT24C16Error {
    fn from(err: ChipError) -> Self {CAT24C16Error::BusError(err)}
}

type CAT24C16Chip<COMM> = Chip<COMM>;

// Page size as a module constant so it can size arrays inside generic impls
const PAGE_SIZE: usize = 16;

pub struct CAT24C16<COMM> {
    pub chip: CAT24C16Chip<COMM>,
    base_address: u8,
}

impl <COMM> CAT24C16<COMM> {
    pub const DEFAULT_I2C_ADDRESS: u8 = 0x50;
    pub const SIZE: usize = 2048;            // Bytes
    pub const BLOCK_SIZE: usize = 256;       // Bytes per I2C device address
    pub const PAGE_SIZE: usize = PAGE_SIZE;  // Bytes per page write
    pub const WRITE_CYCLE_MS: u64 = 5;       // tWR max
}

impl <COMM> CAT24C16<COMM>
where
    COMM: CommProvider + Addressable,
{
    // Constructor for when a Chip is not given
    pub fn new_i2c<T: Into<Option<u8>>>(i2c: COMM, i2c_addr: T) -> Result<Self, CAT24C16Error> {

        // Default i2c address (block 0)
        let i2c_addr = i2c_addr.into();
        let i2c_addr = i2c_addr.unwrap_or(Self::DEFAULT_I2C_ADDRESS);

        let chip = CAT24C16Chip::new_i2c(i2c, i2c_addr);

        d_info!("Constructing new CAT24C16 EEPROM");
        let this = Self {
                            chip,
                            base_address: i2c_addr,
                        };
        Ok(this)
    }

    // Initialize the EEPROM by checking it responds to a read
    pub async fn initialize(&mut self) -> Result<bool, CAT24C16Error> {

        d_info!("Initializing CAT24C16");

        let mut buf = [0u8; 1];
        match self.read(0, &mut buf).await {
            Ok(()) => {
                d_info!("CAT24C16 connection successful");
                Ok(true)
            }
            Err(CAT24C16Error::BusError(_)) => {
                d_info!("CAT24C16 connection failed");
                Ok(false)
            }
            Err(e) => Err(e),
        }
    }

    // Point the comm at the block holding `address`, returning the word address within it
    fn select_block(&mut self, address: usize) -> u8 {
        let block = ((address >> 8) & 0x07) as u8;
        self.chip.comm.set_address(self.base_address | block);
        (address & 0xFF) as u8
    }

    fn check_bounds(address: usize, len: usize) -> Result<(), CAT24C16Error> {
        if address.checked_add(len).map_or(true, |end| end > Self::SIZE) {
            return Err(CAT24C16Error::OutOfBounds);
        }
        Ok(())
    }

    // Read buf.len() bytes starting at address.
    // Reads are split at 256-byte block boundaries, since each block has its own I2C address.
    pub async fn read(&mut self, address: usize, buf: &mut [u8]) -> Result<(), CAT24C16Error> {
        Self::check_bounds(address, buf.len())?;

        let mut done = 0;
        while done < buf.len() {
            let addr = address + done;
            let block_left = Self::BLOCK_SIZE - (addr % Self::BLOCK_SIZE);
            let chunk = block_left.min(buf.len() - done);

            let word = self.select_block(addr);
            DLogger::hold();
            let result = self.chip.read_regs(word, &mut buf[done..done + chunk]).await;
            DLogger::release();
            result?;

            done += chunk;
        }
        Ok(())
    }

    // Write data starting at address.
    // Writes are split at 16-byte page boundaries and wait out the internal write cycle
    // after each page.
    pub async fn write(&mut self, address: usize, data: &[u8]) -> Result<(), CAT24C16Error> {
        Self::check_bounds(address, data.len())?;

        let mut done = 0;
        while done < data.len() {
            let addr = address + done;
            let page_left = PAGE_SIZE - (addr % PAGE_SIZE);
            let chunk = page_left.min(data.len() - done);

            let word = self.select_block(addr);
            DLogger::hold();
            let result = self.chip.write_regs(word, &data[done..done + chunk]).await;
            DLogger::release();
            result?;

            // Wait for the internal write cycle; the chip ignores the bus until it's done
            Timer::after_millis(Self::WRITE_CYCLE_MS).await;

            done += chunk;
        }
        Ok(())
    }

    // Read a single byte
    pub async fn read_byte(&mut self, address: usize) -> Result<u8, CAT24C16Error> {
        let mut buf = [0u8; 1];
        self.read(address, &mut buf).await?;
        Ok(buf[0])
    }

    // Write a single byte
    pub async fn write_byte(&mut self, address: usize, value: u8) -> Result<(), CAT24C16Error> {
        self.write(address, &[value]).await
    }
}
