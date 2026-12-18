#![no_std]
//! EIC770x PCIe clock gates and reset lines.
//!
//! This subset enables the four PCIe output gates used by the host driver; PLL,
//! mux, and divider rate selection remains owned by early firmware, matching the
//! Linux PCIe consumer, which enables these clocks without setting their rates.

use log::debug;
use mmio_api::MmioRaw;
use thiserror::Error;

const PCIE_ACLK_CTRL: usize = 0x170;
const PCIE_CFG_CTRL: usize = 0x174;
const SYSCRG_RESET_OFFSET: usize = 0x400;
const SYSCRG_SIZE: usize = 0x80000;

const PCIE_ACLK_ID: u32 = 0x232;
const PCIE_CFG_CLK_ID: u32 = 0x233;
const PCIE_CR_CLK_ID: u32 = 0x234;
const PCIE_AUX_CLK_ID: u32 = 0x235;
const PCIE_RESET_BANK: u32 = 0x08;
const PCIE_RESET_BITS: [u32; 3] = [0x01, 0x02, 0x04];

/// Delay used by the EIC7700 reset pulse operation.
pub trait Delay {
    fn delay_us(&self, us: u64);
}

/// Invalid clock/reset request or insufficient syscrg mapping.
#[derive(Clone, Copy, Debug, Error, Eq, PartialEq)]
pub enum Error {
    #[error("EIC770x syscrg mapping is too small")]
    InvalidMapping,
    #[error("unsupported EIC7700 PCIe clock id {0:#x}")]
    InvalidClock(u32),
    #[error("unsupported EIC7700 reset {bank:#x}:{bit:#x}")]
    InvalidReset { bank: u32, bit: u32 },
}

/// PCIe clock/reset subset of one EIC770x syscrg register block.
pub struct Eic770xSyscrg {
    registers: MmioRaw,
}

impl Eic770xSyscrg {
    pub fn new(registers: MmioRaw) -> Result<Self, Error> {
        if registers.size() < SYSCRG_SIZE {
            return Err(Error::InvalidMapping);
        }
        Ok(Self { registers })
    }

    pub fn set_pcie_clock(&self, id: u32, enabled: bool) -> Result<(), Error> {
        let (offset, bit) = pcie_clock_register(id)?;
        let syscrg_base = self.registers.phys_addr().as_usize();
        debug!("EIC770x SYSCRG {syscrg_base:#x}: read PCIe clock {id:#x} at {offset:#x}");
        let previous = self.registers.read::<u32>(offset);
        debug!(
            "EIC770x SYSCRG {syscrg_base:#x}: PCIe clock {id:#x} current register={previous:#x}"
        );
        let value = if enabled {
            previous | (1 << bit)
        } else {
            previous & !(1 << bit)
        };
        debug!("EIC770x SYSCRG {syscrg_base:#x}: write PCIe clock {id:#x} register={value:#x}");
        self.registers.write::<u32>(offset, value);
        debug!(
            "EIC770x SYSCRG {syscrg_base:#x}: PCIe clock {id:#x} write complete; read back \
             {offset:#x}"
        );
        let readback = self.registers.read::<u32>(offset);
        debug!(
            "EIC770x SYSCRG {syscrg_base:#x}: PCIe clock {id:#x} readback={readback:#x}, \
             enabled={enabled}"
        );
        Ok(())
    }

    pub fn set_pcie_reset(&self, bank: u32, bit: u32, asserted: bool) -> Result<(), Error> {
        if bank != PCIE_RESET_BANK || !PCIE_RESET_BITS.contains(&bit) {
            return Err(Error::InvalidReset { bank, bit });
        }
        let offset = SYSCRG_RESET_OFFSET + bank as usize * core::mem::size_of::<u32>();
        let syscrg_base = self.registers.phys_addr().as_usize();
        debug!(
            "EIC770x SYSCRG {syscrg_base:#x}: read PCIe reset {bank:#x}:{bit:#x} at {offset:#x}"
        );
        let previous = self.registers.read::<u32>(offset);
        debug!(
            "EIC770x SYSCRG {syscrg_base:#x}: PCIe reset {bank:#x}:{bit:#x} current \
             register={previous:#x}"
        );
        // EIC7700 reset is asserted by clearing its bit and deasserted by setting it.
        let value = if asserted {
            previous & !bit
        } else {
            previous | bit
        };
        debug!(
            "EIC770x SYSCRG {syscrg_base:#x}: write PCIe reset {bank:#x}:{bit:#x} \
             register={value:#x}, asserted={asserted}"
        );
        self.registers.write::<u32>(offset, value);
        debug!(
            "EIC770x SYSCRG {syscrg_base:#x}: PCIe reset {bank:#x}:{bit:#x} write complete; read \
             back {offset:#x}"
        );
        let readback = self.registers.read::<u32>(offset);
        debug!(
            "EIC770x SYSCRG {syscrg_base:#x}: PCIe reset {bank:#x}:{bit:#x} readback={readback:#x}"
        );
        Ok(())
    }

    pub fn pulse_pcie_reset(&self, bank: u32, bit: u32, delay: &dyn Delay) -> Result<(), Error> {
        self.set_pcie_reset(bank, bit, true)?;
        delay.delay_us(12);
        self.set_pcie_reset(bank, bit, false)
    }
}

fn pcie_clock_register(id: u32) -> Result<(usize, u32), Error> {
    match id {
        PCIE_ACLK_ID => Ok((PCIE_ACLK_CTRL, 31)),
        PCIE_CFG_CLK_ID => Ok((PCIE_CFG_CTRL, 31)),
        PCIE_CR_CLK_ID => Ok((PCIE_CFG_CTRL, 0)),
        PCIE_AUX_CLK_ID => Ok((PCIE_CFG_CTRL, 1)),
        _ => Err(Error::InvalidClock(id)),
    }
}

#[cfg(test)]
mod tests {
    use super::{
        PCIE_ACLK_CTRL, PCIE_ACLK_ID, PCIE_AUX_CLK_ID, PCIE_CFG_CLK_ID, PCIE_CFG_CTRL,
        PCIE_CR_CLK_ID, pcie_clock_register,
    };

    #[test]
    fn pcie_clock_ids_select_the_linux_gate_bits() {
        assert_eq!(pcie_clock_register(PCIE_ACLK_ID), Ok((PCIE_ACLK_CTRL, 31)));
        assert_eq!(
            pcie_clock_register(PCIE_CFG_CLK_ID),
            Ok((PCIE_CFG_CTRL, 31))
        );
        assert_eq!(pcie_clock_register(PCIE_CR_CLK_ID), Ok((PCIE_CFG_CTRL, 0)));
        assert_eq!(pcie_clock_register(PCIE_AUX_CLK_ID), Ok((PCIE_CFG_CTRL, 1)));
    }
}
