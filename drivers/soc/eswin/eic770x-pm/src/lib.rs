#![no_std]

extern crate alloc;

use alloc::vec::Vec;

use mmio_api::MmioRaw;
use thiserror::Error;

const PD_CTRL: usize = 0x00;
const PD_SW_COLLAPSE: usize = 0x04;
const PD_PWR_DLY: usize = 0x18;
const PD_CLK_DLY: usize = 0x1c;
const PD_RST_DLY: usize = 0x20;
const PD_CLAMP_DLY: usize = 0x24;
const PD_DEBUG: usize = 0x28;
const PD_STATUS_MASK: u32 = 0x03;
const PMU_TIMEOUT_US: usize = 500;
const TBU_TIMEOUT_MS: usize = 100;
const TBU3_ID: u32 = 0x03;
const TBU3_REG: usize = 0x3d8;
const TBU3_QREQN_PD: u32 = 23;
const TBU3_QACCEPTN_PD: u32 = 22;

/// Delay operations used while polling hardware state.
pub trait Delay {
    fn delay_us(&self, us: u64);
    fn delay_ms(&self, ms: u64);
}

/// Delay values programmed into one EIC770x PMU port.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct DomainDelays {
    pub power: [u32; 4],
    pub clock: [u32; 4],
    pub reset: [u32; 4],
    pub clamp: [u32; 4],
}

/// One child port of the `eswin,win2030-pmu-controller` node.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DomainConfig {
    pub id: u32,
    pub register_offset: usize,
    pub always_on: bool,
    pub delays: DomainDelays,
    pub tbuses: Vec<u32>,
}

/// Failures while operating an EIC770x PMU domain or its TBU.
#[derive(Clone, Copy, Debug, Error, Eq, PartialEq)]
pub enum Error {
    #[error("invalid PMU register mapping")]
    InvalidMapping,
    #[error("duplicate EIC770x PMU domain {0:#x}")]
    DuplicateDomain(u32),
    #[error("unsupported EIC770x PMU domain {0:#x}")]
    UnsupportedDomain(u64),
    #[error("unsupported Win2030 TBU {0:#x}")]
    UnsupportedTbu(u32),
    #[error("timed out powering on EIC770x domain {0:#x}")]
    PowerOnTimeout(u32),
    #[error("timed out powering off EIC770x domain {0:#x}")]
    PowerOffTimeout(u32),
    #[error("timed out powering down Win2030 TBU {0:#x}")]
    TbuTimeout(u32),
}

/// EIC770x PMU controller and its per-die Win2030 TBU register window.
pub struct Eic770xPmu {
    registers: MmioRaw,
    tbu_registers: MmioRaw,
    domains: Vec<DomainConfig>,
}

impl Eic770xPmu {
    /// Maps are provided by the OS adapter and must remain valid for this controller's lifetime.
    pub fn new(
        registers: MmioRaw,
        tbu_registers: MmioRaw,
        domains: Vec<DomainConfig>,
    ) -> Result<Self, Error> {
        if registers.size() < PD_DEBUG + core::mem::size_of::<u32>()
            || tbu_registers.size() < TBU3_REG + core::mem::size_of::<u32>()
        {
            return Err(Error::InvalidMapping);
        }
        for (index, domain) in domains.iter().enumerate() {
            if domain.register_offset + PD_DEBUG + 4 > registers.size()
                || domains[..index].iter().any(|other| other.id == domain.id)
            {
                return Err(
                    if domains[..index].iter().any(|other| other.id == domain.id) {
                        Error::DuplicateDomain(domain.id)
                    } else {
                        Error::InvalidMapping
                    },
                );
            }
        }
        Ok(Self {
            registers,
            tbu_registers,
            domains,
        })
    }

    /// Programs the delay registers declared by each PMU port in the device tree.
    pub fn configure_domains(&self) {
        for domain in &self.domains {
            self.write_domain(domain, PD_PWR_DLY, encode_delay(domain.delays.power));
            self.write_domain(domain, PD_CLK_DLY, encode_delay(domain.delays.clock));
            self.write_domain(domain, PD_RST_DLY, encode_delay(domain.delays.reset));
            self.write_domain(domain, PD_CLAMP_DLY, encode_delay(domain.delays.clamp));
        }
    }

    pub fn power_on(&mut self, id: u64, delay: &dyn Delay) -> Result<(), Error> {
        let domain = self.domain(id)?.clone();
        if !self.domain_is_on(&domain) {
            self.write_domain(&domain, PD_CTRL, 0);
            self.write_domain(&domain, PD_SW_COLLAPSE, 0);
            if !self.poll_domain(&domain, true, delay) {
                return Err(Error::PowerOnTimeout(domain.id));
            }
        }
        for &tbu in &domain.tbuses {
            self.set_tbu_power(tbu, true, delay)?;
        }
        Ok(())
    }

    pub fn power_off(&mut self, id: u64, delay: &dyn Delay) -> Result<(), Error> {
        let domain = self.domain(id)?.clone();
        if domain.always_on {
            return Ok(());
        }
        for &tbu in &domain.tbuses {
            self.set_tbu_power(tbu, false, delay)?;
        }
        if self.domain_is_on(&domain) {
            self.write_domain(&domain, PD_CTRL, 0);
            self.write_domain(&domain, PD_SW_COLLAPSE, 1);
            if !self.poll_domain(&domain, false, delay) {
                return Err(Error::PowerOffTimeout(domain.id));
            }
        }
        Ok(())
    }

    fn domain(&self, id: u64) -> Result<&DomainConfig, Error> {
        let id = u32::try_from(id).map_err(|_| Error::UnsupportedDomain(id))?;
        self.domains
            .iter()
            .find(|domain| domain.id == id)
            .ok_or(Error::UnsupportedDomain(u64::from(id)))
    }

    fn domain_is_on(&self, domain: &DomainConfig) -> bool {
        self.read_domain(domain, PD_DEBUG) & PD_STATUS_MASK != 0
    }

    fn poll_domain(&self, domain: &DomainConfig, on: bool, delay: &dyn Delay) -> bool {
        for _ in 0..PMU_TIMEOUT_US {
            if (self.read_domain(domain, PD_DEBUG) & PD_STATUS_MASK != 0) == on {
                return true;
            }
            delay.delay_us(1);
        }
        false
    }

    fn read_domain(&self, domain: &DomainConfig, offset: usize) -> u32 {
        self.registers.read::<u32>(domain.register_offset + offset)
    }

    fn write_domain(&self, domain: &DomainConfig, offset: usize, value: u32) {
        self.registers
            .write::<u32>(domain.register_offset + offset, value);
    }

    fn set_tbu_power(&self, id: u32, on: bool, delay: &dyn Delay) -> Result<(), Error> {
        if id != TBU3_ID {
            return Err(Error::UnsupportedTbu(id));
        }
        let mut value = self.tbu_registers.read::<u32>(TBU3_REG);
        let qreqn = 1 << TBU3_QREQN_PD;
        let qacceptn = 1 << TBU3_QACCEPTN_PD;
        if on {
            value |= qreqn;
            self.tbu_registers.write::<u32>(TBU3_REG, value);
            return Ok(());
        }

        value &= !qreqn;
        self.tbu_registers.write::<u32>(TBU3_REG, value);
        for _ in 0..TBU_TIMEOUT_MS / 10 {
            if self.tbu_registers.read::<u32>(TBU3_REG) & qacceptn == 0 {
                return Ok(());
            }
            delay.delay_ms(10);
        }
        Err(Error::TbuTimeout(id))
    }
}

fn encode_delay(values: [u32; 4]) -> u32 {
    (values[0] & 0xff)
        | ((values[1] & 0xff) << 8)
        | ((values[2] & 0xf) << 16)
        | ((values[3] & 0xf) << 20)
}

#[cfg(test)]
mod tests {
    use super::encode_delay;

    #[test]
    fn pmu_delay_fields_match_register_layout() {
        assert_eq!(encode_delay([6, 7, 3, 4]), 0x0043_0706);
    }
}
