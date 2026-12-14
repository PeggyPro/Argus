//! Multi-socket Intel package readings. No socket-local limits, voltages or
//! clocks are reported as machine-wide measurements.
use super::{
    Affinity, INTEL, Identity, Module, counters::EnergyCounter, energy_unit, finish,
    intel_temperature,
};
use argus_core::hardware::{CpuSensors, SensorState};
use std::time::Instant;

pub(in crate::sensors) struct Reader {
    module: Module,
    packages: Vec<Package>,
}

struct Package {
    group: u16,
    processor: u8,
    energy: EnergyCounter,
}

#[derive(Default)]
struct Reading {
    celsius: Option<f32>,
    energy: Option<u64>,
    unit: f64,
}

impl Reading {
    fn from_msr(id: Identity, msr: impl Fn(u32) -> Option<u64>) -> Self {
        let celsius = if id.thermal & (1 << 6) != 0 {
            msr(0x1a2)
                .and_then(|target| intel_temperature(msr(0x1b1)?, ((target >> 16) & 255) as u32))
        } else {
            None
        };
        Self {
            celsius,
            unit: msr(0x606).map_or(0.0, |unit| energy_unit(id, unit as u32)),
            energy: msr(0x611),
        }
    }
}

impl Reader {
    pub(super) fn open(processors: Vec<(u16, u8)>) -> Result<Self, SensorState> {
        if !(2..=256).contains(&processors.len()) {
            return Err(SensorState::Unsupported);
        }
        Ok(Self {
            module: Module::open(INTEL)?,
            packages: processors
                .into_iter()
                .map(|(group, processor)| Package {
                    group,
                    processor,
                    energy: EnergyCounter::default(),
                })
                .collect(),
        })
    }

    pub(super) fn sample(&mut self) -> CpuSensors {
        let started = Instant::now();
        aggregate(self.packages.iter_mut().map(|package| {
            let reading = if started.elapsed().as_millis() < 500 {
                package.read(&self.module).unwrap_or_default()
            } else {
                Reading::default()
            };
            package.update(reading, Instant::now())
        }))
    }
}

impl Package {
    fn read(&self, module: &Module) -> Option<Reading> {
        let _affinity = Affinity::set(self.group, self.processor)?;
        let id = Identity::current().filter(|id| id.intel && id.family == 6)?;
        Some(Reading::from_msr(id, |register| module.msr(register)))
    }

    fn update(&mut self, reading: Reading, now: Instant) -> (Option<f32>, Option<f32>) {
        let watts = self.energy.sample(reading.energy, reading.unit, now);
        (reading.celsius, watts)
    }
}

fn aggregate(mut readings: impl Iterator<Item = (Option<f32>, Option<f32>)>) -> CpuSensors {
    // Consume every sample even after a failure, keeping independent baselines.
    let (mut hottest, mut total) = readings.next().unwrap_or_default();
    for (celsius, watts) in readings {
        if let Some(value) = celsius {
            hottest = Some(hottest.map_or(value, |old| old.max(value)));
        }
        total = total.zip(watts).map(|(sum, value)| sum + value);
    }
    finish(CpuSensors {
        package_celsius: hottest,
        package_watts: total,
        ..Default::default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    const XEON: Identity = Identity {
        intel: true,
        family: 6,
        model: 0x4f,
        thermal: 1 << 6,
    };

    fn reading(distance: u64, exponent: u64, energy: u32) -> Reading {
        Reading::from_msr(XEON, |register| match register {
            0x1a2 => Some(95 << 16),
            0x1b1 => Some((1 << 31) | (distance << 16)),
            0x606 => Some(exponent << 8),
            0x611 => Some(energy.into()),
            _ => panic!("unexpected MSR"),
        })
    }

    #[test]
    fn hottest_temperature_and_complete_power_use_independent_counter_baselines() {
        let mut packages = [0, 1].map(|group| Package {
            group,
            processor: 0,
            energy: EnergyCounter::default(),
        });
        let start = Instant::now();
        let mut sample = |seconds, readings: [Reading; 2]| {
            let now = start + Duration::from_secs(seconds);
            aggregate(
                packages
                    .iter_mut()
                    .zip(readings)
                    .map(|(p, r)| p.update(r, now)),
            )
        };

        let first = sample(0, [reading(25, 3, u32::MAX - 79), reading(30, 4, 100)]);
        assert_eq!(first.package_celsius, Some(70.0));
        assert_eq!(first.package_watts, None);
        let next = sample(1, [reading(29, 3, 80), reading(21, 4, 580)]);
        assert_eq!(next.package_celsius, Some(74.0));
        assert_eq!(next.package_watts, Some(50.0));

        let missing = sample(2, [Reading::default(), reading(25, 4, 740)]);
        assert_eq!(missing.package_watts, None);
        assert_eq!(missing.package_celsius, Some(70.0));
        let restored = sample(3, [reading(30, 3, 320), reading(25, 4, 900)]);
        assert_eq!(restored.package_watts, None);
        let idle = sample(4, [reading(30, 3, 320), reading(25, 4, 900)]);
        assert_eq!(idle.package_watts, Some(0.0));
    }

    #[test]
    fn missing_package_thermal_support_does_not_disable_energy_or_invent_a_temperature() {
        let id = Identity { thermal: 1, ..XEON };
        let reading = Reading::from_msr(id, |register| match register {
            0x606 => Some(16 << 8),
            0x611 => Some(123),
            _ => panic!("unexpected MSR"),
        });
        assert_eq!(reading.celsius, None);
        assert_eq!(reading.energy, Some(123));
        assert_eq!(reading.unit, 1.0 / 65536.0);
        let missing = aggregate([(None, None), (None, Some(10.0))].into_iter());
        assert_eq!(missing.state, SensorState::NoData);
        assert_eq!(missing.package_watts, None);
    }

    #[test]
    #[ignore = "Checks this machine's package topology and thread affinity without driver access"]
    fn package_affinity_matches_the_windows_topology_without_driver_access() {
        use windows::Win32::System::SystemInformation::GROUP_AFFINITY;
        use windows::Win32::System::Threading::{GetCurrentThread, GetThreadGroupAffinity};
        let (info, processors) = argus_core::hardware::cpu_info_with_packages();
        assert!(info.sockets > 0);
        assert_eq!(processors.len(), info.sockets as usize);
        for (group, processor) in processors {
            let _affinity = Affinity::set(group, processor).unwrap();
            let mut current = GROUP_AFFINITY::default();
            unsafe { GetThreadGroupAffinity(GetCurrentThread(), &mut current) }.unwrap();
            assert_eq!((current.Group, current.Mask), (group, 1usize << processor));
            let thermal = Identity::current().map(|id| id.thermal);
            println!("group={group} processor={processor} thermal={thermal:x?}");
        }
    }
}
