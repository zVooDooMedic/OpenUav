//! Phone beacon fixes. BLE RSSI alone is a distance measurement, not a
//! position. OpenUav therefore carries two fix sources: a noisy BLE/range
//! fix for coarse recall, and a fiducial dock fix for the final 1.5 m
//! keep-out. A real build should add UWB or BLE channel sounding/AoA when the
//! drone needs a camera-free solution.

use crate::geom::Vec3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FixSource {
    BleRssi,
    DockTag,
}

#[derive(Clone, Debug)]
pub struct PhoneFix {
    pub pos: Vec3,
    pub source: FixSource,
    pub uncertainty: f32,
    pub quality: f32,
    pub rssi: Option<i16>,
}

pub struct RssiModel {
    pub tx_power_dbm: f32,
    pub path_loss_exponent: f32,
}

impl RssiModel {
    pub fn new() -> Self {
        Self {
            tx_power_dbm: -59.0,
            path_loss_exponent: 2.2,
        }
    }

    pub fn rssi_for_distance(&self, distance: f32) -> f32 {
        self.tx_power_dbm
            - 10.0 * self.path_loss_exponent * distance.max(0.1).log10()
    }

    pub fn distance_from_rssi(&self, rssi: f32) -> f32 {
        let ratio = (self.tx_power_dbm - rssi).max(0.0);
        10.0 * ratio / (10.0 * self.path_loss_exponent)
    }
}

/// BLE fix. The caller supplies the bearing from an AoA array, a phone-app
/// anchor, or another source; RSSI alone cannot produce a bearing.
pub fn ble_fix(
    drone: &Vec3,
    phone: Vec3,
    rssi: i16,
    model: &RssiModel,
    bearing: f32,
) -> PhoneFix {
    let true_distance = drone.distance(phone);
    let estimated_distance = model.distance_from_rssi(rssi as f32).max(0.2);
    let error = (estimated_distance - true_distance).abs();
    let pos = drone.add(
        Vec3::new(
            bearing.cos() * estimated_distance,
            bearing.sin() * estimated_distance,
            0.0,
        )
        .add(Vec3::new(0.0, 0.0, 0.0)),
    );
    PhoneFix {
        pos,
        source: FixSource::BleRssi,
        uncertainty: (error + 0.35).max(0.5),
        quality: 0.35,
        rssi: Some(rssi),
    }
}

pub fn dock_fix(phone: Vec3, tag_offset: Vec3) -> PhoneFix {
    PhoneFix {
        pos: phone.add(tag_offset),
        source: FixSource::DockTag,
        uncertainty: 0.12,
        quality: 0.95,
        rssi: None,
    }
}

/// Keep-out radius the planner should use for this fix. Low-quality fixes are
/// inflated so a bad ranging estimate cannot pull the drone into the phone.
pub fn keepout_for(fix: &PhoneFix, desired: f32) -> f32 {
    (desired + fix.uncertainty).max(desired)
}