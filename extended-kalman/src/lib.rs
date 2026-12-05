#![allow(non_camel_case_types)]
#![cfg_attr(not(test), no_std)]

const EKF_STATE_DIM: usize = 18;
const EKF_CONTROL_DIM: usize = 6;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
struct vec3f {
    x: f32,
    y: f32,
    z: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
struct quatf {
    w: f32,
    x: f32,
    y: f32,
    z: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ekf_settings {
    pub accel_var_f2ps4: f32,
    pub accel_bias_var_f2ps4: f32,

    pub gyro_var_rad2ps2: f32,
    pub gyro_bias_var_rad2ps2: f32,

    pub baro_var_ft2: f32,

    pub magn_covar_gauss2: [f32; 3 * 3],
    pub magn_bias_var_gauss2: f32,

    pub gnss_covar_ft2: [f32; 3 * 3],
}

#[repr(C)]
#[derive(Clone)]
struct extended_kalman_filter {
    nominal_state: ekf_nominal_state,

    settings: Ekf_settings,

    world_magn_north_gauss: vec3f,

    // Timestamp of the current state estimate
    state_time_us: u32,

    // Most recent control input, cached so that we can predict to the exact
    // timestamp needed during a given update/prediction step
    control_input: ekf_control_input,

    // Covariance for the *error* state
    state_covar: [f32; EKF_STATE_DIM * EKF_STATE_DIM],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
struct ekf_nominal_state {
    // Stored such that left multiplication by attitude goes from body frame
    // to world frame
    attitude: quatf,

    // Velocity is in the world's frame of reference
    vel_fps: vec3f,

    // Position is in the world's frame of reference
    pos_ft: vec3f,

    gyro_bias_radps: vec3f, // radians / sec
    accel_bias_fps2: vec3f,
    magn_bias_gauss: vec3f,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
struct ekf_control_input_vars {
    accel_fps2: vec3f,
    gyro_radps: vec3f,
}

#[repr(C)]
#[derive(Clone, Copy)]
union ekf_control_input {
    vars: ekf_control_input_vars,
    v: [f32; EKF_CONTROL_DIM],
}

unsafe extern "C" {
    fn ekf_init(ekf: *mut extended_kalman_filter, settings: *const Ekf_settings, local_down: vec3f, local_magn_gauss: vec3f, timestamp_us: u32);
    fn ekf_inject_imu(ekf: *mut extended_kalman_filter, accel_fps2: vec3f, gyro_radps: vec3f, timestamp_us: u32);
    fn ekf_inject_baro(ekf: *mut extended_kalman_filter, altitude_ft: f32, timestamp_us: u32);
    fn ekf_inject_magn(ekf: *mut extended_kalman_filter, magn_north_gauss: vec3f, timestamp_us: u32);
    fn ekf_inject_gnss(ekf: *mut extended_kalman_filter, pos_ft: vec3f, timestamp_us: u32);
}



use core::f32::consts::PI;

use sirin_shared::{
    packet::{EkfDebug, EkfSettingsData, ImuData, MagnetometerData, Vec3},
    state::{Pos, Quaternion, Vel, Accel, AngularVel},
};
use uunit::{MicroGs, Meters, Milliseconds, Quantity};

const FT_TO_M: f32 = 0.3048;
const M_TO_FT: f32 = 1.0 / FT_TO_M;
const G_FTPS2: f32 = 9.80665 * M_TO_FT;
const MAG_LSB_PER_GAUSS: f32 = 6842.0;

const ACCEL_OFFSET_G: [f32; 3] = [-0.001058042, -0.00002938509, 0.009213299];
const ACCEL_SCALE: [f32; 3] = [1.0074443, 1.0089374, 1.0090505];

fn calibrate_g(reading_g: f32, axis: usize) -> f32 {
    (reading_g - ACCEL_OFFSET_G[axis]) * ACCEL_SCALE[axis]
}


fn pos_to_vec3f(p: &Pos) -> vec3f {
    vec3f {
        x: p.x.value * M_TO_FT,
        y: p.y.value * M_TO_FT,
        z: p.z.value * M_TO_FT
    }
}

/// Calibrated still-board gravity reading (m/s² in) as ft/s²
fn gravity_to_vec3f(imu: &Accel) -> vec3f {
    const G_MPS2: f32 = 9.80665;
    vec3f {
        x: calibrate_g(imu.x.value / G_MPS2, 0) * G_FTPS2,
        y: calibrate_g(imu.y.value / G_MPS2, 1) * G_FTPS2,
        z: calibrate_g(imu.z.value / G_MPS2, 2) * G_FTPS2,
    }
}

/// Square root by Newton's method from a nearby starting guess (no libm in no_std).
/// Converges to f32 precision in a few steps when `guess` is within a few percent.
fn sqrt_near(x: f32, guess: f32) -> f32 {
    let mut r = guess;
    for _ in 0..6 {
        r = 0.5 * (r + x / r);
    }
    r
}

fn accel_to_vec3f(a: &Vec3<MicroGs<i32>>) -> vec3f {
    vec3f {
        x: calibrate_g(a.x.value as f32 * 1e-6, 0) * G_FTPS2,
        y: calibrate_g(a.y.value as f32 * 1e-6, 1) * G_FTPS2,
        z: calibrate_g(a.z.value as f32 * 1e-6, 2) * G_FTPS2
    }
}

fn angular_vel_to_vec3f(w: &ImuData) -> Option<vec3f> {
    let w = w.angular_vel.as_ref().ok()?;
    Some(vec3f {
        x: w.x.value as f32 * 1e-6 * (PI / 180.0),
        y: w.y.value as f32 * 1e-6 * (PI / 180.0),
        z: w.z.value as f32 * 1e-6 * (PI / 180.0)
    })
}


/* 
/// Sirin B Magnetometer calibration inside El Diablo ebay
const MAG_HARD_IRON_UT: [f32; 3] = [-74.704506, -169.0767, -71.9992];
const MAG_SOFT_IRON: [[f32; 3]; 3] = [
    [1.0387778, -0.00072778534, -0.046094228],
    [-0.00072778534, 1.1413802, 0.019123822],
    [-0.046094228, 0.019123822, 0.8457911],
];


/// Sirin A Magnetometer calibration outside ebay (Matthew's Code)
const MAG_HARD_IRON_UT: [f32; 3] = [-18.668148, 42.824524, -175.88482];
const MAG_SOFT_IRON: [[f32; 3]; 3] = [
    [0.9940695, 0.042993855, -0.019891627],
    [0.042993855, 0.9750613, 0.007590707],
    [-0.019891627, 0.007590707, 1.0341376],
];


/// Sirin D Magnetometer calibration inside Luke's L1 Ebay + Blue Raven
const MAG_HARD_IRON_UT: [f32; 3] = [-28.617245, 43.30164, -22.6641];
const MAG_SOFT_IRON: [[f32; 3]; 3] = [
    [1.002862, 0.035722543, 0.018164534],
    [0.035722543, 1.0655078, -0.03196912],
    [0.018164534, -0.03196912, 0.93828887],
];
*/

/// Sirin D Magnetometer calibration inside Luke's L1 Ebay - No Blue Raven
const MAG_HARD_IRON_UT: [f32; 3] = [-26.390026, 48.56997, -44.31742];
const MAG_SOFT_IRON: [[f32; 3]; 3] = [
    [1.0038786, 0.041618392, 0.016957337],
    [0.041618392, 1.0593454, -0.028660094],
    [0.016957337, -0.028660094, 0.94296783],
];

/// Magnetometer reading after the same hard/soft-iron calibration the filter
/// uses, in µT. For logging and checking the calibration.
pub fn calibrated_magn_ut(m: &MagnetometerData) -> Option<[f32; 3]> {
    let v = gauss_to_vec3f(m)?;
    Some([v.x * 100.0, v.y * 100.0, v.z * 100.0])
}

fn gauss_to_vec3f(m: &MagnetometerData) -> Option<vec3f> {
    let m = m.mag.as_ref().ok()?;
    let raw_ut = [m.x as f32, m.y as f32, m.z as f32].map(|c| c / MAG_LSB_PER_GAUSS * 100.0);
    let off = [0, 1, 2].map(|i| raw_ut[i] - MAG_HARD_IRON_UT[i]);
    let cal_gauss = [0, 1, 2].map(|r| {
        (MAG_SOFT_IRON[r][0] * off[0] + MAG_SOFT_IRON[r][1] * off[1] + MAG_SOFT_IRON[r][2] * off[2]) / 100.0
    });
    Some(vec3f { x: cal_gauss[0], y: cal_gauss[1], z: cal_gauss[2] })
}

fn vec3f_to_pos(v: vec3f) -> Pos {
    Pos {
        x: Quantity::new(v.x * FT_TO_M),
        y: Quantity::new(v.y * FT_TO_M),
        z: Quantity::new(v.z * FT_TO_M)
    }
}

fn vec3f_to_vel(v: vec3f) -> Vel {
    Vel {
        x: Quantity::new(v.x * FT_TO_M),
        y: Quantity::new(v.y * FT_TO_M),
        z: Quantity::new(v.z * FT_TO_M)
    }
}

fn quatf_to_quaternion(q: quatf) -> Quaternion<f32> {
    Quaternion::new(q.w, q.x, q.y, q.z)
}

pub struct Ekf {
    raw: extended_kalman_filter
}

impl Ekf {
    pub fn new(settings: &Ekf_settings, imu: &Accel, gyro_bias: &AngularVel, mag: &MagnetometerData, timestamp_us: u32) -> Option<Self> {
        let mut raw = core::mem::MaybeUninit::<extended_kalman_filter>::uninit();
        let accel = gravity_to_vec3f(imu);
        let local_down_vec3f = vec3f { x: -accel.x, y: -accel.y, z: -accel.z };
        let local_magn_gauss_vec3f = gauss_to_vec3f(mag)?;
        unsafe {
            ekf_init(raw.as_mut_ptr(), settings, local_down_vec3f, local_magn_gauss_vec3f, timestamp_us);
            let mut raw = raw.assume_init();
            raw.nominal_state.gyro_bias_radps = vec3f {
                x: gyro_bias.x_pitch.value,
                y: gyro_bias.y_roll.value,
                z: gyro_bias.z_yaw.value,
            };
            Some(Self { raw })
        }
    }
    /// Set the starting accelerometer bias from the still-board gravity measurement
    /// (same `Accel` passed to `new`, in m/s²).
    ///
    /// The calibrated reading should be exactly 1 g at rest. Its direction already
    /// sets the attitude, so only the magnitude error is observable: the bias is
    /// the part of the reading along gravity beyond 1 g, `a - 1g * â`.
    /// Returns that error in g (positive = reads high), or `None` if the reading
    /// is too far from 1 g to be a still board and nothing was changed.
    pub fn seed_accel_bias_from_gravity(&mut self, gravity: &Accel) -> Option<f32> {
        const MAX_ERR_G: f32 = 0.05;
        let a = gravity_to_vec3f(gravity);
        let norm = sqrt_near(a.x * a.x + a.y * a.y + a.z * a.z, G_FTPS2);
        let err_g = norm / G_FTPS2 - 1.0;
        if !(err_g.abs() <= MAX_ERR_G) {
            return None;
        }
        let k = 1.0 - G_FTPS2 / norm;
        self.raw.nominal_state.accel_bias_fps2 = vec3f { x: a.x * k, y: a.y * k, z: a.z * k };
        Some(err_g)
    }
    /// Current settings, bias estimates and covariance diagonal, read from the
    /// running filter, in the filter's own units.
    pub fn debug_snapshot(&self, time: Milliseconds<u32>) -> EkfDebug {
        let s = &self.raw.settings;
        let n = &self.raw.nominal_state;
        let v3 = |v: vec3f| Vec3 { x: v.x, y: v.y, z: v.z };
        EkfDebug {
            time,
            settings: EkfSettingsData {
                accel_var_f2ps4: s.accel_var_f2ps4,
                accel_bias_var_f2ps4: s.accel_bias_var_f2ps4,
                gyro_var_rad2ps2: s.gyro_var_rad2ps2,
                gyro_bias_var_rad2ps2: s.gyro_bias_var_rad2ps2,
                baro_var_ft2: s.baro_var_ft2,
                magn_covar_gauss2: s.magn_covar_gauss2,
                magn_bias_var_gauss2: s.magn_bias_var_gauss2,
                gnss_covar_ft2: s.gnss_covar_ft2,
            },
            gyro_bias_radps: v3(n.gyro_bias_radps),
            accel_bias_fps2: v3(n.accel_bias_fps2),
            magn_bias_gauss: v3(n.magn_bias_gauss),
            covar_diag: core::array::from_fn(|i| self.raw.state_covar[i * EKF_STATE_DIM + i]),
        }
    }
    pub fn inject_imu(&mut self, imu: &ImuData, timestamp_us: u32) {
        let (Ok(accel), Some(gyro_radps)) = (&imu.accel, angular_vel_to_vec3f(imu)) else {
            return;
        };
        let accel_fps2 = accel_to_vec3f(accel);
        unsafe {
            ekf_inject_imu(&mut self.raw, accel_fps2, gyro_radps, timestamp_us)
        };
    }
    pub fn inject_baro(&mut self, altitude: Meters<f64>, timestamp_us: u32) {
        let altitude_ft = altitude.value as f32 * M_TO_FT;
        unsafe {
            ekf_inject_baro(&mut self.raw, altitude_ft, timestamp_us)
        };
    }
    pub fn inject_magn(&mut self, mag: &MagnetometerData, timestamp_us: u32) {
        let Some(magn_north_gauss) = gauss_to_vec3f(mag) else {
            return;
        };
        unsafe {
            ekf_inject_magn(&mut self.raw, magn_north_gauss, timestamp_us)
        };
    }
    pub fn inject_gnss(&mut self, pos: &Pos, timestamp_us: u32) {
        let pos_ft = pos_to_vec3f(pos);
        unsafe {
            ekf_inject_gnss(&mut self.raw, pos_ft, timestamp_us)
        };
    }
    pub fn position(&self) -> Pos {
        vec3f_to_pos(self.raw.nominal_state.pos_ft)
    }
    pub fn velocity(&self) -> Vel {
        vec3f_to_vel(self.raw.nominal_state.vel_fps)
    }
    /// Reference magnetic field in the filter's world frame captured at init.
    pub fn world_magn_north_gauss(&self) -> (f32, f32, f32) {
        let m = self.raw.world_magn_north_gauss;
        (m.x, m.y, m.z)
    }
    pub fn attitude(&self) -> Quaternion<f32> {
        quatf_to_quaternion(self.raw.nominal_state.attitude)
    }
}