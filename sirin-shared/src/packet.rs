use core::ops::Div;
use crate::{config::{CallsignBuf, SirinConfig, SirinId}, mode::SirinMode, song::{magic::MagicU8, maybe_unwritten_max_bytes::MaybeUnwrittenMaxBytes, *}, state::{ErrorState, NominalState, Pos, Vel, Quaternion}, time::AbsoluteTimeReference};
use derive_more::Display;
use sirin_macros::*;
use embedded_hal::spi::ErrorKind as SpiErrorKind;

#[allow(dead_code)]
#[allow(unused_variables)]
pub const MAX_OUT_PACKET_SIZE: usize = 256;

#[macro_export]
/// Generate a null-terminated string of fixed length
macro_rules! byte_array_str {
    ($len: expr, $bytestring: expr) => {
        {
            let mut bytes = [0u8; $len];
            let str = $bytestring;
            bytes[0..(str.len())].copy_from_slice(str);
            bytes
        }
    };
}

pub use byte_array_str;
use snafu::Snafu;
use uunit::{Celsius, Centimeters, Meters, MetersPerSecond, MicroGs, Millimeters, Milliseconds, Pascals, Quantity, UnitCentimeters, UnitMicrodegrees, UnitSeconds, WithUnits};

#[derive(Debug)]
pub enum ByteArrayStrError {
    /// Str is too long for the buffer
    TooLong
}

pub trait ByteArrayStr: Sized {
    /// Returns a byte array as `&str`, truncated before the first non-ascii or null byte.
    fn as_str(&self) -> &str;
    fn null_terminate(&self) -> &[u8];
    fn from_str(str: &str) -> Result<Self, ByteArrayStrError>;
}

impl <const SIZE: usize> ByteArrayStr for [u8; SIZE] {
    fn as_str(&self) -> &str {
        for i in 0..self.len() {
            if  self[i] == 0 || !self[i].is_ascii() {
                unsafe {
                    return core::str::from_utf8_unchecked(&self[0..i])
                }
            }
        }

        unsafe {
            return core::str::from_utf8_unchecked(self)
        }
    }

    fn null_terminate(&self) -> &[u8] {
        let mut len = 0;
        while len < self.len() && self[len] != 0 {
            len += 1;
        }
    
        &self[..len]
    }

    fn from_str(str: &str) -> Result<Self, ByteArrayStrError> {
        let mut buf = [0; SIZE];

        if str.len() > SIZE {
            Err(ByteArrayStrError::TooLong)
        } else {
            buf[0..str.len()].copy_from_slice(str.as_bytes());
            Ok(buf)
        }
    }
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, ToSong, FromSong)]
#[song(discriminant(OutPacketType = u8))]
pub enum OutPacket {
    Null,
    Ok,
    Error(PacketError),
    Config(SirinConfig),
    Mode(SirinMode),
    FlightStart(u8),
    LogEntry(LogEntry),
    FlightHeader(Page<FlightHeader>),
    State(SirinState),
    DataState(SirinDataState),
    DeployedApoAt(u32),
    DeployedMainAt(u32),
    // Keep last so the other variants keep their discriminants
    EkfDebug(EkfDebug)
}

/// Copy of the EKF's tuning settings (`Ekf_settings` in extended-kalman), same
/// field order and units. Fixed after the filter starts.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, FromSong, ToSong)]
pub struct EkfSettingsData {
    pub accel_var_f2ps4: f32,
    pub accel_bias_var_f2ps4: f32,
    pub gyro_var_rad2ps2: f32,
    pub gyro_bias_var_rad2ps2: f32,
    pub baro_var_ft2: f32,
    /// 3x3 row-major
    pub magn_covar_gauss2: [f32; 9],
    pub magn_bias_var_gauss2: f32,
    /// 3x3 row-major
    pub gnss_covar_ft2: [f32; 9],
}

/// Live EKF internals for debugging, sent over USB once per main loop iteration.
/// Values are in the filter's own units (ft, rad, gauss).
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, FromSong, ToSong)]
pub struct EkfDebug {
    /// Board uptime, same clock as `SirinData::time`
    pub time: Milliseconds<u32>,
    pub settings: EkfSettingsData,
    pub gyro_bias_radps: Vec3<f32>,
    pub accel_bias_fps2: Vec3<f32>,
    pub magn_bias_gauss: Vec3<f32>,
    /// Diagonal of the error-state covariance (variances), 3 per block:
    /// attitude rad², velocity ft²/s², position ft², gyro bias (rad/s)²,
    /// accel bias (ft/s²)², mag bias gauss²
    pub covar_diag: [f32; 18],
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, FromSong, ToSong)]
pub struct SirinState {
    pub mode: SirinMode,
    pub gps_fix: GpsFix,
    pub altitude: Meters<f64>,
    pub apogee: Option<Meters<f64>>,
    pub gps_dop: GpsDop,

    pub nominal: NominalState,
    pub error: ErrorState,
    /// true if the coordinates given are earth-centered, earth fixed
    /// https://en.wikipedia.org/wiki/Earth-centered,_Earth-fixed_coordinate_system
    pub is_ecef: bool,
}

impl Default for SirinState {
    fn default() -> Self {
        Self {
            mode: SirinMode::Standby,
            gps_fix: GpsFix::default(),
            altitude: 0.0.with_units(),
            apogee: None,
            gps_dop: GpsDop::default(),

            nominal: Default::default(),
            error: Default::default(),
            is_ecef: false,
        }
    }
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, FromSong, ToSong)]
pub struct SirinDataState{
    pub data: SirinData,
    pub mode: SirinMode,
    pub altitude: Meters<f32>,
    pub apogee: Option<Meters<f64>>,
    pub gps_fix: GpsFix,
    pub pos: Pos,
    pub vel: Vel,
    pub rot_quaternion: Quaternion<f32>,
    pub voltage: MatchVoltage,
    // 3-bit value where a 1 indicates if baro, gps, and magnetometer were rejected from
    // the EKF this loop, respectively
    pub lockout: u8,
}

pub const LOCKOUT_BARO: u8 = 0b100;
pub const LOCKOUT_GPS: u8 = 0b010;
pub const LOCKOUT_MAG: u8 = 0b001;

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, FromSong, ToSong)]
pub struct TrackMe{
    pub lat: f64,
    pub lon: f64
}
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, FromSong, ToSong)]
pub struct Vec3<T: SongSize + FromSong + ToSong> {
    pub x: T,
    pub y: T,
    pub z: T
}

pub type CentimetersPerSecond<T> = Quantity<T, <UnitCentimeters as Div<UnitSeconds>>::Output>;

pub type EcefPos = Vec3<Centimeters<i32>>;
pub type EcefVel = Vec3<CentimetersPerSecond<i32>>;

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, SongSize, FromSong, ToSong)]
#[repr(u8)]
pub enum GpsFixType {
    NoFix = 0,
    FixPrediction,
    Fix2d,
    Fix3d,
    FixDifferential,
    TimeOnlyFix
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, FromSong, ToSong)]
pub struct GpsFix {
    pub itow: u32,
    pub satellites: u8,
    pub fix_type: GpsFixType,
    pub pos: EcefPos,
    pub vel: EcefVel,
    pub pos_acc: Centimeters<u32>,
    pub vel_acc: Centimeters<u32>,
    pub pos_dop: f64,
    pub lat: f64,
    pub lon: f64
}

impl Default for GpsFix {
    fn default() -> Self {
        GpsFix {
            itow: 0,
            satellites: 0,
            fix_type: GpsFixType::NoFix,
            pos: Vec3 {
                x: 0.with_units(),
                y: 0.with_units(),
                z: 0.with_units()
            },
            vel: Vec3 {
                x: 0.with_units(),
                y: 0.with_units(),
                z: 0.with_units()
            },
            pos_dop: 0f64,
            pos_acc: 0u32.with_units(),
            vel_acc: 0u32.with_units(),
            lat: 0.0,
            lon: 0.0
        }
    }
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, FromSong, ToSong)]
pub struct GpsDop {
    pub time_of_week_millis: Milliseconds<u32>,
    pub geometric_dop: f32,
    pub position_dop: f32,
    pub time_dop: f32,
    pub vertical_dop: f32,
    pub horizontal_dop: f32,
    pub northing_dop: f32,
    pub easting_dop: f32,
}

impl Default for GpsDop {
    fn default() -> Self {
        GpsDop {  
            time_of_week_millis: 0u32.with_units(),
            geometric_dop: 0f32,
            position_dop: 0f32,
            time_dop: 0f32,
            vertical_dop: 0f32,
            horizontal_dop: 0f32,
            northing_dop: 0f32,
            easting_dop: 0f32
        }
    }
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, FromSong, ToSong)]
pub struct Page<T: SongSize + ToSong + FromSong> {
    pub index: u16,
    pub data: T
}

impl <T: SongSize + ToSong + FromSong> Page<T> {
    pub fn new(index: u16, data: T) -> Self {
        Page {
            index,
            data
        }
    }
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Display, Clone, PartialEq, Eq, SongSize, ToSong, FromSong)]
#[song(discriminant(PacketErrorType = u8))]
pub enum PacketError {
    #[display("The packet type {_1:?} is not supported over {_0:?}.")]
    PacketNotSupportedOverChannel(IoChannel, InPacketType),

    #[display("Flight #{_0} could not be found.")]
    FlightNotFound(u16),
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, ToSong, FromSong)]
pub struct FlashPageDump {
    addr: u32,
    #[cfg(feature = "serde")]
    #[serde(with = "serde_big_array::BigArray")]
    data: [u8; 256]
}

//#[cfg(feature = "serde")]
//#[derive(serde::Serialize, serde::Deserialize)]
#[derive(Debug, Clone, SongSize, ToSong, FromSong)]
#[song(discriminant(InPacketType = u8))]
pub enum InPacket {
    Null,
    Ping,
    SetTime(AbsoluteTimeReference),
    Reboot,
    QueryConfig,
    SetConfig(SirinConfig),
    QueryMode,
    SetMode(SirinMode),
    QueryFlights,
    ReadFlight(u16),
    Tail(bool),
    EraseFlash(MagicU8<0xA8>),
    DeployMain,
    DeployApo,
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, ToSong, FromSong)]
pub struct LogEntry {
    pub time: Milliseconds<u32>,
    pub log: Log
}

impl LogEntry {
    pub fn new(time: Milliseconds<u32>, log: Log) -> Self {
        Self {
            time,
            log
        }
    }
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, ToSong, FromSong)]
#[song(discriminant(LogDataType = u8))]
pub enum Log {
    //State(NominalState),
    State(SirinState),
    Data(SirinData),
    DataState(SirinDataState),
    BarometricAltitude(Meters<f64>),
    TrackMe(TrackMe),
    GpsNmea(#[cfg_attr(feature = "serde", serde(with = "serde_big_array::BigArray"))] [u8; 200])
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, ToSong, FromSong)]
pub struct SirinData {
    pub time: Milliseconds<u32>,
    pub baro: BaroData,
    pub imu: ImuData,
    pub high_g_imu: HighGImuData,
    pub magnetometer: MagnetometerData,
    pub raw_altitude: Meters<f64>
}

pub trait Measurement {
    fn unmeasured() -> Self;
}

impl Measurement for SirinData {
    fn unmeasured() -> Self {
        Self {
            time: 0u32.with_units(),
            baro: BaroData::unmeasured(),
            imu: ImuData::unmeasured(),
            high_g_imu: HighGImuData::unmeasured(),
            magnetometer: MagnetometerData::unmeasured(),
            raw_altitude: 0.0.with_units()
        }
    }
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, ToSong, FromSong, Measurement)]
#[allow(dead_code)]
pub struct BaroData {
    pub pressure: Result<Pascals<f64>, SubsystemError>,
    pub temperature: Result<Celsius<f64>, SubsystemError>
}

type MicrodegreesPerSecond<T> = Quantity<T, <UnitMicrodegrees as Div<UnitSeconds>>::Output>;

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, ToSong, FromSong, Measurement)]
pub struct ImuData {
    pub accel: Result<Vec3<MicroGs<i32>>, SubsystemError>,
    pub angular_vel: Result<Vec3<MicrodegreesPerSecond<i64>>, SubsystemError>
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, ToSong, FromSong, Measurement)]
#[allow(dead_code)]
pub struct HighGImuData {
    // TODO: Put units on this!
    pub accel: Result<Vec3<i32>, SubsystemError>
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, ToSong, FromSong, Measurement)]
#[allow(dead_code)]
pub struct MagnetometerData {
    pub mag: Result<Vec3<i16>, SubsystemError>,
    pub temp: Result<i16, SubsystemError>
}

// TODO: maybe change to `derive_more` crate and remove snafu
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, Copy, Snafu, SongSize, ToSong, FromSong)]
#[repr(u8)]
pub enum SubsystemError {
    #[snafu(display("Sanity check failed"))]
    SanityCheckFailed/*{
        error_msg: &'static str,
        // lazy but w/e -- just convert all numeric types into f64
        // making a different type for each numeric/making the entire error enum
        // generic is too much of a pita.
        value: Option<f64>
    }*/,
    #[snafu(display("Error in SPI bus"))]
    SpiError,
    #[snafu(display("Not measured -- call .measure()"))]
    NotYetMeasured
}

#[allow(unused_variables)]
impl From<SpiErrorKind> for SubsystemError {
    fn from(value: SpiErrorKind) -> Self {
        SubsystemError::SpiError
    }
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, SongSize, ToSong, FromSong)]
#[repr(u8)]
pub enum IoChannel {
    Broadcast = 0,
    Usb,
    ToLoRa,
    FromLoRa,
    Flash,
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct IoPacket<P: SongSize + ToSong + FromSong> {
    pub channel: IoChannel,
    pub packet: P
}

impl <P: SongSize + ToSong + FromSong> IoPacket<P> {
    pub fn new(channel: IoChannel, packet: P) -> Self {
        Self {
            channel,
            packet
        }
    }

    /// TODO: implement full request-response with packet ids
    pub fn reply<R: SongSize + ToSong + FromSong>(&self, packet: R) -> IoPacket<R> {
        IoPacket::new(self.channel, packet)
    }
}
impl core::error::Error for SubsystemError {}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, SongSize, ToSong, FromSong)]
pub struct RadioPacket<P: SongSize + ToSong + FromSong> {
    pub id: SirinId,
    pub callsign: CallsignBuf,
    pub packet: P
}

impl <P: SongSize + ToSong + FromSong> RadioPacket<P> {
    pub fn new(config: &SirinConfig, packet: P) -> Self {
        //let callsign = config.callsign.clone();

        //hardcode my callsign
        let mut callsign: CallsignBuf = [0; _];
        callsign[0..6].copy_from_slice(b"KF8DIB");

        Self {
            id: config.id,
            callsign,
            packet
        }
    }
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, SongSize, ToSong, FromSong)]
pub struct FlightHeader {
    /// Tracking byte -- when this flight is overwritten in the cyclic flash, this byte is zeroed out.
    /// This field must be first!
    pub status: FlightHeaderStatus,

    /// Address of the start of flight logs, without offset.
    addr: [u8; 3],

    pub time_reference: MaybeUnwrittenMaxBytes<AbsoluteTimeReference>,

    /// Time of the flight in terms of ticks since boot
    pub timestamp: u64
}

impl FlightHeader {
    pub fn new(addr: u32, time_reference: Option<AbsoluteTimeReference>, timestamp: u64) -> Self {
        let arr = addr.to_le_bytes();

        Self {
            status: FlightHeaderStatus::Valid,
            addr: [arr[0], arr[1], arr[2]],
            time_reference: MaybeUnwrittenMaxBytes(time_reference),
            timestamp
        }
    }

    pub fn data_addr(&self) -> u32 {
        let arr = [self.addr[0], self.addr[1], self.addr[2], 0];
        u32::from_le_bytes(arr)
    }
}

#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Copy, Debug, SongSize, ToSong, FromSong, PartialEq, Eq)]
#[repr(u8)]
pub enum FlightHeaderStatus {
    // Initial value of NOR flash is 0xFF
    Null = 0xFF,
    Valid = 0x01,
    Overwritten = 0x00
}


#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Copy, Debug, SongSize, ToSong, FromSong, PartialEq)]
pub struct MatchVoltage{
    pub apo_v: f32,
    pub main_v: f32
}

impl MatchVoltage {
    pub fn new(apo: f32, main: f32) -> Self {
        Self {
            apo_v: apo,
            main_v: main
        }
    }
}
