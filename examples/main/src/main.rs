#![no_std]
#![no_main]
#![allow(unused_imports)]

use core::{f32::consts::PI, mem::{self, transmute_copy, MaybeUninit}, pin::Pin, sync::atomic::Ordering, u16};

use bmp3::{hal::{Bmp3RawData, ReadBmp3, RegErrReg, RegStatus}, Bmp3Readout};
use lsm6dsv_spi::{SflpOdr};
use defmt::{debug, info, println, warn, Debug2Format};
use embassy_executor::{task, Executor, Spawner};
use embassy_stm32::{bind_interrupts, dma::NoDma, gpio::{Level, Output, Speed}, peripherals::{self, DMA1_CH0, DMA1_CH1, PD8, PD9, USART3}, usart::{self, Config, Uart}};
use embassy_time::{Duration, Instant, Ticker, Timer, TICK_HZ};
use embedded_hal_1::spi::ErrorKind;
use postcard::take_from_bytes;
use rfm9::{ReadRfm9, Rfm9};
use w25qx::W25Q;
use {defmt_rtt as _, panic_probe as _};
use sirin::{Radio, Sirin, error::SirinError, flash::Flash, gps::{GPS_FIX, gps_task, gps_task_with_nav_db}, io::{EKF_DEBUG, FLASH_LOGGING_ENABLED, IN_CHANNEL, OUT_CHANNEL, broadcast, broadcast_log, flash_io_task, log_to_flash, radio_io_task, send_packet, send_packet_reliable,set_flash_logging_enabled, set_usb_broadcasting_enabled, set_usb_exporting, try_receive_packet, usb_input_task, usb_output_task}, packet::{SirinDataState, GpsFixType, InPacket, IoChannel, IoPacket, Log, LogEntry, OutPacket, PacketError, Page, SirinData, SirinState}, song::{FromSong, SongSize}, spi::SpiDev, state::{Accel, AngularVel, ErrorState, NominalState, Pos, Vel}, subsystems::measure_sirin, sync::Mutex, time::{duration_since_epoch, set_duration_since_epoch}, uunit::{Gs, Meters, MetersPerSecond2, MicroGs, WithUnits}};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::{Channel, TrySendError}, pubsub::{PubSubBehavior, Publisher, Subscriber}};
use sirin_shared::{mode::SirinMode, packet::{LOCKOUT_BARO, LOCKOUT_GPS, LOCKOUT_MAG}, physics::{approx_pressure_altitude, speed_of_sound_sq}, time::AbsoluteTimeReference};
use sirin::song::SongDiscriminant;
use sirin::packet::MatchVoltage;
use nalgebra as na;
use na::{Matrix3, Matrix6, Vector3, UnitQuaternion, Rotation3, ComplexField};
use extended_kalman::{Ekf, Ekf_settings};
mod config;

unsafe fn transmute_into_static<T>(item: &mut T) -> &'static mut T {
    core::mem::transmute(item)
}

#[cortex_m_rt::entry]
unsafe fn main() -> ! {
    let mut executor = Executor::new();
    let executor: &'static mut Executor = transmute_into_static(&mut executor);
    let mut sirin = MaybeUninit::<Sirin>::uninit();
    let sirin = transmute_into_static(&mut sirin);
    executor.run(|spawner| {
        spawner.must_spawn(setup_task(spawner, sirin))
    })
}

#[task()]
async fn setup_task(spawner: Spawner, sirin: &'static mut MaybeUninit<Sirin>) {
    debug!("Begin Sirin init");

    let sirin = Sirin::init(sirin, spawner).await;

    debug!("End Sirin init");

    match main_task(sirin).await {
        Ok(()) => {
            panic!("The main task ended! (It shouldn't do that)")
        },
        Err(e) => {
            panic!("The main task ran into an error: {:?}", e)
        }
    }
}

async fn main_task(sirin: &'static mut Sirin) -> Result<(), SirinError> {
    //println!("Time since epoch: {}", duration_since_epoch().unwrap());
    
    // Flight parameters live in config.rs
    let accel_threshold: Gs<f64> = config::ACCEL_THRESHOLD_GS_SQUARED.with_units(); 
    let altitude_threshold = config::ALTITUDE_THRESHOLD_M; 
    let main_deployment_altitude = config::MAIN_DEPLOYMENT_ALTITUDE_M; 
    let flight_duration = config::FLIGHT_DURATION_S; 
    let apogee_error = config::APOGEE_ERROR_M; 
    let timeout = config::APOGEE_TIMEOUT_S; 

    let mut apo_deployed = false;
    let mut main_deployed = false;
    

    let mut state = SirinState::default();

    //For debugging purposes
    FLASH_LOGGING_ENABLED.store(false, Ordering::Relaxed);

    //Find the true barometric reading (bug causes large negative values upon initialization)
    let mut altitude_array: [f64; 100] = [0.0; 100];
    for i in 0..100 {
        let altitude = approx_pressure_altitude(sirin.baro.read().await?.pressure.convert());
        altitude_array[i] = altitude.value;
        Timer::after_millis(25).await;
    }
    altitude_array.sort_unstable_by(|a, b | a.partial_cmp(b).unwrap());
    let initial_altitude: Meters<f64> = altitude_array[50].with_units();
    info!("Initial altitude: {}", initial_altitude.value);

    //Spawn background tasks
    sirin.spawner.spawn(radio_io_task(&sirin.config, &mut sirin.radio)).unwrap();
    sirin.spawner.spawn(usb_input_task(&mut sirin.usb.read_ep)).unwrap();
    sirin.spawner.spawn(usb_output_task(&mut sirin.usb.write_ep)).unwrap();

    let mut flash = Mutex::new(&mut sirin.flash);
    let flash_static: &'static Mutex<&'static mut Flash> = unsafe { transmute_into_static(&mut flash) };
    sirin.spawner.spawn(flash_io_task(flash_static)).unwrap();
    sirin.spawner.spawn(gps_task_with_nav_db(&mut sirin.gps_rx, &mut sirin.gps_tx, flash_static)).unwrap();

    info!("Keep Sirin still while blue light is on.");
    for i in 0..5{
        if i == 5{
            break;
        }
        sirin.led_blue.set_high();
        Timer::after_millis(100).await;
        sirin.led_blue.set_low();
        Timer::after_millis(300).await;
    }
    sirin.led_blue.set_high();

    // Checking for gravity vector and gyro bias while the board is still
    let (gravity, gyro_bias): (Accel, AngularVel) = {
        const SAMPLES: u32 = 400;
        // Skip a sample if any gyro axis exceeds this
        const STILL_GYRO_UDPS: i64 = 3_000_000;
        // Start over if any axis varies more than this
        const MAX_STD_UG: f64 = 20_000.0;
        // Start over if any gyro axis varies more than this (1 dps)
        const MAX_GYRO_STD_UDPS: f64 = 1_000_000.0;

        let mut ticker = Ticker::every(Duration::from_millis(5));
        loop {
            let mut sum = [0i64; 3];
            let mut sum_sq = [0f64; 3];
            let mut gyro_sum = [0i64; 3];
            let mut gyro_sum_sq = [0f64; 3];
            let mut n: u32 = 0;
            for _ in 0..SAMPLES {
                ticker.next().await;
                let (Ok(a), Ok(w)) = (sirin.imu.accel().await, sirin.imu.angular_vel().await) else {
                    continue;
                };
                if [w.x_pitch.value, w.y_roll.value, w.z_yaw.value]
                    .iter()
                    .any(|v| v.abs() > STILL_GYRO_UDPS)
                {
                    continue;
                }
                for (i, v) in [a.x.value, a.y.value, a.z.value].into_iter().enumerate() {
                    sum[i] += v as i64;
                    sum_sq[i] += (v as f64) * (v as f64);
                }
                for (i, v) in [w.x_pitch.value, w.y_roll.value, w.z_yaw.value].into_iter().enumerate() {
                    gyro_sum[i] += v;
                    gyro_sum_sq[i] += (v as f64) * (v as f64);
                }
                n += 1;
            }

            if n < SAMPLES / 2 {
                info!("Gravity: board moving or IMU reads failing ({}/{} samples kept), retrying", n, SAMPLES);
                continue;
            }
            let nf = n as f64;
            let mean_ug = [sum[0] as f64 / nf, sum[1] as f64 / nf, sum[2] as f64 / nf];
            let moved = (0..3).any(|i| sum_sq[i] / nf - mean_ug[i] * mean_ug[i] > MAX_STD_UG * MAX_STD_UG);
            if moved {
                info!("Gravity: board moved during measurement, retrying");
                continue;
            }
            let gyro_mean_udps = [gyro_sum[0] as f64 / nf, gyro_sum[1] as f64 / nf, gyro_sum[2] as f64 / nf];
            let gyro_std_udps = [0, 1, 2].map(|i| {
                ComplexField::sqrt((gyro_sum_sq[i] / nf - gyro_mean_udps[i] * gyro_mean_udps[i]).max(0.0))
            });
            if gyro_std_udps.iter().any(|&s| s > MAX_GYRO_STD_UDPS) {
                info!(
                    "Gyro bias: board turned during measurement (std x={} y={} z={} µdps), retrying",
                    gyro_std_udps[0], gyro_std_udps[1], gyro_std_udps[2],
                );
                continue;
            }

            let ms2 = |axis: usize| {
                ((mean_ug[axis] * 1e-6) as f32) * 9.80665
            };
            let g = Accel {
                x: ms2(0).with_units(),
                y: ms2(1).with_units(),
                z: ms2(2).with_units(),
            };
            info!(
                "Gravity ({} samples): x={} y={} z={} m/s²",
                n, g.x.value, g.y.value, g.z.value,
            );

            let rad_s = |axis: usize| ((gyro_mean_udps[axis] * 1e-6) as f32) * (PI / 180.0);
            let bias = AngularVel {
                x_pitch: rad_s(0).with_units(),
                y_roll: rad_s(1).with_units(),
                z_yaw: rad_s(2).with_units(),
            };
            info!(
                "Gyro bias ({} samples): x={} y={} z={} µdps",
                n, gyro_mean_udps[0], gyro_mean_udps[1], gyro_mean_udps[2],
            );
            break (g, bias);
        }
    };

    // Checking for an initial magnetic heading while the board is still
    let mag_reference: sirin::packet::MagnetometerData = {
        const SAMPLES: u32 = 30;
        // Start over if any axis varies more than this
        const MAX_STD_COUNTS: f64 = 150.0;

        let mut ticker = Ticker::every(Duration::from_millis(100));
        loop {
            let mut sum = [0i64; 3];
            let mut sum_sq = [0f64; 3];
            let mut n: u32 = 0;
            for _ in 0..SAMPLES {
                ticker.next().await;
                let Ok((x, y, z)) = sirin.magnetometer.magnetic().await else {
                    continue;
                };
                for (i, v) in [x, y, z].into_iter().enumerate() {
                    sum[i] += v as i64;
                    sum_sq[i] += (v as f64) * (v as f64);
                }
                n += 1;
            }

            if n < SAMPLES / 2 {
                info!("Magnetometer: reads failing ({}/{} samples kept), retrying", n, SAMPLES);
                continue;
            }
            let nf = n as f64;
            let mean = [sum[0] as f64 / nf, sum[1] as f64 / nf, sum[2] as f64 / nf];
            let moved = (0..3).any(|i| sum_sq[i] / nf - mean[i] * mean[i] > MAX_STD_COUNTS * MAX_STD_COUNTS);
            if moved {
                info!("Magnetometer: board moved during measurement, retrying");
                continue;
            }
            let m = sirin::packet::Vec3 {
                x: mean[0].round() as i16,
                y: mean[1].round() as i16,
                z: mean[2].round() as i16,
            };
            info!(
                "Magnetometer reference ({} samples): x={} y={} z={} counts",
                n, m.x, m.y, m.z,
            );
            break sirin::packet::MagnetometerData { mag: Ok(m), temp: Ok(0) };
        }
    };

    sirin.led_blue.set_low();


    info!("Start main");

    let mut ticker = Ticker::every(Duration::from_millis((1000.0 / config::LOOP_RATE_HZ) as u64));

    let mut launched_at = None;
    let mut dur: Option<Duration> = None;
    let mut max_altitude: Meters<f64> = 0.0.with_units();
    let mut desired_mode = None;
    let mut ticks_since_broadcast: u32 = 0;
    let mut usb_ticks_since_broadcast: u32 = 0;
    let mut apogee_check = ThresholdWindow::<{ config::THRESHOLD_WINDOW }>::new();
    let mut landed_check = ThresholdWindow::<{ config::THRESHOLD_WINDOW }>::new();


    // Kalman filter init
    let ekf_settings = Ekf_settings {
        accel_var_f2ps4: 0.001272,
        accel_bias_var_f2ps4: 1e-5,
        gyro_var_rad2ps2: 3.668276077e-7,
        gyro_bias_var_rad2ps2: 1e-10,       // σ ≈ 0.00105 rad/s (≈ 0.06 °/s)
        baro_var_ft2: 10.0,
        magn_covar_gauss2: [                // σ = 3.2 mG (x, y), 4.1 mG (z)
            0.025 * 0.025, 0.0, 0.0,
            0.0, 0.025 * 0.025, 0.0,
            0.0, 0.0, 0.025 * 0.025,
        ],
        magn_bias_var_gauss2: 1e-6,
        gnss_covar_ft2: [                   // unused while you don't inject GPS
            18.0, 0.0, 0.0,
            0.0, 18.0, 0.0,
            0.0, 0.0, 200.0,
        ],
    };

    let t_us = Instant::now().as_micros() as u32;
    // Baro is locked out while transonic
    let mut baro_locked_out = false;
    // Last raw magnetometer reading so each sample is injected only once
    let mut last_mag: Option<(i16, i16, i16)> = None;
    // When the board last became still
    let mut calm_since: Option<Instant> = None;

    let mut filter = Ekf::new(&ekf_settings, &gravity, &gyro_bias, &mag_reference, t_us).unwrap();
    // The accel's offset drifts ~10-20 mg between runs, so start the filter's bias
    // from this run's still-board gravity reading instead of zero
    match filter.seed_accel_bias_from_gravity(&gravity) {
        Some(err_g) => info!("Accel bias seeded: reads {} mg off 1 g at rest", err_g * 1000.0),
        None => warn!("Accel bias not seeded: gravity reading too far from 1 g"),
    }

    // Converts GPS ECEF coordinates to the local east/north/up frame
    const MAG_DECLINATION_DEG: f32 = 0.0;
    let (north_cos, north_sin) = {
        let (mx, my, _) = filter.world_magn_north_gauss();
        let h = ComplexField::sqrt(mx * mx + my * my);
        let (c, s) = (mx / h, my / h);
        let d = MAG_DECLINATION_DEG * (PI / 180.0);
        let (cd, sd) = (ComplexField::cos(d), ComplexField::sin(d));
        (c * cd - s * sd, s * cd + c * sd)
    };
    // Pad ECEF position
    let mut gps_pad: Option<([i32; 3], [[f64; 3]; 3])> = None;

    loop {
        //True only once velocity is successfully calculated
        let mut velocity_valid = true;

        //info!("Handle input packets");
        while let Ok(io_packet) = try_receive_packet() {
            info!("Received packet: {:?}", Debug2Format(&io_packet));
            match io_packet.packet {
                InPacket::DeployMain => {
                    sirin.parachute_main.set_high();
                }
                InPacket::DeployApo => {
                    sirin.parachute_apo.set_high();
                }
                InPacket::Null => {
                    continue;
                },
                InPacket::Ping => {}
                InPacket::SetTime(ref reference) => {
                    info!("SetTime packet received!");
                    if duration_since_epoch().is_some() {
                        continue;
                    }

                    // Subtract current uptime from time since boot
                    let ms_since_epoch = reference.ms_since_epoch - Instant::now().as_millis();

                    set_duration_since_epoch(Duration::from_millis(ms_since_epoch));
                    //set_flash_logging_enabled(true);
                    info!("Awaiting flash lock...");
                    let mut flash = flash.lock().await;
                    info!("Flash locked in main");
                    flash.set_absolute_time_reference(AbsoluteTimeReference { ms_since_epoch }).await?;
                    info!("Flash task complete");
                    //set_flash_logging_enabled(false);

                    // skip OK packet
                    continue;
                }
                InPacket::Reboot => {
                    Sirin::reboot();
                }
                InPacket::QueryConfig => {
                    send_packet(IoPacket::new(
                        io_packet.channel,
                        OutPacket::Config(sirin.config.clone())
                    ));
                }
                InPacket::SetConfig(ref config) => {
                    //info!("Updating the config to {:?}", Debug2Format(&config));

                    flash.lock().await.save_config(&config).await.unwrap();
                    Sirin::reboot();
                }
                InPacket::QueryMode => {
                    send_packet(io_packet.reply(OutPacket::Mode(state.mode)));
                }
                InPacket::SetMode(m) => {
                    desired_mode = Some(m);
                }
                InPacket::QueryFlights => {
                    //info!("QueryFlights packet received!");
                    let flash = flash.lock().await;

                    //info!("Querying flights...");

                    for (i, header) in flash.flight_headers.iter().enumerate() {
                        send_packet(io_packet.reply(OutPacket::FlightHeader(
                            Page::new(i as u16, header.header.clone())
                        )));
                    }
                }
                InPacket::ReadFlight(index) => {
                    let mut flash = flash.lock().await;
                    // Look up by list position, the same numbering QueryFlights reports
                    // (the deque's physical slots stop matching once old flights are removed)
                    let Some(header) = flash.flight_headers.iter().nth(index as usize).cloned() else {
                        //TODO: Fix error
                        //send_packet(io_packet.reply(OutPacket::Error(PacketError::FlightNotFound(index))));
                        warn!("Flight {} not found ({} flights stored)", index, flash.flight_headers.len());
                        // Reply anyway so the host's export ends instead of waiting forever
                        send_packet_reliable(io_packet.reply(OutPacket::Ok)).await;
                        continue;
                    };

                    info!("Reading flight {} (header slot {})", index, header.index);

                    // Drop live USB data (and any already queued) until the export is done
                    set_usb_exporting(true);

                    // Wait for USB to take each log so none are dropped
                    let mut iter = flash.read_logs(&header);
                    let mut host_reading = true;
                    while let Some(log) = iter.next().await {
                        //info!("Sent log: {}", Debug2Format(&log));
                        if !send_packet_reliable(io_packet.reply(log?)).await {
                            warn!("Host stopped reading, export of flight {} abandoned", index);
                            host_reading = false;
                            break;
                        }
                    }

                    //info!("Done writing logs.")
                    if host_reading {
                        send_packet_reliable(io_packet.reply(OutPacket::Ok)).await;
                    }
                    set_usb_exporting(false);
                    continue;
                }
                InPacket::Tail(enabled) => {
                    set_usb_broadcasting_enabled(enabled);
                    continue;
                }
                InPacket::EraseFlash(..) => {
                    let mut flash = flash.lock().await;
                    info!("Starting chip erase...");
                    flash.w25q.chip_erase().await?;
                    embassy_time::Timer::after_millis(50).await;
                    info!("Waiting until flash is ready...");
                    flash.w25q.until_ready().await?;
                    info!("Finished chip erase.");

                    send_packet(io_packet.reply(OutPacket::Ok));

                    Timer::after_millis(500).await;

                    Sirin::reboot();
                }
            }

            send_packet(io_packet.reply(OutPacket::Ok));
        }

        ticker.next().await;

        //info!("Measure Sirin data");
        sirin.data = measure_sirin(
            &mut sirin.baro,
            &mut sirin.imu,
            &mut sirin.high_g_imu,
            &mut sirin.magnetometer
        ).await;

        filter.inject_imu(&sirin.data.imu, Instant::now().as_micros() as u32);

        // GPS to be locked out during flight
        let gps_locked_out = !config::GPS_IN_FLIGHT && state.mode == SirinMode::Flight;

        if let Some(fix) = GPS_FIX.try_take() {
            let new_3d_fix = fix.fix_type == GpsFixType::Fix3d;
            state.gps_fix = fix;
            // Only inject a new 3D fix
            if new_3d_fix && !gps_locked_out {
                let f = &state.gps_fix;
                let ecef = [f.pos.x.value, f.pos.y.value, f.pos.z.value];
                let (pad, r) = *gps_pad.get_or_insert_with(|| {
                    let lat = f.lat * (core::f64::consts::PI / 180.0);
                    let lon = f.lon * (core::f64::consts::PI / 180.0);
                    let (sl, cl) = (ComplexField::sin(lat), ComplexField::cos(lat));
                    let (so, co) = (ComplexField::sin(lon), ComplexField::cos(lon));
                    (ecef, [
                        [-so, co, 0.0],             // east
                        [-sl * co, -sl * so, cl],   // north
                        [cl * co, cl * so, sl],     // up
                    ])
                });
                // Subtract the pad while still in integer cm
                let d = [0, 1, 2].map(|i| (ecef[i] - pad[i]) as f64 * 0.01);
                let [e, n, u] = r.map(|row| row[0] * d[0] + row[1] * d[1] + row[2] * d[2]);
                let (e, n) = (e as f32, n as f32);
                // East/north -> filter world x/y
                let x = e * north_sin + n * north_cos;
                let y = -e * north_cos + n * north_sin;
                filter.inject_gnss(
                    &Pos { x: x.with_units(), y: y.with_units(), z: (u as f32).with_units() },
                    Instant::now().as_micros() as u32
                );
            }
        } 

        // Only inject magnetometer readings when the board is nearly still and the reading is new
        // Max rotation speed: 25 deg/s
        const MAG_MAX_GYRO_UDPS: f32 = 25_000_000.0;

        const MAG_MAX_ACCEL_ERR_UG: f32 = 100_000.0;
        // The board must stay still this long before readings are injected
        const MAG_SETTLE_MS: u64 = 100;
        let calm = match (&sirin.data.imu.angular_vel, &sirin.data.imu.accel) {
            (Ok(w), Ok(a)) => {
                let w2 = [w.x.value, w.y.value, w.z.value].iter().map(|&v| (v as f32) * (v as f32)).sum::<f32>();
                let a2 = [a.x.value, a.y.value, a.z.value].iter().map(|&v| (v as f32) * (v as f32)).sum::<f32>();
                let a_lo = 1_000_000.0 - MAG_MAX_ACCEL_ERR_UG;
                let a_hi = 1_000_000.0 + MAG_MAX_ACCEL_ERR_UG;
                w2 < MAG_MAX_GYRO_UDPS * MAG_MAX_GYRO_UDPS && a2 > a_lo * a_lo && a2 < a_hi * a_hi
            }
            _ => false,
        };
        if !calm {
            calm_since = None;
        } else if calm_since.is_none() {
            calm_since = Some(Instant::now());
        }
        let mag_locked_out = !calm_since.is_some_and(|t| Instant::now() - t >= Duration::from_millis(MAG_SETTLE_MS));

        if let Ok(m) = &sirin.data.magnetometer.mag {
            let new_mag = last_mag != Some((m.x, m.y, m.z));
            last_mag = Some((m.x, m.y, m.z));

            if new_mag && !mag_locked_out {
                filter.inject_magn(&sirin.data.magnetometer, Instant::now().as_micros() as u32);
            }
        }

        // Baro lockout above Mach 0.8, to resume below Mach 0.75
        let v = filter.velocity();
        let v_sq = (v.x.value * v.x.value + v.y.value * v.y.value + v.z.value * v.z.value) as f64;
        let alt_msl = initial_altitude.value + filter.position().z.value as f64;
        let mach_sq = v_sq / speed_of_sound_sq(alt_msl.with_units());
        if baro_locked_out {
            if mach_sq < config::BARO_RESUME_MACH * config::BARO_RESUME_MACH {
                baro_locked_out = false;
                info!("Baro injection resumed");
            }
        } else if mach_sq > config::BARO_LOCKOUT_MACH * config::BARO_LOCKOUT_MACH {
            baro_locked_out = true;
            info!("Baro injection locked out (transonic)");
        }

        if let Ok(pressure) = sirin.data.baro.pressure {
            if !baro_locked_out {
                filter.inject_baro(approx_pressure_altitude(pressure.convert()) - initial_altitude, Instant::now().as_micros() as u32);
            }
        }

        let lockout = (if baro_locked_out { LOCKOUT_BARO } else { 0 })
            | (if gps_locked_out { LOCKOUT_GPS } else { 0 })
            | (if mag_locked_out { LOCKOUT_MAG } else { 0 });

        if config::EKF_DEBUG_ENABLED {
            EKF_DEBUG.signal(filter.debug_snapshot(sirin.data.time));
        }

        //Calculate DataState
        let datastate = SirinDataState{
            data: sirin.data.clone(),
            mode: state.mode.clone(),
            altitude: filter.position().z,
            apogee: state.apogee.clone(),
            gps_fix: state.gps_fix.clone(),
            pos: filter.position(),
            vel: filter.velocity(),
            rot_quaternion: filter.attitude(),
            voltage: sirin.match_sense.read(),
            lockout,
        };

        if datastate.altitude.value as f64 > max_altitude.value {
            max_altitude = (datastate.altitude.value as f64).with_units();
        }

        let accel_mag_squared = if let Ok(accel) = &sirin.data.imu.accel {
            let x_f64: MicroGs<f64> = (accel.x.value as f64).with_units();
            let x: Gs<f64> = x_f64.convert();
            let y_f64: MicroGs<f64> = (accel.y.value as f64).with_units();
            let y: Gs<f64> = y_f64.convert();
            let z_f64: MicroGs<f64> = (accel.z.value as f64).with_units();
            let z: Gs<f64> = z_f64.convert();
            Some(x * x + y * y + z * z)
        } else {
            None
        };

        match state.mode {
            SirinMode::Standby => {
                if datastate.altitude.value as f64 > altitude_threshold
                    || accel_mag_squared.is_some_and(|accel| accel.value > accel_threshold.value)
                    || desired_mode == Some(SirinMode::Flight)
                {
                    sirin.led_white.set_high();
                    state.mode = SirinMode::Flight;
                    info!("Entered flight mode...");
                    FLASH_LOGGING_ENABLED.store(true, Ordering::Relaxed);
                    launched_at = Some(Instant::now());
                }
            },
            SirinMode::Flight => {
                //Log a DataState packet every 100 milliseconds
                log_to_flash(OutPacket::LogEntry(
                    LogEntry::new(
                        sirin.data.time,
                        Log::DataState(datastate.clone())
                    )
                ));

                dur = launched_at.map(|t| Instant::now() - t);

                //Check apogee: altitude must be below the max by apogee_error
                //for THRESHOLD_REQUIRED of the last THRESHOLD_WINDOW measurements
                apogee_check.push(max_altitude.value > datastate.altitude.value as f64 + apogee_error);
                if state.apogee.is_none() && apogee_check.passes(config::THRESHOLD_REQUIRED) {
                    state.apogee = Some(max_altitude);

                    //Deploy apo parachute
                    if !apo_deployed && dur.is_some_and(|d| d > Duration::from_secs(timeout)) {
                        Sirin::deploy_chute_apo(&mut sirin.parachute_apo);
                        log_to_flash(OutPacket::DeployedApoAt(sirin.data.time.value));
                        apo_deployed = true;
                    }

                    state.mode = SirinMode::Descent;
                    info!("Exiting flight mode...");
                    info!("Entered descent mode...");
                }
            },
            SirinMode::Descent => {
                // Maintain active flight duration update
                dur = launched_at.map(|t| Instant::now() - t);
                sirin.led_white.set_low();
                sirin.led_blue.set_high();

                // Log DataState packet during descent
                log_to_flash(OutPacket::LogEntry(LogEntry::new(
                    sirin.data.time,
                    Log::DataState(datastate.clone()),
                )));

                //Deploy main parachute
                if state.apogee.is_some() {
                    if (datastate.altitude.value as f64) < main_deployment_altitude {
                        if !main_deployed {
                            Sirin::deploy_chute_main(&mut sirin.parachute_main);
                            log_to_flash(OutPacket::DeployedMainAt(sirin.data.time.value));
                            main_deployed = true;
                        }
                    }
                }

                //Landed once the filter's vertical speed is below threshold near the pad for
                //THRESHOLD_REQUIRED of the last THRESHOLD_WINDOW measurements. The altitude check
                //stops it passing at apogee, where vertical speed is also near zero.
                let vz = datastate.vel.z.value as f64;
                landed_check.push(
                    velocity_valid
                        && vz.is_finite()
                        && ComplexField::abs(vz) < config::LANDED_VELOCITY_THRESHOLD_M_S
                        && (datastate.altitude.value as f64) < config::LANDED_MAX_ALTITUDE_M
                );
                if landed_check.passes(config::THRESHOLD_REQUIRED) {
                    desired_mode = Some(SirinMode::Landed);
                    info!("Exiting descent mode...");
                }

                if let Some(launched_at) = launched_at {
                    dur = Some(Instant::now() - launched_at);
                    if dur.unwrap() > Duration::from_secs(config::FLIGHT_TIMEOUT_S) {
                        desired_mode = Some(SirinMode::Landed);
                        info!("Flight duration exceeded, exiting descent mode...");
                    }
                }

                if desired_mode == Some(SirinMode::Landed) {
                    sirin.led_white.set_low();
                    state.mode = SirinMode::Landed;
                    FLASH_LOGGING_ENABLED.store(false, Ordering::Relaxed);
                }
                
            },
            SirinMode::Landed => {
                sirin.led_blue.set_low();
            }
        }

        if let Some(mode) = desired_mode {
            state.mode = mode;
            desired_mode = None;
        }

        //info!("Broadcast");
        //TODO: This might be double logging to flash during flight
        //broadcast_log(sirin.data.time, Log::Data(sirin.data.clone()));
        //broadcast_log(sirin.data.time, Log::State(state.clone()));

        //Broadcast over USB at the rate set in config
        if config::USB_BROADCASTING_ALLOWED{
            usb_ticks_since_broadcast += 1;
            if usb_ticks_since_broadcast >= period_ticks(config::USB_BROADCAST_HZ) {
                usb_ticks_since_broadcast = 0;
                OUT_CHANNEL.publish_immediate(IoPacket::new(
                    IoChannel::Usb, OutPacket::LogEntry(LogEntry::new(
                        sirin.data.time,
                        Log::DataState(datastate.clone())
                    ))
                ));
            }
        }

        //Broadcast over LoRa at the rate set for the current mode
        ticks_since_broadcast += 1;
        if ticks_since_broadcast >= period_ticks(broadcast_rate_hz(state.mode)) {
            ticks_since_broadcast = 0;
            OUT_CHANNEL.publish_immediate(IoPacket::new(
                IoChannel::ToLoRa, OutPacket::LogEntry(LogEntry::new(
                    sirin.data.time,
                    Log::DataState(datastate.clone())
                ))
            ));
            if config::EKF_DEBUG_RADIO_ENABLED {
                OUT_CHANNEL.publish_immediate(IoPacket::new(
                    IoChannel::ToLoRa, OutPacket::EkfDebug(filter.debug_snapshot(sirin.data.time))
                ));
            }
        }
    }
}

//TODO: Move all the code below into a more permanent location

// Broadcast rate for each flight mode
fn broadcast_rate_hz(mode: SirinMode) -> f64 {
    match mode {
        SirinMode::Standby => config::STANDBY_BROADCAST_HZ,
        SirinMode::Flight => config::FLIGHT_BROADCAST_HZ,
        SirinMode::Descent => config::DESCENT_BROADCAST_HZ,
        SirinMode::Landed => config::LANDED_BROADCAST_HZ,
    }
}

// Loop ticks between broadcasts at "rate_hz"
fn period_ticks(rate_hz: f64) -> u32 {
    let ticks = config::LOOP_RATE_HZ / rate_hz;
    ((ticks + 0.5) as u32).max(1)
}
// Ring buffer and impl to account for outliers in apogee / landing detection 
struct ThresholdWindow<const N: usize> {
    history: [bool; N],
    next: usize,
    filled: usize,
}

impl<const N: usize> ThresholdWindow<N> {
    const fn new() -> Self {
        Self { history: [false; N], next: 0, filled: 0 }
    }

    fn push(&mut self, met: bool) {
        self.history[self.next] = met;
        self.next = (self.next + 1) % N;
        self.filled = (self.filled + 1).min(N);
    }

    fn passes(&self, required: usize) -> bool {
        self.filled == N && self.history.iter().filter(|&&met| met).count() >= required
    }
}