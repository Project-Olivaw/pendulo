//! BLE GATT peripheral (TrouBLE on esp-radio), speaking the `olivaw-pilot` app's protocol.
//!
//! - service `12345678-1234-5678-1234-56789abcdef0`
//!   - `...def1` drive: write, write without response: `"<left>,<right>"` per-mille
//!   - `...def2` telemetry: read, notify: the 19-byte frame of `pendulo-link`
//!   - `...def3` control: write, write without response: stop, clear (arm), stick scale
//! - Battery Service `0x180F`
//!
//! One phone at a time. When it disconnects the core is told at once and centres the stick.

// The TrouBLE derive macros borrow their field types; nothing to fix here.
#![allow(clippy::needless_borrows_for_generic_args)]

use core::sync::atomic::Ordering;

use embassy_futures::join::join;
use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Ticker, Timer};
use esp_radio::ble::controller::BleConnector;
use pendulo_link::{Control, TELEMETRY_LEN, parse_drive};
use pendulo_params as params;
use trouble_host::prelude::*;

use crate::shared::{RSSI_DBM, now_ms, with_core};

/// The HCI controller: esp-radio's BLE connector behind bt-hci.
pub type Controller = ExternalController<BleConnector<'static>, 1>;

const CONNECTIONS_MAX: usize = 1;
const L2CAP_CHANNELS_MAX: usize = 2;
/// Longest drive frame accepted (`"-1000,-1000\r\n"` is 13 bytes).
const DRIVE_MAX: usize = 20;
/// A static random address (the two top bits set), fixed so the phone recognises the robot.
const ADDRESS: [u8; 6] = [0x50, 0x45, 0x4E, 0x44, 0x4C, 0xC1];
/// Telemetry notifications per second.
const TELEMETRY_HZ: u64 = 5;
/// The service UUID as little-endian bytes, for the scan response.
const SERVICE_UUID_BYTES: [u8; 16] = [
    0xf0, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12,
];

#[gatt_server]
struct Server {
    robot: RobotService,
    battery: BatteryService,
}

/// The car service of `olivaw-fw`, so the same app connects.
#[gatt_service(uuid = "12345678-1234-5678-1234-56789abcdef0")]
struct RobotService {
    /// ASCII `"<left>,<right>"` per-mille.
    #[characteristic(uuid = "12345678-1234-5678-1234-56789abcdef1", write, write_without_response)]
    drive: [u8; DRIVE_MAX],
    /// Packed telemetry.
    #[characteristic(uuid = "12345678-1234-5678-1234-56789abcdef2", read, notify)]
    telemetry: [u8; TELEMETRY_LEN],
    /// Control opcode and payload.
    #[characteristic(uuid = "12345678-1234-5678-1234-56789abcdef3", write, write_without_response)]
    control: [u8; 3],
}

/// Standard Battery Service, so the phone's own UI shows the pack too.
#[gatt_service(uuid = service::BATTERY)]
struct BatteryService {
    /// Percent.
    #[characteristic(uuid = characteristic::BATTERY_LEVEL, read, notify, value = 0)]
    level: u8,
}

/// Runs the BLE host forever: advertise, accept one phone, serve it, repeat.
#[embassy_executor::task]
pub async fn run(controller: Controller) {
    let mut resources: HostResources<DefaultPacketPool, CONNECTIONS_MAX, L2CAP_CHANNELS_MAX> =
        HostResources::new();
    let stack = trouble_host::new(controller, &mut resources).set_random_address(Address::random(ADDRESS));
    let Host {
        mut peripheral,
        runner,
        ..
    } = stack.build();

    let config = GapConfig::Peripheral(PeripheralConfig {
        name: params::BLE_NAME,
        appearance: &appearance::UNKNOWN,
    });
    let server = match Server::new_with_config(config) {
        Ok(server) => server,
        Err(e) => {
            log::error!("ble: cannot build the GATT server: {e}");
            return;
        }
    };

    let serve_forever = async {
        loop {
            match advertise(&mut peripheral).await {
                Ok(conn) => match conn.with_attribute_server(&server) {
                    Ok(gatt) => serve(&server, &gatt, &stack).await,
                    Err(e) => log::error!("ble: attribute server: {e:?}"),
                },
                Err(e) => {
                    log::warn!("ble: advertise failed: {e:?}");
                    Timer::after(Duration::from_secs(1)).await;
                }
            }
        }
    };
    let _ = join(host_runner(runner), serve_forever).await;
}

async fn host_runner<C: trouble_host::Controller>(mut runner: Runner<'_, C, DefaultPacketPool>) {
    if let Err(e) = runner.run().await {
        log::error!("ble: host runner exited: {e:?}");
    }
}

async fn advertise<'a, C: trouble_host::Controller>(
    peripheral: &mut Peripheral<'a, C, DefaultPacketPool>,
) -> Result<Connection<'a, DefaultPacketPool>, BleHostError<C::Error>> {
    let mut adv_data = [0u8; 31];
    let flags = AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED);
    let name = AdStructure::CompleteLocalName(params::BLE_NAME.as_bytes());
    let len = AdStructure::encode_slice(&[flags, name], &mut adv_data)?;
    let mut scan_data = [0u8; 31];
    let scan_len = AdStructure::encode_slice(
        &[AdStructure::ServiceUuids128(&[SERVICE_UUID_BYTES])],
        &mut scan_data,
    )?;
    log::info!("ble: advertising as {}", params::BLE_NAME);
    let advertisement = Advertisement::ConnectableScannableUndirected {
        adv_data: &adv_data[..len],
        scan_data: &scan_data[..scan_len],
    };
    let advertiser = peripheral
        .advertise(&AdvertisementParameters::default(), advertisement)
        .await?;
    let conn = advertiser.accept().await?;
    log::info!("ble: connected");
    Ok(conn)
}

async fn serve<C: trouble_host::Controller>(
    server: &Server<'_>,
    conn: &GattConnection<'_, '_, DefaultPacketPool>,
    stack: &Stack<'_, C, DefaultPacketPool>,
) {
    with_core(|core| core.set_linked(true));
    match select(gatt_loop(server, conn), notify_loop(server, conn, stack)).await {
        Either::First(()) => log::info!("ble: disconnected"),
        Either::Second(()) => log::warn!("ble: notify failed, dropping the connection"),
    }
    with_core(|core| core.set_linked(false));
    RSSI_DBM.store(0, Ordering::Relaxed);
}

/// Handles writes until the phone disconnects.
async fn gatt_loop(server: &Server<'_>, conn: &GattConnection<'_, '_, DefaultPacketPool>) {
    let drive_handle = server.robot.drive.handle;
    let control_handle = server.robot.control.handle;
    loop {
        match conn.next().await {
            GattConnectionEvent::Disconnected { reason } => {
                log::info!("ble: disconnect reason {reason:?}");
                return;
            }
            GattConnectionEvent::Gatt { event } => {
                if let GattEvent::Write(w) = &event {
                    let (handle, now) = (w.handle(), now_ms());
                    if handle == drive_handle {
                        on_drive(w.data(), now);
                    } else if handle == control_handle {
                        on_control(w.data(), now);
                    }
                }
                match event.accept() {
                    Ok(reply) => reply.send().await,
                    Err(e) => log::warn!("ble: event accept: {e:?}"),
                }
            }
            _ => {}
        }
    }
}

fn on_drive(data: &[u8], now: u32) {
    match parse_drive(data) {
        Ok(stick) => with_core(|core| core.drive(stick, now)),
        Err(e) => log::warn!("ble: bad drive frame: {e:?}"),
    }
}

fn on_control(data: &[u8], now: u32) {
    match Control::decode(data) {
        Ok(control) => {
            if let Err(e) = with_core(|core| core.control(control, now)) {
                log::warn!("ble: cannot arm, {}", e.reason());
            }
        }
        Err(e) => log::warn!("ble: bad control frame: {e:?}"),
    }
}

/// Sends telemetry; returns when a notification fails.
async fn notify_loop<C: trouble_host::Controller>(
    server: &Server<'_>,
    conn: &GattConnection<'_, '_, DefaultPacketPool>,
    stack: &Stack<'_, C, DefaultPacketPool>,
) {
    let mut ticker = Ticker::every(Duration::from_hz(TELEMETRY_HZ));
    let mut n = 0u32;
    loop {
        ticker.next().await;
        n = n.wrapping_add(1);
        if n.is_multiple_of(10)
            && let Ok(rssi) = conn.raw().rssi(stack).await
        {
            RSSI_DBM.store(rssi, Ordering::Relaxed);
        }
        let t = with_core(|core| core.telemetry(now_ms(), RSSI_DBM.load(Ordering::Relaxed)));
        if server.robot.telemetry.notify(conn, &t.encode()).await.is_err() {
            return;
        }
        if n.is_multiple_of(25) && server.battery.level.notify(conn, &t.battery_pct).await.is_err() {
            return;
        }
    }
}
