// Copyright (C) 2026 David "Buzz" Bussenschutt
//
// This file is part of MissionPlannerRust, a Rust implementation derived from
// Mission Planner (Copyright (C) 2010-2024 Michael Oborne and contributors,
// https://github.com/ArduPilot/MissionPlanner); NOTICE records the changes.
//
// MissionPlannerRust is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by the
// Free Software Foundation, version 3 of the License.
//
// MissionPlannerRust is distributed in the hope that it will be useful, but
// WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY
// or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details.
//
// You should have received a copy of the GNU General Public License along with
// MissionPlannerRust. If not, see <https://www.gnu.org/licenses/>.
//
// SPDX-License-Identifier: GPL-3.0-only

//! The live link: one transport, one I/O thread, many vehicles.
//!
//! Replaces `ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs`.
//!
//! # Threading model
//!
//! One thread per link owns the transport, the frame decoder and every vehicle's working state.
//! Nothing else touches them, so the hot path needs no locks at all. The thread publishes
//! immutable snapshots on a fixed cadence; readers (the UI, a recorder, a script) take those
//! with a single atomic load.
//!
//! Outbound messages go through a queue rather than being written by the caller's thread, so a
//! slow or blocked link can never stall a UI frame.
//!
//! The C# design instead shares a mutable `MAVLinkInterface` across threads with locks around it,
//! which is why Mission Planner's UI can hitch when a link degrades.
//!
//! # Protocol state machines
//!
//! Every conversation that asks the vehicle something and waits is an explicit state machine,
//! fed each message and each pass of this thread's loop, holding Mission Planner's retry counts
//! and waits from [`ProtocolTimeouts`] (DELIVERABLES.md Deliverable 4). `tests/retries.rs` drives each one
//! against a scripted vehicle that drops, repeats, delays, skips and refuses, and asserts it
//! stops - complete or a clean failure - within its waits, having sent exactly the C#'s number of
//! retries; `tests/routing.rs` runs them among fifty vehicles on one link. C# lines are in
//! `ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs` unless named.
//!
//! * [`param_download::ParamDownload`] - `getParamListAsync`. `Streaming` → `Recovering` →
//!   `Complete`, or `Cancelled` by the caller. Recovery after 4000 ms quiet or the last index
//!   arriving short (:2086, :2111); the whole list again at most twice under three quarters
//!   (:2114); then rounds of 10 reads (:2184) every 1000 ms (:2132); never gives up by itself
//!   (:2223). Tests: `parameters_arriving_in_any_order_*`, `the_last_index_arriving_short_*`,
//!   `holes_are_read_ten_at_a_time_*`, `a_stream_under_three_quarters_*`,
//!   `a_hole_never_filled_*`, `a_parameter_outside_a_download_*`,
//!   `a_parameter_download_over_a_bad_link_*`.
//! * [`requests::Request`] - one machine for five C# loops, `Queued` → `Waiting` → `Finished`:
//!   - `SetParam`, `setParamAsync`: 3 retries, 700 ms (:1745, :1751); unknown names and
//!     unchanged values not sent (:1637-1648). Tests: `a_set_whose_echo_never_comes_*`,
//!     `a_late_echo_*`, `an_echo_of_a_different_value_*`, `an_echo_of_another_parameter_*`,
//!     `a_set_that_cannot_or_need_not_be_sent_*`.
//!   - `ReadParam`, `GetParamAsync`: 3, 700 ms (:2326, :2330). Test:
//!     `a_read_answered_only_wrongly_*`.
//!   - `Command`, `doCommandAsync`: 3, 2000 ms (:2726, :2728); arming 10 s (:2761-2765);
//!     calibration and bootloader 1 retry, 25 s (:2745-2754); `IN_PROGRESS` waits again with no
//!     retries (:2815-2820); any other result ends it (:2826-2830); reboot and the rest not
//!     waited for (:2717-2770). Tests: `a_command_never_acknowledged_*`, `in_progress_then_*`,
//!     `every_refusal_*`, `an_ack_for_another_command_*`, `acks_arriving_in_the_other_order_*`,
//!     `arming_waits_*`, `a_calibration_is_sent_twice_*`, `the_commands_not_waited_for_*`.
//!   - `SetCurrent`, `setWPCurrentAsync`: 5, 2000 ms (:2469, :2473). Test:
//!     `set_current_is_sent_six_times_*`.
//!   - `SetRallyPoint`, `setRallyPoint` and the `getRallyPoint` it reads back with: the point
//!     sent up to 3 times (:6419), each read back with 3 retries, 700 ms (:6325, :6329);
//!     `requests::RallyPointSet` says where it departs from the C#. Tests:
//!     `requests::tests::a_rally_point_*`.
//!   - `SetFencePoint` and `GetFencePoint`, `setFencePoint` and `getFencePoint`: the point sent
//!     up to 3 times (:6426), each read back with 3 retries, 700 ms (:5926, :5930);
//!     `requests::FencePointSet` says how. Tests: `requests::tests::a_fence_point_*`.
//!   - `GetWp`, `getWPAsync` for one item on its own, as a script's `MAV.getWP` reads it: 5
//!     retries, 2500 ms (:3459, :3463); a wrong item asks again at once. `requests::WpRead` says
//!     how. Tests: `requests::tests::get_wp_*`, `retries::get_wp_*`.
//!   - `SetWpTotal`, `setWPTotalAsync` on its own, before a script's `setWP`s: 3 retries, 700 ms
//!     (:3779, :3783), the vehicle's first request taken from everything else. Tests:
//!     `requests::tests::set_wp_total_*`, `retries::set_wp_total_*`.
//! * [`mission_transfer::MissionTransfer`] - mission, fence and rally alike.
//!   - Download, `AwaitingCount` → `Downloading` → `Complete` or `Failed`: `getWPCountAsync` 6,
//!     700 ms (:3297, :3301); `getWPAsync` 5, 2500 ms (:3459, :3463). Tests: `a_download_*`.
//!   - Upload, `Uploading` → `Complete` or `Failed`: `setWPTotalAsync` 3, 700 ms (:3779, :3783);
//!     `setWPAsync` 10, 450 ms (:4250, :4254); each `MAV_MISSION_RESULT` as `mav_mission.upload`
//!     treats it (ExtLibs/ArduPilot/mav_mission.cs:101-151). Tests: `an_upload_*`,
//!     `every_mission_result_*`, `a_second_error_*`, `an_item_never_followed_up_*`,
//!     `a_vehicle_stuck_on_one_item_*`, `a_refused_count_*`, `invalid_sequence_then_silence_*`.
//!
//! Where a machine departs from the C# on purpose, its module says why, and the test pinning the
//! difference cites the C# lines.

#![forbid(unsafe_code)]

pub mod camera;
pub mod camera_points;
pub mod commands;
pub mod current_settings;
pub mod fence_points;
pub mod ftp;
pub mod gimbal_manager;
pub mod inject;
pub mod inspector;
pub mod messages;
pub mod mirror;
pub mod mission_points;
pub mod mission_transfer;
pub mod packet_stats;
pub mod param_cache;
pub mod param_download;
pub mod param_fetch;
mod protocols;
pub mod requests;
mod script_support;
pub mod signing;
pub mod testing;
pub mod timeouts;
pub mod tlog;
pub mod traffic;

use mp_os::Lock as _;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use web_time::{Duration, Instant};

use mission_transfer::{Action, MissionTransfer};
use mp_mavlink::{DecodeStats, FrameDecoder, Message as _, encode_v2};
use mp_mavlink_dialects::all::{
    CameraFeedback, CompassmotStatus, DIALECT, Heartbeat, MavCmd, MavMessage,
    MissionItem as MissionItemMessage, MissionItemInt as MissionItemIntMessage, MissionRequest,
    MissionRequestInt, MissionWritePartialList,
};
use mp_mission::{MISSION_TYPE_MISSION, MissionItem, WireItem};
use mp_params::{ParamTable, ParamType, ParamValue, decode_param_id};
use mp_transport::{OpenError, ReadTime, Transport};
use mp_vehicle::{
    DateTime, FenceItem, LatLngAlt, StateHandle, StreamRates, VehicleId, VehicleRegistry,
};
use param_download::{ParamAction, ParamDownload};
use requests::{ParamKey, Request, RequestKind};
pub use timeouts::{ProtocolTimeouts, Retry};

/// MAVFTP's requests, outcomes and errors, for callers of [`Link::ftp`] that do not depend on
/// `mp-ftp` themselves.
pub use mp_ftp::{FtpError, mavftp};

/// MAVLink component id for a ground control station.
pub const MAV_COMP_ID_MISSIONPLANNER: u8 = 190;
/// `MAV_TYPE_GCS`.
const MAV_TYPE_GCS: u8 = 6;
/// `MAV_AUTOPILOT_INVALID`, which is what a GCS reports.
const MAV_AUTOPILOT_INVALID: u8 = 8;

/// `ADSB_FLAGS_VALID_HEADING`. Zero is a legitimate heading, so absence needs its own signal.
const ADSB_VALID_HEADING: u16 = 0x0004;
/// `ADSB_FLAGS_VALID_VELOCITY`.
const ADSB_VALID_VELOCITY: u16 = 0x0008;

/// `MAV_AUTOPILOT_ARDUPILOTMEGA`. ArduPilot encodes parameters differently from the
/// specification, so which autopilot is on the other end is not a cosmetic detail.
const MAV_AUTOPILOT_ARDUPILOTMEGA: u8 = 3;

/// How many finished requests the link keeps for their callers to read.
///
/// A caller reads a request's outcome some time after it ends - a frame later, or a second
/// later on a slow screen - so a finished request cannot be dropped at once. Nor can every one be
/// kept, or a script setting parameters in a loop grows the link without bound.
const FINISHED_REQUESTS_KEPT: usize = 256;

/// How many `COMPASSMOT_STATUS` messages the link holds for the page that reads them: ArduPilot
/// sends one per loop of `compassmot`, 50 a second, so this is some seconds' worth - more than
/// a frame of the screen that takes them ever leaves.
const COMPASSMOT_HELD: usize = 512;

/// Minimum time the I/O loop spends per iteration when there is nothing to read.
const IDLE_POLL: Duration = Duration::from_millis(1);

/// The parameters the low-airspeed warning reads, `AIRSPEED_MIN` first.
/// `// C#: ExtLibs/ArduPilot/CurrentState.cs:3866-3874`
const AIRSPEED_MIN_PARAMS: [&str; 2] = ["AIRSPEED_MIN", "ARSPD_FBW_MIN"];

/// The default snapshot cadence, [`LinkConfig::publish_interval`]: shorter than a frame of
/// any display up to 200 Hz.
pub const DEFAULT_PUBLISH_INTERVAL: Duration = Duration::from_millis(5);

/// How a link gets a transport back once the one it had closed under it: `mp_transport::open`
/// of the same URL, or a test's factory. `None` for a link over an in-memory double or a replay,
/// which end as they always did.
///
/// The owner's ruling (PLAN.md section 12 D23, 2026-10-03): a link that was connected stays
/// connected - a vehicle or SITL rebooting, a TCP peer resetting, a serial device vanishing - and
/// is opened again, aggressively, with nothing asked. Mission Planner's own main link does not do
/// this: `MainV2`'s serial reader idles on a closed `BaseStream` and the connect button shows
/// the loss (`MainV2.cs:2463-2497`); only its mirror, NMEA, CoT and moving-base `TcpSerial`
/// streams reconnect (`CommsTCPSerial.cs:86-87, 330-355`, `autoReconnect`, five seconds
/// between tries, the settings' host and port asked for again with `reconnectnoprompt`).
pub type Reopen = Box<dyn FnMut() -> Result<Box<dyn Transport>, mp_transport::OpenError> + Send>;

/// How long the link waits between two tries to open its transport again. The C#'s
/// `doAutoReconnect` waits five seconds; the owner asked for aggression.
pub const RECONNECT_INTERVAL: Duration = Duration::from_secs(1);

/// How often, while waiting between tries, the thread looks for a close.
const RECONNECT_POLL: Duration = Duration::from_millis(50);

/// How long [`Link::close`] waits for the link thread before detaching it: longer than a normal
/// read pass (`DEFAULT_READ_TIMEOUT`, 100 ms) so recordings flush and healthy ports close
/// cleanly, while keeping callers safe from a kernel-stalled serial `close(fd)` or TCP connect.
pub const CLOSE_WAIT: Duration = Duration::from_millis(500);

/// How the link should behave.
#[derive(Debug, Clone)]
pub struct LinkConfig {
    /// Our own system id, as seen by the vehicle: 32-bit, as the C#'s `gcssysid` (e6454ccdd).
    /// `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:230`
    pub sysid: u32,
    /// Our own component id.
    pub compid: u8,
    /// How often to publish state snapshots: 5 ms, so a display up to 200 Hz finds a fresh
    /// snapshot every frame. It was 20 ms until 2026-09-26, longer than a 60 Hz frame (16.7 ms),
    /// which showed about one frame in six the snapshot the frame before had shown
    /// (`tests/gui/storm.gui`: 570 frames, 469 distinct snapshots). Publishing is one copy of
    /// each vehicle's state into an `ArcSwap`, so 200 a second cost nothing that shows.
    pub publish_interval: Duration,
    /// How often to announce ourselves. Vehicles use this to detect GCS loss (failsafe).
    pub heartbeat_interval: Duration,
    /// Whether to send heartbeats at all. A passive observer or log replay should not.
    pub send_heartbeat: bool,
    /// Where to record every received frame, in Mission Planner's `.tlog` format.
    pub record_path: Option<std::path::PathBuf>,
    /// Whether to ask each vehicle for its telemetry streams: zero never asks, and anything else
    /// asks at the vehicle's own rates, [`mp_vehicle::VehicleState::rates`], as
    /// `UpdateCurrentSettings` does - see [`current_settings`]. The number is not a rate: the
    /// rates are the vehicle state's, which start from [`StreamRates::backups`] and which
    /// [`Link::set_stream_rates`] changes, as the Planner page's combos change `cs.rateX`.
    ///
    /// ArduPilot streams almost nothing until a GCS asks: a fresh SITL sends only heartbeats.
    /// **Not the C#'s:** Mission Planner always asks. Zero is for a tool or a test that must
    /// leave a vehicle's streams alone.
    pub stream_rate_hz: u16,
    /// How long each protocol step waits and how often it retries: Mission Planner's numbers by
    /// default, which is the only thing to fly with. Tests shorten the waits and keep the counts.
    pub timeouts: ProtocolTimeouts,
    /// Whether to stamp each vehicle's state with when its newest frame arrived
    /// ([`mp_vehicle::VehicleState::packet_in`]), so a screen can measure packet-to-pixel
    /// latency (DELIVERABLES.md Deliverable 9). Measurement scaffolding: off by default and in every
    /// product path, where it costs one untaken branch a frame; `planner`'s `MP_STORM` turns it
    /// on. **Not the C#'s.**
    pub stamp_arrivals: bool,
    /// `Settings.GetDataDirectory()`, under which each vehicle's parameters are kept as
    /// `paramcache/<aptype>/<uid2>/<sysid>/<compid>/param.json`, written two seconds after they
    /// change (see [`param_cache`]). `None` keeps no cache, which is the default, so that a tool
    /// or a test writes nothing into the user's folders; for the planner's links it is
    /// `mp_settings::data_directory()`, since `MAVState` always writes.
    /// `// C#: ExtLibs/ArduPilot/Mavlink/MAVState.cs:27-46, 63-95`
    pub data_directory: Option<std::path::PathBuf>,
    /// `MainV2.UseCachedParams`: whether [`Link::read_cached_params`] reads a vehicle's
    /// `param.json`, less than an hour old, in place of fetching its parameters. False, as the
    /// C#'s is, and nothing in the C# sets it.
    /// `// C#: MainV2.cs:450, 1659-1667`
    pub use_cached_params: bool,
}

impl Default for LinkConfig {
    fn default() -> Self {
        Self {
            sysid: 255,
            compid: MAV_COMP_ID_MISSIONPLANNER,
            publish_interval: DEFAULT_PUBLISH_INTERVAL,
            heartbeat_interval: Duration::from_secs(1),
            send_heartbeat: true,
            record_path: None,
            stream_rate_hz: 4,
            timeouts: ProtocolTimeouts::default(),
            stamp_arrivals: false,
            data_directory: None,
            use_cached_params: false,
        }
    }
}

/// A request handed to the link: see [`Link::set_param`], [`Link::command`] and their kin.
///
/// Numbered in the order they were made, which is also the order an answer is offered to them:
/// one `COMMAND_ACK` answers the oldest command waiting for it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct RequestId(u64);

/// Errors from running a link.
#[derive(Debug, thiserror::Error)]
pub enum LinkError {
    /// The transport could not be opened.
    #[error(transparent)]
    Open(#[from] OpenError),
    /// The link thread could not be started.
    #[error("could not start link thread: {0}")]
    Thread(String),
    /// A recording could not be created or written.
    #[error("{context}: {source}")]
    Record {
        /// What was being attempted.
        context: String,
        /// The underlying error.
        #[source]
        source: std::io::Error,
    },
}

/// Counters describing the link as a whole.
#[derive(Debug, Clone, Copy, Default)]
pub struct LinkStats {
    /// Bytes read from the transport.
    pub bytes_read: u64,
    /// Bytes written to the transport.
    pub bytes_written: u64,
    /// Frames sent.
    pub frames_sent: u64,
    /// `WhenPacketReceived`'s count: packets that passed their checksum, their signature and the
    /// target check, the Link Stats window's packets (see [`packet_stats`]).
    /// `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:5169`
    pub packets_received: u64,
    /// `WhenPacketLost`'s sum: the sequence numbers those packets skipped, vehicle by vehicle.
    /// `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:5133-5154`
    pub packets_lost: u64,
    /// The longest interval between two of those packets since [`LinkStats::interval_since`].
    /// `// C#: Controls/ConnectionStats.cs:123-132`
    pub max_packet_interval: Duration,
    /// When the longest interval started being counted: the link's start, or the last
    /// [`LinkSender::restart_stats`].
    pub interval_since: Option<Instant>,
    /// Snapshot publishes performed.
    pub publishes: u64,
    /// Decoder counters.
    pub decode: DecodeStats,
}

/// Shared between the link thread and its owners.
#[derive(Debug, Default)]
struct Shared {
    /// How the transport describes itself *now*. A UDP link learns its peer from the first
    /// datagram, so a description captured at connect time says "no peer yet" for the rest of the
    /// session - which is exactly wrong on the one screen a pilot looks at.
    description: Mutex<String>,
    handles: Mutex<BTreeMap<VehicleId, StateHandle>>,
    /// Parameters received per vehicle.
    params: Mutex<BTreeMap<VehicleId, ParamTable>>,
    /// Parameter downloads the caller has started, finished ones included so their outcome can
    /// be read. Gaps are only chased inside one of these: a single `PARAM_VALUE` - the echo of a
    /// parameter set - carries the vehicle's full count, and treating that as a download with a
    /// thousand holes would flood the link with requests nobody made.
    param_downloads: Mutex<BTreeMap<VehicleId, ParamDownload>>,
    /// Parameter fetches - MAVFTP first, the stream after - the caller has started, finished ones
    /// included so their outcome can be read (`param_fetch`).
    param_fetches: Mutex<BTreeMap<VehicleId, param_fetch::ParamFetch>>,
    /// Each vehicle's `param.json` - what its parameters hold beyond the table, and its write -
    /// when the link keeps one (see [`param_cache`]). Locked after `params` wherever both are.
    param_cache: Mutex<param_cache::ParamCaches>,
    /// Requests the link thread has picked up, finished ones included.
    requests: Mutex<BTreeMap<RequestId, Request>>,
    /// Requests the link thread has yet to pick up.
    request_queue: Mutex<Vec<(RequestId, Request)>>,
    /// The number the next request gets.
    next_request: AtomicU64,
    /// Transfers the caller has started, and their current state.
    ///
    /// Keyed by vehicle *and* list type: a mission download and a fence download are separate
    /// conversations that use the same messages, and a single key per vehicle would let one
    /// answer the other's questions.
    missions: Mutex<BTreeMap<(VehicleId, u8), MissionTransfer>>,
    /// Transfers the link thread has yet to pick up.
    mission_requests: Mutex<Vec<MissionTransfer>>,
    /// What the vehicle has said, and how it answered our commands.
    messages: Mutex<messages::MessageLog>,
    /// The state of an accelerometer calibration, if one is running.
    accel_calibration: Mutex<mp_calibration::AccelCalibration>,
    /// Every compass calibration message since the last clear, as the Compass page reads them.
    compass_calibration: Mutex<mp_calibration::MagCalLog>,
    /// Every `COMPASSMOT_STATUS` since the last take, oldest first, with who sent it: what the
    /// C#'s `SubscribeToPacketType(COMPASSMOT_STATUS, ...)` hands the Compass/Motor Calib page
    /// (C#: GCSViews/ConfigurationView/ConfigCompassMot.cs:29, 87-119). Bounded at
    /// [`COMPASSMOT_HELD`], the oldest dropped, so a vehicle calibrating while no page reads them
    /// cannot grow it without end.
    compassmot: Mutex<std::collections::VecDeque<(VehicleId, CompassmotStatus)>>,
    /// Other aircraft, from ADS-B.
    traffic: Mutex<traffic::TrafficReport>,
    /// Dataflash logs the vehicle has listed.
    log_listings: Mutex<BTreeMap<u16, mp_ftp::logs::LogListing>>,
    /// A log download in progress.
    log_download: Mutex<Option<mp_ftp::logs::LogDownload>>,
    /// Each vehicle's MAVFTP client, made on its first request and kept (see [`ftp`]).
    ftp: Mutex<BTreeMap<VehicleId, mp_ftp::mavftp::MavFtp>>,
    /// `MAVState.fencepoints` for every vehicle (see [`fence_points`]).
    fence_points: Mutex<fence_points::FencePoints>,
    /// `MAVState.camerapoints` for every vehicle (see [`camera_points`]).
    camera_points: Mutex<camera_points::CameraPoints>,
    /// `MAVState.wps` and `MAVState.rallypoints` for every vehicle (see [`mission_points`]).
    mission_points: Mutex<mission_points::MissionPoints>,
    /// What the screens write into a vehicle's state, for the link thread to apply.
    state_writes: Mutex<Vec<(VehicleId, StateWrite)>>,
    /// The link thread's counters, published each pass: shared with every [`LinkSender`], which
    /// the Link Stats window reads them through.
    stats: Arc<Mutex<LinkStats>>,
    /// When the Link Stats window asked for the longest interval between packets to be counted
    /// again from, for the link thread's next pass ([`LinkSender::restart_stats`]).
    stats_restart: Arc<Mutex<Option<Instant>>>,
    running: AtomicBool,
    /// Whether the link thread is between transports: the one it had closed under it, the next
    /// not yet open (`reopen_transport`).
    reconnecting: AtomicBool,
    /// How many fresh transports have taken over since the link opened.
    reconnects: AtomicU32,
    /// How many opens have been tried since the transport closed; 0 once one has succeeded.
    reconnect_attempts: AtomicU32,
    /// Why the last try failed, while reconnecting.
    reconnect_error: Mutex<Option<String>>,
    frames_received: AtomicU64,
    /// `inject_seq_no`, the GPS injection's sequence number, one per link: shared with every
    /// [`LinkSender`], which is what injects.
    /// `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:3881`
    inject_seq: Arc<AtomicU32>,
    /// `cs.Base` set from outside the link - the RTK page's base station - waiting for the link
    /// thread to write it into the vehicle's state.
    /// `// C#: GCSViews/ConfigurationView/ConfigSerialInjectGPS.cs:910, 1077, 1098`
    bases: Arc<Mutex<Vec<(VehicleId, LatLngAlt)>>>,
    /// `MAVState.Camera` per component (see [`camera`] and `protocols`).
    cameras: Mutex<BTreeMap<VehicleId, camera::Camera>>,
    /// `MAVState.GimbalManager` per component (see [`gimbal_manager`] and `protocols`).
    gimbal_managers: Mutex<BTreeMap<VehicleId, gimbal_manager::GimbalManager>>,
    /// `CameraProtocol.VideoStreams`: every `VIDEO_STREAM_INFORMATION` a started camera reported,
    /// by its system, component and stream id.
    video_streams: Mutex<BTreeMap<(u32, u8, u8), mp_mavlink_dialects::all::VideoStreamInformation>>,
    /// `OnPacketReceived` and `OnPacketSent`'s subscribers (see [`inspector`]).
    packets: inspector::Subscribers,
    /// Each vehicle's MAVLink 2 signing, the `setupSigning`s waiting, and `Mavlink2Signed` (see
    /// [`signing`]): shared with every [`LinkSender`], which asks for a `setupSigning`.
    signing: Arc<Mutex<signing::Signing>>,
}

/// A field the C#'s screens write into `MainV2.comPort.MAV.cs` from outside it.
#[derive(Debug, Clone, Copy, PartialEq)]
enum StateWrite {
    /// `cs.rateattitude` to `cs.raterc`.
    StreamRates(StreamRates),
    /// `cs.altoffsethome`.
    AltOffsetHome(f32),
}

/// A way to send on a link without holding the link.
///
/// See [`Link::sender`]. Sends are queued for the link thread, which numbers and writes them;
/// a `false` from [`LinkSender::send`] means the link is gone, not that the frame was slow.
#[derive(Debug, Clone)]
pub struct LinkSender {
    outbound: std::sync::mpsc::Sender<Vec<u8>>,
    sysid: u32,
    compid: u8,
    /// The link's `inject_seq_no`.
    inject_seq: Arc<AtomicU32>,
    /// The link's queue of `cs.Base` writes.
    bases: Arc<Mutex<Vec<(VehicleId, LatLngAlt)>>>,
    /// The link's signing.
    signing: Arc<Mutex<signing::Signing>>,
    /// The link's counters, as its thread last published them.
    stats: Arc<Mutex<LinkStats>>,
    /// The link's restart of the longest interval between packets, asked.
    stats_restart: Arc<Mutex<Option<Instant>>>,
}

impl LinkSender {
    /// Queues a message for transmission. Never blocks; false once the link has stopped.
    pub fn send(&self, message: &MavMessage) -> bool {
        queue_frame(&self.outbound, self.sysid, self.compid, message)
    }

    /// `InjectGpsData(sysid, compid, data, length, rtcm_message)`: `data` cut into
    /// `GPS_RTCM_DATA` fragments, or `GPS_INJECT_DATA` pieces for `target`, as
    /// [`inject::gps_inject_messages`] cuts them, and queued. How many were queued; none once the
    /// link has stopped, as `generatePacket` sends nothing on a closed port.
    /// `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:3887-3962`
    pub fn inject_gps_data(&self, target: VehicleId, data: &[u8], rtcm_message: bool) -> usize {
        let mut messages = Vec::new();
        // One number per message even with two senders at once: the messages are made from the
        // number the counter is moved on from.
        let _ = self
            .inject_seq
            .fetch_update(Ordering::AcqRel, Ordering::Acquire, |current| {
                let mut seq = current;
                messages = inject::gps_inject_messages(target, data, rtcm_message, &mut seq);
                Some(seq)
            });
        messages.iter().filter(|message| self.send(message)).count()
    }

    /// `MAV.cs.Base = position`: the vehicle's moving base, written into its state by the link
    /// thread before the next snapshot. The setter keeps the old point when latitude, longitude
    /// and altitude are all the same, which writing the same values again amounts to.
    /// `// C#: ExtLibs/ArduPilot/CurrentState.cs:1591-1604`
    pub fn set_base(&self, target: VehicleId, position: LatLngAlt) {
        if let Ok(mut bases) = self.bases.os_lock() {
            bases.push((target, position));
        }
    }

    /// `setupSigning(sysid, compid, userseed, key)`: `SETUP_SIGNING` sent to `target` twice -
    /// `key` resized to 32 bytes, or the SHA-256 of `userseed`, with the time; zeros and 0 for an
    /// empty seed and no key - then signing to it on, or off with its key forgotten. Queued for
    /// the link thread, which does both in that order. What `signing` will be, as the C#'s call
    /// returns it.
    /// `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:1526-1581`
    pub fn setup_signing(&self, target: VehicleId, userseed: &str, key: Option<&[u8]>) -> bool {
        let setup = signing::Setup::new(target, userseed, key);
        if let Ok(mut signing) = self.signing.os_lock() {
            signing.queue(setup);
        }
        !setup.clear
    }

    /// `MAVlist[sysid, compid]`'s signing: whether frames to it are signed, and the key its
    /// packets last passed with (`MAV.signingKey`). `None` for a vehicle never heard or signed to.
    /// `// C#: ExtLibs/ArduPilot/Mavlink/MAVState.cs:151-162`
    #[must_use]
    pub fn signing(&self, id: VehicleId) -> Option<signing::MavSigning> {
        self.signing.os_lock().ok()?.vehicle(id)
    }

    /// `Mavlink2Signed`: signed packets read since the start of the current second.
    /// `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:420`
    #[must_use]
    pub fn signed_packets(&self) -> u32 {
        self.signing
            .os_lock()
            .map_or(0, |signing| signing.signed_packets())
    }

    /// The link's counters as its thread last published them: what the Link Stats window counts
    /// from - bytes, packets, losses and the longest interval (see [`packet_stats`]).
    #[must_use]
    pub fn stats(&self) -> LinkStats {
        self.stats.os_lock().map(|held| *held).unwrap_or_default()
    }

    /// `ConnectionStats_Load`'s `TimeInterval()` subscribed at `at`, as the window's `Load` and its
    /// Reset subscribe it: the longest interval between received packets counted again from `at`,
    /// which the link thread takes on its next pass and then publishes with
    /// [`LinkStats::interval_since`] `at`.
    /// `// C#: Controls/ConnectionStats.cs:35-37, 123-132, 186-190`
    pub fn restart_stats(&self, at: Instant) {
        if let Ok(mut held) = self.stats_restart.os_lock() {
            *held = Some(at);
        }
    }

    /// `MAVlist[sysid, compid].mavlinkv2`: whether frames to the vehicle are MAVLink 2; `None` for
    /// one never heard. `// C#: ExtLibs/ArduPilot/Mavlink/MAVState.cs:172`
    #[must_use]
    pub fn mavlink2(&self, id: VehicleId) -> Option<bool> {
        self.signing.os_lock().ok()?.mavlinkv2(id)
    }

    /// The Link Stats window's "Mavlink 2", `MAV.mavlinkv2 = chk_mavlink2.Checked`: frames to the
    /// vehicle MAVLink 1 while off, until a MAVLink 2 packet from it turns it on again.
    /// `// C#: Controls/ConnectionStats.cs:176-179; ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:1303, 5025-5027`
    pub fn set_mavlink2(&self, id: VehicleId, on: bool) {
        if let Ok(mut held) = self.signing.os_lock() {
            held.set_mavlinkv2(id, on);
        }
    }

    /// The Link Stats window's "Signing", `MAV.signing = chk_signing.Checked`: frames to the
    /// vehicle signed while on - with its key, or zeros while it has none - and not while off.
    /// `// C#: Controls/ConnectionStats.cs:181-184; ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:1353, 1381-1436`
    pub fn set_signing(&self, id: VehicleId, on: bool) {
        if let Ok(mut held) = self.signing.os_lock() {
            held.set_signing(id, on);
        }
    }

    /// Whether `other` sends on the same link as this one: false for a handle to a link opened
    /// since.
    #[must_use]
    pub fn same_link(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.signing, &other.signing)
    }
}

/// Encodes a message as a v2 frame from `sysid`/`compid` and queues it for the link thread.
///
/// Sequence numbering is the link thread's job, so it is applied there; zero here. Shared by
/// [`Link::send`] and [`LinkSender::send`] so the two cannot drift - a sender that framed
/// differently from the link would be a bug found on the wire, by a vehicle.
fn queue_frame(
    outbound: &std::sync::mpsc::Sender<Vec<u8>>,
    sysid: u32,
    compid: u8,
    message: &MavMessage,
) -> bool {
    let mut payload = [0u8; 255];
    let len = message.encode(&mut payload);
    let mut frame = [0u8; mp_mavlink::MAX_FRAME_LEN];
    let Some(payload) = payload.get(..len) else {
        return false;
    };
    let Ok(n) = encode_v2(
        &mut frame,
        0,
        sysid,
        compid,
        message.id(),
        payload,
        message.crc_extra(),
        0,
    ) else {
        return false;
    };
    frame
        .get(..n)
        .is_some_and(|bytes| outbound.send(bytes.to_vec()).is_ok())
}

/// A running link.
#[derive(Debug)]
pub struct Link {
    /// Bytes received at the previous nudge, so a stall can be told from a transfer in flight.
    last_log_progress: AtomicU32,
    shared: Arc<Shared>,
    outbound: std::sync::mpsc::Sender<Vec<u8>>,
    thread: Option<wasm_thread::JoinHandle<()>>,
    description: String,
    config: LinkConfig,
}

impl Link {
    /// Opens a link from a URL such as `udp:14550`, `tcp:127.0.0.1:5760` or `file:flight.tlog`.
    pub fn connect(url: &str, config: LinkConfig) -> Result<Self, LinkError> {
        let transport = mp_transport::open(url)?;
        // A replay ends with its file, and a listening link waits for its peer by its nature -
        // opening either again would not be a reconnection. Everything else is opened again by
        // its URL whenever it closes under the link (`reopen_transport`).
        let reopen: Option<Reopen> = match url.parse::<mp_transport::LinkUrl>() {
            Ok(mp_transport::LinkUrl::File { .. } | mp_transport::LinkUrl::TcpListen { .. }) => {
                None
            }
            _ => {
                let url = url.to_owned();
                Some(Box::new(move || mp_transport::open(&url)))
            }
        };
        Ok(Self::from_transport_reopening(transport, config, reopen))
    }

    /// Runs a link over an already-open transport. Used by tests with in-memory doubles; such a
    /// link ends when its transport closes.
    #[must_use]
    pub fn from_transport(transport: Box<dyn Transport>, config: LinkConfig) -> Self {
        Self::from_transport_reopening(transport, config, None)
    }

    /// Runs a link over an already-open transport, with `reopen` to get another when that one
    /// closes under it (none: the link ends then).
    #[must_use]
    pub fn from_transport_reopening(
        transport: Box<dyn Transport>,
        config: LinkConfig,
        reopen: Option<Reopen>,
    ) -> Self {
        let shared = Arc::new(Shared::default());
        shared.running.store(true, Ordering::Release);
        let description = transport.description().to_owned();
        shared
            .description
            .os_lock()
            .map(|mut d| *d = description.clone())
            .unwrap_or(());
        if let Ok(mut caches) = shared.param_cache.os_lock() {
            caches.directory.clone_from(&config.data_directory);
        }
        let (tx, rx) = std::sync::mpsc::channel::<Vec<u8>>();

        let thread_shared = Arc::clone(&shared);
        let thread_config = config.clone();
        let thread = wasm_thread::Builder::new()
            .name("mp-link".to_owned())
            .spawn(move || run_link(transport, thread_config, &thread_shared, &rx, reopen))
            .ok();

        Self {
            last_log_progress: AtomicU32::new(0),
            shared,
            outbound: tx,
            thread,
            description,
            config,
        }
    }

    /// Every vehicle heard from so far.
    #[must_use]
    pub fn vehicles(&self) -> Vec<VehicleId> {
        self.shared
            .handles
            .os_lock()
            .map(|h| h.keys().copied().collect())
            .unwrap_or_default()
    }

    /// A snapshot reader for one vehicle.
    #[must_use]
    pub fn vehicle(&self, id: VehicleId) -> Option<StateHandle> {
        self.shared.handles.os_lock().ok()?.get(&id).cloned()
    }

    /// The first vehicle that looks like an autopilot, which is what a single-vehicle UI shows.
    #[must_use]
    pub fn primary_vehicle(&self) -> Option<(VehicleId, StateHandle)> {
        let handles = self.shared.handles.os_lock().ok()?;
        // Component 1 is the autopilot; prefer it over gimbals, companions and other GCSs.
        handles
            .iter()
            .find(|(id, _)| id.compid == 1)
            .or_else(|| handles.iter().next())
            .map(|(id, handle)| (*id, handle.clone()))
    }

    /// Starts a parameter download and returns immediately.
    ///
    /// Progress is observable through [`Link::params`] and [`Link::param_download`]; the link
    /// thread re-requests any gaps, as `getParamListAsync` does, so the caller does not need to
    /// implement retry logic. A download already running for this vehicle starts again from
    /// nothing, as a second call to the C# does.
    pub fn download_params(&self, target: VehicleId) -> bool {
        let download = ParamDownload::new(target, self.config.timeouts, Instant::now());
        let first = download.begin();
        if let Ok(mut downloads) = self.shared.param_downloads.os_lock() {
            downloads.insert(target, download);
        }
        match first {
            ParamAction::RequestList => self.send(&commands::request_param_list(target)),
            ParamAction::Nothing | ParamAction::RequestIndices(_) => true,
        }
    }

    /// The state of a vehicle's parameter download, if one has been started.
    #[must_use]
    pub fn param_download(&self, target: VehicleId) -> Option<ParamDownload> {
        self.shared
            .param_downloads
            .os_lock()
            .ok()?
            .get(&target)
            .cloned()
    }

    /// Stops a parameter download, as the C#'s progress dialog's Cancel does. What arrived stays
    /// in the table.
    pub fn cancel_param_download(&self, target: VehicleId) {
        if let Ok(mut downloads) = self.shared.param_downloads.os_lock()
            && let Some(download) = downloads.get_mut(&target)
        {
            download.cancel();
        }
    }

    /// Sets a parameter and waits, on the link thread, for the vehicle to echo it: `setParam`.
    ///
    /// Refused without sending when the vehicle has not listed the parameter, and skipped when it
    /// already holds `value` unless `force`, as the C# does. The outcome is read with
    /// [`Link::request`].
    pub fn set_param(&self, target: VehicleId, name: &str, value: f64, force: bool) -> RequestId {
        self.queue_request(
            target,
            RequestKind::SetParam {
                name: name.to_owned(),
                value,
                force,
            },
        )
    }

    /// Reads one parameter by name: `GetParam`.
    pub fn read_param(&self, target: VehicleId, name: &str) -> RequestId {
        self.queue_request(
            target,
            RequestKind::ReadParam(ParamKey::Name(name.to_owned())),
        )
    }

    /// Sends a `COMMAND_LONG` and waits for its `COMMAND_ACK`: `doCommand`.
    ///
    /// `require_ack` false sends once and does not wait, as the C#'s `requireack` does.
    pub fn command(
        &self,
        target: VehicleId,
        command: u16,
        params: [f32; 7],
        require_ack: bool,
    ) -> RequestId {
        self.queue_request(
            target,
            RequestKind::Command {
                command,
                params,
                require_ack,
            },
        )
    }

    /// Makes a mission item the current one and waits for `MISSION_CURRENT`: `setWPCurrent`.
    pub fn set_current_waypoint(&self, target: VehicleId, seq: u16) -> RequestId {
        self.queue_request(target, RequestKind::SetCurrent { seq })
    }

    /// Sends a `COMMAND_INT` and waits for its `COMMAND_ACK`: `doCommandInt`, three more times
    /// two seconds apart, anything but `ACCEPTED` a refusal.
    ///
    /// `require_ack` false sends once and does not wait, as the C#'s `requireack` does.
    #[allow(clippy::too_many_arguments)] // the C#'s seven, plus the frame and the wait
    pub fn command_int(
        &self,
        target: VehicleId,
        command: u16,
        frame: u8,
        params: [f32; 4],
        x: i32,
        y: i32,
        z: f32,
        require_ack: bool,
    ) -> RequestId {
        self.queue_request(
            target,
            RequestKind::CommandInt {
                command,
                frame,
                params,
                x,
                y,
                z,
                require_ack,
            },
        )
    }

    /// Sends one mission item and waits for the vehicle to acknowledge it or ask for the next:
    /// `setWP`, ten more times 450 ms apart. `item` must be a `MISSION_ITEM` or a
    /// `MISSION_ITEM_INT`; anything else is refused with `None` and nothing is sent.
    pub fn set_wp(&self, target: VehicleId, item: MavMessage) -> Option<RequestId> {
        let seq = match &item {
            MavMessage::MissionItem(m) => m.seq,
            MavMessage::MissionItemInt(m) => m.seq,
            _ => return None,
        };
        Some(self.queue_request(
            target,
            RequestKind::SetWp {
                item: Box::new(item),
                seq,
            },
        ))
    }

    /// Asks for the home position and waits for `HOME_POSITION`: `getHomePosition`, three more
    /// asks 700 ms apart. The position itself lands in the vehicle's state as every
    /// `HOME_POSITION` does; the request says when.
    pub fn get_home_position(&self, target: VehicleId) -> RequestId {
        self.queue_request(target, RequestKind::GetHomePosition)
    }

    /// Sets one rally point with the legacy `RALLY_POINT` message and reads it back with
    /// `RALLY_FETCH_POINT`: `setRallyPoint`. See [`requests::RallyPointSet`].
    pub fn set_rally_point(&self, target: VehicleId, point: requests::RallyPointSet) -> RequestId {
        self.queue_request(target, RequestKind::SetRallyPoint(point))
    }

    /// Sets one geofence point with the legacy `FENCE_POINT` message and reads it back with
    /// `FENCE_FETCH_POINT`: `setFencePoint`. See [`requests::FencePointSet`].
    /// `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:6376-6400`
    pub fn set_fence_point(&self, target: VehicleId, point: requests::FencePointSet) -> RequestId {
        self.queue_request(target, RequestKind::SetFencePoint(point))
    }

    /// Reads one geofence point with `FENCE_FETCH_POINT`: `getFencePoint`. What came back is
    /// [`Request::fence_point`] once the request is accepted.
    /// `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:5871-5929`
    pub fn get_fence_point(&self, target: VehicleId, idx: u8) -> RequestId {
        self.queue_request(target, RequestKind::GetFencePoint { idx })
    }

    /// Reads item `seq` of one of the vehicle's lists on its own: `getWP`, with
    /// `MISSION_REQUEST_INT` when the vehicle's capabilities have `MISSION_INT` - as they stand
    /// now, as the C# reads them when it is called - and `MISSION_REQUEST` otherwise. What came
    /// back is [`Request::wp`] once the request is accepted. No mission transfer is started or
    /// touched. See [`requests::WpRead`].
    /// `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:3393-3558`
    pub fn get_wp(&self, target: VehicleId, seq: u16, mission_type: u8) -> RequestId {
        let use_int = self.vehicle(target).is_some_and(|handle| {
            handle.load().autopilot_info.capabilities & requests::CAPABILITY_MISSION_INT != 0
        });
        self.queue_request(
            target,
            RequestKind::GetWp {
                seq,
                mission_type,
                use_int,
            },
        )
    }

    /// Tells the vehicle how many items one of its lists is about to get, and waits for it to ask
    /// for the first: `setWPTotal`. No mission transfer is started or touched; the items are
    /// sent one at a time with [`Link::set_wp`]. See [`RequestKind::SetWpTotal`].
    /// `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:3746-3872`
    pub fn set_wp_total(&self, target: VehicleId, total: u16, mission_type: u8) -> RequestId {
        self.queue_request(
            target,
            RequestKind::SetWpTotal {
                total,
                mission_type,
            },
        )
    }

    /// Where a request is, or `None` if the link has forgotten it or never had it.
    #[must_use]
    pub fn request(&self, id: RequestId) -> Option<Request> {
        // The table is held while the queue is read, in the link thread's lock order (requests,
        // then the queue), so the request cannot be picked up between the two reads and be in
        // neither. It was, once: a caller that took `None` for "forgotten" abandoned a write the
        // vehicle then accepted.
        let held = self.shared.requests.os_lock().ok()?;
        if let Some(request) = held.get(&id) {
            return Some(request.clone());
        }
        let queue = self.shared.request_queue.os_lock().ok()?;
        queue
            .iter()
            .find(|(queued, _)| *queued == id)
            .map(|(_, request)| request.clone())
    }

    fn queue_request(&self, target: VehicleId, kind: RequestKind) -> RequestId {
        let id = RequestId(self.shared.next_request.fetch_add(1, Ordering::Relaxed));
        let target = request_target(&self.shared, target);
        if let Ok(mut queue) = self.shared.request_queue.os_lock() {
            queue.push((id, Request::new(target, kind)));
        }
        id
    }

    /// Starts downloading the vehicle's mission. Progress is observable through
    /// [`Link::mission_transfer`].
    pub fn download_mission(&self, target: VehicleId) -> bool {
        self.download_list(target, MISSION_TYPE_MISSION)
    }

    /// Starts uploading a mission to the vehicle.
    pub fn upload_mission(&self, target: VehicleId, items: Vec<MissionItem>) -> bool {
        self.upload_list(target, items, MISSION_TYPE_MISSION)
    }

    /// Write Fast: starts `saveWPsFast`'s upload of a mission, the items sent in bursts without
    /// waiting to be asked for each.
    /// `// C#: GCSViews/FlightPlanner.cs:6340-6579`
    pub fn upload_mission_fast(&self, target: VehicleId, items: Vec<MissionItem>) -> bool {
        self.queue_transfer(MissionTransfer::upload_fast(
            target,
            items,
            MISSION_TYPE_MISSION,
        ))
    }

    /// Starts downloading one of the vehicle's lists: mission, geofence or rally points.
    ///
    /// They share one protocol, so this is the same transfer with a different `mission_type`.
    pub fn download_list(&self, target: VehicleId, mission_type: u8) -> bool {
        self.queue_transfer(MissionTransfer::download(target, mission_type))
    }

    /// Starts uploading one of the vehicle's lists.
    pub fn upload_list(
        &self,
        target: VehicleId,
        items: Vec<MissionItem>,
        mission_type: u8,
    ) -> bool {
        self.queue_transfer(MissionTransfer::upload(target, items, mission_type))
    }

    fn queue_transfer(&self, transfer: MissionTransfer) -> bool {
        self.shared
            .mission_requests
            .os_lock()
            .map(|mut queue| queue.push(transfer))
            .is_ok()
    }

    /// The state of a vehicle's mission transfer, if one has been started.
    #[must_use]
    pub fn mission_transfer(&self, target: VehicleId) -> Option<MissionTransfer> {
        self.list_transfer(target, MISSION_TYPE_MISSION)
    }

    /// The state of a transfer of one particular list.
    #[must_use]
    pub fn list_transfer(&self, target: VehicleId, mission_type: u8) -> Option<MissionTransfer> {
        self.shared
            .missions
            .os_lock()
            .ok()?
            .get(&(target, mission_type))
            .cloned()
    }

    /// A vehicle's geofence as the traffic on this link has shown it, in sequence order:
    /// `MAVState.fencepoints`, which `GeoFenceDist` measures from (see [`fence_points`]).
    #[must_use]
    pub fn fence_points(&self, target: VehicleId) -> Vec<FenceItem> {
        self.shared
            .fence_points
            .os_lock()
            .map(|held| held.items(target))
            .unwrap_or_default()
    }

    /// A vehicle's camera shots as the traffic on this link has shown them, oldest first:
    /// `MAVState.camerapoints`, which the flight screen draws (see [`camera_points`]).
    #[must_use]
    pub fn camera_points(&self, target: VehicleId) -> Vec<CameraFeedback> {
        self.shared
            .camera_points
            .os_lock()
            .map(|held| held.points(target))
            .unwrap_or_default()
    }

    /// A vehicle's mission as the traffic on this link has shown it, in sequence order:
    /// `MAVState.wps`, which the flight screen draws and counts (see [`mission_points`]).
    #[must_use]
    pub fn wps(&self, target: VehicleId) -> Vec<MissionItem> {
        self.shared
            .mission_points
            .os_lock()
            .map(|held| held.wps(target))
            .unwrap_or_default()
    }

    /// A vehicle's rally points as the traffic on this link has shown them, in sequence order:
    /// `MAVState.rallypoints`, which the flight screen draws (see [`mission_points`]).
    #[must_use]
    pub fn rally_points(&self, target: VehicleId) -> Vec<MissionItem> {
        self.shared
            .mission_points
            .os_lock()
            .map(|held| held.rally_points(target))
            .unwrap_or_default()
    }

    /// `MAV.rallypoints.Clear()`, as Clear Rally Points does it beside its markers.
    /// `// C#: GCSViews/FlightPlanner.cs:2108-2109`
    pub fn clear_rally_points(&self, target: VehicleId) {
        if let Ok(mut held) = self.shared.mission_points.os_lock() {
            held.clear(target, mission_points::MISSION_TYPE_RALLY);
        }
    }

    /// Sets a vehicle's stream rates, [`mp_vehicle::VehicleState::rates`], as the Planner page's
    /// rate combos set `MainV2.comPort.MAV.cs.rateX`; the link's next stream requests ask for
    /// them. Applied by the link thread on its next pass and carried by the next snapshot.
    /// `// C#: GCSViews/ConfigurationView/ConfigPlanner.cs:574-641`
    pub fn set_stream_rates(&self, target: VehicleId, rates: StreamRates) {
        self.write_state(target, StateWrite::StreamRates(rates));
    }

    /// Sets a vehicle's [`mp_vehicle::VehicleState::alt_offset_home`], as the flight screen's
    /// Set Home Alt sets `MainV2.comPort.MAV.cs.altoffsethome`. Applied by the link thread on its
    /// next pass and carried by the next snapshot. `// C#: GCSViews/FlightData.cs:1238-1249`
    pub fn set_alt_offset_home(&self, target: VehicleId, offset: f32) {
        self.write_state(target, StateWrite::AltOffsetHome(offset));
    }

    fn write_state(&self, target: VehicleId, write: StateWrite) {
        if let Ok(mut writes) = self.shared.state_writes.os_lock() {
            writes.push((target, write));
        }
    }

    /// Whether a transfer of this list has been asked for and not yet picked up by the link
    /// thread - in which case [`Link::list_transfer`] still shows the one before it.
    ///
    /// The link thread holds the queue while it moves what it picks up into the table, and this
    /// reads the queue under the same lock, so a transfer is always in one or the other when it
    /// is asked about: a caller that sees it not queued and reads the table finds the new one.
    #[must_use]
    pub fn list_transfer_queued(&self, target: VehicleId, mission_type: u8) -> bool {
        self.shared.mission_requests.os_lock().is_ok_and(|queue| {
            queue
                .iter()
                .any(|transfer| transfer.target == target && transfer.mission_type == mission_type)
        })
    }

    /// A snapshot of a vehicle's parameters.
    #[must_use]
    pub fn params(&self, target: VehicleId) -> Option<ParamTable> {
        self.shared.params.os_lock().ok()?.get(&target).cloned()
    }

    /// One parameter of a vehicle's table, as it was last heard, without copying the table.
    #[must_use]
    pub fn param_value(&self, target: VehicleId, name: &str) -> Option<ParamValue> {
        self.shared.params.os_lock().ok()?.get(&target)?.get(name)
    }

    /// Which state a vehicle's parameter table is in, without copying it: its
    /// [`ParamTable::generation`], which moves each time a parameter arrives.
    ///
    /// For a caller that keeps what it made from [`Link::params`] and asks every frame whether
    /// that is still current - the copy is fourteen hundred names, the question is a number.
    #[must_use]
    pub fn params_generation(&self, target: VehicleId) -> Option<u64> {
        self.shared
            .params
            .os_lock()
            .ok()?
            .get(&target)
            .map(ParamTable::generation)
    }

    /// The most recent messages from the vehicle, newest last.
    ///
    /// Bounded by `count` because the caller is usually a render pass, and a render pass that
    /// copies an unbounded history gets slower the longer the flight lasts.
    #[must_use]
    pub fn recent_messages(&self, count: usize) -> Vec<messages::LogMessage> {
        self.shared
            .messages
            .os_lock()
            .map(|log| log.recent(count))
            .unwrap_or_default()
    }

    /// How many messages the log had to evict.
    #[must_use]
    pub fn messages_dropped(&self) -> u64 {
        self.shared
            .messages
            .os_lock()
            .map(|log| log.dropped())
            .unwrap_or(0)
    }

    /// What an accelerometer calibration is waiting for, if one is running.
    #[must_use]
    pub fn accel_calibration(&self) -> mp_calibration::AccelCalibration {
        self.shared
            .accel_calibration
            .os_lock()
            .map(|held| *held)
            .unwrap_or(mp_calibration::AccelCalibration::Idle)
    }

    /// Forgets any calibration state, so a finished run does not look like a running one.
    pub fn clear_accel_calibration(&self) {
        if let Ok(mut held) = self.shared.accel_calibration.os_lock() {
            *held = mp_calibration::AccelCalibration::Idle;
        }
    }

    /// What the vehicle has said about a compass calibration since the last clear: the last
    /// progress and report per compass, in the order each compass was first heard.
    #[must_use]
    pub fn compass_calibration(&self) -> mp_calibration::MagCalLog {
        self.shared
            .compass_calibration
            .os_lock()
            .map(|held| held.clone())
            .unwrap_or_default()
    }

    /// Forgets compass calibration progress: the C#'s `mprog.Clear()` and `mrep.Clear()`.
    pub fn clear_compass_calibration(&self) {
        if let Ok(mut held) = self.shared.compass_calibration.os_lock() {
            *held = mp_calibration::MagCalLog::default();
        }
    }

    /// Every `COMPASSMOT_STATUS` heard since the last call, oldest first, with the vehicle that
    /// sent it; taking them empties the list.
    /// `// C#: GCSViews/ConfigurationView/ConfigCompassMot.cs:29, 87-119`
    #[must_use]
    pub fn take_compassmot_status(&self) -> Vec<(VehicleId, CompassmotStatus)> {
        self.shared
            .compassmot
            .os_lock()
            .map(|mut held| held.drain(..).collect())
            .unwrap_or_default()
    }

    /// Asks the vehicle to list its dataflash logs.
    ///
    /// Clears what was listed before, so a second listing does not leave logs that have since
    /// been erased sitting in the list.
    pub fn request_log_list(&self, target: VehicleId) -> bool {
        if let Ok(mut held) = self.shared.log_listings.os_lock() {
            held.clear();
        }
        self.send(&commands::request_log_list(target))
    }

    /// The logs the vehicle has listed, smallest id first.
    #[must_use]
    pub fn log_listings(&self) -> Vec<mp_ftp::logs::LogListing> {
        self.shared
            .log_listings
            .os_lock()
            .map(|held| held.values().copied().collect())
            .unwrap_or_default()
    }

    /// Starts downloading one log.
    pub fn download_log(&self, target: VehicleId, id: u16, size: u32) -> bool {
        if let Ok(mut held) = self.shared.log_download.os_lock() {
            *held = Some(mp_ftp::logs::LogDownload::new(target, id, size));
        }
        self.last_log_progress.store(0, Ordering::Release);
        self.send(&commands::request_log_data(
            target,
            id,
            0,
            mp_ftp::logs::WINDOW_BYTES.min(size),
        ))
    }

    /// How far a log download has got, if one is running.
    #[must_use]
    pub fn log_download_progress(&self) -> Option<(u16, u32, u32)> {
        let held = self.shared.log_download.os_lock().ok()?;
        let download = held.as_ref()?;
        Some((download.id, download.filled(), download.size))
    }

    /// Asks again for the first gap, but only if nothing has arrived since the last nudge.
    ///
    /// Called on a timer by the owner. Two failure modes to avoid, and they pull in opposite
    /// directions: a transfer that only waits never finishes over a lossy link, and a transfer
    /// that re-requests while data is still flowing throttles itself to one window per nudge.
    /// Measured against SITL, the second cost a factor of thirty. So: nudge only on a stall.
    pub fn nudge_log_download(&self, target: VehicleId) -> bool {
        let Ok(held) = self.shared.log_download.os_lock() else {
            return false;
        };
        let Some(download) = held.as_ref() else {
            return false;
        };
        let id = download.id;
        let filled = download.filled();
        let gap = download.first_gap();
        let size = download.size;
        drop(held);

        // Still arriving. Leave it alone; the vehicle is working through the window it was given.
        let previous = self.last_log_progress.swap(filled, Ordering::AcqRel);
        if filled > previous {
            return true;
        }

        match gap {
            Some(offset) => {
                let remaining = size.saturating_sub(offset);
                self.send(&commands::request_log_data(
                    target,
                    id,
                    offset,
                    mp_ftp::logs::WINDOW_BYTES.min(remaining),
                ))
            }
            None => self.send(&commands::log_request_end(target)),
        }
    }

    /// The assembled log, once every byte has arrived.
    #[must_use]
    pub fn finished_log(&self) -> Option<(u16, Vec<u8>)> {
        let held = self.shared.log_download.os_lock().ok()?;
        let download = held.as_ref()?;
        download
            .is_complete()
            .then(|| (download.id, download.assemble()))
    }

    /// Forgets a download.
    pub fn clear_log_download(&self) {
        if let Ok(mut held) = self.shared.log_download.os_lock() {
            *held = None;
        }
    }

    /// Other aircraft currently known about, oldest sightings already dropped.
    ///
    /// Forgetting happens on read rather than on a timer: there is no other thread to run it on,
    /// and a caller that has stopped looking does not need the list pruned.
    #[must_use]
    pub fn traffic(&self) -> Vec<traffic::Traffic> {
        let Ok(mut held) = self.shared.traffic.os_lock() else {
            return Vec::new();
        };
        held.forget_old(Instant::now());
        held.all()
    }

    /// Link counters.
    #[must_use]
    pub fn stats(&self) -> LinkStats {
        self.shared.stats.os_lock().map(|s| *s).unwrap_or_default()
    }

    /// Total frames received.
    #[must_use]
    pub fn frames_received(&self) -> u64 {
        self.shared.frames_received.load(Ordering::Relaxed)
    }

    /// Whether the link thread is still running.
    #[must_use]
    pub fn is_running(&self) -> bool {
        self.shared.running.load(Ordering::Acquire)
    }

    /// Whether the transport has closed under the link and the next is not yet open. The link
    /// is still running: what it knew - vehicles, parameters, messages - it keeps.
    #[must_use]
    pub fn reconnecting(&self) -> bool {
        self.shared.reconnecting.load(Ordering::Acquire)
    }

    /// How many fresh transports have taken over since the link opened.
    #[must_use]
    pub fn reconnects(&self) -> u32 {
        self.shared.reconnects.load(Ordering::Acquire)
    }

    /// How many opens have been tried since the transport closed, while reconnecting.
    #[must_use]
    pub fn reconnect_attempts(&self) -> u32 {
        self.shared.reconnect_attempts.load(Ordering::Acquire)
    }

    /// Why the last try to open the transport again failed, while reconnecting.
    #[must_use]
    pub fn reconnect_error(&self) -> Option<String> {
        self.shared
            .reconnect_error
            .os_lock()
            .ok()
            .and_then(|error| error.clone())
    }

    /// `MAVlist[id].Camera`: the component's camera as it stands, if the C# makes one for it.
    #[must_use]
    pub fn camera(&self, id: VehicleId) -> Option<camera::Camera> {
        self.shared.cameras.os_lock().ok()?.get(&id).cloned()
    }

    /// `MAVlist[id].GimbalManager`: the component's gimbal manager as it stands.
    #[must_use]
    pub fn gimbal_manager(&self, id: VehicleId) -> Option<gimbal_manager::GimbalManager> {
        self.shared
            .gimbal_managers
            .os_lock()
            .ok()?
            .get(&id)
            .cloned()
    }

    /// `CameraProtocol.VideoStreams`, in key order: (system, component, stream id).
    #[must_use]
    pub fn video_streams(
        &self,
    ) -> Vec<(
        (u32, u8, u8),
        mp_mavlink_dialects::all::VideoStreamInformation,
    )> {
        self.shared
            .video_streams
            .os_lock()
            .map(|held| held.iter().map(|(k, v)| (*k, *v)).collect())
            .unwrap_or_default()
    }

    /// `Camera.RequestCameraInformationAsync()`: started unless it is already under way; false
    /// where the component has no started camera. `// C#: CameraProtocol.cs:224-262`
    pub fn request_camera_information(&self, id: VehicleId) -> bool {
        protocols::request_information(&self.shared, id)
    }

    /// Whether that request is still under way: what the C#'s `.Wait()` waits for.
    #[must_use]
    pub fn camera_information_pending(&self, id: VehicleId) -> bool {
        protocols::information_pending(&self.shared, id)
    }

    /// Queues a message for transmission.
    ///
    /// Returns false if the link has stopped. Never blocks: a wedged link must not stall the
    /// caller.
    pub fn send(&self, message: &MavMessage) -> bool {
        queue_frame(
            &self.outbound,
            self.config.sysid,
            self.config.compid,
            message,
        )
    }

    /// A handle that can send on this link from another thread.
    ///
    /// For the thing that must not wait for a frame: the joystick reader (Deliverable 15's 5 ms from stick
    /// to wire is not reachable from a UI timer, so it runs on a thread of its own and sends
    /// from there). Everything `send` needs is cheap to copy - the outbound queue is a channel
    /// and the ids are two bytes - so the handle carries copies rather than a borrow of the link,
    /// and it cannot keep anything alive: when the link thread stops, the channel closes and
    /// [`LinkSender::send`] reports false, exactly as [`Link::send`] does.
    #[must_use]
    pub fn sender(&self) -> LinkSender {
        LinkSender {
            outbound: self.outbound.clone(),
            sysid: self.config.sysid,
            compid: self.config.compid,
            inject_seq: Arc::clone(&self.shared.inject_seq),
            bases: Arc::clone(&self.shared.bases),
            signing: Arc::clone(&self.shared.signing),
            stats: Arc::clone(&self.shared.stats),
            stats_restart: Arc::clone(&self.shared.stats_restart),
        }
    }

    /// `OnPacketReceived += handler` and `OnPacketSent += handler` at once: `handler` hears
    /// every packet the link reads and every one it writes, [`inspector::Packet::sent`] telling
    /// which, on the link thread, until the subscription is dropped - the C#'s `-=`.
    /// `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:69-86, 114-130`
    pub fn on_packet(
        &self,
        handler: impl FnMut(&inspector::Packet) + Send + 'static,
    ) -> inspector::PacketSubscription {
        inspector::PacketSubscription::new(&self.shared, Box::new(handler))
    }

    /// Whether `subscription` is to this link, rather than to one it replaced.
    #[must_use]
    pub fn carries(&self, subscription: &inspector::PacketSubscription) -> bool {
        subscription.is_on(&self.shared)
    }

    /// How the link describes itself right now, e.g. `udp:0.0.0.0:14550 <-> 127.0.0.1:52341`.
    #[must_use]
    pub fn description(&self) -> String {
        self.shared
            .description
            .os_lock()
            .map(|d| d.clone())
            .unwrap_or_else(|_| self.description.clone())
    }

    /// Stops the link thread and waits for it up to [`CLOSE_WAIT`].
    ///
    /// A healthy link stops within its read timeout (100 ms), flushing its recording and closing
    /// its transport before this returns. A link thread wedged inside a blocking OS call (e.g. a
    /// Linux `cdc_acm` `close(fd)` waiting on an unresponsive USB-CDC peer, or a TCP connect
    /// timeout during reconnection) is detached after [`CLOSE_WAIT`] rather than hanging the
    /// caller indefinitely.
    pub fn close(&mut self) {
        self.shared.running.store(false, Ordering::Release);
        self.shared.reconnecting.store(false, Ordering::Release);
        if let Some(thread) = self.thread.take() {
            // On a web page's main thread nothing may wait (`mp_os::may_block`): the thread, told
            // to stop, ends on its own at its next read.
            let deadline = Instant::now()
                + if mp_os::may_block() {
                    CLOSE_WAIT
                } else {
                    Duration::ZERO
                };
            while !thread.is_finished() && Instant::now() < deadline {
                wasm_thread::sleep(Duration::from_millis(2));
            }
            if thread.is_finished() {
                let _ = thread.join();
            }
        }
    }

    /// Signals the link thread to stop and detaches it without waiting.
    ///
    /// Used by the GUI thread so disconnecting from an errant USB/UART or a stalled reconnect
    /// never blocks a frame from refreshing. The link thread still finishes its current I/O pass,
    /// flushes its recording, closes the transport, and exits in the background.
    pub fn stop_nonblocking(&mut self) {
        self.shared.running.store(false, Ordering::Release);
        self.shared.reconnecting.store(false, Ordering::Release);
        let _ = self.thread.take();
    }
}

impl Drop for Link {
    fn drop(&mut self) {
        self.close();
    }
}

/// Drops the oldest finished requests beyond [`FINISHED_REQUESTS_KEPT`]. One still waiting is
/// never dropped, however old: something is still going to answer it or time it out.
fn forget_finished_requests(held: &mut BTreeMap<RequestId, Request>) {
    let mut finished = held
        .values()
        .filter(|request| request.is_finished())
        .count();
    while finished > FINISHED_REQUESTS_KEPT {
        let Some(oldest) = held
            .iter()
            .find(|(_, request)| request.is_finished())
            .map(|(id, _)| *id)
        else {
            break;
        };
        held.remove(&oldest);
        finished -= 1;
    }
}

/// Encodes a message from this link, numbers it, and writes it to the transport and recording.
fn send_message(
    shared: &Shared,
    transport: &mut dyn Transport,
    recorder: Option<&mut tlog::TlogWriter>,
    stats: &mut LinkStats,
    config: &LinkConfig,
    tx_seq: &mut u8,
    message: &MavMessage,
) -> bool {
    let mut payload = [0u8; 255];
    let len = message.encode(&mut payload);
    let mut frame = [0u8; mp_mavlink::MAX_FRAME_LEN];
    let Some(body) = payload.get(..len) else {
        return false;
    };
    let Ok(n) = encode_v2(
        &mut frame,
        *tx_seq,
        config.sysid,
        config.compid,
        message.id(),
        body,
        message.crc_extra(),
        0,
    ) else {
        return false;
    };
    *tx_seq = tx_seq.wrapping_add(1);
    frame
        .get(..n)
        .is_some_and(|bytes| send_frame(shared, transport, recorder, stats, bytes))
}

/// Writes a frame to the transport and to the recording, if one is running.
///
/// Both directions belong in a telemetry log. Mission Planner records what it sends as well as
/// what it receives, and a recording missing every command the ground station sent is exactly the
/// recording you cannot use to work out why a vehicle did what it did.
/// Sends everything queued with [`Link::send`] and its senders, re-stamping each frame's
/// sequence number here, where it is owned.
fn drain_outbound(
    shared: &Shared,
    outbound: &std::sync::mpsc::Receiver<Vec<u8>>,
    tx_seq: &mut u8,
    transport: &mut dyn Transport,
    mut recorder: Option<&mut tlog::TlogWriter>,
    stats: &mut LinkStats,
) {
    while let Ok(mut bytes) = outbound.try_recv() {
        if let Some(seq) = bytes.get_mut(4) {
            *seq = *tx_seq;
            *tx_seq = tx_seq.wrapping_add(1);
        }
        // The checksum covers the sequence byte, so it must be recomputed after re-stamping.
        if let Some(fixed) = restamp_checksum(&bytes) {
            bytes = fixed;
        }
        send_frame(shared, transport, recorder.as_deref_mut(), stats, &bytes);
    }
}

/// Writes one frame, records it, and tells the packet subscribers it went: `generatePacket`'s
/// write, `SaveToTlog`, then `OnPacketSent`, which the C# raises once the write has not thrown.
/// A frame for a vehicle spoken to in MAVLink 1 is framed so first, and one for a vehicle being
/// signed to is signed, so what is written, recorded and told is the frame as it goes, as the
/// C#'s is (see [`signing`]): `generatePacket`'s two branches, the first never signed.
/// `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:1302-1458`
fn send_frame(
    shared: &Shared,
    transport: &mut dyn Transport,
    recorder: Option<&mut tlog::TlogWriter>,
    stats: &mut LinkStats,
    bytes: &[u8],
) -> bool {
    let widened = with_wide_target(shared, bytes);
    let bytes = widened.as_deref().unwrap_or(bytes);
    // MAVLink 1 into a buffer of its own, so framing it allocates nothing.
    let mut mavlink1 = [0u8; mp_mavlink::MAX_FRAME_LEN];
    let (mavlink1_len, signed) = match shared.signing.os_lock() {
        Ok(mut held) => match held.mavlink1(bytes, &mut mavlink1) {
            Some(len) => (Some(len), None),
            None => (None, held.sign(bytes, signing::timestamp_now)),
        },
        Err(_) => (None, None),
    };
    let bytes = match (mavlink1_len.and_then(|len| mavlink1.get(..len)), &signed) {
        (Some(framed), _) => framed,
        (None, Some(signed)) => signed.as_slice(),
        (None, None) => bytes,
    };
    if transport.write_all(bytes).is_err() {
        return false;
    }
    stats.bytes_written += bytes.len() as u64;
    stats.frames_sent += 1;
    if let Some(writer) = recorder {
        // A failed write to the log must not stop the link. The recording is a record of the
        // flight; the flight matters more.
        let _ = writer.write_frame(bytes);
    }
    if shared.packets.any() {
        shared.packets.sent(bytes);
    }
    true
}

/// The link thread.
/// The transport closed under the link: closed for good, then opened again through `reopen`,
/// once a second, until one opens or the link is closed. True with the fresh transport in place
/// and the shared description its; false when there is no `reopen` or the link was closed while
/// waiting. The frame decoder resyncs on the new bytes; the vehicles, parameters, requests and
/// recording the thread holds are untouched, so to everything above the link the vehicle only
/// went quiet.
fn reopen_transport(
    reopen: &mut Option<Reopen>,
    shared: &Shared,
    transport: &mut Box<dyn Transport>,
) -> bool {
    let Some(open) = reopen.as_mut() else {
        return false;
    };
    transport.close();
    shared.reconnecting.store(true, Ordering::Release);
    shared.reconnect_attempts.store(0, Ordering::Release);
    let give_up = |shared: &Shared| {
        shared.reconnecting.store(false, Ordering::Release);
        false
    };
    loop {
        if !shared.running.load(Ordering::Acquire) {
            return give_up(shared);
        }
        shared.reconnect_attempts.fetch_add(1, Ordering::AcqRel);
        match open() {
            Ok(mut fresh) => {
                if !shared.running.load(Ordering::Acquire) {
                    fresh.close();
                    return give_up(shared);
                }
                *transport = fresh;
                if let Ok(mut description) = shared.description.os_lock() {
                    *description = transport.description().to_owned();
                }
                if let Ok(mut error) = shared.reconnect_error.os_lock() {
                    *error = None;
                }
                shared.reconnects.fetch_add(1, Ordering::AcqRel);
                shared.reconnect_attempts.store(0, Ordering::Release);
                shared.reconnecting.store(false, Ordering::Release);
                return true;
            }
            Err(err) => {
                if let Ok(mut error) = shared.reconnect_error.os_lock() {
                    *error = Some(err.to_string());
                }
                let until = Instant::now() + RECONNECT_INTERVAL;
                while Instant::now() < until {
                    if !shared.running.load(Ordering::Acquire) {
                        return give_up(shared);
                    }
                    wasm_thread::sleep(RECONNECT_POLL);
                }
            }
        }
    }
}

fn run_link(
    mut transport: Box<dyn Transport>,
    config: LinkConfig,
    shared: &Arc<Shared>,
    outbound: &std::sync::mpsc::Receiver<Vec<u8>>,
    mut reopen: Option<Reopen>,
) {
    let mut decoder = FrameDecoder::new();
    let mut registry = VehicleRegistry::new();
    let mut recorder = config.record_path.as_ref().and_then(|path| {
        tlog::TlogWriter::create(path)
            .inspect_err(|e| eprintln!("recording disabled: {e}"))
            .ok()
    });
    let mut last_flush = Instant::now();
    let mut buf = [0u8; 4096];
    let mut stats = LinkStats::default();
    // The Link Stats window's packets, losses and longest interval (see `packet_stats`).
    let mut counter = packet_stats::Counter::new(Instant::now(), &mut stats);
    let mut tx_seq: u8 = 0;

    let mut pending_actions: Vec<(VehicleId, u8, Action)> = Vec::new();
    // Reused every pass, so a pass with nothing in flight allocates nothing.
    let mut param_actions: Vec<(VehicleId, ParamAction)> = Vec::new();
    let mut param_recorded: Vec<Vec<u8>> = Vec::new();
    let mut picked_up: Vec<(RequestId, Request)> = Vec::new();
    let mut request_sends: Vec<requests::Outgoing> = Vec::new();
    let mut ftp_sends: Vec<(VehicleId, mp_ftp::mavftp::wire::Header)> = Vec::new();
    let mut last_publish = Instant::now();
    // Bytes read since the last publish, and whether the transport's reads have been cut short
    // to when that publish is due (see the publish below).
    let mut unpublished = false;
    let mut read_cut_short = false;
    let mut last_heartbeat = Instant::now() - config.heartbeat_interval;
    // Every vehicle heard, with `UpdateCurrentSettings`' clocks for it (see `current_settings`).
    let mut known: BTreeMap<VehicleId, current_settings::Clocks> = BTreeMap::new();
    // `MAVDetected`'s components, and those still waiting for their camera and gimbal manager to
    // start (see `protocols`).
    let mut detected: std::collections::BTreeSet<VehicleId> = std::collections::BTreeSet::new();
    let mut protocol_starts: protocols::Starts = Vec::new();
    let mut protocol_sends: Vec<MavMessage> = Vec::new();
    let gcs = VehicleId::new(config.sysid, config.compid);

    while shared.running.load(Ordering::Acquire) {
        // The Link Stats window opened or reset since the last pass: the longest interval between
        // packets counted again from then. C#: Controls/ConnectionStats.cs:35-37, 123-132, 186-190
        if let Some(at) = shared
            .stats_restart
            .os_lock()
            .ok()
            .and_then(|mut held| held.take())
        {
            counter.restart(at, &mut stats);
        }
        // Inbound.
        let read_started = Instant::now();
        match transport.read(&mut buf) {
            Ok(0) => {
                if !transport.is_open() {
                    if reopen_transport(&mut reopen, shared, &mut transport) {
                        // A transport opened again reads at its own timeout.
                        read_cut_short = false;
                        continue;
                    }
                    break;
                }
                // A blocking transport has already spent its timeout here. One that returns
                // immediately - an in-memory double, an exhausted replay, a non-blocking socket -
                // would otherwise spin a core flat. Idle CPU is a stated budget for this port, so
                // yield only when the read cost us nothing.
                if read_started.elapsed() < IDLE_POLL {
                    wasm_thread::sleep(IDLE_POLL);
                }
            }
            Ok(n) => {
                unpublished = true;
                stats.bytes_read += n as u64;
                // Each packet is stamped with when it was sent before it is applied: now on a
                // live link, the recording's clock in a replay, whose reads never cross a record.
                // C#: MAVLinkInterface.cs:4710, 6613
                let sent_at = match transport.read_time() {
                    ReadTime::Live => DateTime::now(),
                    ReadTime::Recorded(stamp) => stamp
                        .and_then(DateTime::from_tlog_micros)
                        .unwrap_or(DateTime::MIN),
                };
                let arrived = Instant::now();
                // `logreadmode`: a log's packets are not checked for their signatures. A new
                // second starts `Mavlink2Signed` again. C#: MAVLinkInterface.cs:4912-4937, 5037
                let logreadmode = matches!(transport.read_time(), ReadTime::Recorded(_));
                // Whether any vehicle is spoken to in MAVLink 1, which only then makes a packet's
                // framing worth looking at (below).
                let mut mavlink1_somewhere = false;
                if let Ok(mut held) = shared.signing.os_lock() {
                    held.new_second(signing::utc_second());
                    mavlink1_somewhere = held.any_mavlink1();
                }
                if let Some(chunk) = buf.get(..n) {
                    decoder.push_and_drain(chunk, &DIALECT, |frame| {
                        shared.frames_received.fetch_add(1, Ordering::Relaxed);
                        // A vehicle's first packet sets the number expected next and how it is
                        // spoken to; a MAVLink 2 packet from one spoken to in MAVLink 1 turns it to
                        // MAVLink 2. C#: MAVLinkInterface.cs:5016-5027
                        let from = VehicleId::new(frame.sysid, frame.compid);
                        let v2 = matches!(frame.version, mp_mavlink::MavVersion::V2);
                        if (counter.first_heard(from, frame.seq) || (v2 && mavlink1_somewhere))
                            && let Ok(mut held) = shared.signing.os_lock()
                        {
                            held.heard(from, v2);
                            mavlink1_somewhere = held.any_mavlink1();
                        }
                        // A signed packet that passes neither its vehicle's key nor any in the
                        // store is dropped here, before it is recorded or seen by anything.
                        // C#: MAVLinkInterface.cs:5035-5065
                        if frame.is_signed()
                            && !logreadmode
                            && !shared
                                .signing
                                .os_lock()
                                .is_ok_and(|mut held| held.check_against_store(frame))
                        {
                            return;
                        }
                        if let Some(writer) = recorder.as_mut() {
                            // Record the frame exactly as received, before any interpretation:
                            // a recording must not depend on our decoder understanding it.
                            let _ = writer.write_frame(frame.raw);
                        }
                        if let Some(msg) = MavMessage::decode(frame.msgid, frame.payload) {
                            // A frame whose header names its target, and not this ground
                            // station or everyone, goes no further on a live link once recorded.
                            // C#: MAVLinkInterface.cs:5072-5076
                            if !logreadmode && frame.target_system.is_some() {
                                let (system, component) = target_of(frame, &msg);
                                if !is_targeted_to(system, component, gcs) {
                                    return;
                                }
                            }
                            // `WhenPacketReceived` and `WhenPacketLost`: the packet counted, and
                            // the numbers it skipped - in a log, not the ground station's own.
                            // C#: MAVLinkInterface.cs:5104-5108, 5124-5169
                            if !(logreadmode && (frame.sysid == gcs.sysid || frame.sysid == 253)) {
                                counter.received(from, frame.seq, arrived, &mut stats);
                            }
                            // `OnPacketReceived`, for whoever listens: the MAVLink Inspector.
                            // C#: MAVLinkInterface.cs:5347-5349
                            if shared.packets.any() {
                                shared.packets.notify(&inspector::Packet::received(
                                    frame, msg, sent_at, arrived,
                                ));
                            }
                            let id = registry.apply_at(
                                frame.sysid,
                                frame.compid,
                                frame.seq,
                                &msg,
                                sent_at,
                            );
                            // Packet-in, for a packet-to-pixel measurement; off unless asked.
                            if config.stamp_arrivals
                                && let Some(state) = registry.working_mut(id)
                            {
                                state.packet_in = Some(arrived);
                            }
                            known
                                .entry(id)
                                .or_insert_with(|| current_settings::Clocks::new(arrived))
                                .heard(&msg);
                            // `MAVDetected` on a component's first heartbeat, and the camera and
                            // gimbal managers told of every packet. C#: MAVLinkInterface.cs:5288-5303
                            if matches!(msg, MavMessage::Heartbeat(_) | MavMessage::HighLatency2(_))
                                && detected.insert(id)
                            {
                                protocols::detected(shared, id, arrived, &mut protocol_starts);
                            }
                            protocols::observe(shared, id, &msg);
                            // The fence, the mission and the rally points the vehicle holds, as
                            // MAVState.fencepoints, wps and rallypoints have them: from this
                            // link's own upload, before the transfer moves on, and from whatever
                            // passes (see `fence_points` and `mission_points`).
                            file_list_upload(shared, id, gcs, &msg, frame.target_system);
                            if matches!(
                                msg,
                                MavMessage::MissionCount(_)
                                    | MavMessage::MissionItem(_)
                                    | MavMessage::MissionItemInt(_)
                                    | MavMessage::FencePoint(_)
                                    | MavMessage::RallyPoint(_)
                            ) {
                                if let Ok(mut held) = shared.fence_points.os_lock() {
                                    held.observe(
                                        frame.sysid,
                                        frame.compid,
                                        config.sysid,
                                        frame.target_system,
                                        &msg,
                                    );
                                }
                                if let Ok(mut held) = shared.mission_points.os_lock() {
                                    held.observe(
                                        frame.sysid,
                                        frame.compid,
                                        config.sysid,
                                        frame.target_system,
                                        &msg,
                                    );
                                }
                            }
                            // A set-WP of one item (setWPAsync) waits for the vehicle's ack or
                            // its request for the item after; the C# holds the port for that
                            // loop, so no transfer runs meanwhile, and one that takes the
                            // message keeps it from the transfer machines. A set-total
                            // (setWPTotalAsync) takes the vehicle's first request, or its ack,
                            // likewise. A single item's read (getWPAsync) is answered by the
                            // item. A HOME_POSITION answers a getHomePosition.
                            let mut taken = false;
                            {
                                // `IsTargetedTo(gcssysid, MAV_COMP_ID_MISSIONPLANNER)`: the
                                // header's target first, and 0 everyone.
                                // C#: MAVLinkInterface.cs:3799, 3829, 3861, 4097, 4130, 4178
                                let to_us = |system: u8, component: u8| {
                                    is_targeted_to(
                                        frame.target_system.or(Some(u32::from(system))),
                                        Some(component),
                                        gcs,
                                    )
                                };
                                let now = Instant::now();
                                match &msg {
                                    MavMessage::MissionAck(m) => {
                                        let mut filed = None;
                                        if let Ok(mut held) = shared.requests.os_lock() {
                                            let addressed =
                                                to_us(m.target_system, m.target_component);
                                            for request in held.values_mut() {
                                                if request.on_mission_ack(id, addressed, m.r#type) {
                                                    taken = true;
                                                    // setWPAsync files its item on any ack.
                                                    filed = set_wp_filed(
                                                        request,
                                                        mission_points::Finish::Ack,
                                                    );
                                                    break;
                                                }
                                            }
                                        }
                                        file_set_wp(shared, id, filed);
                                    }
                                    MavMessage::MissionRequest(MissionRequest {
                                        seq,
                                        target_system,
                                        target_component,
                                        ..
                                    })
                                    | MavMessage::MissionRequestInt(MissionRequestInt {
                                        seq,
                                        target_system,
                                        target_component,
                                        ..
                                    }) => {
                                        let mut counted = None;
                                        let mut filed = None;
                                        if let Ok(mut held) = shared.requests.os_lock() {
                                            let addressed = to_us(*target_system, *target_component);
                                            for request in held.values_mut() {
                                                let (took, send) = request
                                                    .on_mission_request(id, addressed, *seq, now);
                                                if took {
                                                    taken = true;
                                                    if send != requests::Outgoing::Nothing {
                                                        request_sends.push(send);
                                                    }
                                                    if let RequestKind::SetWpTotal {
                                                        total,
                                                        mission_type,
                                                    } = request.kind
                                                        && request.is_finished()
                                                    {
                                                        counted = Some((total, mission_type));
                                                    }
                                                    // setWPAsync files its item when the
                                                    // vehicle asks for the next - where, by
                                                    // which request (mission_points::Finish).
                                                    if matches!(
                                                        request.outcome(),
                                                        Some(requests::RequestOutcome::Accepted {
                                                            ..
                                                        })
                                                    ) {
                                                        let finish = if matches!(
                                                            msg,
                                                            MavMessage::MissionRequest(_)
                                                        ) {
                                                            mission_points::Finish::Request
                                                        } else {
                                                            mission_points::Finish::RequestInt
                                                        };
                                                        filed = set_wp_filed(request, finish);
                                                    }
                                                    break;
                                                }
                                            }
                                        }
                                        file_set_wp(shared, id, filed);
                                        if let Some((total, mission_type)) = counted {
                                            wp_total_answered(shared, id, total, mission_type);
                                        }
                                    }
                                    // A getWP's answer, or not; read by the transfers as well,
                                    // as the C#'s packet handling reads every item that passes.
                                    MavMessage::MissionItem(MissionItemMessage {
                                        target_system,
                                        target_component,
                                        ..
                                    })
                                    | MavMessage::MissionItemInt(MissionItemIntMessage {
                                        target_system,
                                        target_component,
                                        ..
                                    }) => {
                                        if let Ok(mut held) = shared.requests.os_lock() {
                                            let addressed = to_us(*target_system, *target_component);
                                            for request in held.values_mut() {
                                                match request.on_mission_item(id, addressed, &msg) {
                                                    requests::Outgoing::Nothing => {}
                                                    send => request_sends.push(send),
                                                }
                                            }
                                        }
                                    }
                                    MavMessage::HomePosition(_) => {
                                        if let Ok(mut held) = shared.requests.os_lock() {
                                            for request in held.values_mut() {
                                                request.on_home_position(id);
                                            }
                                        }
                                    }
                                    _ => {}
                                }
                            }
                            // Mission transfer is lock-step, so every relevant message may
                            // produce exactly one reply. The state machine decides which.
                            //
                            // Which state machine is decided by the list type on the message: the
                            // mission, the geofence and the rally points use the same messages,
                            // so routing by vehicle alone would let a fence's MISSION_COUNT be
                            // answered as if it were the mission's - and write a geofence into
                            // the flight plan.
                            if !taken
                                && let Some((kind, action)) = route_transfer(shared, id, &msg)
                                && action != Action::Nothing
                            {
                                pending_actions.push((id, kind, action));
                            }

                            // What the vehicle says about itself, and about our commands. Both
                            // go to one log because that is how an operator reads them: "Arm
                            // denied" and "PreArm: Compass not calibrated" arrive together and
                            // only make sense together.
                            match &msg {
                                MavMessage::Statustext(text) => {
                                    if let Ok(mut log) = shared.messages.os_lock() {
                                        log.push(
                                            id,
                                            messages::Severity::from_wire(text.severity),
                                            messages::decode_status_text(&text.text),
                                        );
                                    }
                                }
                                // The vehicle asking for the airframe to be moved. It uses
                                // COMMAND_LONG in the reverse of its usual direction, which is
                                // unusual enough that it is easy to miss: the same command id
                                // carries the request and our confirmation.
                                MavMessage::CommandLong(long)
                                    if long.command == mp_calibration::CMD_ACCELCAL_VEHICLE_POS =>
                                {
                                    #[allow(
                                        clippy::cast_possible_truncation,
                                        clippy::cast_sign_loss
                                    )]
                                    let value = long.param1 as u32;
                                    let state = mp_calibration::AccelCalibration::from_wire(value);
                                    if let Ok(mut held) = shared.accel_calibration.os_lock() {
                                        *held = state;
                                    }
                                }
                                // Compass calibration reports per compass, because ArduPilot
                                // calibrates every enabled one at once. A vehicle can have its
                                // external compass pass and its internal one fail.
                                MavMessage::MagCalProgress(progress) => {
                                    if let Ok(mut held) = shared.compass_calibration.os_lock() {
                                        held.observe_progress(progress);
                                    }
                                }
                                MavMessage::MagCalReport(report) => {
                                    if let Ok(mut held) = shared.compass_calibration.os_lock() {
                                        held.observe_report(report);
                                    }
                                }
                                // Compass/motor interference while `compassmot` runs, one
                                // message per throttle step.
                                MavMessage::CompassmotStatus(status) => {
                                    if let Ok(mut held) = shared.compassmot.os_lock() {
                                        if held.len() >= COMPASSMOT_HELD {
                                            held.pop_front();
                                        }
                                        held.push_back((id, *status));
                                    }
                                }
                                // The vehicle listing what it holds. One message per log.
                                // Other aircraft. ArduPilot forwards what its ADS-B receiver
                                // hears, one message per aircraft per update.
                                MavMessage::AdsbVehicle(adsb) => {
                                    if let Ok(position) =
                                        mp_units::LatLon::from_mavlink_e7(adsb.lat, adsb.lon)
                                        && let Ok(mut held) = shared.traffic.os_lock()
                                    {
                                        held.observe(traffic::Traffic {
                                            icao: adsb.icao_address,
                                            callsign: traffic::decode_callsign(&adsb.callsign),
                                            position,
                                            // Millimetres on the wire, which is the same unit
                                            // GLOBAL_POSITION_INT uses and is easy to read as
                                            // metres by mistake.
                                            altitude: f64::from(adsb.altitude) / 1000.0,
                                            // Centi-degrees, and 0 is a legitimate heading, so
                                            // absence is signalled by the flags rather than by
                                            // the value.
                                            heading: (adsb.flags & ADSB_VALID_HEADING != 0)
                                                .then(|| f64::from(adsb.heading) / 100.0),
                                            speed: (adsb.flags & ADSB_VALID_VELOCITY != 0)
                                                .then(|| f64::from(adsb.hor_velocity) / 100.0),
                                            last_seen: Instant::now(),
                                        });
                                    }
                                }
                                MavMessage::LogEntry(entry) => {
                                    if let Ok(mut held) = shared.log_listings.os_lock() {
                                        // num_logs of zero means the vehicle holds none, and it
                                        // still sends one LOG_ENTRY to say so. Recording that as
                                        // a log would offer the operator a download of nothing.
                                        if entry.num_logs > 0 {
                                            held.insert(
                                                entry.id,
                                                mp_ftp::logs::LogListing {
                                                    id: entry.id,
                                                    size: entry.size,
                                                    time_utc: entry.time_utc,
                                                },
                                            );
                                        }
                                    }
                                }
                                // MAVFTP: to the sending vehicle's client (see `ftp`).
                                MavMessage::FileTransferProtocol(message) => {
                                    ftp::route(shared, id, message, Instant::now(), &mut ftp_sends);
                                }
                                MavMessage::LogData(data) => {
                                    if let Ok(mut held) = shared.log_download.os_lock()
                                        && let Some(download) = held.as_mut()
                                        && download.id == data.id
                                    {
                                        let count = usize::from(data.count);
                                        if let Some(slice) = data.data.get(..count) {
                                            download.receive(data.ofs, slice);
                                        }
                                    }
                                }
                                // `CAMERA_FEEDBACK`: the shot onto the vehicle's list, and
                                // `timesincelastshot` worked out from the list as the flight
                                // screen's map loop works it out - here as the shot arrives.
                                // C#: MAVLinkInterface.cs:5704-5713; GCSViews/FlightData.cs:4135-4152
                                MavMessage::CameraFeedback(point) => {
                                    if let Ok(mut held) = shared.camera_points.os_lock() {
                                        held.observe(id, point);
                                        let interval =
                                            mp_vehicle::VehicleState::shot_interval(held.times(id));
                                        if let Some(interval) = interval
                                            && let Some(state) = registry.working_mut(id)
                                        {
                                            state.time_since_last_shot = interval;
                                        }
                                    }
                                }
                                // A rally point read back answers the set that asked for it
                                // (getRallyPoint), if it is addressed to us.
                                MavMessage::RallyPoint(point) => {
                                    // C#: MAVLinkInterface.cs:5917, 6353 (IsTargetedTo)
                                    let to_us = is_targeted_to(
                                        frame
                                            .target_system
                                            .or(Some(u32::from(point.target_system))),
                                        Some(point.target_component),
                                        gcs,
                                    );
                                    if let Ok(mut held) = shared.requests.os_lock() {
                                        let now = Instant::now();
                                        for request in held.values_mut() {
                                            match request.on_rally_point(id, to_us, point, now) {
                                                requests::Outgoing::Nothing => {}
                                                send => request_sends.push(send),
                                            }
                                        }
                                    }
                                }
                                // A fence point read back answers the set or the fetch that
                                // asked for it (getFencePoint), if it is addressed to us.
                                MavMessage::FencePoint(point) => {
                                    // C#: MAVLinkInterface.cs:5917, 6353 (IsTargetedTo)
                                    let to_us = is_targeted_to(
                                        frame
                                            .target_system
                                            .or(Some(u32::from(point.target_system))),
                                        Some(point.target_component),
                                        gcs,
                                    );
                                    if let Ok(mut held) = shared.requests.os_lock() {
                                        let now = Instant::now();
                                        for request in held.values_mut() {
                                            match request.on_fence_point(id, to_us, point, now) {
                                                requests::Outgoing::Nothing => {}
                                                send => request_sends.push(send),
                                            }
                                        }
                                    }
                                }
                                // Any MISSION_CURRENT answers a set-current (setWPCurrentAsync).
                                MavMessage::MissionCurrent(_) => {
                                    if let Ok(mut held) = shared.requests.os_lock() {
                                        for request in held.values_mut() {
                                            request.on_mission_current(id);
                                        }
                                    }
                                }
                                MavMessage::CommandAck(ack) => {
                                    // The oldest command waiting for this ack takes it.
                                    if let Ok(mut held) = shared.requests.os_lock() {
                                        let now = Instant::now();
                                        for request in held.values_mut() {
                                            if request.on_command_ack(
                                                id,
                                                ack.command,
                                                ack.result,
                                                now,
                                            ) {
                                                break;
                                            }
                                        }
                                    }
                                    if let Ok(mut log) = shared.messages.os_lock() {
                                        let severity = if messages::command_failed(ack.result) {
                                            messages::Severity::Error
                                        } else {
                                            messages::Severity::Info
                                        };
                                        let command =
                                            MavCmd(u32::from(ack.command)).name().map_or_else(
                                                || format!("command {}", ack.command),
                                                ToOwned::to_owned,
                                            );
                                        log.push(
                                            id,
                                            severity,
                                            format!(
                                                "{command}: {}",
                                                messages::command_result_name(ack.result)
                                            ),
                                        );
                                    }
                                }
                                _ => {}
                            }

                            if let MavMessage::ParamValue(param) = msg {
                                let name = decode_param_id(&param.param_id);
                                // ArduPilot sends every parameter as a float and uses param_type
                                // only to describe how it stores the value; PX4 and the
                                // specification put the declared type's bytes in the field.
                                // Decoding with the wrong rule turns a 3,264 mAh battery capacity
                                // into 1,162,756,096 - a number that looks like data.
                                let is_ardupilot = registry.working(id).is_some_and(|state| {
                                    state.autopilot == MAV_AUTOPILOT_ARDUPILOTMEGA
                                });
                                // Every PARAM_VALUE counts toward a download, whatever its
                                // type, as every one does in getParamListAsync. The one that
                                // completes it is getParamListAsync's `AddRange`, which
                                // `param.json` is written after (see `param_cache`).
                                // C#: MAVLinkInterface.cs:2240-2242
                                let mut list_fetched = false;
                                if let Ok(mut downloads) = shared.param_downloads.os_lock()
                                    && let Some(download) = downloads.get_mut(&id)
                                {
                                    let was_finished = download.is_finished();
                                    download.on_param_value(
                                        param.param_index,
                                        param.param_count,
                                        Instant::now(),
                                    );
                                    list_fetched = !was_finished
                                        && download.state()
                                            == param_download::ParamDownloadState::Complete;
                                }
                                if let Some(kind) = ParamType::from_wire(param.param_type) {
                                    let airspeed = AIRSPEED_MIN_PARAMS.contains(&name.as_str());
                                    let value = if is_ardupilot {
                                        ParamValue::from_ardupilot(param.param_value, kind)
                                    } else {
                                        ParamValue::from_param_value_field(param.param_value, kind)
                                    };
                                    // A set or read waiting for this parameter is answered by it,
                                    // before the table takes the name. The requests stay locked
                                    // until the table has the value, so a caller that sees the
                                    // request finished finds the table already agreeing with it.
                                    // Lock order: requests, then parameters.
                                    let mut held = shared.requests.os_lock();
                                    let mut answered = param_cache::Answered::default();
                                    if let Ok(held) = held.as_mut() {
                                        for request in held.values_mut() {
                                            if request.on_param_value(
                                                id,
                                                &name,
                                                param.param_index,
                                                value,
                                            ) {
                                                answered.took(&request.kind);
                                            }
                                        }
                                    }
                                    if let Ok(mut table) = shared.params.os_lock() {
                                        let table = table.entry(id).or_default();
                                        // `param[st] = new MAVLinkParam(...)` as `param.json`'s
                                        // list sees it, before the table takes the name. Lock
                                        // order: parameters, then the cache.
                                        param_cache::on_param_value(
                                            shared,
                                            id,
                                            &name,
                                            table.get(&name).is_some(),
                                            answered,
                                            is_ardupilot,
                                            Instant::now(),
                                        );
                                        table.insert(
                                            name,
                                            value,
                                            param.param_index,
                                            param.param_count,
                                        );
                                        // The low-airspeed warning reads these from the
                                        // vehicle's `MAV.param`, which every PARAM_VALUE
                                        // updates as it passes.
                                        // C#: MAVLinkInterface.cs:5729-5759;
                                        // CurrentState.cs:3861-3883
                                        if airspeed && let Some(state) = registry.working_mut(id) {
                                            let [min, fbw_min] = AIRSPEED_MIN_PARAMS.map(|name| {
                                                table.get(name).map(ParamValue::as_f64)
                                            });
                                            state.set_airspeed_min_params(min, fbw_min);
                                        }
                                    }
                                    drop(held);
                                }
                                if list_fetched {
                                    param_cache::list_fetched(shared, id, Instant::now());
                                }
                            }
                        }
                    });
                }
            }
            Err(_) => {
                if reopen_transport(&mut reopen, shared, &mut transport) {
                    read_cut_short = false;
                    continue;
                }
                break;
            }
        }

        // What the screens wrote into a vehicle's state since the last pass.
        if let Ok(mut writes) = shared.state_writes.os_lock() {
            for (id, write) in writes.drain(..) {
                let Some(state) = registry.working_mut(id) else {
                    continue;
                };
                match write {
                    StateWrite::StreamRates(rates) => state.rates = rates,
                    StateWrite::AltOffsetHome(offset) => state.alt_offset_home = offset,
                }
            }
        }

        // `UpdateCurrentSettings` on every vehicle listed, after each read, at most every 50 ms
        // each; and inside it, the telemetry streams asked for at each vehicle's own rates -
        // never while a recording is played, which the C# plays with its port closed. See
        // `current_settings`. C#: MainV2.cs:3065-3076; CurrentState.cs:4583-4666
        let now = Instant::now();
        let recording = matches!(transport.read_time(), ReadTime::Recorded(_));
        let port_open = transport.is_open() && !recording;
        for (id, clocks) in &mut known {
            if !clocks.due(now) {
                continue;
            }
            let Some(state) = registry.working_mut(*id) else {
                continue;
            };
            // `BaseStream != null && !BaseStream.IsOpen && !logreadmode`.
            state.update_current_settings(!transport.is_open() && !recording);
            let rates = state.rates;
            if config.stream_rate_hz == 0
                || !port_open
                || !clocks.streams_due(now, config.timeouts.stream_rerequest)
            {
                continue;
            }
            for (stream, hz) in current_settings::stream_requests(rates) {
                let Some(request) = current_settings::request_datastream(*id, stream, hz) else {
                    continue;
                };
                // `getDatastream` sends each one twice. C#: MAVLinkInterface.cs:3258-3259
                for _ in 0..2 {
                    send_message(
                        shared,
                        transport.as_mut(),
                        recorder.as_mut(),
                        &mut stats,
                        &config,
                        &mut tx_seq,
                        &request,
                    );
                }
            }
            // `MAV.Camera?.RequestMessageIntervals(ratestatus)` and
            // `MAV.GimbalManager?.Discover()`. C#: CurrentState.cs:4657-4658
            protocols::on_streams(shared, *id, rates.status, &mut protocol_sends);
        }

        // The cameras and gimbal managers started two seconds after their heartbeat, and the
        // camera information requests' answers followed up (see `protocols`).
        protocols::tick(
            shared,
            Instant::now(),
            &mut protocol_starts,
            &mut protocol_sends,
        );
        for message in protocol_sends.drain(..) {
            send_message(
                shared,
                transport.as_mut(),
                recorder.as_mut(),
                &mut stats,
                &config,
                &mut tx_seq,
                &message,
            );
        }

        // MAVFTP: let each client's wait run out, and send what the clients want sent - this
        // pass's replies' answers included.
        ftp::tick(shared, Instant::now(), &mut ftp_sends);
        for (id, payload) in ftp_sends.drain(..) {
            send_message(
                shared,
                transport.as_mut(),
                recorder.as_mut(),
                &mut stats,
                &config,
                &mut tx_seq,
                &ftp::ftp_message(id, &payload),
            );
        }

        // Pick up transfers the caller queued, and start them.
        if let Ok(mut queued) = shared.mission_requests.os_lock() {
            for transfer in queued.drain(..) {
                let transfer = transfer.with_timeouts(config.timeouts);
                let id = transfer.target;
                let kind = transfer.mission_type;
                let first = transfer.begin();
                if let Ok(mut transfers) = shared.missions.os_lock() {
                    transfers.insert((id, kind), transfer);
                }
                pending_actions.push((id, kind, first));
            }
        }

        // Retry whatever step is outstanding.
        if let Ok(mut transfers) = shared.missions.os_lock() {
            for ((id, kind), transfer) in transfers.iter_mut() {
                let action = transfer.on_tick();
                if action != Action::Nothing {
                    pending_actions.push((*id, *kind, action));
                }
            }
        }

        // Send whatever the state machines decided, outside their lock.
        for (id, kind, action) in pending_actions.drain(..) {
            let message = match action {
                // Write Fast's burst: the items straight after one another, as `saveWPsFast`'s
                // loop sends them, without waiting for a request between them.
                Action::SendItems(items) => {
                    for item in items {
                        send_message(
                            shared,
                            transport.as_mut(),
                            recorder.as_mut(),
                            &mut stats,
                            &config,
                            &mut tx_seq,
                            &commands::send_mission_item(id, &item, kind),
                        );
                    }
                    continue;
                }
                Action::RequestList => commands::request_mission_list(id, kind),
                Action::RequestItem(seq) => commands::request_mission_item(id, seq, kind),
                Action::SendCount(count) => commands::send_mission_count(id, count, kind),
                Action::SendItem(item) => commands::send_mission_item(id, &item, kind),
                Action::SendAck => {
                    commands::send_mission_ack(id, mission_transfer::MISSION_ACCEPTED, kind)
                }
                Action::SendPartialList { start, end } => {
                    MavMessage::MissionWritePartialList(MissionWritePartialList {
                        start_index: i16::try_from(start).unwrap_or(i16::MAX),
                        end_index: i16::try_from(end).unwrap_or(i16::MAX),
                        target_system: id.payload_target(),
                        target_component: id.compid,
                        mission_type: kind,
                    })
                }
                Action::Nothing => continue,
            };
            send_message(
                shared,
                transport.as_mut(),
                recorder.as_mut(),
                &mut stats,
                &config,
                &mut tx_seq,
                &message,
            );
        }

        // Parameter downloads: chase the holes a lossy stream leaves, as getParamListAsync does.
        // Only a download the caller started is chased; see `Shared::param_downloads`.
        if let Ok(mut downloads) = shared.param_downloads.os_lock() {
            let now = Instant::now();
            for (id, download) in downloads.iter_mut() {
                match download.on_tick(now) {
                    ParamAction::Nothing => {}
                    action => param_actions.push((*id, action)),
                }
            }
        }
        // Parameter fetches: the file read watched, the stream started when it fails.
        param_fetch::tick(
            shared,
            config.timeouts,
            Instant::now(),
            &mut param_actions,
            &mut param_recorded,
        );
        // `param.json`, two seconds after the parameters changed. C#: MAVState.cs:65-95
        param_cache::tick(
            shared,
            &registry,
            Instant::now(),
            config.timeouts.param_cache_write,
        );
        // `SaveToTlog` of a MAVFTP fetch's parameters. C#: MAVLinkInterface.cs:1903-1912
        for frame in param_recorded.drain(..) {
            if let Some(writer) = recorder.as_mut() {
                let _ = writer.write_frame(&frame);
            }
        }
        for (id, action) in param_actions.drain(..) {
            match action {
                ParamAction::Nothing => {}
                ParamAction::RequestList => {
                    send_message(
                        shared,
                        transport.as_mut(),
                        recorder.as_mut(),
                        &mut stats,
                        &config,
                        &mut tx_seq,
                        &commands::request_param_list(id),
                    );
                }
                // Ten at a time rather than every hole at once: asking for hundreds floods a
                // 57,600 baud radio and the replies collide with the telemetry stream.
                ParamAction::RequestIndices(burst) => {
                    for index in burst.as_slice() {
                        send_message(
                            shared,
                            transport.as_mut(),
                            recorder.as_mut(),
                            &mut stats,
                            &config,
                            &mut tx_seq,
                            &commands::request_param_by_index(id, *index),
                        );
                    }
                }
            }
        }

        // What the screens sent straight out before this pass, ahead of the requests they made
        // after it: the C# writes to the port in call order, and `setMode` then `doCommand` -
        // TakeOff's Guided and then its take-off - reached the vehicle take-off first when the
        // queue was drained only at the end of the pass, and ArduCopter refused it (2026-09-26).
        drain_outbound(
            shared,
            outbound,
            &mut tx_seq,
            transport.as_mut(),
            recorder.as_mut(),
            &mut stats,
        );

        // Requests: pick up what the caller queued, send it, and retry what is outstanding.
        //
        // The pick-up happens under the table's lock. A caller looking a request up reads the
        // table and then the queue, and between the queue being drained and the table taking
        // the request it was in neither: `Link::request` said `None` for a request that was
        // alive, and a caller that took `None` for "forgotten" gave up on a write the vehicle
        // then accepted. Lock order, as at the PARAM_VALUE arm: requests, then parameters.
        if let Ok(mut held) = shared.requests.os_lock() {
            if let Ok(mut queue) = shared.request_queue.os_lock() {
                picked_up.append(&mut queue);
            }
            if !picked_up.is_empty() {
                let now = Instant::now();
                for (_, request) in &mut picked_up {
                    let ardupilot = registry
                        .working(request.target)
                        .is_some_and(|state| state.autopilot == MAV_AUTOPILOT_ARDUPILOTMEGA);
                    let send = match shared.params.os_lock() {
                        Ok(tables) => request.begin(
                            &config.timeouts,
                            tables.get(&request.target),
                            ardupilot,
                            now,
                        ),
                        Err(_) => request.begin(&config.timeouts, None, ardupilot, now),
                    };
                    request_sends.push(send);
                }
                held.extend(picked_up.drain(..));
                forget_finished_requests(&mut held);
            }
        }
        if let Ok(mut held) = shared.requests.os_lock() {
            let now = Instant::now();
            for request in held.values_mut() {
                match request.on_tick(now) {
                    requests::Outgoing::Nothing => {}
                    send => request_sends.push(send),
                }
            }
        }
        for send in request_sends.drain(..) {
            let messages = match send {
                requests::Outgoing::Nothing => continue,
                requests::Outgoing::Once(message) => [Some(message), None],
                requests::Outgoing::Twice(message) => [Some(message), Some(message)],
                requests::Outgoing::Pair(first, second) => [Some(first), Some(second)],
            };
            for message in messages.iter().flatten() {
                send_message(
                    shared,
                    transport.as_mut(),
                    recorder.as_mut(),
                    &mut stats,
                    &config,
                    &mut tx_seq,
                    message,
                );
            }
        }

        // Publish snapshots on a cadence rather than per packet: no display can show more than
        // one state per frame, so per-packet publishing is pure overhead - and the cadence is
        // shorter than any frame, so no frame shows a snapshot the frame before had.
        if last_publish.elapsed() >= config.publish_interval {
            // `cs.Base` from the RTK page, into the vehicle's state for this snapshot.
            // `// C#: GCSViews/ConfigurationView/ConfigSerialInjectGPS.cs:910, 1077, 1098`
            if let Ok(mut bases) = shared.bases.os_lock() {
                for (id, position) in bases.drain(..) {
                    if let Some(state) = registry.working_mut(id) {
                        state.base = position;
                    }
                }
            }
            registry.publish_all();
            if let Ok(mut description) = shared.description.os_lock() {
                // Borrowed, so asking is free; the text is copied only when it changed - a UDP
                // link learning its peer - and then into the buffer the old text had.
                let current = transport.description();
                if description.as_str() != current {
                    description.clear();
                    description.push_str(current);
                }
            }
            stats.publishes += 1;
            last_publish = Instant::now();
            unpublished = false;

            // Expose a handle for each vehicle whose heartbeat has been heard: the C# lists a
            // component on its first packet in MAVList's hidden list and moves it to the visible
            // one on its first heartbeat (MAVList.cs:29, 107-110, `MAVDetected`), and nothing is
            // asked of a vehicle before that - OpenBg waits for two heartbeats before the
            // connection counts as made (MAVLinkInterface.cs:818). A parameter list requested
            // before the heartbeat was decoded by the wrong rule, the autopilot being unknown
            // (CI's SITL run, 2026-10-03: BATT_CAPACITY read as 1,162,756,096).
            expose_handles(shared, &registry, detected.iter());
        }

        // What was read since the last publish is published once the interval is up - when a
        // read returns, which on a quiet link was when the transport's read timeout ran out
        // (100 ms): a vehicle's packet arriving on its own just after a publish waited that long
        // for the screen (the owner's question of 2026-10-05, packet to pixel;
        // tests/publish_latency.rs). Until it is published the read waits only until it is due.
        if unpublished != read_cut_short {
            let wait = if unpublished {
                config
                    .publish_interval
                    .saturating_sub(last_publish.elapsed())
                    .max(IDLE_POLL)
            } else {
                mp_transport::DEFAULT_READ_TIMEOUT
            };
            if transport.set_read_timeout(wait).is_ok() {
                read_cut_short = unpublished;
            }
        }

        // Heartbeat, so the vehicle does not declare GCS failsafe.
        if config.send_heartbeat && last_heartbeat.elapsed() >= config.heartbeat_interval {
            let hb = Heartbeat {
                custom_mode: 0,
                r#type: MAV_TYPE_GCS,
                autopilot: MAV_AUTOPILOT_INVALID,
                base_mode: 0,
                system_status: 0,
                mavlink_version: 3,
            };
            let mut payload = [0u8; Heartbeat::LEN];
            hb.encode(&mut payload);
            let mut frame = [0u8; mp_mavlink::MAX_FRAME_LEN];
            if let Ok(n) = encode_v2(
                &mut frame,
                tx_seq,
                config.sysid,
                config.compid,
                Heartbeat::ID,
                &payload,
                Heartbeat::CRC_EXTRA,
                0,
            ) {
                tx_seq = tx_seq.wrapping_add(1);
                if let Some(bytes) = frame.get(..n) {
                    send_frame(
                        shared,
                        transport.as_mut(),
                        recorder.as_mut(),
                        &mut stats,
                        bytes,
                    );
                }
            }
            last_heartbeat = Instant::now();
        }

        // `setupSigning`s asked since the last pass: each `SETUP_SIGNING` sent twice, signed or not
        // as the vehicle's state still says, then signing switched. C#: MAVLinkInterface.cs:1526-1581
        let setups = shared
            .signing
            .os_lock()
            .map(|mut held| held.take_setups())
            .unwrap_or_default();
        for setup in setups {
            let message = setup.message(signing::timestamp_now());
            for _ in 0..2 {
                send_message(
                    shared,
                    transport.as_mut(),
                    recorder.as_mut(),
                    &mut stats,
                    &config,
                    &mut tx_seq,
                    &message,
                );
            }
            if let Ok(mut held) = shared.signing.os_lock() {
                held.finish(&setup);
            }
        }

        // Outbound queue: what was queued during this pass.
        drain_outbound(
            shared,
            outbound,
            &mut tx_seq,
            transport.as_mut(),
            recorder.as_mut(),
            &mut stats,
        );

        // Flush the recording periodically so a crash costs seconds, not the whole flight.
        if let Some(writer) = recorder.as_mut()
            && last_flush.elapsed() >= Duration::from_secs(1)
        {
            let _ = writer.flush();
            last_flush = Instant::now();
        }

        stats.decode = *decoder.stats();
        if let Ok(mut shared_stats) = shared.stats.os_lock() {
            *shared_stats = stats;
        }
    }

    if let Some(writer) = recorder.as_mut() {
        let _ = writer.flush();
    }
    // A `param.json` still waiting is written now: the C#'s timer fires after the port closes.
    param_cache::tick(shared, &registry, Instant::now(), Duration::ZERO);
    decoder.flush(&DIALECT, |_| {});
    registry.publish_all();
    // And every vehicle's handle, or a link that ended before its first publish - a short
    // recording played unpaced - would leave the vehicles it heard unreachable.
    expose_handles(shared, &registry, detected.iter());
    stats.decode = *decoder.stats();
    if let Ok(mut shared_stats) = shared.stats.os_lock() {
        *shared_stats = stats;
    }
    shared.running.store(false, Ordering::Release);
}

/// Makes a reader handle reachable through [`Link::vehicle`] for each of `ids` that has none yet.
fn expose_handles<'a>(
    shared: &Shared,
    registry: &VehicleRegistry,
    ids: impl Iterator<Item = &'a VehicleId>,
) {
    if let Ok(mut handles) = shared.handles.os_lock() {
        for id in ids {
            if !handles.contains_key(id)
                && let Some(handle) = registry.handle(*id)
            {
                handles.insert(*id, handle);
            }
        }
    }
}

/// What this link's own upload of a list does to the vehicle's copy of it - `wps`, `fencepoints`
/// or `rallypoints`, as the transfer's type names - read before the transfer moves on: the
/// vehicle's first request, for item 0 or 1, clears it (`setWPTotalAsync`, either request
/// message), and a `MISSION_REQUEST` for the item after the one last sent, or any `MISSION_ACK`,
/// files that one (`setWPAsync`). Only answers addressed to this ground station count, as the C#
/// checks.
///
/// A `MISSION_REQUEST_INT` files nothing, as in the C#: its `setWPAsync` for an `_INT` item - the
/// one this link's transfers send - has no branch for that message. Against a vehicle that asks
/// with it, only the last item - acknowledged - is filed, until the list is read back.
/// `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:3794-3823, 3824-3853, 4264-4299,
/// 4300-4346`
fn file_list_upload(
    shared: &Arc<Shared>,
    id: VehicleId,
    gcs: VehicleId,
    msg: &MavMessage,
    header_target: Option<u32>,
) {
    // (the item asked for, whether a request may file, to whom it is addressed, the list)
    let (asked, files, target, kind) = match msg {
        MavMessage::MissionRequestInt(m) => (
            Some(m.seq),
            false,
            (m.target_system, m.target_component),
            m.mission_type,
        ),
        MavMessage::MissionRequest(m) => (
            Some(m.seq),
            true,
            (m.target_system, m.target_component),
            m.mission_type,
        ),
        MavMessage::MissionAck(m) => (
            None,
            true,
            (m.target_system, m.target_component),
            m.mission_type,
        ),
        _ => return,
    };
    // `IsTargetedTo(gcssysid, MAV_COMP_ID_MISSIONPLANNER)`. C#: MAVLinkInterface.cs:4272, 4304
    if !is_targeted_to(
        header_target.or(Some(u32::from(target.0))),
        Some(target.1),
        gcs,
    ) {
        return;
    }
    let Ok(transfers) = shared.missions.os_lock() else {
        return;
    };
    let Some(transfer) = transfers.get(&(id, kind)) else {
        return;
    };
    let mission_transfer::TransferState::Uploading { last_requested } = *transfer.state() else {
        return;
    };
    let filed = match (last_requested, asked) {
        // setWPTotalAsync: the first request answers the count.
        (None, Some(0 | 1)) => {
            clear_list(shared, id, kind);
            return;
        }
        // setWPAsync: on to the next item, or the ack, files the one sent.
        (Some(sent), Some(next)) if files && u32::from(next) == u32::from(sent) + 1 => sent,
        (Some(sent), None) => sent,
        _ => return,
    };
    if let Some(item) = transfer.items().get(usize::from(filed)) {
        if kind == mp_mission::fence::MISSION_TYPE_FENCE {
            if let Ok(mut held) = shared.fence_points.os_lock() {
                held.store(id, item.seq, fence_points::uploaded(item));
            }
        } else if let Ok(mut held) = shared.mission_points.os_lock() {
            held.store(id, kind, item.seq, mission_points::uploaded(item));
        }
    }
}

/// `wps.Clear()`, `fencepoints.Clear()` or `rallypoints.Clear()`, as `mission_type` names.
fn clear_list(shared: &Shared, id: VehicleId, mission_type: u8) {
    if mission_type == mp_mission::fence::MISSION_TYPE_FENCE {
        if let Ok(mut held) = shared.fence_points.os_lock() {
            held.clear(id);
        }
    } else if let Ok(mut held) = shared.mission_points.os_lock() {
        held.clear(id, mission_type);
    }
}

/// What `setWPTotalAsync` does once the vehicle has asked for the first item: for the mission,
/// `WP_TOTAL`, `CMD_TOTAL` and `MIS_TOTAL` - those the vehicle has listed - held as `total - 1`
/// and `wps` emptied; for the geofence, `fencepoints` emptied; for the rally points,
/// `rallypoints`.
///
/// The C# writes the totals into `MAV.param`, the vehicle being flown; this writes them into the
/// table of the vehicle asked, which is that one whenever a script asks.
/// `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:3803-3820, 3833-3850`
fn wp_total_answered(shared: &Shared, id: VehicleId, total: u16, mission_type: u8) {
    if mission_type == MISSION_TYPE_MISSION
        && let Ok(mut tables) = shared.params.os_lock()
        && let Some(table) = tables.get_mut(&id)
    {
        for name in ["WP_TOTAL", "CMD_TOTAL", "MIS_TOTAL"] {
            if let Some(held) = table.get(name) {
                // `MAV.param[name].Value = wp_total - 1`: the value in the parameter's own
                // type; the index it was listed at and the count stay as they were.
                let value = ParamValue::from_f64(f64::from(total) - 1.0, held.param_type());
                table.insert(name.to_owned(), value, u16::MAX, 0);
            }
        }
    }
    clear_list(shared, id, mission_type);
}

/// What a finished set-WP files, if its item is one of a list's: see
/// [`fence_points::set_wp_item`] and [`mission_points::set_wp_item`].
#[derive(Debug, Clone, Copy, PartialEq)]
enum Filed {
    /// `fencepoints[seq]`.
    Fence(u16, FenceItem),
    /// `wps[seq]` or `rallypoints[seq]`, as the type names.
    List(u8, u16, MissionItem),
}

/// What a set-WP ended by `finish` files, if anything.
fn set_wp_filed(request: &Request, finish: mission_points::Finish) -> Option<Filed> {
    let RequestKind::SetWp { item, .. } = &request.kind else {
        return None;
    };
    if !request.is_finished() {
        return None;
    }
    // The fence's item is filed on an ack or a MISSION_REQUEST, never on the INT request.
    if finish != mission_points::Finish::RequestInt
        && let Some((seq, fence)) = fence_points::set_wp_item(item)
    {
        return Some(Filed::Fence(seq, fence));
    }
    mission_points::set_wp_item(item, finish)
        .map(|(list, seq, filed)| Filed::List(list, seq, filed))
}

/// `wps[req.seq]`, `fencepoints[req.seq]` or `rallypoints[req.seq]` `= (Locationwp) req`, for a
/// set-WP's item.
/// `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:4107-4117, 4145-4155, 4193-4196`
fn file_set_wp(shared: &Shared, id: VehicleId, filed: Option<Filed>) {
    match filed {
        Some(Filed::Fence(seq, item)) => {
            if let Ok(mut held) = shared.fence_points.os_lock() {
                held.store(id, seq, item);
            }
        }
        Some(Filed::List(list, seq, item)) => {
            if let Ok(mut held) = shared.mission_points.os_lock() {
                held.store(id, list, seq, item);
            }
        }
        None => {}
    }
}

/// Hands a message to the transfer it belongs to, and returns what that transfer wants to send.
///
/// `MISSION_ITEM_INT` is the awkward one: it carries no `mission_type` of its own, so it belongs
/// to whichever of this vehicle's transfers is currently waiting for an item. There is only ever
/// one, because each transfer is lock-step and asks for the next item only after the last arrived.
fn route_transfer(shared: &Arc<Shared>, id: VehicleId, msg: &MavMessage) -> Option<(u8, Action)> {
    let declared = match msg {
        MavMessage::MissionCount(m) => Some(m.mission_type),
        MavMessage::MissionRequestInt(m) => Some(m.mission_type),
        MavMessage::MissionRequest(m) => Some(m.mission_type),
        MavMessage::MissionAck(m) => Some(m.mission_type),
        MavMessage::MissionItemInt(_) => None,
        // Not part of a transfer at all.
        _ => return None,
    };

    let mut transfers = shared.missions.os_lock().ok()?;

    let kind = match declared {
        Some(kind) => kind,
        None => *transfers
            .iter()
            .find(|((target, _), transfer)| *target == id && transfer.expects_item())
            .map(|((_, kind), _)| kind)?,
    };

    let transfer = transfers.get_mut(&(id, kind))?;
    let action = match msg {
        MavMessage::MissionCount(m) => transfer.on_count(m.count),
        MavMessage::MissionItemInt(m) => transfer.on_item(&WireItem {
            seq: m.seq,
            frame: m.frame,
            command: m.command,
            current: m.current,
            autocontinue: m.autocontinue,
            param1: m.param1,
            param2: m.param2,
            param3: m.param3,
            param4: m.param4,
            x: m.x,
            y: m.y,
            z: m.z,
        }),
        // ArduPilot answers a MISSION_COUNT with the request variant matching the protocol the
        // GCS appears to be speaking, and it defaults to the older MISSION_REQUEST (id 40) rather
        // than MISSION_REQUEST_INT (id 51). Handling only the _INT form makes an upload stall at
        // zero percent with no error - the vehicle is waiting for us and we are waiting for it.
        MavMessage::MissionRequestInt(m) => transfer.on_request(m.seq),
        MavMessage::MissionRequest(m) => transfer.on_request(m.seq),
        MavMessage::MissionAck(m) => transfer.on_ack(m.r#type),
        _ => Action::Nothing,
    };
    Some((kind, action))
}

/// Recomputes a v2 frame's checksum after its sequence byte was re-stamped.
/// `IsTargetedTo(system, component)`: a message for no system, system 0 or `system`, and for no
/// component, component 0 or `component`. `target_system` is `GetTargetSystem`'s - the header's
/// with `TARGET32`, else the payload's byte. `// C#: ExtLibs/Mavlink/MAVLinkMessage.cs:39-62`
#[must_use]
pub fn is_targeted_to(
    target_system: Option<u32>,
    target_component: Option<u8>,
    to: VehicleId,
) -> bool {
    target_system.is_none_or(|system| system == 0 || system == to.sysid)
        && target_component.is_none_or(|component| component == 0 || component == to.compid)
}

/// `GetTargetSystem()` and `GetTargetComponent()` of a frame and its message: the header's target
/// first, else the message's `target_system` (`target` in `MANUAL_CONTROL`, `GetTargetSystemField`),
/// and its `target_component`. `// C#: ExtLibs/Mavlink/MAVLinkMessage.cs:39-54; MavlinkHeader.cs:37-41`
#[must_use]
pub fn target_of(
    frame: &mp_mavlink::Frame<'_>,
    message: &MavMessage,
) -> (Option<u32>, Option<u8>) {
    let fields = message.fields();
    let byte = |name: &str| {
        fields
            .iter()
            .find(|(field, _)| *field == name)
            .and_then(|(_, value)| match value {
                mp_mavlink::FieldValue::Unsigned(value) => u8::try_from(*value).ok(),
                _ => None,
            })
    };
    let payload_system = byte("target_system").or_else(|| {
        matches!(message, MavMessage::ManualControl(_))
            .then(|| byte("target"))
            .flatten()
    });
    (
        frame.target_system.or(payload_system.map(u32::from)),
        byte("target_component"),
    )
}

/// `generatePacket`'s header target, for a frame this link sends: to a vehicle whose id is over
/// 255 a message that names a target carries the whole id in its header, with `TARGET32`, and 255
/// in its payload's byte (`SetPayloadTarget`). The frame again with it, or `None` to send it as it
/// is. **Divergence:** the C# frames to the vehicle it is asked to send to (`MAV.sysid` unless
/// told otherwise); this link's sends name no vehicle but the payload's byte, so a 255 there is the
/// one vehicle heard whose id is over 255 - of the component the message names, where it names
/// one - and with none such, or several, or a vehicle whose id is 255 itself, the frame goes as it
/// is. `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:1292-1297, 1347-1361`
fn with_wide_target(shared: &Shared, bytes: &[u8]) -> Option<Vec<u8>> {
    // The vehicles first: a link whose vehicles' ids all fit a byte sends every frame as it is,
    // without parsing it.
    if !shared
        .handles
        .os_lock()
        .is_ok_and(|handles| handles.keys().any(|id| id.sysid > 255))
    {
        return None;
    }
    let (frame, _) = mp_mavlink::parse(bytes, &DIALECT).ok()?;
    if frame.target_system.is_some() {
        return None;
    }
    let message = MavMessage::decode(frame.msgid, frame.payload)?;
    let (system, component) = target_of(&frame, &message);
    if system != Some(255) {
        return None;
    }
    let target = the_wide_vehicle(shared, component)?;
    let crc_extra = mp_mavlink::Dialect::crc_extra(&DIALECT, frame.msgid)?;
    let mut out = [0u8; mp_mavlink::MAX_FRAME_LEN];
    let n = mp_mavlink::encode_v2_targeted(
        &mut out,
        frame.seq,
        frame.sysid,
        frame.compid,
        frame.msgid,
        frame.payload,
        crc_extra,
        frame.compat_flags,
        Some(target),
    )
    .ok()?;
    out.get(..n).map(<[u8]>::to_vec)
}

/// The one vehicle heard whose id is over 255 - of `component`, where one other than 0 is named -
/// that a payload's 255 means: `None` with no such vehicle, several, or a vehicle whose id is 255
/// itself heard. Allocates nothing. See [`with_wide_target`].
fn the_wide_vehicle(shared: &Shared, component: Option<u8>) -> Option<u32> {
    let handles = shared.handles.os_lock().ok()?;
    if handles.keys().any(|id| id.sysid == 255) {
        return None;
    }
    let mut candidates = handles
        .keys()
        .filter(|id| id.sysid > 255 && component.is_none_or(|c| c == 0 || c == id.compid))
        .map(|id| id.sysid);
    let target = candidates.next()?;
    if candidates.any(|other| other != target) {
        return None;
    }
    Some(target)
}

/// The vehicle a request is for. A screen that sends what a builder made reads the vehicle back
/// from the message (`route`, `command_long_parts`), and for one whose id is over 255 the payload
/// holds 255: that is the vehicle [`with_wide_target`] frames the request to, so its answers -
/// from the vehicle's whole id - are the ones the request waits for. **Divergence:** the C#'s
/// `doCommand`, `setWPCurrent` and the rest are handed the vehicle's whole id, and frame and
/// wait by it. `// C#: ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs:2491, 2800, 2922`
fn request_target(shared: &Shared, target: VehicleId) -> VehicleId {
    if target.sysid != 255 {
        return target;
    }
    the_wide_vehicle(shared, Some(target.compid))
        .map_or(target, |sysid| VehicleId::new(sysid, target.compid))
}

fn restamp_checksum(frame: &[u8]) -> Option<Vec<u8>> {
    let payload_len = usize::from(*frame.get(1)?);
    // The header as long as its flags make it: this link's own id may be 32-bit.
    let (header_len, msgid) = mp_mavlink::v2_layout(frame)?;
    let crc_extra = mp_mavlink::Dialect::crc_extra(&DIALECT, msgid)?;
    let payload_end = header_len + payload_len;
    let checksum = mp_mavlink::crc::checksum(frame.get(1..payload_end)?, crc_extra);

    let mut out = frame.to_vec();
    out.get_mut(payload_end..payload_end + 2)?
        .copy_from_slice(&checksum.to_le_bytes());
    Some(out)
}
