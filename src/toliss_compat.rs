//! The ToLiss FCU and EFIS control panel interface, served from FlyByWire's
//! FCU, so cockpit hardware that already drives the ToLiss Airbuses drives
//! this aircraft too: miniCOCKPIT's miniFCU and miniEFIS, WINWING's FCU and
//! EFIS panels through the WINCTRL plugin, and anything else written against
//! the `AirbusFBW/...` datarefs and `toliss_airbus/...` commands.
//!
//! Hardware plugins know an aircraft by its datarefs and commands, and the
//! ToLiss set is the one nearly all of them support. This aircraft's FCU
//! lives in FlyByWire's own variables (`fbw/A32NX_FCU_...`) and events
//! (`fbw/event/A32NX_FCU_...`), which no hardware plugin knows. This module
//! publishes the ToLiss names next to them. The mapping follows what
//! miniCOCKPIT's X-Plane plugin (3.0.19) and WINCTRL do with a ToLiss A340.
//!
//! - **Out** (lights, dashes, dots, modes): read-only `AirbusFBW/...`
//!   datarefs set every tick from the FCU's own outputs.
//! - **In by command** (pushbuttons, knob pushes and pulls): `AirbusFBW/...`
//!   and `toliss_airbus/...` commands, each queued as the FlyByWire event
//!   the cockpit's own button sends ([`afs_events::send_from_panel`]), so a
//!   control panel backed up on the MFD ignores the hardware as it ignores
//!   the cockpit's panel.
//! - **In by write** (`AP1Engage`, `AP2Engage`, `HDGTRKmode`, `MetricAlt`,
//!   `ALT100_1000`, the ND mode and range selectors, the baro unit, TERR ON
//!   ND): writable datarefs, because that is how ToLiss takes them. A write
//!   is turned into pushes or knob detents.
//! - **In through X-Plane's own autopilot dials** ([`Dials`]): miniCOCKPIT
//!   turns the heading and altitude knobs, and the others when spun fast, by
//!   writing the new window value straight into
//!   `sim/cockpit/autopilot/heading_mag`, `airspeed`, `altitude` and
//!   `vertical_velocity`, and switches SPD/MACH by writing
//!   `airspeed_is_mach`. `xplane_mirror.rs` writes those datarefs from the
//!   FCU every tick, so a value found there that it did not write is the
//!   hardware's, and becomes knob detents (an absolute set for altitude).
//!   The EFIS baro knobs work the same way through X-Plane's two altimeter
//!   settings, which `lib.rs` writes from the FCU ([`TolissCompat::before_baro`]).
//!
//! Slow knob turns that arrive as `sim/autopilot/airspeed_up` and its family
//! need nothing here: `afs_events.rs` already takes those commands.
//!
//! ## Being recognised by miniCOCKPIT
//!
//! miniCOCKPIT's plugin picks its profile from X-Plane's aircraft name
//! (`sim/aircraft/view/acf_ui_name`), and only knows a fixed list. For it to
//! drive this aircraft the name has to start with the one it has for the
//! ToLiss A340-600, `ToLiss Airbus A340-642`, which selects the profile with
//! an ALT pushbutton in place of EXPED. X-Plane does not let a plugin change
//! that name while the aircraft is loaded (tried on X-Plane 12: the write is
//! ignored), so it has to be in the .acf: `tools/minicockpit_name.ps1` puts
//! the prefix on the `P acf/_name` line and takes it off again. With
//! `miniCockpitName` on, [`AircraftName`] says so in the log when the name
//! is not the one miniCOCKPIT needs.
//!
//! ## Differences from a ToLiss aircraft
//!
//! - The A380 has an **ALT** pushbutton where the A320 has EXPED.
//!   `PushButtonAltitude` and `EXPEDbutton` both push it. Its light shows as
//!   `APVerticalMode` 104 (what miniCOCKPIT lights the button for on the
//!   A340), as `EXPEDilluminated`, and at index 51 of `OHPLightsATA31`.
//! - The A380 has one FD pushbutton: `fd1_push` and `fd2_push` both push it
//!   and `FD1Engage`/`FD2Engage` both show its light.
//! - The heading window has no managed dot of its own on this FCU, so
//!   `HDGmanaged` follows the dashes. `ALTmanaged` follows
//!   `A32NX_FCU_ALT_MANAGED`.
//! - ND range: ToLiss counts 0 = 10 NM; this FCU has ZOOM below 10 NM and
//!   640 above 320. ZOOM reads as 0.
//! - miniCOCKPIT's A340 profile stops the altitude window at its own
//!   ceiling for that aircraft, below the A380's.
//! - Panel and display brightness are reported full, and `AnnunMode` is
//!   always 1 (BRT): the annunciator light test does not reach the hardware.
//! - The overhead panel is not mapped. The `AirbusFBW/...` datarefs
//!   and commands miniCOCKPIT's plugin uses for its miniOVHD exist
//!   ([`PLACEHOLDERS`], [`PLACEHOLDER_COMMANDS`]) so that its lookups
//!   succeed, but they are not connected to anything.
//!
//! ## Turning it off
//!
//! Other add-ons also recognise a ToLiss aircraft by these datarefs. If one
//! of them misbehaves, set `"tolissHardwareCompat": false` in the aircraft's
//! settings file (`user_prefs.rs`) and reload the aircraft: nothing here is
//! registered then. `"miniCockpitName": false` only stops the log line
//! about the aircraft's name.

use systems::simulation::{SimulatorReaderWriter, VariableRegistry};

use crate::afs_events::{self, EfisButton, Event};
use crate::published::{self, Command, Published, Value};
use crate::xp::{DataRef, Xplm};
use crate::Vars;

/// Index of the ALT pushbutton's light in `AirbusFBW/OHPLightsATA31`
/// (ToLiss A330/A340), and the array's length.
const ATA31_ALT_LIGHT: usize = 51;
const ATA31_LEN: usize = 80;

/// `AirbusFBW/APVerticalMode` while the ALT pushbutton's light is on: the
/// value miniCOCKPIT lights the button for on the ToLiss A330 and A340.
const VERTICAL_MODE_ALT: f64 = 104.;

/// A write-driven control is not acted on again for this long, so a plugin
/// that repeats its write until the dataref follows does not push twice.
const WRITE_HOLDOFF_S: f64 = 0.4;

/// How long a dial keeps showing the value hardware wrote while the FCU
/// catches up with it.
const DIAL_HOLD_S: f64 = 0.6;

/// Hectopascals in an inch of mercury.
const HPA_PER_INHG: f64 = 33.8639;

/// The most detents one write may turn a selector.
const MAX_DETENTS: i32 = 12;

/// What miniCOCKPIT's plugin looks for at the start of the aircraft's name
/// (compared without case) to load its ToLiss A340-600 profile.
const MINICOCKPIT_NAME: &str = "ToLiss Airbus A340-642";

/// How long after loading the aircraft's name is checked.
const NAME_CHECK_S: f64 = 5.;

/// `AirbusFBW/...` datarefs miniCOCKPIT's plugin reads or writes for its
/// overhead panel. They hold what is written and are connected to nothing:
/// see the module doc. The second field is an array's length, 0 for a
/// number.
const PLACEHOLDERS: [(&str, usize); 16] = [
    ("AirbusFBW/FCUSpeedKnobRotation", 0),
    ("AirbusFBW/FCUHeadingKnobRotation", 0),
    ("AirbusFBW/FCUAltKnobRotation", 0),
    ("AirbusFBW/FCUVSKnobRotation", 0),
    ("AirbusFBW/ECAMNDSwitching", 0),
    ("AirbusFBW/ProbeHeatSwitch", 0),
    ("AirbusFBW/LeftWiperSwitch", 0),
    ("AirbusFBW/RightWiperSwitch", 0),
    ("AirbusFBW/Pack1Switch", 0),
    ("AirbusFBW/Pack2Switch", 0),
    ("AirbusFBW/OHPLightsATA21", 80),
    ("AirbusFBW/OHPLightsATA24", 80),
    ("AirbusFBW/OHPLightsATA30", 80),
    ("AirbusFBW/OHPLightsATA34", 80),
    ("AirbusFBW/OHPLightsATA49", 80),
    ("AirbusFBW/PRobeHeatLights", 16),
];

/// The same for the integer arrays, which this plugin's datarefs cannot
/// hold: they read as empty and ignore writes.
const PLACEHOLDER_ARRAYS: [&str; 4] =
    ["AirbusFBW/ADIRUSwitchArray", "AirbusFBW/OHPLightSwitches", "AirbusFBW/FuelAutoPumpOHPArray", "AirbusFBW/FuelOHPArray"];

/// Commands miniCOCKPIT's plugin looks up for a ToLiss aircraft and this
/// aircraft has no counterpart wired for: the glareshield chrono buttons and
/// the overhead panel. They exist so that the plugin never holds an empty
/// command handle (firing one takes X-Plane down), and do nothing.
const PLACEHOLDER_COMMANDS: [&str; 49] = [
    "AirbusFBW/CaptChronoButton",
    "AirbusFBW/CoChronoButton",
    "AirbusFBW/TOConfigPress",
    "AirbusFBW/purser/aft",
    "AirbusFBW/purser/all",
    "AirbusFBW/purser/fwd",
    "toliss_airbus/antiicecommands/ENG1Toggle",
    "toliss_airbus/antiicecommands/ENG2Toggle",
    "toliss_airbus/antiicecommands/ENG3Toggle",
    "toliss_airbus/antiicecommands/ENG4Toggle",
    "toliss_airbus/antiicecommands/WingToggle",
    "toliss_airbus/apucommands/BleedToggle",
    "toliss_airbus/apucommands/MasterToggle",
    "toliss_airbus/apucommands/StarterToggle",
    "toliss_airbus/eleccommands/Bat1Toggle",
    "toliss_airbus/eleccommands/Bat2Toggle",
    "toliss_airbus/eleccommands/ExtPowAOff",
    "toliss_airbus/eleccommands/ExtPowAOn",
    "toliss_airbus/eleccommands/ExtPowBOff",
    "toliss_airbus/eleccommands/ExtPowBOn",
    "toliss_airbus/eleccommands/ExtPowToggle",
    "toliss_airbus/fuelcommands/PumpLCenterOff",
    "toliss_airbus/fuelcommands/PumpLCenterOn",
    "toliss_airbus/fuelcommands/PumpLWing1Off",
    "toliss_airbus/fuelcommands/PumpLWing1On",
    "toliss_airbus/fuelcommands/PumpLWing2Off",
    "toliss_airbus/fuelcommands/PumpLWing2On",
    "toliss_airbus/fuelcommands/PumpRCenterOff",
    "toliss_airbus/fuelcommands/PumpRCenterOn",
    "toliss_airbus/fuelcommands/PumpRWing1Off",
    "toliss_airbus/fuelcommands/PumpRWing1On",
    "toliss_airbus/fuelcommands/PumpRWing2Off",
    "toliss_airbus/fuelcommands/PumpRWing2On",
    "toliss_airbus/gpwscommands/Flap3Toggle",
    "toliss_airbus/lightcommands/BeaconToggle",
    "toliss_airbus/lightcommands/DomeLightDown",
    "toliss_airbus/lightcommands/DomeLightUp",
    "toliss_airbus/lightcommands/FSBSignToggle",
    "toliss_airbus/lightcommands/LLandLightDown",
    "toliss_airbus/lightcommands/LLandLightUp",
    "toliss_airbus/lightcommands/NavLightDown",
    "toliss_airbus/lightcommands/NavLightUp",
    "toliss_airbus/lightcommands/NoseLightDown",
    "toliss_airbus/lightcommands/NoseLightUp",
    "toliss_airbus/lightcommands/RLandLightDown",
    "toliss_airbus/lightcommands/RLandLightUp",
    "toliss_airbus/lightcommands/StrobeLightDown",
    "toliss_airbus/lightcommands/StrobeLightUp",
    "toliss_airbus/lightcommands/TurnoffLightToggle",
];

/// The speed and heading windows' managed dot. This FCU has no heading dot
/// of its own, and its speed dot is only lit by the flight guidance, so a
/// dashed window also counts as managed: on ToLiss dashes never show without
/// the dot.
fn managed_dot(dot: f64, dashes: f64) -> bool {
    dot != 0. || dashes != 0.
}

/// `AirbusFBW/ATHRmode`: 0 off, 1 armed, 2 active. Hardware lights the A/THR
/// button for anything above 0, so the FCU's own light also counts as armed.
fn athr_mode(status: f64, light_on: f64) -> f64 {
    if status >= 1. {
        status.min(2.)
    } else if light_on != 0. {
        1.
    } else {
        0.
    }
}

/// ToLiss's ND range index (0 = 10 NM ... 5 = 320) from this FCU's
/// (0 = ZOOM, 1 = 10 NM ... 7 = 640).
fn toliss_range(nd_range: f64) -> f64 {
    (nd_range - 1.).max(0.)
}

/// The FCU's range scale as `afs_events.rs` counts detents on it: 0..4 are
/// the OANS zoom steps, 5 is 10 NM, 11 is 640.
fn range_scale(nd_range: f64, oans_range: f64) -> f64 {
    if nd_range <= 0. {
        oans_range.clamp(0., 4.)
    } else {
        nd_range + 4.
    }
}

/// Detents to turn the range knob from where it is to a ToLiss range index.
fn range_detents(nd_range: f64, oans_range: f64, toliss_index: f64) -> i32 {
    let target = toliss_index.round().clamp(0., 6.) + 5.;
    clamp_detents(target - range_scale(nd_range, oans_range))
}

/// Detents to turn the mode knob to a ToLiss ND mode (0 LS, 1 VOR, 2 NAV,
/// 3 ARC, 4 PLAN: the same numbers FlyByWire uses).
fn mode_detents(mode: f64, toliss_mode: f64) -> i32 {
    clamp_detents(toliss_mode.round().clamp(0., 4.) - mode.round())
}

fn clamp_detents(d: f64) -> i32 {
    (d.round() as i32).clamp(-MAX_DETENTS, MAX_DETENTS)
}

/// Whether a write of the state hardware wants (ToLiss toggles AP1, AP2,
/// HDG/TRK and METRIC ALT that way) asks for a push: only when it differs
/// from what the FCU shows.
fn wants_push(written: f64, shown: f64) -> bool {
    (written != 0.) != (shown != 0.)
}

/// ToLiss shows the flight path angle through
/// `sim/cockpit/autopilot/vertical_velocity` as degrees times 1000 while the
/// FCU is in TRK/FPA (0.6 degrees reads 600), and hardware steps it by 100
/// like a vertical speed. `xplane_mirror.rs` leaves that dial at 0 in FPA
/// mode.
fn fpa_as_toliss_vertical_velocity(fpa_deg: f64) -> f64 {
    fpa_deg * 1000.
}

/// Speed knob detents for a window value hardware wrote over the one shown:
/// 1 kt, or Mach 0.01. `None` when the change is too large to be a knob.
fn speed_detents(shown: f64, written: f64, mach: bool) -> Option<i32> {
    let (step, most) = if mach { (0.01, 0.3) } else { (1., 100.) };
    let change = written - shown;
    (change.abs() <= most).then(|| (change / step).round() as i32)
}

/// Heading knob detents, the short way round the compass.
fn heading_detents(shown: f64, written: f64) -> i32 {
    let mut change = (written - shown) % 360.;
    if change > 180. {
        change -= 360.;
    } else if change < -180. {
        change += 360.;
    }
    change.round() as i32
}

/// V/S knob detents: 100 ft/min, or 0.1 degree of flight path angle, which
/// ToLiss also shows as 100. `None` when the change is too large.
fn vertical_detents(shown: f64, written: f64) -> Option<i32> {
    let change = written - shown;
    (change.abs() <= 6000.).then(|| (change / 100.).round() as i32)
}

/// Baro knob detents for an altimeter setting (inHg) hardware wrote over the
/// one shown: 0.01 inHg, or 1 hPa when the panel is set to hPa. `None` when
/// the change is too large to be a knob.
fn baro_detents(shown_inhg: f64, written_inhg: f64, panel_in_inhg: bool) -> Option<i32> {
    let change = written_inhg - shown_inhg;
    if !change.is_finite() || change.abs() > 3. {
        return None;
    }
    let detents = if panel_in_inhg { change / 0.01 } else { change * HPA_PER_INHG };
    Some((detents.round() as i32).clamp(-100, 100))
}

/// An altitude hardware wrote, if it is one the FCU can take.
fn altitude_target(written: f64) -> Option<f64> {
    (written.is_finite() && (0. ..=50_000.).contains(&written)).then(|| written.round())
}

/// Whether an aircraft name already starts the way miniCOCKPIT looks for.
fn name_recognised(name: &str) -> bool {
    name.len() >= MINICOCKPIT_NAME.len() && name.as_bytes()[..MINICOCKPIT_NAME.len()].eq_ignore_ascii_case(MINICOCKPIT_NAME.as_bytes())
}

/// The name miniCOCKPIT recognises: its prefix, then the aircraft's own name.
fn recognised_name(own: &str) -> String {
    if own.is_empty() {
        MINICOCKPIT_NAME.to_owned()
    } else {
        format!("{MINICOCKPIT_NAME} profile: {own}")
    }
}

/// A value hardware asked for by writing a dataref, held until the FCU has
/// had time to follow the pushes it was turned into.
#[derive(Default)]
struct Requested {
    want: Option<f64>,
    holdoff: f64,
}

impl Requested {
    /// Take this tick's write, and give the value to act on once the last
    /// action has settled.
    fn poll(&mut self, value: Value, delta: f64) -> Option<f64> {
        if let Some(v) = published::take(value) {
            self.want = Some(v);
        }
        self.holdoff = (self.holdoff - delta.max(0.)).max(0.);
        if self.holdoff > 0. {
            return None;
        }
        self.want.take()
    }

    fn acted(&mut self) {
        self.holdoff = WRITE_HOLDOFF_S;
    }
}

/// One of X-Plane's autopilot dials, which `xplane_mirror.rs` writes from
/// the FCU and hardware writes a new window value into.
#[derive(Default)]
struct Dial {
    dataref: Option<DataRef>,
    /// What the dial held when this module last looked, after the mirror.
    shown: Option<f64>,
    /// The value hardware wrote, kept on the dial until the FCU shows it (or
    /// the time left runs out), so a second write made before the FCU has
    /// followed the first still counts from the right value.
    held: Option<(f64, f64)>,
}

impl Dial {
    fn new(xplm: &Xplm, name: &str) -> Self {
        Self { dataref: xplm.find(name), shown: None, held: None }
    }

    /// (value last shown, value now) when something other than this plugin
    /// has written the dial since [`Dial::settle`].
    fn written(&self, xplm: &Xplm) -> Option<(f64, f64)> {
        let now = xplm.get_f(self.dataref?) as f64;
        let shown = self.shown?;
        ((now - shown).abs() > 1e-4).then_some((shown, now))
    }

    fn hold(&mut self, value: f64) {
        self.held = Some((value, DIAL_HOLD_S));
    }

    fn forget(&mut self) {
        self.shown = None;
        self.held = None;
    }

    /// After the mirror has written the FCU's value: put a held value back
    /// until the FCU agrees with it, and remember what the dial shows.
    fn settle(&mut self, xplm: &Xplm, delta: f64) {
        let Some(d) = self.dataref else { return };
        if let Some((value, left)) = self.held {
            let left = left - delta.max(0.);
            let fcu = xplm.get_f(d) as f64;
            if left <= 0. || (fcu - value).abs() < 1e-3 {
                self.held = None;
            } else {
                xplm.set_f(d, value as f32);
                self.held = Some((value, left));
            }
        }
        self.shown = Some(xplm.get_f(d) as f64);
    }
}

/// X-Plane's autopilot dials as hardware writes them. See the module doc.
struct Dials {
    speed: Dial,
    heading: Dial,
    altitude: Dial,
    vertical: Dial,
    is_mach: Option<DataRef>,
    mach_shown: Option<bool>,
    mach_holdoff: f64,
}

impl Dials {
    fn new(xplm: &Xplm) -> Self {
        Self {
            speed: Dial::new(xplm, "sim/cockpit2/autopilot/airspeed_dial_kts_mach"),
            heading: Dial::new(xplm, "sim/cockpit2/autopilot/heading_dial_deg_mag_pilot"),
            altitude: Dial::new(xplm, "sim/cockpit2/autopilot/altitude_dial_ft"),
            vertical: Dial::new(xplm, "sim/cockpit2/autopilot/vvi_dial_fpm"),
            is_mach: xplm.find("sim/cockpit2/autopilot/airspeed_is_mach"),
            mach_shown: None,
            mach_holdoff: 0.,
        }
    }

    /// Before the mirror overwrites them: turn what hardware wrote into FCU
    /// inputs. `panel_active` is the AFS control panel being powered and not
    /// backed up; without it the writes are dropped.
    fn take_writes(&mut self, xplm: &Xplm, panel_active: bool, delta: f64) {
        self.mach_holdoff = (self.mach_holdoff - delta.max(0.)).max(0.);
        let mach = self.is_mach.map(|d| xplm.get_i(d) != 0);
        let mach_written = matches!((mach, self.mach_shown), (Some(now), Some(shown)) if now != shown);
        if mach_written {
            // The window's unit is changing: what the speed dial holds is
            // not a knob turn.
            self.speed.forget();
            if panel_active && self.mach_holdoff <= 0. {
                crate::diag::event("toliss-compat", "airspeed_is_mach written: SPD/MACH push");
                afs_events::send_from_panel(Event::FcuSpdMachTogglePush);
                self.mach_holdoff = WRITE_HOLDOFF_S;
            }
        }
        if !panel_active {
            return;
        }
        if let Some((shown, now)) = self.speed.written(xplm) {
            if let Some(detents) = speed_detents(shown, now, mach.unwrap_or(false)) {
                afs_events::turn_from_panel(0, detents);
                self.speed.hold(now);
            }
        }
        if let Some((shown, now)) = self.heading.written(xplm) {
            afs_events::turn_from_panel(1, heading_detents(shown, now));
            self.heading.hold(now);
        }
        if let Some((_, now)) = self.altitude.written(xplm) {
            if let Some(target) = altitude_target(now) {
                crate::diag::event("toliss-compat", &format!("altitude dial written: FCU altitude set {target}"));
                afs_events::send_from_panel(Event::FcuAltSet(target));
                self.altitude.hold(now);
            }
        }
        if let Some((shown, now)) = self.vertical.written(xplm) {
            if let Some(detents) = vertical_detents(shown, now) {
                afs_events::turn_from_panel(3, detents);
                self.vertical.hold(now);
            }
        }
    }

    /// After the mirror: remember what the dials show.
    fn settle(&mut self, xplm: &Xplm, delta: f64) {
        for dial in [&mut self.speed, &mut self.heading, &mut self.altitude, &mut self.vertical] {
            dial.settle(xplm, delta);
        }
        self.mach_shown = self.is_mach.map(|d| xplm.get_i(d) != 0);
    }
}

/// X-Plane's name for the loaded aircraft, checked once against what
/// miniCOCKPIT's plugin looks for. See the module doc.
struct AircraftName {
    dataref: Option<DataRef>,
    until_check: f64,
    reported: bool,
}

impl AircraftName {
    fn new(xplm: &Xplm) -> Self {
        Self { dataref: xplm.find("sim/aircraft/view/acf_ui_name"), until_check: NAME_CHECK_S, reported: false }
    }

    fn update(&mut self, xplm: &Xplm, delta: f64) {
        if self.reported {
            return;
        }
        self.until_check -= delta.max(0.);
        if self.until_check > 0. {
            return;
        }
        self.reported = true;
        let Some(d) = self.dataref else { return };
        let name = xplm.get_text(d, 260);
        if name_recognised(&name) {
            crate::log(&format!("toliss compat: aircraft name \"{name}\": miniCOCKPIT will load its ToLiss A340 profile"));
        } else {
            crate::log(&format!(
                "toliss compat: aircraft name \"{name}\": miniCOCKPIT will not recognise the aircraft until the .acf's name is \"{}\" (tools/minicockpit_name.ps1)",
                recognised_name(&name)
            ));
        }
    }
}

/// One side's EFIS control panel.
struct Efis {
    /// `L` or `R` in FlyByWire's names.
    side: &'static str,
    baro_std: Value,
    baro_unit: Value,
    ls_on: Value,
    filters: [(Value, &'static str); 5],
    terrain: Value,
    terrain_requested: Requested,
    nd_mode: Value,
    nd_range: Value,
    mode_requested: Requested,
    range_requested: Requested,
}

struct Inner {
    _published: Published,
    fcu_avail: Value,
    annun_mode: Value,
    spd_managed: Value,
    spd_dashed: Value,
    hdg_managed: Value,
    hdg_dashed: Value,
    alt_managed: Value,
    vs_dashed: Value,
    hdg_trk_mode: Value,
    hdg_trk_requested: Requested,
    metric_alt: Value,
    metric_alt_on: bool,
    metric_alt_requested: Requested,
    vertical_mode: Value,
    ap_engage: [Value; 2],
    ap_requested: [Requested; 2],
    athr_mode: Value,
    loc_illuminated: Value,
    appr_illuminated: Value,
    exped_illuminated: Value,
    alt_100_1000: Value,
    fd_engage: [Value; 2],
    altitude_reference: Value,
    ata31: [Value; 2],
    efis: [Efis; 2],
    commands: Vec<(Command, Event)>,
    dials: Dials,
    /// X-Plane's captain and first officer altimeter settings.
    baro: [Dial; 2],
    name: Option<AircraftName>,
}

/// The ToLiss interface, or nothing when the preference turns it off.
pub struct TolissCompat {
    inner: Option<Inner>,
}

fn v(vars: &mut Vars, name: impl Into<String>) -> f64 {
    let id = vars.get(name.into());
    vars.read(&id)
}

fn write(vars: &mut Vars, name: impl Into<String>, value: f64) {
    let id = vars.get(name.into());
    SimulatorReaderWriter::write(vars, &id, value);
}

impl TolissCompat {
    pub fn new(xplm: &Xplm) -> Self {
        let prefs = crate::user_prefs::get();
        if !prefs.toliss_compat {
            crate::log("toliss compat: off (tolissHardwareCompat is false); no AirbusFBW datarefs registered");
            return Self { inner: None };
        }
        let inner = Inner::new(xplm, prefs.minicockpit_name);
        crate::log(&format!(
            "toliss compat: AirbusFBW/toliss_airbus FCU and EFIS interface registered ({} commands) for miniCOCKPIT, WINWING and other ToLiss-profile hardware",
            inner.commands.len()
        ));
        Self { inner: Some(inner) }
    }

    /// Once a tick, before `afs_events::take` and before `lib.rs` writes the
    /// FCU's baro settings into X-Plane's altimeters: an altimeter setting
    /// found there that the plugin did not write is the hardware's baro knob.
    pub fn before_baro(&mut self, vars: &mut Vars, xplm: &Xplm) {
        let Some(inner) = &mut self.inner else { return };
        for (i, (dial, side)) in inner.baro.iter_mut().zip(["L", "R"]).enumerate() {
            let Some((shown, now)) = dial.written(xplm) else { continue };
            let in_inhg = v(vars, format!("A32NX_FCU_EFIS_{side}_BARO_IS_INHG")) != 0.;
            if let Some(detents) = baro_detents(shown, now, in_inhg) {
                if detents != 0 {
                    crate::diag::event("toliss-compat", &format!("altimeter setting {side} written {now:.2}: {detents} baro detent(s)"));
                    afs_events::send_from_panel(Event::FcuEfisBaroTurn(i, detents as i8));
                }
                dial.hold(now);
            }
        }
    }

    /// Right after `lib.rs` has written the FCU's baro settings.
    pub fn after_baro(&mut self, xplm: &Xplm, delta: f64) {
        if let Some(inner) = &mut self.inner {
            for dial in &mut inner.baro {
                dial.settle(xplm, delta);
            }
        }
    }

    /// Once a tick, after the systems tick and just before
    /// `xplane_mirror::update` overwrites X-Plane's autopilot dials: take
    /// what hardware wrote into them.
    pub fn before_mirror(&mut self, vars: &mut Vars, xplm: &Xplm, delta: f64) {
        if let Some(inner) = &mut self.inner {
            let panel_active = v(vars, "A32NX_FCU_AFS_CP_ACTIVE") != 0.;
            inner.dials.take_writes(xplm, panel_active, delta);
        }
    }

    /// Once a tick, after `xplane_mirror::update`.
    pub fn update(&mut self, vars: &mut Vars, xplm: &Xplm, delta: f64) {
        if let Some(inner) = &mut self.inner {
            inner.update(vars, xplm, delta);
        }
    }
}

impl Inner {
    fn new(xplm: &Xplm, minicockpit_name: bool) -> Self {
        let mut p = Published::default();
        let ro = |p: &mut Published, name: &str| p.number(name, 0., false);
        let rw = |p: &mut Published, name: &str| p.number(name, 0., true);

        let mut commands = Vec::new();
        {
            let mut cmd = |p: &mut Published, name: &str, what: &str, event: Event| {
                commands.push((p.command(name, &format!("ToLiss-compatible: {what}")), event));
            };
            cmd(&mut p, "AirbusFBW/PushSPDSel", "push the FCU speed knob", Event::FcuSpdPush);
            cmd(&mut p, "AirbusFBW/PullSPDSel", "pull the FCU speed knob", Event::FcuSpdPull);
            cmd(&mut p, "AirbusFBW/PushHDGSel", "push the FCU heading knob", Event::FcuHdgPush);
            cmd(&mut p, "AirbusFBW/PullHDGSel", "pull the FCU heading knob", Event::FcuHdgPull);
            cmd(&mut p, "AirbusFBW/PushAltitude", "push the FCU altitude knob", Event::FcuAltPush);
            cmd(&mut p, "AirbusFBW/PullAltitude", "pull the FCU altitude knob", Event::FcuAltPull);
            cmd(&mut p, "AirbusFBW/PushVSSel", "push the FCU V/S knob", Event::FcuVsPush);
            cmd(&mut p, "AirbusFBW/PullVSSel", "pull the FCU V/S knob", Event::FcuVsPull);
            cmd(&mut p, "AirbusFBW/LOCbutton", "FCU LOC pushbutton", Event::FcuLocPush);
            cmd(&mut p, "AirbusFBW/APPRbutton", "FCU APPR pushbutton", Event::FcuApprPush);
            cmd(&mut p, "AirbusFBW/ATHRbutton", "FCU A/THR pushbutton", Event::FcuAthrPush);
            cmd(&mut p, "AirbusFBW/PushButtonAltitude", "FCU ALT pushbutton", Event::FcuAltButtonPush);
            cmd(&mut p, "AirbusFBW/EXPEDbutton", "FCU ALT pushbutton (EXPED on the A320)", Event::FcuAltButtonPush);
            cmd(&mut p, "toliss_airbus/ap1_push", "FCU AP1 pushbutton", Event::FcuAp1Push);
            cmd(&mut p, "toliss_airbus/ap2_push", "FCU AP2 pushbutton", Event::FcuAp2Push);
            cmd(&mut p, "toliss_airbus/fd1_push", "FCU FD pushbutton", Event::FcuFdPush);
            cmd(&mut p, "toliss_airbus/fd2_push", "FCU FD pushbutton", Event::FcuFdPush);
            cmd(&mut p, "toliss_airbus/hdgtrk_button_push", "FCU HDG-V/S / TRK-FPA pushbutton", Event::FcuTrkFpaTogglePush);
            cmd(&mut p, "toliss_airbus/ias_mach_button_push", "FCU SPD/MACH pushbutton", Event::FcuSpdMachTogglePush);
            cmd(&mut p, "toliss_airbus/metric_alt_button_push", "FCU METRIC ALT pushbutton", Event::FcuMetricAltTogglePush);
            for (side, who, disp) in [(0, "capt", "Capt"), (1, "copilot", "Co")] {
                cmd(&mut p, &format!("toliss_airbus/{who}_baro_push"), "EFIS baro knob push", Event::FcuEfisBaroPush(side));
                cmd(&mut p, &format!("toliss_airbus/{who}_baro_pull"), "EFIS baro knob pull (STD)", Event::FcuEfisBaroPull(side));
                for (suffix, button) in [
                    ("LSButtonPush", EfisButton::Ls),
                    ("CstrPushButton", EfisButton::Cstr),
                    ("WptPushButton", EfisButton::Wpt),
                    ("VorDPushButton", EfisButton::Vord),
                    ("NdbPushButton", EfisButton::Ndb),
                    ("ArptPushButton", EfisButton::Arpt),
                ] {
                    cmd(&mut p, &format!("toliss_airbus/dispcommands/{disp}{suffix}"), "EFIS control panel pushbutton", Event::FcuEfisButton(side, button));
                }
            }
        }
        for name in PLACEHOLDER_COMMANDS {
            p.command(name, "ToLiss-compatible: not connected on this aircraft");
        }

        let efis = [("L", "Capt", "1"), ("R", "FO", "2")].map(|(side, who, nd)| Efis {
            side,
            baro_std: ro(&mut p, &format!("AirbusFBW/BaroStd{who}")),
            baro_unit: rw(&mut p, &format!("AirbusFBW/BaroUnit{who}")),
            ls_on: ro(&mut p, &format!("AirbusFBW/ILSon{who}")),
            filters: [("CSTR", "CSTR"), ("WPT", "WPT"), ("VORD", "VORD"), ("NDB", "NDB"), ("ARPT", "ARPT")]
                .map(|(toliss, light)| (ro(&mut p, &format!("AirbusFBW/NDShow{toliss}{who}")), light)),
            terrain: rw(&mut p, &format!("AirbusFBW/TerrainSelectedND{nd}")),
            terrain_requested: Requested::default(),
            nd_mode: rw(&mut p, &format!("AirbusFBW/NDmode{who}")),
            nd_range: rw(&mut p, &format!("AirbusFBW/NDrange{who}")),
            mode_requested: Requested::default(),
            range_requested: Requested::default(),
        });

        let rheostats = p.numbers("AirbusFBW/SupplLightLevelRehostats", 2);
        published::set_at(rheostats, 0, 1.);
        published::set_at(rheostats, 1, 1.);
        for (name, len) in PLACEHOLDERS {
            if len == 0 {
                p.number(name, 0., true);
            } else {
                p.numbers(name, len);
            }
        }
        for name in PLACEHOLDER_ARRAYS {
            p.numbers(name, 1);
        }

        Self {
            fcu_avail: ro(&mut p, "AirbusFBW/FCUAvail"),
            annun_mode: p.number("AirbusFBW/AnnunMode", 1., false),
            spd_managed: ro(&mut p, "AirbusFBW/SPDmanaged"),
            spd_dashed: ro(&mut p, "AirbusFBW/SPDdashed"),
            hdg_managed: ro(&mut p, "AirbusFBW/HDGmanaged"),
            hdg_dashed: ro(&mut p, "AirbusFBW/HDGdashed"),
            alt_managed: ro(&mut p, "AirbusFBW/ALTmanaged"),
            vs_dashed: ro(&mut p, "AirbusFBW/VSdashed"),
            hdg_trk_mode: rw(&mut p, "AirbusFBW/HDGTRKmode"),
            hdg_trk_requested: Requested::default(),
            metric_alt: rw(&mut p, "AirbusFBW/MetricAlt"),
            metric_alt_on: false,
            metric_alt_requested: Requested::default(),
            vertical_mode: ro(&mut p, "AirbusFBW/APVerticalMode"),
            ap_engage: [rw(&mut p, "AirbusFBW/AP1Engage"), rw(&mut p, "AirbusFBW/AP2Engage")],
            ap_requested: Default::default(),
            athr_mode: ro(&mut p, "AirbusFBW/ATHRmode"),
            loc_illuminated: ro(&mut p, "AirbusFBW/LOCilluminated"),
            appr_illuminated: ro(&mut p, "AirbusFBW/APPRilluminated"),
            exped_illuminated: ro(&mut p, "AirbusFBW/EXPEDilluminated"),
            alt_100_1000: rw(&mut p, "AirbusFBW/ALT100_1000"),
            fd_engage: [ro(&mut p, "AirbusFBW/FD1Engage"), ro(&mut p, "AirbusFBW/FD2Engage")],
            altitude_reference: ro(&mut p, "toliss_airbus/pfdoutputs/general/ap_altitude_reference"),
            ata31: [p.numbers("AirbusFBW/OHPLightsATA31", ATA31_LEN), p.numbers("AirbusFBW/OHPLightsATA31_Raw", ATA31_LEN)],
            efis,
            commands,
            dials: Dials::new(xplm),
            baro: ["pilot", "copilot"].map(|who| Dial::new(xplm, &format!("sim/cockpit2/gauges/actuators/barometer_setting_in_hg_{who}"))),
            name: minicockpit_name.then(|| AircraftName::new(xplm)),
            _published: p,
        }
    }

    fn update(&mut self, vars: &mut Vars, xplm: &Xplm, delta: f64) {
        if let Some(name) = &mut self.name {
            name.update(xplm, delta);
        }

        // -- In: pushbuttons and knob pushes --------------------------------
        for (command, event) in &self.commands {
            for _ in 0..published::presses(*command) {
                crate::diag::event("toliss-compat", &format!("{event:?}"));
                if *event == Event::FcuMetricAltTogglePush {
                    self.metric_alt_on = !self.metric_alt_on;
                }
                afs_events::send_from_panel(*event);
            }
        }

        // -- In: AP1/AP2 by write -------------------------------------------
        let ap_lights = [v(vars, "A32NX_FCU_AP_1_LIGHT_ON"), v(vars, "A32NX_FCU_AP_2_LIGHT_ON")];
        for (i, event) in [Event::FcuAp1Push, Event::FcuAp2Push].into_iter().enumerate() {
            if let Some(written) = self.ap_requested[i].poll(self.ap_engage[i], delta) {
                if wants_push(written, ap_lights[i]) {
                    crate::diag::event("toliss-compat", &format!("AP{}Engage written {written}: {event:?}", i + 1));
                    afs_events::send_from_panel(event);
                    self.ap_requested[i].acted();
                }
            }
            published::set(self.ap_engage[i], ap_lights[i]);
        }

        // -- In: HDG-V/S / TRK-FPA and METRIC ALT by write --------------------
        let trk_fpa = v(vars, "A32NX_FCU_AFS_DISPLAY_TRK_FPA_MODE");
        if let Some(written) = self.hdg_trk_requested.poll(self.hdg_trk_mode, delta) {
            if wants_push(written, trk_fpa) {
                crate::diag::event("toliss-compat", &format!("HDGTRKmode written {written}: TRK/FPA push"));
                afs_events::send_from_panel(Event::FcuTrkFpaTogglePush);
                self.hdg_trk_requested.acted();
            }
        }
        if let Some(written) = self.metric_alt_requested.poll(self.metric_alt, delta) {
            if wants_push(written, self.metric_alt_on as u8 as f64) {
                crate::diag::event("toliss-compat", &format!("MetricAlt written {written}: METRIC ALT push"));
                afs_events::send_from_panel(Event::FcuMetricAltTogglePush);
                self.metric_alt_on = !self.metric_alt_on;
                self.metric_alt_requested.acted();
            }
        }
        published::set(self.metric_alt, self.metric_alt_on as u8 as f64);

        // -- In: the altitude knob's 100/1000 selector by write --------------
        if let Some(written) = published::take(self.alt_100_1000) {
            write(vars, "A32NX_FCU_ALT_INCREMENT_1000", (written != 0.) as u8 as f64);
        }
        published::set(self.alt_100_1000, v(vars, "A32NX_FCU_ALT_INCREMENT_1000"));

        // -- Out: the FCU ------------------------------------------------------
        let spd_dashes = v(vars, "A32NX_FCU_AFS_DISPLAY_SPD_MACH_DASHES");
        let hdg_dashes = v(vars, "A32NX_FCU_AFS_DISPLAY_HDG_TRK_DASHES");
        let vs_dashes = v(vars, "A32NX_FCU_AFS_DISPLAY_VS_FPA_DASHES");
        let alt_light = v(vars, "A32NX_FCU_ALT_LIGHT_ON");
        let fd_light = v(vars, "A32NX_FCU_FD_LIGHT_ON");
        let b = |x: bool| x as u8 as f64;
        published::set(self.fcu_avail, b(v(vars, "A32NX_FCU_AFS_CP_ACTIVE") != 0.));
        published::set(self.annun_mode, 1.);
        published::set(self.spd_dashed, b(spd_dashes != 0.));
        published::set(self.spd_managed, b(managed_dot(v(vars, "A32NX_FCU_SPD_MANAGED_DOT"), spd_dashes)));
        published::set(self.hdg_dashed, b(hdg_dashes != 0.));
        published::set(self.hdg_managed, b(managed_dot(v(vars, "A32NX_FCU_HDG_MANAGED_DOT"), hdg_dashes)));
        published::set(self.alt_managed, b(v(vars, "A32NX_FCU_ALT_MANAGED") != 0.));
        published::set(self.vs_dashed, b(vs_dashes != 0.));
        published::set(self.hdg_trk_mode, b(trk_fpa != 0.));
        published::set(self.vertical_mode, if alt_light != 0. { VERTICAL_MODE_ALT } else { 0. });
        published::set(self.athr_mode, athr_mode(v(vars, "A32NX_AUTOTHRUST_STATUS"), v(vars, "A32NX_FCU_ATHR_LIGHT_ON")));
        published::set(self.loc_illuminated, b(v(vars, "A32NX_FCU_LOC_LIGHT_ON") != 0.));
        published::set(self.appr_illuminated, b(v(vars, "A32NX_FCU_APPR_LIGHT_ON") != 0.));
        published::set(self.exped_illuminated, b(alt_light != 0.));
        for value in self.ata31 {
            published::set_at(value, ATA31_ALT_LIGHT, b(alt_light != 0.));
        }
        for value in self.fd_engage {
            published::set(value, b(fd_light != 0.));
        }
        published::set(self.altitude_reference, v(vars, "A32NX_FCU_AFS_DISPLAY_ALT_VALUE"));
        if trk_fpa != 0. && vs_dashes == 0. {
            if let Some(d) = self.dials.vertical.dataref {
                xplm.set_f(d, fpa_as_toliss_vertical_velocity(v(vars, "A32NX_FCU_AFS_DISPLAY_VS_FPA_VALUE")) as f32);
            }
        }
        // The dials now hold the FCU's values (the mirror's, and the flight
        // path angle above): from here on, anything else in them is a write.
        self.dials.settle(xplm, delta);

        // -- The EFIS control panels -----------------------------------------
        for (i, e) in self.efis.iter_mut().enumerate() {
            let s = e.side;
            let nd_mode = v(vars, format!("A32NX_EFIS_{s}_ND_MODE"));
            let nd_range = v(vars, format!("A32NX_EFIS_{s}_ND_RANGE"));
            let terrain = v(vars, format!("A32NX_FCU_EFIS_{s}_TERR_LIGHT_ON"));
            if let Some(want) = e.mode_requested.poll(e.nd_mode, delta) {
                let detents = mode_detents(nd_mode, want);
                for _ in 0..detents.abs() {
                    afs_events::send_from_panel(Event::FcuEfisModeTurn(i, detents.signum() as i8));
                }
                if detents != 0 {
                    crate::diag::event("toliss-compat", &format!("NDmode {s} written {want}: {detents} detent(s)"));
                    e.mode_requested.acted();
                }
            }
            if let Some(want) = e.range_requested.poll(e.nd_range, delta) {
                let detents = range_detents(nd_range, v(vars, format!("A32NX_EFIS_{s}_OANS_RANGE")), want);
                for _ in 0..detents.abs() {
                    afs_events::send_from_panel(Event::FcuEfisRangeTurn(i, detents.signum() as i8));
                }
                if detents != 0 {
                    crate::diag::event("toliss-compat", &format!("NDrange {s} written {want}: {detents} detent(s)"));
                    e.range_requested.acted();
                }
            }
            if let Some(written) = e.terrain_requested.poll(e.terrain, delta) {
                if wants_push(written, terrain) {
                    crate::diag::event("toliss-compat", &format!("TerrainSelectedND {s} written {written}: TERR push"));
                    afs_events::send_from_panel(Event::FcuEfisButton(i, EfisButton::Terr));
                    e.terrain_requested.acted();
                }
            }
            if let Some(written) = published::take(e.baro_unit) {
                // ToLiss: 0 inHg, 1 hPa.
                write(vars, format!("A32NX_FCU_EFIS_{s}_BARO_IS_INHG"), (written == 0.) as u8 as f64);
            }
            published::set(e.nd_mode, nd_mode);
            published::set(e.nd_range, toliss_range(nd_range));
            published::set(e.terrain, b(terrain != 0.));
            published::set(e.baro_unit, b(v(vars, format!("A32NX_FCU_EFIS_{s}_DISPLAY_BARO_IS_INHG")) == 0.));
            published::set(e.baro_std, b(v(vars, format!("A32NX_FCU_EFIS_{s}_DISPLAY_BARO_IS_STD")) != 0.));
            published::set(e.ls_on, b(v(vars, format!("A32NX_FCU_EFIS_{s}_LS_LIGHT_ON")) != 0.));
            for (value, light) in e.filters {
                published::set(value, b(v(vars, format!("A32NX_FCU_EFIS_{s}_{light}_LIGHT_ON")) != 0.));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_dashed_window_shows_its_managed_dot() {
        assert!(!managed_dot(0., 0.));
        assert!(managed_dot(1., 0.));
        assert!(managed_dot(0., 1.), "dashes without a dot never show on ToLiss hardware");
    }

    #[test]
    fn athr_mode_lights_the_button_whenever_the_fcu_does() {
        assert_eq!(athr_mode(0., 0.), 0.);
        assert_eq!(athr_mode(0., 1.), 1.);
        assert_eq!(athr_mode(1., 1.), 1.);
        assert_eq!(athr_mode(2., 1.), 2.);
        assert_eq!(athr_mode(3., 0.), 2., "ToLiss has no mode above 2");
    }

    #[test]
    fn nd_range_maps_between_the_two_scales() {
        assert_eq!(toliss_range(0.), 0., "ZOOM reads as 10 NM");
        assert_eq!(toliss_range(1.), 0.);
        assert_eq!(toliss_range(6.), 5.);
        // 10 NM -> 320 NM is five detents up.
        assert_eq!(range_detents(1., 4., 5.), 5);
        // 320 NM -> 10 NM is five down.
        assert_eq!(range_detents(6., 4., 0.), -5);
        // Already there.
        assert_eq!(range_detents(3., 4., 2.), 0);
        // From ZOOM at OANS step 2 up to 10 NM: steps 3, 4, then 10 NM.
        assert_eq!(range_detents(0., 2., 0.), 3);
    }

    #[test]
    fn nd_mode_turns_the_shortest_way_and_stays_in_range() {
        assert_eq!(mode_detents(2., 4.), 2);
        assert_eq!(mode_detents(3., 0.), -3);
        assert_eq!(mode_detents(1., 1.), 0);
        assert_eq!(mode_detents(0., 9.), 4, "a mode past PLAN is PLAN");
    }

    #[test]
    fn a_write_only_pushes_when_it_changes_the_state() {
        assert!(wants_push(1., 0.));
        assert!(wants_push(0., 1.));
        assert!(!wants_push(1., 1.));
        assert!(!wants_push(0., 0.));
    }

    #[test]
    fn a_repeated_write_is_held_off_then_acted_on_once() {
        let mut p = Published::default();
        let value = p.number("test/toliss_compat/requested", 0., true);
        let mut r = Requested::default();
        assert_eq!(r.poll(value, 0.02), None, "nothing written yet");
        published::write_named("test/toliss_compat/requested", 1.).unwrap();
        assert_eq!(r.poll(value, 0.02), Some(1.));
        r.acted();
        published::write_named("test/toliss_compat/requested", 1.).unwrap();
        assert_eq!(r.poll(value, 0.02), None, "inside the hold-off");
        assert_eq!(r.poll(value, WRITE_HOLDOFF_S), Some(1.), "the held write comes through once");
        assert_eq!(r.poll(value, 0.02), None);
    }

    #[test]
    fn flight_path_angle_uses_tolisss_scale() {
        assert_eq!(fpa_as_toliss_vertical_velocity(0.6), 600.);
        assert_eq!(fpa_as_toliss_vertical_velocity(-3.), -3000.);
    }

    #[test]
    fn a_speed_written_over_the_window_is_knob_detents() {
        assert_eq!(speed_detents(250., 251., false), Some(1));
        assert_eq!(speed_detents(250., 238., false), Some(-12));
        assert_eq!(speed_detents(0.84, 0.85, true), Some(1));
        assert_eq!(speed_detents(0.85, 0.80, true), Some(-5));
        assert_eq!(speed_detents(250., 0.78, false), None, "a change of unit is not a turn");
        assert_eq!(speed_detents(0.78, 250., true), None);
    }

    #[test]
    fn a_heading_written_over_the_window_turns_the_short_way() {
        assert_eq!(heading_detents(270., 271.), 1);
        assert_eq!(heading_detents(359., 2.), 3);
        assert_eq!(heading_detents(2., 358.), -4);
        assert_eq!(heading_detents(90., 100.), 10);
    }

    #[test]
    fn a_vertical_speed_written_over_the_window_is_knob_detents() {
        assert_eq!(vertical_detents(0., 100.), Some(1));
        assert_eq!(vertical_detents(-1500., -1800.), Some(-3));
        // Flight path angle, shown as degrees times 1000: 0.1 degree a detent.
        assert_eq!(vertical_detents(-3000., -2900.), Some(1));
        assert_eq!(vertical_detents(0., 20_000.), None);
    }

    #[test]
    fn an_altitude_written_over_the_window_is_set_as_it_is() {
        assert_eq!(altitude_target(36_000.), Some(36_000.));
        assert_eq!(altitude_target(4_999.6), Some(5_000.));
        assert_eq!(altitude_target(-200.), None);
        assert_eq!(altitude_target(f64::NAN), None);
    }

    #[test]
    fn an_altimeter_setting_written_over_the_window_is_baro_detents() {
        assert_eq!(baro_detents(29.92, 29.93, true), Some(1));
        assert_eq!(baro_detents(29.92, 29.82, true), Some(-10));
        // One hectopascal is 0.02953 inHg.
        assert_eq!(baro_detents(29.92, 29.92 + 1. / HPA_PER_INHG, false), Some(1));
        assert_eq!(baro_detents(29.92, 29.92 - 5. / HPA_PER_INHG, false), Some(-5));
        assert_eq!(baro_detents(29.92, 29.92, true), Some(0));
        assert_eq!(baro_detents(29.92, 0., true), None, "not a knob turn");
    }

    #[test]
    fn the_aircraft_name_is_given_minicockpits_prefix_once() {
        assert!(!name_recognised("FlyByWire A380X"));
        assert!(!name_recognised(""));
        let shown = recognised_name("FlyByWire A380X");
        assert_eq!(shown, "ToLiss Airbus A340-642 profile: FlyByWire A380X");
        assert!(name_recognised(&shown));
        assert!(name_recognised("toliss airbus a340-642"), "miniCOCKPIT compares without case");
        assert_eq!(recognised_name(""), "ToLiss Airbus A340-642");
    }

    #[test]
    fn a_dial_without_a_dataref_reports_no_write() {
        let dial = Dial::default();
        assert!(dial.written(&Xplm::dummy()).is_none());
    }
}
