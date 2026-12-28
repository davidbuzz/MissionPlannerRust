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

//! What a `ZedGraphControl` does with the mouse: its zoom, its pan, the stack each pushes onto,
//! and the context menu that walks the stack back - the one piece every graph here gets.
//!
//! Every `ZedGraphControl` in Mission Planner keeps ZedGraph's defaults for these. None sets
//! `IsEnableHZoom`, `IsEnableVZoom`, `IsEnableWheelZoom`, `IsEnableHPan`, `IsEnableVPan`,
//! `IsZoomOnMouseCenter`, `ZoomStepFraction`, `IsShowContextMenu` or `IsShowCopyMessage`, and the
//! one that sets anything of the kind is the FFT window's, whose `NewZedGraph` and Designer set
//! `IsShowPointValues` ([`Settings::POINT_VALUES`]). So on every graph:
//!
//! * a left drag with no key held draws a rectangle, and every axis is zoomed to what it covered
//!   once the button comes up - if it covered more than four pixels each way;
//! * Ctrl and a left drag, or a middle drag with no key, pans every axis with the pointer, and the
//!   ranges it started from go on the stack once, when the button comes up, if anything moved;
//! * each wheel event zooms every axis by a tenth about the middle of its range - towards the user
//!   out, away in - `IsZoomOnMouseCenter` being false;
//! * a second press of a double click starts neither (`e.Clicks > 1`): what a double click does
//!   is the screen's own - ZedGraph only raises `DoubleClickEvent` - and no Mission Planner graph
//!   zooms out on one;
//! * the context menu is Copy, Save Image As..., Show Point Values (ticked while on), the undo of
//!   the last step named for it (Un-Zoom or Un-Pan), Undo All Zoom/Pan - those two dimmed with
//!   nothing to undo - and Set Scale to Default. Mission Planner's ZedGraph builds Page Setup... and
//!   Print... and never adds them to the menu (their `Items.Add` is commented out), so neither is
//!   offered here either;
//! * Show Point Values shows the point nearest the pointer, within seven pixels.
//!
//! The scroll bars are hidden on every graph (`IsShowHScrollBar`, `IsShowVScrollBar` false), so
//! no step is ever a scroll and "Undo Scroll" is never shown.
//!
//! Each graph's own axes go through [`Axes`]: the x axis's ends, and every y axis's range in turn.
//! Automatic scaling - every axis fitted to the data, where a graph starts and where Set Scale to
//! Default returns it - is `None` here; the ranges a zoom, a pan or the stack set are `Some`.
//! `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.cs:89-244, 335-438, 754-845;
//! ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:393-617, 670-704, 839-1125, 1183-1374;
//! ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:98-219, 620-887;
//! ExtLibs/ZedGraph/ZedGraph/ZoomStateStack.cs:95-176; ExtLibs/ZedGraph/ZedGraph/ZoomState.cs;
//! ExtLibs/ZedGraph/ZedGraph/ZedGraphLocale.resx; Controls/fftui.cs:139`

use crate::Range;

/// `ZoomStepFraction`'s default: a wheel event changes each range by a tenth.
/// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.cs:219`
pub const ZOOM_STEP_FRACTION: f64 = 0.1;

/// A dragged rectangle must cover more than this many pixels each way to zoom, as
/// `HandleZoomFinish` accepts one.
/// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:1236-1239`
pub const DRAG_MINIMUM: f64 = 4.0;

/// `ZoomResolution`: a rectangle whose ends are closer than this on an axis is refused.
/// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:1230`
pub const ZOOM_RESOLUTION: f64 = 1e-300;

/// `GraphPane.Default.NearestTol`: how near, in pixels, a point must be to the pointer to be
/// shown. `// C#: ExtLibs/ZedGraph/ZedGraph/GraphPane.cs:194`
pub const NEAREST_TOLERANCE: f64 = 7.0;

/// `Scale.Default.TargetXSteps`: the major steps an axis is divided into.
/// `// C#: ExtLibs/ZedGraph/ZedGraph/Scale.cs:262`
pub const TARGET_STEPS: f64 = 7.0;

/// What a `ZedGraphControl` allows, as its properties hold it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Settings {
    /// `IsEnableHZoom`: the x axis zooms.
    pub h_zoom: bool,
    /// `IsEnableVZoom`: the y axes zoom.
    pub v_zoom: bool,
    /// `IsEnableWheelZoom`: the wheel zooms, with either of the two above.
    pub wheel_zoom: bool,
    /// `IsEnableHPan`: the x axis pans.
    pub h_pan: bool,
    /// `IsEnableVPan`: the y axes pan.
    pub v_pan: bool,
    /// `IsZoomOnMouseCenter`: the wheel zooms about the pointer rather than the middle.
    pub zoom_on_mouse_center: bool,
    /// `ZoomStepFraction`.
    pub zoom_step_fraction: f64,
    /// `IsShowPointValues`, as the control starts.
    pub show_point_values: bool,
    /// `IsShowContextMenu`.
    pub show_context_menu: bool,
    /// `IsShowCopyMessage`: Copy says "Image copied to clipboard".
    pub show_copy_message: bool,
}

impl Settings {
    /// ZedGraph's defaults, which every Mission Planner graph but the FFT window's keeps.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.cs:89-244`
    pub const ZEDGRAPH: Self = Self {
        h_zoom: true,
        v_zoom: true,
        wheel_zoom: true,
        h_pan: true,
        v_pan: true,
        zoom_on_mouse_center: false,
        zoom_step_fraction: ZOOM_STEP_FRACTION,
        show_point_values: false,
        show_context_menu: true,
        show_copy_message: true,
    };

    /// The FFT window's: ZedGraph's, with `IsShowPointValues = true`.
    /// `// C#: Controls/fftui.cs:139; Controls/fftui.Designer.cs:54`
    pub const POINT_VALUES: Self = Self {
        show_point_values: true,
        ..Self::ZEDGRAPH
    };
}

impl Default for Settings {
    fn default() -> Self {
        Self::ZEDGRAPH
    }
}

/// A graph's axes as a zoom sees them.
pub trait Axes: Clone + PartialEq {
    /// The x axis's ends, least first.
    fn x(&self) -> (f64, f64);
    /// Sets the x axis's ends.
    fn set_x(&mut self, x: (f64, f64));
    /// Every y axis's range in turn - `YAxisList`, then `Y2AxisList` - for a change made to each.
    fn each_y(&mut self, change: &mut dyn FnMut(&mut Range));
}

/// An x axis and its y axes, for a graph that has nothing more.
#[derive(Debug, Clone, PartialEq)]
pub struct Plain {
    /// The x axis's ends.
    pub x: (f64, f64),
    /// Each y axis's range.
    pub y: Vec<Range>,
}

impl Plain {
    /// One x axis and one y axis.
    #[must_use]
    pub fn new(x: (f64, f64), y: Range) -> Self {
        Self { x, y: vec![y] }
    }

    /// The first y axis's range.
    #[must_use]
    pub fn y_axis(&self) -> Option<Range> {
        self.y.first().copied()
    }
}

impl Axes for Plain {
    fn x(&self) -> (f64, f64) {
        self.x
    }

    fn set_x(&mut self, x: (f64, f64)) {
        self.x = x;
    }

    fn each_y(&mut self, change: &mut dyn FnMut(&mut Range)) {
        for range in &mut self.y {
            change(range);
        }
    }
}

/// What pushed a state onto the zoom stack: `ZoomState.StateType`, less `Scroll`, which only the
/// hidden scroll bars push.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// A rectangle dragged, or Set Scale to Default.
    Zoom,
    /// The wheel.
    WheelZoom,
    /// A pan.
    Pan,
}

impl Kind {
    /// The context menu's first undo item, named for what it undoes.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:158-187;
    /// ExtLibs/ZedGraph/ZedGraph/ZedGraphLocale.resx`
    #[must_use]
    pub const fn undo_text(self) -> &'static str {
        match self {
            Self::Zoom | Self::WheelZoom => UNZOOM,
            Self::Pan => "Un-Pan",
        }
    }
}

/// `unzoom`, the undo item's text with nothing to undo or a zoom on top.
const UNZOOM: &str = "Un-Zoom";

/// A mouse button.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Button {
    /// `MouseButtons.Left`.
    Left,
    /// `MouseButtons.Middle`.
    Middle,
    /// `MouseButtons.Right`.
    Right,
}

/// The modifier keys held, `Control.ModifierKeys`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Keys {
    /// Ctrl.
    pub control: bool,
    /// Shift.
    pub shift: bool,
    /// Alt.
    pub alt: bool,
}

impl Keys {
    /// `Keys.None`.
    #[must_use]
    pub const fn none(self) -> bool {
        !self.control && !self.shift && !self.alt
    }

    /// `Keys.Control`, and nothing else with it: `ModifierKeys == Keys.Control`.
    #[must_use]
    pub const fn control_only(self) -> bool {
        self.control && !self.shift && !self.alt
    }
}

/// What a press on the chart starts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Gesture {
    /// A pan: `_panButtons` (left) with `_panModifierKeys` (Ctrl), or `_panButtons2` (middle)
    /// with `_panModifierKeys2` (none).
    Pan,
    /// A rectangle: `_zoomButtons` (left) with `_zoomModifierKeys` (none). `_zoomButtons2` is
    /// `MouseButtons.None`, so there is no second.
    Zoom,
}

/// `ZedGraphControl_MouseDown`: what a press starts, the pan tried before the zoom. The keys
/// must be exactly the ones named - Ctrl and Shift with the left button is neither. A link
/// (Alt and the left button), a selection and a point edit are off on every graph.
/// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:455-480;
/// ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.cs:335-438`
#[must_use]
pub const fn gesture(settings: &Settings, button: Button, keys: Keys) -> Option<Gesture> {
    let pan = (matches!(button, Button::Left) && keys.control_only())
        || (matches!(button, Button::Middle) && keys.none());
    let zoom = matches!(button, Button::Left) && keys.none();
    if (settings.h_pan || settings.v_pan) && pan {
        Some(Gesture::Pan)
    } else if (settings.h_zoom || settings.v_zoom) && zoom {
        Some(Gesture::Zoom)
    } else {
        None
    }
}

/// `Scale.CalcStepSize`: the range over the target steps, rounded to 1, 2 or 5 times a power of
/// ten - an axis's major step when ZedGraph picks it.
/// `// C#: ExtLibs/ZedGraph/ZedGraph/Scale.cs:2577-2598`
#[must_use]
pub fn step_size(range: f64, target_steps: f64) -> f64 {
    let temp_step = range / target_steps;
    let mag = temp_step.log10().floor();
    let mag_pow = 10f64.powf(mag);
    // `(int)(tempStep / magPow + .5)`: towards zero.
    let mut mag_msd = (temp_step / mag_pow + 0.5).trunc();
    if mag_msd > 5.0 {
        mag_msd = 10.0;
    } else if mag_msd > 2.0 {
        mag_msd = 5.0;
    } else if mag_msd > 1.0 {
        mag_msd = 2.0;
    }
    mag_msd * mag_pow
}

/// The rolling timer of the flight screen's tuning graph and the Raw Sensor window's: once the
/// newest time is past one major step short of the x axis's right-hand end, the axis is put back
/// on the window that follows it. So a zoom or a pan of the x axis lasts until the next tick
/// that finds the time there - at once, for any range shown up to now - while the y axes stay
/// as the zoom left them.
/// `// C#: GCSViews/FlightData.cs:5454-5461; Controls/RAW_Sensor.cs:115-122`
#[must_use]
pub fn rolls(x: (f64, f64), time: f64) -> bool {
    time > x.1 - step_size(x.1 - x.0, TARGET_STEPS)
}

/// A graph's zoom: the ranges shown, if the user has chosen any, and how to get back.
#[derive(Debug, Clone, PartialEq)]
pub struct Zoom<A> {
    /// What the control allows.
    settings: Settings,
    /// The ranges shown, or `None` for automatic.
    current: Option<A>,
    /// `ZoomStack`: what each step replaced, the latest last.
    stack: Vec<(Option<A>, Kind)>,
    /// A pan under way: the ranges it started from (`ZoomStateSave`), and the pointer's last
    /// place, `_dragStartPt`.
    panning: Option<(Option<A>, (f64, f64))>,
}

impl<A> Default for Zoom<A> {
    fn default() -> Self {
        Self::new(Settings::ZEDGRAPH)
    }
}

impl<A> Zoom<A> {
    /// A graph that has not been zoomed, allowing what `settings` allows.
    #[must_use]
    pub const fn new(settings: Settings) -> Self {
        Self {
            settings,
            current: None,
            stack: Vec::new(),
            panning: None,
        }
    }

    /// What the control allows.
    #[must_use]
    pub const fn settings(&self) -> &Settings {
        &self.settings
    }

    /// Whether the user has zoomed or panned.
    #[must_use]
    pub const fn is_zoomed(&self) -> bool {
        self.current.is_some()
    }

    /// The ranges a zoom or pan set, if any; `None` while every axis is automatic.
    #[must_use]
    pub const fn current(&self) -> Option<&A> {
        self.current.as_ref()
    }

    /// The ranges a zoom or pan set, if any: what a timer moves directly, as the C#'s timers set
    /// `Scale.Max` with nothing pushed.
    pub const fn current_mut(&mut self) -> Option<&mut A> {
        self.current.as_mut()
    }

    /// What the context menu's first undo item would undo, if anything: `ZoomStack.Top.Type`.
    #[must_use]
    pub fn top(&self) -> Option<Kind> {
        self.stack.last().map(|(_, kind)| *kind)
    }

    /// How deep the stack is.
    #[must_use]
    pub fn depth(&self) -> usize {
        self.stack.len()
    }

    /// `ZoomOutAll` with nothing to keep, and a cleared chart: automatic scaling, no stack.
    pub fn reset(&mut self) {
        *self = Self::new(self.settings);
    }

    /// Whether a pan is under way.
    #[must_use]
    pub const fn is_panning(&self) -> bool {
        self.panning.is_some()
    }

    /// The context menu opening while a pan is under way: `contextMenuStrip1_Opening` sets
    /// `_isPanning = false`, and the pan's movement stays without going on the stack.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:111-113`
    pub fn forget_pan(&mut self) {
        self.panning = None;
    }
}

impl<A: Axes> Zoom<A> {
    /// The ranges shown, given what automatic scaling would show.
    #[must_use]
    pub fn scales(&self, automatic: A) -> A {
        self.current.clone().unwrap_or(automatic)
    }

    /// A rectangle dragged from one place to another, each a fraction of the plotting area
    /// across and down, on an area `size` pixels wide and high. Unless it covers more than four
    /// pixels on each axis that zooms it is a click, and nothing changes; otherwise each axis
    /// that zooms shows what the rectangle covered, and what was shown goes on the stack. True
    /// when it zoomed, which is when `ZoomEvent` is raised.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:1232-1351, 1364-1374`
    pub fn drag_zoom(
        &mut self,
        automatic: A,
        from: (f64, f64),
        to: (f64, f64),
        size: (f32, f32),
    ) -> bool {
        let (h, v) = (self.settings.h_zoom, self.settings.v_zoom);
        let (width, height) = (f64::from(size.0), f64::from(size.1));
        // `BoundPointToRect`: the rectangle kept to the plotting area.
        let (from, to) = (clamp_unit(from), clamp_unit(to));
        let wide = (to.0 * width - from.0 * width).abs() > DRAG_MINIMUM || !h;
        let tall = (to.1 * height - from.1 * height).abs() > DRAG_MINIMUM || !v;
        if !(wide && tall) {
            return false;
        }
        let before = self.current.clone();
        let mut scales = self.scales(automatic);
        let at = |range: (f64, f64), fraction: f64| fraction.mul_add(range.1 - range.0, range.0);
        let x = scales.x();
        let (x1, x2) = (at(x, from.0), at(x, to.0));
        // `zoomLimitExceeded`: ends too close together to tell apart.
        let mut too_close = h && (x1 - x2).abs() < ZOOM_RESOLUTION;
        if v && !too_close {
            scales.each_y(&mut |range: &mut Range| {
                let span = range.high - range.low;
                if ((from.1 - to.1) * span).abs() < ZOOM_RESOLUTION {
                    too_close = true;
                }
            });
        }
        if too_close {
            return false;
        }
        if h {
            scales.set_x((x1.min(x2), x1.max(x2)));
        }
        if v {
            // Down the screen is down the axis.
            scales.each_y(&mut |range: &mut Range| {
                let y1 = (1.0 - from.1).mul_add(range.high - range.low, range.low);
                let y2 = (1.0 - to.1).mul_add(range.high - range.low, range.low);
                *range = Range {
                    low: y1.min(y2),
                    high: y1.max(y2),
                };
            });
        }
        self.stack.push((before, Kind::Zoom));
        self.current = Some(scales);
        true
    }

    /// `ZedGraphControl_MouseWheel`: a wheel event, towards the user or away, with the pointer
    /// at `at` - a fraction of the plotting area across and down. Every axis that zooms is
    /// scaled by the step fraction - out towards the user, in away - about the middle of its
    /// range, or about the pointer with `IsZoomOnMouseCenter`; what was shown goes on the stack.
    /// False, and nothing done, where the wheel does not zoom.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:839-1011`
    pub fn wheel(&mut self, automatic: A, towards_user: bool, at: (f64, f64)) -> bool {
        let settings = self.settings;
        if !((settings.v_zoom || settings.h_zoom) && settings.wheel_zoom) {
            return false;
        }
        // `zoomFraction = 1 + (e.Delta < 0 ? 1.0 : -1.0) * ZoomStepFraction`.
        let sign: f64 = if towards_user { 1.0 } else { -1.0 };
        let fraction = sign.mul_add(settings.zoom_step_fraction, 1.0);
        let before = self.current.clone();
        let mut scales = self.scales(automatic);
        // `ZoomScale`: the new half range either side of the centre - the pointer's value, or
        // the middle of the range. A fraction ZedGraph would not take leaves the axis alone.
        let zoom = |low: f64, high: f64, pointer: f64| -> (f64, f64) {
            if fraction.is_nan() || fraction <= 0.0001 || fraction >= 1000.0 {
                return (low, high);
            }
            let half = (high - low) * fraction / 2.0;
            let centre = if settings.zoom_on_mouse_center {
                pointer
            } else {
                f64::midpoint(low, high)
            };
            (centre - half, centre + half)
        };
        if settings.h_zoom {
            let (low, high) = scales.x();
            let pointer = at.0.mul_add(high - low, low);
            scales.set_x(zoom(low, high, pointer));
        }
        if settings.v_zoom {
            scales.each_y(&mut |range: &mut Range| {
                let pointer = (1.0 - at.1).mul_add(range.high - range.low, range.low);
                let (low, high) = zoom(range.low, range.high, pointer);
                *range = Range { low, high };
            });
        }
        self.stack.push((before, Kind::WheelZoom));
        self.current = Some(scales);
        true
    }

    /// A pan starts where the pointer is, with what is shown kept to go on the stack.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:459-469`
    pub fn begin_pan(&mut self, at: (f64, f64)) {
        self.panning = Some((self.current.clone(), at));
    }

    /// `HandlePanDrag`: the pointer moved during a pan, and every axis that pans moves with it.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:1017-1050, 1099-1125`
    pub fn pan_to(&mut self, automatic: A, at: (f64, f64)) {
        let (h, v) = (self.settings.h_pan, self.settings.v_pan);
        let Some((_, last)) = self.panning.as_mut() else {
            return;
        };
        let (dx, dy) = (last.0 - at.0, last.1 - at.1);
        *last = at;
        let mut scales = self.scales(automatic);
        if h {
            let (low, high) = scales.x();
            let shift = dx * (high - low);
            scales.set_x((low + shift, high + shift));
        }
        if v {
            scales.each_y(&mut |range: &mut Range| {
                // Down the screen is down the axis, so dragging down moves the range up.
                let shift = -dy * (range.high - range.low);
                *range = Range {
                    low: range.low + shift,
                    high: range.high + shift,
                };
            });
        }
        self.current = Some(scales);
    }

    /// `HandlePanFinish`: the pan's button came up, and if anything moved, what it started from
    /// goes on the stack. True when it pushed, which is when `ZoomEvent` is raised.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:1052-1068`
    pub fn end_pan(&mut self) -> bool {
        let Some((before, _)) = self.panning.take() else {
            return false;
        };
        if before == self.current {
            return false;
        }
        self.stack.push((before, Kind::Pan));
        true
    }

    /// `HandlePanCancel`, Escape during a pan: what it started from put back, nothing pushed.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:1070-1085`
    pub fn cancel_pan(&mut self) -> bool {
        let Some((before, _)) = self.panning.take() else {
            return false;
        };
        self.current = before;
        true
    }

    /// `ZoomOut`, Un-Zoom or Un-Pan: back one step. False, and nothing done, with an empty
    /// stack - the item is disabled then.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:802-828;
    /// ExtLibs/ZedGraph/ZedGraph/ZoomStateStack.cs:124-136`
    pub fn undo(&mut self) -> bool {
        let Some((before, _)) = self.stack.pop() else {
            return false;
        };
        self.current = before;
        true
    }

    /// `ZoomOutAll`, Undo All Zoom/Pan: back to what was shown before the first step.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:860-887;
    /// ExtLibs/ZedGraph/ZedGraph/ZoomStateStack.cs:147-160`
    pub fn undo_all(&mut self) -> bool {
        if self.stack.is_empty() {
            return false;
        }
        let first = self.stack.swap_remove(0);
        self.stack.clear();
        self.current = first.0;
        true
    }

    /// `RestoreScale`, Set Scale to Default: automatic scaling again, what was shown pushed so
    /// Un-Zoom brings it back.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:638-700`
    pub fn set_default(&mut self) {
        let before = self.current.take();
        self.stack.push((before, Kind::Zoom));
    }

    /// The x axis centred on a value, its span kept - set straight on the scale, with nothing
    /// pushed, as the log browser's `GoToSample` sets `Scale.Min` and `Max`.
    /// `// C#: Log/LogBrowse.cs:3497-3503`
    pub fn centre_x(&mut self, shown: A, x: f64) {
        let mut scales = shown;
        let (low, high) = scales.x();
        let half = (high - low) / 2.0;
        scales.set_x((x - half, x + half));
        self.current = Some(scales);
    }
}

fn clamp_unit((x, y): (f64, f64)) -> (f64, f64) {
    (x.clamp(0.0, 1.0), y.clamp(0.0, 1.0))
}

/// One item of the context menu, as `contextMenuStrip1_Opening` makes it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Item {
    /// Its `Name` and `Tag`: `copy`, `save_as`, `show_val`, `unzoom`, `undo_all`,
    /// `set_default`.
    pub name: &'static str,
    /// Its text, `ZedGraphLocale.resx`'s.
    pub text: &'static str,
    /// Whether it can be clicked.
    pub enabled: bool,
    /// Whether it is ticked: Show Point Values, while it is on.
    pub checked: bool,
}

/// What choosing a menu item asks of the screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Chosen {
    /// Nothing more: an item that did nothing, or Show Point Values, which only ticks.
    Nothing,
    /// The ranges changed: `ZoomEvent`.
    Zoomed,
    /// Copy: the chart's image to the clipboard.
    Copy,
    /// Save Image As...: the chart's image to a file the user names.
    SaveAs,
}

/// A `ZedGraphControl`'s mouse and menu: the zoom, a rectangle being dragged, the menu, Show
/// Point Values and where the pointer is.
#[derive(Debug, Clone, PartialEq)]
pub struct Control<A> {
    /// The zoom and its stack.
    zoom: Zoom<A>,
    /// A rectangle being dragged, from and to, as fractions of the plotting area.
    band: Option<((f64, f64), (f64, f64))>,
    /// The context menu, open at a fraction of the plotting area.
    menu: Option<(f64, f64)>,
    /// `IsShowPointValues`.
    point_values: bool,
    /// The pointer over the plotting area, as a fraction of it.
    pointer: Option<(f64, f64)>,
}

impl<A> Default for Control<A> {
    fn default() -> Self {
        Self::new(Settings::ZEDGRAPH)
    }
}

impl<A> Control<A> {
    /// A control as `new ZedGraphControl()` makes one, with `settings` set on it.
    #[must_use]
    pub const fn new(settings: Settings) -> Self {
        Self {
            zoom: Zoom::new(settings),
            band: None,
            menu: None,
            point_values: settings.show_point_values,
            pointer: None,
        }
    }

    /// What the control allows.
    #[must_use]
    pub const fn settings(&self) -> &Settings {
        self.zoom.settings()
    }

    /// The zoom and its stack.
    #[must_use]
    pub const fn zoom(&self) -> &Zoom<A> {
        &self.zoom
    }

    /// The zoom, to change.
    pub const fn zoom_mut(&mut self) -> &mut Zoom<A> {
        &mut self.zoom
    }

    /// The rectangle being dragged, if one is.
    #[must_use]
    pub const fn band(&self) -> Option<((f64, f64), (f64, f64))> {
        self.band
    }

    /// The context menu, if it is open, at a fraction of the plotting area.
    #[must_use]
    pub const fn menu(&self) -> Option<(f64, f64)> {
        self.menu
    }

    /// `IsShowPointValues`.
    #[must_use]
    pub const fn point_values(&self) -> bool {
        self.point_values
    }

    /// The pointer over the plotting area, as a fraction of it.
    #[must_use]
    pub const fn pointer(&self) -> Option<(f64, f64)> {
        self.pointer
    }

    /// Whether a rectangle or a pan is under way.
    #[must_use]
    pub const fn dragging(&self) -> bool {
        self.band.is_some() || self.zoom.is_panning()
    }

    /// The pointer left the plotting area.
    pub const fn leave(&mut self) {
        self.pointer = None;
    }

    /// The menu closed with nothing chosen.
    pub const fn close_menu(&mut self) {
        self.menu = None;
    }

    /// `ZoomOutAll` after a curve is added, and a cleared chart: automatic scaling, no stack,
    /// nothing being dragged.
    pub fn reset(&mut self) {
        self.zoom.reset();
        self.band = None;
    }

    /// The context menu opens where the right button went down, ending whatever was being
    /// dragged as `contextMenuStrip1_Opening` does (`_isZooming = _isPanning = false`).
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:98-116`
    pub fn open_menu(&mut self, at: (f64, f64)) {
        self.band = None;
        self.zoom.forget_pan();
        if self.settings().show_context_menu {
            self.menu = Some(at);
        }
    }

    /// The items `contextMenuStrip1_Opening` puts in the menu, in its order: none with
    /// `IsShowContextMenu` off. Page Setup... and Print... are made and never added.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:118-208`
    #[must_use]
    pub fn items(&self) -> Vec<Item> {
        if !self.settings().show_context_menu {
            return Vec::new();
        }
        let top = self.zoom.top();
        let undoable = top.is_some();
        vec![
            Item {
                name: "copy",
                text: "Copy",
                enabled: true,
                checked: false,
            },
            Item {
                name: "save_as",
                text: "Save Image As...",
                enabled: true,
                checked: false,
            },
            Item {
                name: "show_val",
                text: "Show Point Values",
                enabled: true,
                checked: self.point_values,
            },
            Item {
                name: "unzoom",
                text: top.map_or(UNZOOM, Kind::undo_text),
                enabled: undoable,
                checked: false,
            },
            Item {
                name: "undo_all",
                text: "Undo All Zoom/Pan",
                enabled: undoable,
                checked: false,
            },
            Item {
                name: "set_default",
                text: "Set Scale to Default",
                enabled: true,
                checked: false,
            },
        ]
    }
}

impl<A: Axes> Control<A> {
    /// The ranges shown, given what automatic scaling would show.
    #[must_use]
    pub fn scales(&self, automatic: A) -> A {
        self.zoom.scales(automatic)
    }

    /// `ZedGraphControl_MouseDown` on the plotting area, not the second press of a double click:
    /// a pan or a rectangle starts, by the button and the keys ([`gesture`]). Any press closes
    /// the menu, as a click outside a `ContextMenuStrip` closes it. True when a drag began.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:393-480`
    pub fn press(&mut self, at: (f64, f64), button: Button, keys: Keys) -> bool {
        self.menu = None;
        self.band = None;
        self.zoom.forget_pan();
        match gesture(self.settings(), button, keys) {
            Some(Gesture::Pan) => {
                self.zoom.begin_pan(at);
                true
            }
            Some(Gesture::Zoom) => {
                self.band = Some((at, at));
                true
            }
            None => false,
        }
    }

    /// `ZedGraphControl_MouseMove`: the pointer is at `at`; a pan moves every axis with it, and
    /// a rectangle's far corner follows it. `shown` is what the chart shows, `None` with nothing
    /// on it.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:670-704, 1187-1210`
    pub fn motion(&mut self, shown: Option<A>, at: (f64, f64)) {
        self.pointer = Some(at);
        if self.zoom.is_panning()
            && let Some(shown) = shown
        {
            self.zoom.pan_to(shown, at);
        }
        if let Some((_, to)) = self.band.as_mut() {
            *to = at;
        }
    }

    /// `ZedGraphControl_MouseUp`: a rectangle zooms, a pan ends. True when either raised
    /// `ZoomEvent`.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:585-617`
    pub fn release(&mut self, shown: Option<A>, size: (f32, f32)) -> bool {
        if self.zoom.is_panning() {
            return self.zoom.end_pan();
        }
        match (self.band.take(), shown) {
            (Some((from, to)), Some(shown)) => self.zoom.drag_zoom(shown, from, to, size),
            _ => false,
        }
    }

    /// `ZedGraphControl_MouseWheel`: one zoom step a wheel event, by the sign of its movement
    /// alone - positive away from the user - whatever its size, as the C# reads only
    /// `e.Delta < 0`. True when it zoomed.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:839-878`
    pub fn wheel(&mut self, shown: Option<A>, delta: f64, at: (f64, f64)) -> bool {
        if delta == 0.0 || !delta.is_finite() {
            return false;
        }
        let Some(shown) = shown else {
            return false;
        };
        self.zoom.wheel(shown, delta < 0.0, at)
    }

    /// `ZedGraphControl_KeyDown` with Escape: a pan put back where it started, a rectangle
    /// dropped. True when anything was under way.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:555-578`
    pub fn cancel(&mut self) -> bool {
        let panned = self.zoom.cancel_pan();
        let banded = self.band.take().is_some();
        panned || banded
    }

    /// A menu item chosen, by its name. The menu closes; Show Point Values turns the point
    /// values on or off; Un-Zoom, Undo All Zoom/Pan and Set Scale to Default change the ranges -
    /// the two undos nothing with nothing to undo, as they are disabled then; Copy and Save
    /// Image As... are the screen's to do.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:227-230, 337-340,
    /// 620-645, 781-788, 841-848`
    pub fn choose(&mut self, item: &str) -> Chosen {
        self.menu = None;
        match item {
            "copy" => Chosen::Copy,
            "save_as" => Chosen::SaveAs,
            "show_val" => {
                self.point_values = !self.point_values;
                Chosen::Nothing
            }
            "unzoom" if self.zoom.undo() => Chosen::Zoomed,
            "undo_all" if self.zoom.undo_all() => Chosen::Zoomed,
            "set_default" => {
                self.zoom.set_default();
                Chosen::Zoomed
            }
            _ => Chosen::Nothing,
        }
    }
}

/// `FindNearestPoint` over every point of every curve: the curve and the point nearest the
/// pointer within `NearestTol` pixels, only points inside the x range and their curve's y range
/// counting, the first met kept on a tie (`dist >= minDist` passes over a later one). Each curve
/// is its points and the range of the y axis it is drawn against; the pointer is a fraction of
/// the plotting area across and down, the area `size` pixels.
/// `// C#: ExtLibs/ZedGraph/ZedGraph/GraphPane.cs:2019-2215`
#[must_use]
pub fn nearest<I, P>(
    curves: I,
    x: (f64, f64),
    pointer: (f64, f64),
    size: (f32, f32),
) -> Option<(usize, (f64, f64))>
where
    I: IntoIterator<Item = (P, Range)>,
    P: IntoIterator<Item = (f64, f64)>,
{
    let (width, height) = (f64::from(size.0), f64::from(size.1));
    let x_span = x.1 - x.0;
    if !(x_span > 0.0 && width > 0.0 && height > 0.0) {
        return None;
    }
    let pointer_x = pointer.0.mul_add(x_span, x.0);
    let mut best: Option<(f64, usize, (f64, f64))> = None;
    for (index, (points, range)) in curves.into_iter().enumerate() {
        let y_span = range.high - range.low;
        if y_span.is_nan() || y_span <= 0.0 {
            continue;
        }
        let pointer_y = (1.0 - pointer.1).mul_add(y_span, range.low);
        for (px, py) in points {
            if !(x.0..=x.1).contains(&px) || !(range.low..=range.high).contains(&py) {
                continue;
            }
            let dx = (px - pointer_x) * width / x_span;
            let dy = (py - pointer_y) * height / y_span;
            let distance = dx.mul_add(dx, dy * dy);
            if best.is_none_or(|(least, _, _)| distance < least) {
                best = Some((distance, index, (px, py)));
            }
        }
    }
    best.filter(|(distance, _, _)| *distance < NEAREST_TOLERANCE * NEAREST_TOLERANCE)
        .map(|(_, index, point)| (index, point))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(one: f64, other: f64) -> bool {
        (one - other).abs() < 1e-9
    }

    /// An x axis from 0 to 100 and two y axes, -10 to 10 and 0 to 1000.
    fn automatic() -> Plain {
        Plain {
            x: (0.0, 100.0),
            y: vec![
                Range {
                    low: -10.0,
                    high: 10.0,
                },
                Range {
                    low: 0.0,
                    high: 1000.0,
                },
            ],
        }
    }

    const SIZE: (f32, f32) = (400.0, 200.0);

    /// Every graph keeps ZedGraph's defaults, the FFT window turning point values on.
    #[test]
    fn the_settings_are_zedgraphs_defaults() {
        let settings = Settings::default();
        assert_eq!(settings, Settings::ZEDGRAPH);
        assert!(settings.h_zoom && settings.v_zoom && settings.wheel_zoom);
        assert!(settings.h_pan && settings.v_pan);
        assert!(!settings.zoom_on_mouse_center);
        assert!(close(settings.zoom_step_fraction, 0.1));
        assert!(!settings.show_point_values);
        assert!(settings.show_context_menu && settings.show_copy_message);
        const { assert!(Settings::POINT_VALUES.show_point_values) };
        assert!(Control::<Plain>::new(Settings::POINT_VALUES).point_values());
        assert!(!Control::<Plain>::default().point_values());
    }

    /// The left button alone zooms, Ctrl with it or the middle button alone pans, and keys
    /// other than exactly those start nothing.
    #[test]
    fn the_button_and_keys_choose_the_gesture() {
        let settings = Settings::ZEDGRAPH;
        let none = Keys::default();
        let control = Keys {
            control: true,
            ..Keys::default()
        };
        let control_shift = Keys {
            control: true,
            shift: true,
            alt: false,
        };
        assert_eq!(
            gesture(&settings, Button::Left, none),
            Some(Gesture::Zoom)
        );
        assert_eq!(
            gesture(&settings, Button::Left, control),
            Some(Gesture::Pan)
        );
        assert_eq!(
            gesture(&settings, Button::Middle, none),
            Some(Gesture::Pan)
        );
        assert_eq!(gesture(&settings, Button::Middle, control), None);
        assert_eq!(gesture(&settings, Button::Left, control_shift), None);
        assert_eq!(gesture(&settings, Button::Right, none), None);
        let no_pan = Settings {
            h_pan: false,
            v_pan: false,
            ..Settings::ZEDGRAPH
        };
        assert_eq!(gesture(&no_pan, Button::Middle, none), None);
        assert_eq!(gesture(&no_pan, Button::Left, none), Some(Gesture::Zoom));
    }

    /// A rectangle's corners, as fractions of the plotting area, become the axes' ranges - down
    /// the screen down the axis - and a drag of four pixels or fewer either way is a click.
    #[test]
    fn a_dragged_rectangle_becomes_every_axis_range() {
        let mut zoom = Zoom::<Plain>::default();
        // Three pixels across is a click; so is four.
        assert!(!zoom.drag_zoom(automatic(), (0.5, 0.2), (0.5075, 0.9), SIZE));
        assert!(!zoom.drag_zoom(automatic(), (0.5, 0.2), (0.51, 0.9), SIZE));
        // Five across, and five down, zoom.
        assert!(zoom.drag_zoom(automatic(), (0.5, 0.5), (0.5125, 0.525), SIZE));
        zoom.reset();
        assert!(!zoom.is_zoomed());
        // Dragged from the bottom right to the top left: the same as the other way.
        assert!(zoom.drag_zoom(automatic(), (0.75, 0.75), (0.25, 0.25), SIZE));
        let scales = zoom.scales(automatic());
        assert_eq!(scales.x, (25.0, 75.0));
        assert_eq!(
            scales.y,
            vec![
                Range {
                    low: -5.0,
                    high: 5.0
                },
                Range {
                    low: 250.0,
                    high: 750.0
                }
            ]
        );
        assert_eq!(zoom.top(), Some(Kind::Zoom));
        assert_eq!(zoom.depth(), 1);
        // Outside the plotting area the rectangle is kept to it.
        let mut zoom = Zoom::<Plain>::default();
        assert!(zoom.drag_zoom(automatic(), (-0.5, 0.0), (0.5, 1.5), SIZE));
        let scales = zoom.scales(automatic());
        assert_eq!(scales.x, (0.0, 50.0));
        assert_eq!(scales.y_axis(), automatic().y_axis());
        // A second rectangle is a fraction of what the first left.
        assert!(zoom.drag_zoom(automatic(), (0.0, 0.0), (0.5, 0.5), SIZE));
        assert_eq!(zoom.scales(automatic()).x, (0.0, 25.0));
        assert_eq!(zoom.depth(), 2);
    }

    /// With only one direction zooming, the other axis is left alone and its size does not
    /// count against the drag.
    #[test]
    fn a_rectangle_zooms_only_the_axes_that_zoom() {
        let mut zoom = Zoom::<Plain>::new(Settings {
            v_zoom: false,
            ..Settings::ZEDGRAPH
        });
        // No height at all: still a zoom of x.
        assert!(zoom.drag_zoom(automatic(), (0.2, 0.5), (0.4, 0.5), SIZE));
        let scales = zoom.scales(automatic());
        assert!(close(scales.x.0, 20.0) && close(scales.x.1, 40.0));
        assert_eq!(scales.y, automatic().y);
    }

    /// The wheel zooms by the step fraction about the middle of each range, as
    /// `IsZoomOnMouseCenter` is false on every graph: towards the user out, away in.
    #[test]
    fn the_wheel_zooms_by_the_step_fraction_about_the_middle() {
        let mut zoom = Zoom::<Plain>::default();
        // Wherever the pointer is.
        assert!(zoom.wheel(automatic(), false, (0.9, 0.1)));
        let scales = zoom.scales(automatic());
        assert!(close(scales.x.0, 5.0) && close(scales.x.1, 95.0), "{scales:?}");
        let y = scales.y_axis().expect("a y axis");
        assert!(close(y.low, -9.0) && close(y.high, 9.0), "{y:?}");
        assert!(zoom.wheel(automatic(), true, (0.5, 0.5)));
        let scales = zoom.scales(automatic());
        // 90 wide, 1.1 times: 99, about 50.
        assert!(close(scales.x.0, 0.5) && close(scales.x.1, 99.5), "{scales:?}");
        assert_eq!(zoom.depth(), 2);
        assert_eq!(zoom.top(), Some(Kind::WheelZoom));
        assert_eq!(Kind::WheelZoom.undo_text(), "Un-Zoom");
    }

    /// With `IsZoomOnMouseCenter` the new range is centred on the value under the pointer, as
    /// `ZoomScale` centres it.
    #[test]
    fn the_wheel_zooms_about_the_pointer_when_asked() {
        let mut zoom = Zoom::<Plain>::new(Settings {
            zoom_on_mouse_center: true,
            ..Settings::ZEDGRAPH
        });
        // The pointer at x = 20, and a quarter of the way up the first y axis: -5.
        assert!(zoom.wheel(automatic(), false, (0.2, 0.75)));
        let scales = zoom.scales(automatic());
        assert!(close(scales.x.0, -25.0) && close(scales.x.1, 65.0), "{scales:?}");
        let y = scales.y_axis().expect("a y axis");
        assert!(close(y.low, -14.0) && close(y.high, 4.0), "{y:?}");
        // A wheel that does not zoom pushes nothing.
        let mut still = Zoom::<Plain>::new(Settings {
            wheel_zoom: false,
            ..Settings::ZEDGRAPH
        });
        assert!(!still.wheel(automatic(), false, (0.5, 0.5)));
        assert_eq!(still.depth(), 0);
    }

    /// A pan moves every axis with the pointer, and goes on the stack once, when it ends; a pan
    /// that went nowhere pushes nothing, and Escape puts a pan back.
    #[test]
    fn a_pan_moves_every_axis_and_is_one_step() {
        let mut zoom = Zoom::<Plain>::default();
        zoom.begin_pan((0.5, 0.5));
        zoom.pan_to(automatic(), (0.4, 0.6));
        zoom.pan_to(automatic(), (0.3, 0.6));
        let scales = zoom.scales(automatic());
        // Dragged left a fifth: the axis shows twenty further on.
        assert!(close(scales.x.0, 20.0) && close(scales.x.1, 120.0), "{scales:?}");
        // Dragged down a tenth: the first y axis shows two higher.
        let y = scales.y_axis().expect("a y axis");
        assert!(close(y.low, -8.0) && close(y.high, 12.0), "{y:?}");
        assert!(zoom.end_pan());
        assert_eq!(zoom.depth(), 1);
        assert_eq!(zoom.top().map(Kind::undo_text), Some("Un-Pan"));
        zoom.begin_pan((0.5, 0.5));
        assert!(!zoom.end_pan());
        assert_eq!(zoom.depth(), 1);
        let panned = zoom.scales(automatic());
        zoom.begin_pan((0.5, 0.5));
        zoom.pan_to(automatic(), (0.9, 0.9));
        assert!(zoom.cancel_pan());
        assert_eq!(zoom.scales(automatic()), panned);
        assert_eq!(zoom.depth(), 1);
    }

    /// Un-Zoom goes back a step, Undo All to before the first, Set Scale to Default to
    /// automatic with what it replaced on the stack.
    #[test]
    fn the_stack_walks_back() {
        let mut zoom = Zoom::<Plain>::default();
        assert!(!zoom.undo());
        assert!(!zoom.undo_all());
        assert!(zoom.wheel(automatic(), false, (0.5, 0.5)));
        let first = zoom.scales(automatic());
        assert!(zoom.drag_zoom(automatic(), (0.1, 0.1), (0.9, 0.9), SIZE));
        assert!(zoom.undo());
        assert_eq!(zoom.scales(automatic()), first);
        assert!(zoom.wheel(automatic(), false, (0.5, 0.5)));
        assert!(zoom.wheel(automatic(), false, (0.5, 0.5)));
        assert!(zoom.undo_all());
        assert!(!zoom.is_zoomed());
        assert_eq!(zoom.depth(), 0);
        assert!(zoom.wheel(automatic(), false, (0.5, 0.5)));
        let wheeled = zoom.scales(automatic());
        zoom.set_default();
        assert!(!zoom.is_zoomed());
        assert_eq!(zoom.depth(), 2);
        assert_eq!(zoom.top(), Some(Kind::Zoom));
        assert!(zoom.undo());
        assert_eq!(
            zoom.scales(automatic()),
            wheeled,
            "Un-Zoom brings back what Set Scale to Default replaced"
        );
        zoom.reset();
        assert_eq!(zoom, Zoom::default());
    }

    /// The menu as `contextMenuStrip1_Opening` builds it, its undo named for the last step and
    /// dimmed with none; Page Setup and Print are not in it.
    #[test]
    fn the_menu_is_zedgraphs() {
        let mut control = Control::<Plain>::default();
        let names: Vec<&str> = control.items().iter().map(|item| item.name).collect();
        assert_eq!(
            names,
            ["copy", "save_as", "show_val", "unzoom", "undo_all", "set_default"]
        );
        let texts: Vec<&str> = control.items().iter().map(|item| item.text).collect();
        assert_eq!(
            texts,
            [
                "Copy",
                "Save Image As...",
                "Show Point Values",
                "Un-Zoom",
                "Undo All Zoom/Pan",
                "Set Scale to Default"
            ]
        );
        let enabled: Vec<bool> = control.items().iter().map(|item| item.enabled).collect();
        assert_eq!(enabled, [true, true, true, false, false, true]);
        assert!(control.items().iter().all(|item| !item.checked));

        // A pan on top: Un-Pan, and both undos enabled.
        assert!(control.press((0.5, 0.5), Button::Middle, Keys::default()));
        control.motion(Some(automatic()), (0.4, 0.4));
        assert!(control.release(Some(automatic()), SIZE));
        let items = control.items();
        assert_eq!(items.get(3).map(|item| item.text), Some("Un-Pan"));
        assert!(items.get(3).is_some_and(|item| item.enabled));
        assert!(items.get(4).is_some_and(|item| item.enabled));

        // Show Point Values ticks.
        control.open_menu((0.5, 0.5));
        assert_eq!(control.choose("show_val"), Chosen::Nothing);
        assert!(control.point_values());
        assert!(control.items().get(2).is_some_and(|item| item.checked));
        assert_eq!(control.menu(), None, "a choice closes the menu");

        // No menu at all with IsShowContextMenu off.
        let mut quiet = Control::<Plain>::new(Settings {
            show_context_menu: false,
            ..Settings::ZEDGRAPH
        });
        quiet.open_menu((0.5, 0.5));
        assert_eq!(quiet.menu(), None);
        assert!(quiet.items().is_empty());
    }

    /// Each item does what its handler does.
    #[test]
    fn the_items_do_what_their_handlers_do() {
        let mut control = Control::<Plain>::default();
        assert_eq!(control.choose("unzoom"), Chosen::Nothing, "nothing to undo");
        assert_eq!(control.choose("undo_all"), Chosen::Nothing);
        assert_eq!(control.choose("copy"), Chosen::Copy);
        assert_eq!(control.choose("save_as"), Chosen::SaveAs);
        assert_eq!(control.choose("page_setup"), Chosen::Nothing, "never in the menu");
        assert!(control.wheel(Some(automatic()), 1.0, (0.5, 0.5)));
        assert!(control.wheel(Some(automatic()), 1.0, (0.5, 0.5)));
        assert_eq!(control.choose("unzoom"), Chosen::Zoomed);
        assert_eq!(control.zoom().depth(), 1);
        assert_eq!(control.choose("undo_all"), Chosen::Zoomed);
        assert!(!control.zoom().is_zoomed());
        assert_eq!(control.choose("set_default"), Chosen::Zoomed);
        assert_eq!(control.zoom().depth(), 1);
    }

    /// A press, the pointer's movement and the release, as the mouse gives them: a rectangle,
    /// a pan, the wheel by its sign, and the right button opening the menu and ending a drag.
    #[test]
    fn the_mouse_drives_the_zoom() {
        let mut control = Control::<Plain>::default();
        assert!(control.press((0.25, 0.25), Button::Left, Keys::default()));
        control.motion(Some(automatic()), (0.75, 0.75));
        assert_eq!(control.band(), Some(((0.25, 0.25), (0.75, 0.75))));
        assert!(control.dragging());
        assert!(control.release(Some(automatic()), SIZE));
        assert_eq!(control.band(), None);
        assert_eq!(control.scales(automatic()).x, (25.0, 75.0));
        assert_eq!(control.pointer(), Some((0.75, 0.75)));
        control.leave();
        assert_eq!(control.pointer(), None);

        // Ctrl and the left button pan.
        let shown = control.scales(automatic());
        let control_key = Keys {
            control: true,
            ..Keys::default()
        };
        assert!(control.press((0.5, 0.5), Button::Left, control_key));
        control.motion(Some(shown.clone()), (0.6, 0.5));
        assert!(control.release(Some(shown), SIZE));
        let x = control.scales(automatic()).x;
        assert!(close(x.0, 20.0) && close(x.1, 70.0), "{x:?}");
        assert_eq!(control.zoom().top(), Some(Kind::Pan));

        // The wheel: one step an event by its sign, nothing for none.
        assert!(!control.wheel(Some(automatic()), 0.0, (0.5, 0.5)));
        assert!(control.wheel(Some(automatic()), -120.0, (0.5, 0.5)));
        assert_eq!(control.zoom().top(), Some(Kind::WheelZoom));
        assert!(!control.wheel(None, 1.0, (0.5, 0.5)), "nothing shown");

        // The right button opens the menu and drops a rectangle; the next press closes it.
        assert!(control.press((0.1, 0.1), Button::Left, Keys::default()));
        control.open_menu((0.3, 0.4));
        assert_eq!(control.band(), None);
        assert_eq!(control.menu(), Some((0.3, 0.4)));
        assert!(!control.press((0.1, 0.1), Button::Right, Keys::default()));
        assert_eq!(control.menu(), None);

        // Escape drops a rectangle.
        assert!(control.press((0.1, 0.1), Button::Left, Keys::default()));
        assert!(control.cancel());
        assert!(!control.dragging());
        let depth = control.zoom().depth();
        assert!(!control.release(Some(automatic()), SIZE));
        assert_eq!(control.zoom().depth(), depth);

        control.reset();
        assert_eq!(control.zoom().depth(), 0);
    }

    /// ZedGraph's major step: ten seconds over seven is one second, a hundred over seven ten
    /// (14.3 rounds to the 1 of 1.43), 0.3 over seven 0.05.
    #[test]
    fn the_step_is_one_two_or_five_times_a_power_of_ten() {
        assert!(close(step_size(10.0, TARGET_STEPS), 1.0));
        assert!(close(step_size(100.0, TARGET_STEPS), 10.0));
        assert!(close(step_size(0.3, TARGET_STEPS), 0.05));
        assert!(close(step_size(50.0, TARGET_STEPS), 10.0));
        assert!(close(step_size(13.3, TARGET_STEPS), 2.0));
    }

    /// The rolling timer takes the x axis back once the time is past a step short of its end:
    /// a zoom into the past at once; a zoom out until the time catches it up.
    #[test]
    fn the_rolling_axis_takes_the_x_axis_back() {
        // Ten seconds ending at 21, the time 20: one step short is 20, not past it.
        assert!(!rolls((11.0, 21.0), 20.0));
        assert!(rolls((11.0, 21.0), 20.5));
        // Zoomed into seconds 5 to 8 with the time at 20.
        assert!(rolls((5.0, 8.0), 20.0));
        // Zoomed out to end at 60: not until the time is past 50.
        assert!(!rolls((0.0, 60.0), 45.0));
        assert!(rolls((0.0, 60.0), 50.5));
    }

    /// The nearest point within seven pixels, on the axis its curve is drawn against, the first
    /// curve's on a tie.
    #[test]
    fn the_nearest_point_is_within_seven_pixels() {
        let near = vec![(10.0, 0.0), (50.0, 5.0)];
        let far = vec![(52.0, 900.0)];
        let y = automatic().y;
        let (left, right) = (
            y.first().copied().expect("left"),
            y.get(1).copied().expect("right"),
        );
        let curves = || vec![(near.clone(), left), (far.clone(), right)];
        // 50, 5 on the first axis is at (0.5, 0.25).
        assert_eq!(
            nearest(curves(), (0.0, 100.0), (0.505, 0.26), SIZE),
            Some((0, (50.0, 5.0)))
        );
        // 52, 900 on the second is at (0.52, 0.1).
        assert_eq!(
            nearest(curves(), (0.0, 100.0), (0.52, 0.11), SIZE).map(|(index, _)| index),
            Some(1)
        );
        // Nothing within seven pixels.
        assert_eq!(nearest(curves(), (0.0, 100.0), (0.3, 0.5), SIZE), None);
        // A point off the axes does not count, however near.
        assert_eq!(
            nearest(vec![(vec![(150.0, 0.0)], left)], (0.0, 100.0), (1.0, 0.5), SIZE),
            None
        );
        // A tie keeps the first.
        let same = vec![(vec![(50.0, 0.0)], left), (vec![(50.0, 0.0)], left)];
        assert_eq!(
            nearest(same, (0.0, 100.0), (0.5, 0.5), SIZE).map(|(index, _)| index),
            Some(0)
        );
    }
}
