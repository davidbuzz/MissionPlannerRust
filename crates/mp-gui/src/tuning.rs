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

//! The live tuning graph.
//!
//! Watching a value against time is how tuning is done, and how a pilot answers "is that
//! oscillation in the vehicle or in my head". Mission Planner puts one on the flight screen; this
//! is the same thing.
//!
//! The arithmetic is in `mp_chart`, which has no gpui in it and its own tests. This module is the
//! drawing: each series the line through it, as the C#'s `AddCurve(..., SymbolType.None)` draws
//! it (`crate::plotline`). It was first a min/max bar a column, cheaper to lay out than a path is
//! to tessellate, but ten seconds at 10 Hz is a hundred samples over 180 columns, and a bar each
//! is a row of dots. The line goes through the same min/max reduction, so it cannot hide a
//! one-sample spike either.
//!
//! The graph zooms, pans and has its context menu as `zg1` has them - ZedGraph's defaults, which
//! `FlightData` leaves alone ([`crate::plotline::zedgraph`]). `ZedGraphTimer` then moves the x
//! axis on as the time passes (`rolls`): a zoom or a pan of the x axis is undone at the next
//! sample once the time is near its end - at once, for anything up to now - and the y axes stay as
//! the zoom left them. `zg1`'s double click opens the C#'s field chooser, which the buttons under
//! the graph stand for here, so a double click does nothing more.
//! `// C#: GCSViews/FlightData.cs:1950-2030, 5431-5469, 5786; GCSViews/FlightData.Designer.cs:2503-2514`

// This module is internal to the binary; `pub` here documents intent rather than exporting API.
#![allow(unreachable_pub)]

use gpui::{AnyElement, Context, div, prelude::*, px, rgb};
use mp_chart::zoom::{Plain, Settings, rolls};
use mp_chart::{Range, Series, auto_range, window};

use crate::MissionPlanner;
use crate::plotline::zedgraph::{self, Chart, Hooks, Picture};
use crate::telemetry::TelemetryView;
use crate::ui::{action, panel, theme};

/// The plotting area's name, which a script clicks, wheels and drags over; its menu's items are
/// `tuning-chart-menu-<name>`.
const CHART_ID: &str = "tuning-chart";

/// The facts the chart's zoom is recorded under: `tuning.chart.zoom.depth` and the rest
/// ([`Chart::record_facts`]).
const FACTS: &str = "tuning.chart";

/// How many samples a series keeps.
///
/// Ten seconds are shown and telemetry arrives at around 10 Hz, so a hundred would do - but a
/// vehicle streaming attitude at 50 Hz fills that in two seconds and the trace becomes a stub
/// whenever the link speeds up. Six hundred is ten seconds of the fastest stream anybody runs.
const SAMPLES: usize = 600;

/// How many columns a series is reduced to across the plot.
const COLUMNS: usize = 180;

/// A field that can be plotted, and how to read it from a snapshot.
type Reader = fn(&mp_vehicle::VehicleState) -> f64;

/// The fields offered, in the order Mission Planner's default selection lists them.
///
/// Deliberately short. The C# offers every property on `CurrentState` through a double-click
/// dialog of about two hundred entries, which is a list nobody reads; these are the ones a tune is
/// actually watched on.
const FIELDS: &[(&str, Reader)] = &[
    ("roll", |state| state.attitude.roll.0.to_degrees()),
    ("pitch", |state| state.attitude.pitch.0.to_degrees()),
    ("yaw", |state| state.attitude.yaw.0.to_degrees()),
    ("roll rate", |state| {
        f64::from(state.attitude.roll_rate).to_degrees()
    }),
    ("pitch rate", |state| {
        f64::from(state.attitude.pitch_rate).to_degrees()
    }),
    ("altitude", |state| state.altitude_relative.0),
    ("climb", |state| state.climb_rate.0),
    ("ground speed", |state| state.ground_speed.0),
    ("throttle", |state| f64::from(state.throttle_percent)),
    ("battery", |state| f64::from(state.battery.voltage)),
    ("vibration z", |state| f64::from(state.vibration.z)),
];

/// Everything the tuning graph keeps between frames.
#[derive(Debug)]
pub struct Tuning {
    /// One series per chosen field, in the order they were chosen.
    series: Vec<Series>,
    /// Which fields are shown, by index into [`FIELDS`].
    chosen: Vec<usize>,
    /// When the graph started, so the x axis is seconds rather than a wall clock.
    started: web_time::Instant,
    /// The snapshot count last sampled, so a stalled link does not draw a flat line that looks
    /// like a real measurement of zero.
    last_seen: u64,
    /// Whether the graph is showing.
    ///
    /// Off until asked for, as in the C#: `splitContainer1.Panel1` holds the chart and starts
    /// collapsed, and `CB_tuning` is what uncollapses it.
    /// `// C#: GCSViews/FlightData.cs:1912-1928`
    visible: bool,
    /// `zg1`'s zoom, pan and menu, at ZedGraph's defaults.
    /// `// C#: GCSViews/FlightData.Designer.cs:2503-2514`
    chart: Chart<Plain>,
}

impl Default for Tuning {
    fn default() -> Self {
        Self::new()
    }
}

impl Tuning {
    /// Roll and pitch, which is what a tune is usually watched on.
    #[must_use]
    pub fn new() -> Self {
        let mut tuning = Self {
            series: Vec::new(),
            chosen: Vec::new(),
            started: web_time::Instant::now(),
            last_seen: 0,
            visible: false,
            chart: Chart::new(Settings::ZEDGRAPH),
        };
        tuning.toggle(0);
        tuning.toggle(1);
        tuning
    }

    /// Adds or removes a field.
    pub fn toggle(&mut self, field: usize) {
        let Some((name, _)) = FIELDS.get(field) else {
            return;
        };
        if let Some(position) = self.chosen.iter().position(|chosen| *chosen == field) {
            self.chosen.remove(position);
            self.series.remove(position);
        } else {
            self.chosen.push(field);
            self.series.push(Series::new(*name, SAMPLES));
        }
    }

    /// Whether a field is being shown.
    #[must_use]
    pub fn shows(&self, field: usize) -> bool {
        self.chosen.contains(&field)
    }

    /// Takes a sample from a snapshot, if it is a new one, then says what the graph holds for a
    /// script (`record_facts`): this is what every frame calls, whatever the screen.
    pub fn sample(&mut self, view: &TelemetryView) {
        self.take(view);
        if self.visible {
            self.roll();
        }
        self.record_facts();
    }

    /// `ZedGraphTimer_Tick`'s x axis: one a zoom or a pan set goes back on the rolling window once
    /// the newest sample is past a major step short of its end, as `xScale.Max` and `Min` are set
    /// again there - with nothing pushed, so Un-Zoom still brings back what the zoom replaced. The
    /// window it goes back on is this graph's own ([`window`]).
    /// `// C#: GCSViews/FlightData.cs:5454-5461`
    fn roll(&mut self) {
        let Some(newest) = self.newest() else {
            return;
        };
        if let Some(current) = self.chart.control.zoom_mut().current_mut()
            && rolls(current.x, newest)
        {
            current.x = window(newest);
        }
    }

    /// The sample itself.
    ///
    /// Only on a new snapshot. Sampling the same state repeatedly draws a horizontal line that
    /// looks exactly like a measurement of a steady value, when what it means is that nothing has
    /// arrived - and on a tuning graph those two readings lead to opposite conclusions.
    fn take(&mut self, view: &TelemetryView) {
        // Nothing is sampled while the graph is hidden. The C# stops `ZedGraphTimer` when the
        // panel collapses, and doing the same means a session that never opens the graph does no
        // work for it at all.
        if !self.visible {
            return;
        }
        let Some(state) = view.state.as_ref() else {
            return;
        };
        if state.messages_applied == self.last_seen {
            return;
        }
        self.last_seen = state.messages_applied;
        let at = self.started.elapsed().as_secs_f64();
        for (slot, field) in self.chosen.iter().enumerate() {
            if let Some((_, read)) = FIELDS.get(*field)
                && let Some(series) = self.series.get_mut(slot)
            {
                series.push(at, read(state));
            }
        }
    }

    /// The series being shown.
    pub fn series(&self) -> &[Series] {
        &self.series
    }

    /// Whether the graph is showing.
    #[must_use]
    pub const fn is_visible(&self) -> bool {
        self.visible
    }

    /// Shows or hides the graph.
    ///
    /// Showing restarts the clock, so the ten seconds on screen are the ten seconds since it was
    /// asked for rather than a window into a buffer filled while nobody was looking - which is
    /// what the C# does by only running `ZedGraphTimer` while the panel is uncollapsed.
    pub fn set_visible(&mut self, visible: bool) {
        if visible && !self.visible {
            self.clear();
        }
        self.visible = visible;
    }

    /// Forgets everything drawn so far.
    ///
    /// Also what Play does when it starts a log: `list1` to `list20` emptied and `tickStart`
    /// taken again, so the seconds along the bottom count from the press.
    /// `// C#: GCSViews/FlightData.cs:569-590`
    pub fn clear(&mut self) {
        self.started = web_time::Instant::now();
        for series in &mut self.series {
            series.clear();
        }
        // `zg1.GraphPane.XAxis.Scale.Min = 0; Max = 1`: the x axis set straight back to the start,
        // here the window the graph starts on, a zoom's y axes as they were.
        // `// C#: GCSViews/FlightData.cs:592-593`
        if let Some(current) = self.chart.control.zoom_mut().current_mut() {
            current.x = window(0.0);
        }
    }

    /// How many samples the graph holds: the longest series' count.
    #[must_use]
    pub fn samples(&self) -> usize {
        self.series.iter().map(Series::len).max().unwrap_or(0)
    }

    /// When the newest sample was taken, in seconds on the graph's clock; `None` with none.
    #[must_use]
    pub fn newest(&self) -> Option<f64> {
        self.series
            .iter()
            .filter_map(Series::latest_time)
            .reduce(f64::max)
    }

    /// What a script can see: how many samples the graph holds, `tuning.samples`, and the
    /// newest one's time in whole seconds, `tuning.newest` - "none" with none. A Play that
    /// starts a log empties the one and starts the other from 0.
    fn record_facts(&self) {
        crate::facts::record("tuning.samples", self.samples());
        crate::facts::record(
            "tuning.newest",
            self.newest()
                .map_or_else(|| "none".to_owned(), |at| format!("{:.0}", at.floor())),
        );
        self.chart.record_facts(FACTS);
    }

    /// What the plot shows: the rolling window and the series' range over it, or what a zoom or
    /// a pan set; `None` with nothing to show.
    #[must_use]
    pub fn shown(&self) -> Option<Plain> {
        let latest = self
            .series()
            .iter()
            .filter_map(Series::latest_time)
            .fold(0.0_f64, f64::max);
        let (from, to) = window(latest);
        let borrowed: Vec<&Series> = self.series().iter().collect();
        let range = auto_range(&borrowed, from, to)?;
        Some(self.chart.control.scales(Plain::new((from, to), range)))
    }

    /// Show Point Values' words for the point nearest `pointer`, a fraction of a plot `size`
    /// pixels showing `shown`: `"( " + x + ", " + y + " )"`, each in `PointValueFormat`'s "G".
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:628-656, 706-792`
    #[must_use]
    pub fn point_text(
        &self,
        shown: &Plain,
        pointer: (f64, f64),
        size: (f32, f32),
    ) -> Option<String> {
        zedgraph::series_point_text(&self.series, shown, pointer, size)
    }
}

/// The colour each series gets, by position.
const TRACE_COLOURS: &[u32] = &[
    theme::ACCENT,
    theme::OK,
    theme::WARN,
    theme::ALERT,
    0x9f_7fff,
    0x7f_ffcc,
];

/// Each series the line through it over `from..to`, in its colour.
fn lines(series: &[Series], range: Range, from: f64, to: f64) -> Vec<crate::plotline::Line> {
    series
        .iter()
        .enumerate()
        .map(|(index, series)| crate::plotline::Line {
            points: crate::plotline::curve(series, range, from, to, COLUMNS),
            colour: rgb(TRACE_COLOURS
                .get(index % TRACE_COLOURS.len())
                .copied()
                .unwrap_or(theme::TEXT))
            .into(),
            diamonds: false,
        })
        .collect()
}

/// The tuning panel.
pub fn panel_for(tuning: &Tuning, cx: &mut Context<MissionPlanner>) -> AnyElement {
    // Hidden until asked for, so a screen that already scrolls does not carry a plot nobody is
    // watching. `// C#: GCSViews/FlightData.cs:1912-1928`
    if !tuning.is_visible() {
        return panel(
            "tuning",
            div().child(action(
                "tuning-show",
                "show tuning graph",
                theme::ACCENT,
                true,
                cx.listener(|this, _event: &(), _window, cx| {
                    this.tuning.set_visible(true);
                    cx.notify();
                }),
            )),
        )
        .into_any_element();
    }

    // What the plot shows: the rolling window, or what a zoom or a pan left.
    let shown = tuning.shown();
    let (from, to) = shown.as_ref().map_or_else(
        || {
            let latest = tuning
                .series()
                .iter()
                .filter_map(mp_chart::Series::latest_time)
                .fold(0.0_f64, f64::max);
            window(latest)
        },
        |shown| shown.x,
    );
    let drawn = shown.as_ref().and_then(|shown| {
        shown
            .y_axis()
            .map(|range| lines(tuning.series(), range, shown.x.0, shown.x.1))
    });

    let mut plot = crate::probe::measured(CHART_ID, div())
        .id(CHART_ID)
        .relative()
        .h(px(120.0))
        .w_full();
    if let Some(drawn) = drawn.as_ref() {
        plot = plot.child(crate::plotline::element(drawn.clone()));
    } else {
        plot = plot.child(
            div()
                .absolute()
                .top(px(50.0))
                .text_xs()
                .text_color(rgb(theme::DIM))
                .child("waiting for telemetry"),
        );
    }
    let size = tuning.chart.size();
    let tooltip = match (shown.as_ref(), tuning.chart.point_query()) {
        (Some(shown), Some(pointer)) => tuning.point_text(shown, pointer, size),
        _ => None,
    };
    // Copy's and Save Image As...'s picture: the plot, and the seconds and the values under it.
    let picture = || {
        let values: Vec<String> = tuning
            .series()
            .iter()
            .map(|series| {
                format!(
                    "{} {}",
                    series.name,
                    series
                        .latest()
                        .map_or_else(|| "--".to_owned(), |value| format!("{value:.2}"))
                )
            })
            .collect();
        Picture::of(
            size,
            drawn.as_deref().unwrap_or_default(),
            &[],
            &[format!("{from:.0}s to {to:.0}s"), values.join("   ")],
        )
    };
    let plot = zedgraph::attach(
        plot,
        &tuning.chart,
        shown,
        tooltip,
        picture,
        CHART_ID,
        |this: &mut MissionPlanner| Some(&mut this.tuning.chart),
        Hooks::NONE,
        cx,
    );

    // The field buttons, which are how a different value gets watched.
    let mut chooser = div().flex().flex_wrap().gap_1();
    for (index, (name, _)) in FIELDS.iter().enumerate() {
        let shown = tuning.shows(index);
        chooser = chooser.child(
            crate::probe::measured(format!("tuning-{name}"), div())
                .id(gpui::SharedString::from(format!("tuning-{name}")))
                .px_2()
                .py(px(1.0))
                .rounded_sm()
                .border_1()
                .border_color(rgb(if shown { theme::ACCENT } else { theme::BORDER }))
                .text_xs()
                .text_color(rgb(if shown { theme::ACCENT } else { theme::TEXT }))
                .cursor_pointer()
                .hover(|style| style.bg(rgb(theme::BORDER)))
                .child((*name).to_owned())
                .on_click(cx.listener(move |this, _event, _window, cx| {
                    this.tuning.toggle(index);
                    cx.notify();
                })),
        );
    }

    // The current value of each trace, in its own colour, because reading a number off a plot is
    // guesswork and the number is the thing being tuned to.
    let mut legend = div().flex().flex_wrap().gap_3();
    for (index, series) in tuning.series().iter().enumerate() {
        let colour = TRACE_COLOURS
            .get(index % TRACE_COLOURS.len())
            .copied()
            .unwrap_or(theme::TEXT);
        legend = legend.child(
            div()
                .flex()
                .items_center()
                .gap_1()
                .child(div().size_2().rounded_full().bg(rgb(colour)))
                .child(
                    div()
                        .text_xs()
                        .text_color(rgb(theme::DIM))
                        .child(series.name.clone()),
                )
                .child(
                    div().text_xs().text_color(rgb(colour)).child(
                        series
                            .latest()
                            .map_or_else(|| "--".to_owned(), |value| format!("{value:.2}")),
                    ),
                ),
        );
    }

    panel(
        "tuning",
        div()
            .flex()
            .flex_col()
            .gap_2()
            .child(plot)
            .child(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .child(
                        div()
                            .text_xs()
                            .text_color(rgb(theme::DIM))
                            .child(format!("{from:.0}s to {to:.0}s")),
                    )
                    // No Clear: the C#'s graph has none - it is emptied as playback starts
                    // (`clear`) - and the one this graph had is gone (the owner's word of
                    // 2026-10-16).
                    .child(
                        div()
                            .flex()
                            .gap_2()
                            .child(action(
                                "tuning-hide",
                                "hide",
                                theme::DIM,
                                true,
                                cx.listener(|this, _event: &(), _window, cx| {
                                    this.tuning.set_visible(false);
                                    cx.notify();
                                }),
                            )),
                    ),
            )
            .child(legend)
            .child(chooser),
    )
    .into_any_element()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Off until asked for, as the C# panel starts collapsed.
    #[test]
    fn the_graph_is_hidden_until_it_is_asked_for() {
        let mut tuning = Tuning::new();
        assert!(!tuning.is_visible());
        tuning.set_visible(true);
        assert!(tuning.is_visible());
        tuning.set_visible(false);
        assert!(!tuning.is_visible());
    }

    /// A hidden graph does no work, as the C# stops its timer when the panel collapses.
    #[test]
    fn nothing_is_sampled_while_it_is_hidden() {
        let mut tuning = Tuning::new();
        let view = crate::telemetry::TelemetryView::disconnected(String::new());
        tuning.sample(&view);
        assert!(tuning.series().iter().all(mp_chart::Series::is_empty));
    }

    /// The default is the pair a tune is usually watched on.
    #[test]
    fn it_starts_showing_roll_and_pitch() {
        let tuning = Tuning::new();
        assert_eq!(tuning.series().len(), 2);
        assert!(tuning.shows(0));
        assert!(tuning.shows(1));
        assert!(!tuning.shows(2));
    }

    /// Choosing and unchoosing keeps the series and the choice in step.
    #[test]
    fn toggling_a_field_adds_and_removes_its_series() {
        let mut tuning = Tuning::new();
        tuning.toggle(5);
        assert_eq!(tuning.series().len(), 3);
        assert_eq!(tuning.series()[2].name, "altitude");

        tuning.toggle(0);
        assert_eq!(tuning.series().len(), 2);
        assert!(!tuning.shows(0));
        // And the remaining series are still the ones that were chosen, in order.
        let names: Vec<&str> = tuning.series().iter().map(|s| s.name.as_str()).collect();
        assert_eq!(names, vec!["pitch", "altitude"]);
    }

    /// A field that does not exist must not panic or desynchronise the two lists.
    #[test]
    fn a_field_outside_the_list_is_ignored() {
        let mut tuning = Tuning::new();
        tuning.toggle(999);
        assert_eq!(tuning.series().len(), 2);
        assert_eq!(tuning.series().len(), tuning.chosen.len());
    }

    /// Ten seconds of 10 Hz telemetry is a hundred samples over 180 columns: one line through
    /// all of them, left to right, not a bar a column - which drew a row of dots.
    #[test]
    fn a_series_is_one_line_through_its_samples() {
        let mut tuning = Tuning::new();
        for step in 0..100 {
            let at = f64::from(step) / 10.0;
            tuning.series[0].push(at, at.sin());
            tuning.series[1].push(at, at.cos());
        }
        let (from, to) = window(9.9);
        let borrowed: Vec<&Series> = tuning.series().iter().collect();
        let range = auto_range(&borrowed, from, to).expect("a range");
        let drawn = lines(tuning.series(), range, from, to);
        assert_eq!(drawn.len(), 2);
        for line in &drawn {
            assert_eq!(line.points.len(), 100, "a point a sample");
            assert!(line.points.windows(2).all(|pair| pair[0].0 < pair[1].0));
            assert!(
                line.points
                    .iter()
                    .all(|(_, y)| (0.0..=1.0).contains(y)),
                "the range holds the line"
            );
        }
        assert_ne!(drawn[0].colour, drawn[1].colour);
    }

    /// No Clear button: the C#'s graph has none - playback starting empties it - and this one's
    /// is gone (the owner's word of 2026-10-16). The id is put together here so that this test's
    /// own text is not what it looks for.
    #[test]
    fn the_graph_has_no_clear_button() {
        let id = ["tuning", "clear"].join("-");
        assert!(!include_str!("tuning.rs").contains(&format!("\"{id}\"")));
    }

    /// Clearing - as Play does when it starts a log - empties every series and takes the clock
    /// again, so the next sample is at its start; the fields chosen stay.
    /// `// C#: GCSViews/FlightData.cs:569-590`
    #[test]
    fn clearing_empties_the_graph_and_starts_its_clock_again() {
        let mut tuning = Tuning::new();
        tuning.set_visible(true);
        assert_eq!((tuning.samples(), tuning.newest()), (0, None));
        for step in 0..30 {
            let at = 100.0 + f64::from(step) / 10.0;
            tuning.series[0].push(at, at.sin());
        }
        tuning.series[1].push(100.5, 1.0);
        assert_eq!(tuning.samples(), 30);
        assert!(tuning.newest().is_some_and(|at| at > 102.0));
        tuning.clear();
        assert_eq!((tuning.samples(), tuning.newest()), (0, None));
        assert_eq!(tuning.series().len(), 2);
        let mut state = mp_vehicle::VehicleState::default();
        state.messages_applied = 1;
        let mut view = crate::telemetry::TelemetryView::disconnected(String::new());
        view.state = Some(std::sync::Arc::new(state));
        tuning.sample(&view);
        assert_eq!(tuning.samples(), 1);
        assert!(tuning.newest().is_some_and(|at| at < 1.0));
    }

    /// Ten seconds of a sine on roll, the graph showing.
    fn sampled() -> Tuning {
        let mut tuning = Tuning::new();
        tuning.set_visible(true);
        for step in 0..100 {
            let at = 20.0 + f64::from(step) / 10.0;
            tuning.series[0].push(at, at.sin());
        }
        tuning
    }

    /// The graph zooms as `zg1` does, and `ZedGraphTimer` puts a zoomed x axis back on the rolling
    /// window at the next sample, the y axis left as the zoom made it; Un-Zoom brings back what
    /// the wheel replaced.
    /// `// C#: GCSViews/FlightData.cs:5454-5461`
    #[test]
    fn a_zoom_keeps_its_y_axis_and_the_timer_takes_its_x_axis_back() {
        let mut tuning = sampled();
        let shown = tuning.shown().expect("something shown");
        assert_eq!(shown.x, window(29.9));
        let automatic_y = shown.y_axis().expect("a y axis");
        // A notch away from the user: everything a tenth narrower about the middle.
        assert!(tuning.chart.control.wheel(Some(shown.clone()), 1.0, (0.5, 0.5)));
        let zoomed = tuning.shown().expect("something shown");
        let span = |range: Range| range.high - range.low;
        let y = zoomed.y_axis().expect("a y axis");
        assert!((span(y) - 0.9 * span(automatic_y)).abs() < 1e-9);
        assert!((zoomed.x.1 - zoomed.x.0 - 9.0).abs() < 1e-9);
        // The next sample: the time is past a step short of the zoomed end, so x rolls back.
        tuning.roll();
        let rolled = tuning.shown().expect("something shown");
        assert_eq!(rolled.x, window(29.9));
        assert_eq!(rolled.y_axis(), Some(y), "the y axis stays zoomed");
        assert_eq!(tuning.chart.control.zoom().depth(), 1);
        // Un-Zoom: automatic again.
        assert_eq!(
            tuning.chart.control.choose("unzoom"),
            mp_chart::zoom::Chosen::Zoomed
        );
        assert!(!tuning.chart.control.zoom().is_zoomed());
        assert_eq!(tuning.shown(), Some(shown));
    }

    /// A rectangle dragged over the plot zooms both axes to it; the x axis then rolls back.
    #[test]
    fn a_dragged_rectangle_zooms_the_y_axis_to_it() {
        let mut tuning = sampled();
        let shown = tuning.shown().expect("something shown");
        let range = shown.y_axis().expect("a y axis");
        assert!(tuning.chart.control.press(
            (0.25, 0.25),
            mp_chart::zoom::Button::Left,
            mp_chart::zoom::Keys::default()
        ));
        tuning.chart.control.motion(Some(shown.clone()), (0.75, 0.75));
        assert!(
            tuning
                .chart
                .control
                .release(Some(shown.clone()), (400.0, 120.0))
        );
        let zoomed = tuning.shown().expect("something shown");
        let y = zoomed.y_axis().expect("a y axis");
        let quarter = (range.high - range.low) / 4.0;
        assert!((y.low - (range.low + quarter)).abs() < 1e-9, "{y:?}");
        assert!((y.high - (range.high - quarter)).abs() < 1e-9, "{y:?}");
        assert!((zoomed.x.0 - (shown.x.0 + 2.5)).abs() < 1e-9);
        tuning.roll();
        assert_eq!(tuning.shown().map(|shown| shown.x), Some(window(29.9)));
    }

    /// Play's `XAxis.Scale.Min = 0`, `Max = 1`: a zoomed x axis back at the start, its y axis kept.
    /// `// C#: GCSViews/FlightData.cs:592-593`
    #[test]
    fn play_puts_a_zoomed_x_axis_back_at_the_start() {
        let mut tuning = sampled();
        let shown = tuning.shown().expect("something shown");
        assert!(tuning.chart.control.wheel(Some(shown), 1.0, (0.5, 0.5)));
        let y = tuning
            .chart
            .control
            .zoom()
            .current()
            .and_then(Plain::y_axis);
        tuning.clear();
        let current = tuning.chart.control.zoom().current().expect("still zoomed");
        assert_eq!(current.x, window(0.0));
        assert_eq!(current.y_axis(), y);
    }

    /// Show Point Values' words: the point nearest the pointer as `( x, y )`, each as .NET's "G"
    /// writes it; nothing further than seven pixels.
    #[test]
    fn point_values_are_zedgraphs_words() {
        let mut tuning = Tuning::new();
        tuning.series[0].push(1.0, 0.5);
        tuning.series[0].push(2.0, -0.25);
        let shown = Plain::new(
            (0.0, 10.0),
            Range {
                low: -1.0,
                high: 1.0,
            },
        );
        // (2, -0.25) is at a fifth across and five eighths down.
        assert_eq!(
            tuning.point_text(&shown, (0.2, 0.625), (400.0, 120.0)),
            Some("( 2, -0.25 )".to_owned())
        );
        assert_eq!(
            tuning.point_text(&shown, (0.6, 0.5), (400.0, 120.0)),
            None
        );
    }

    /// The zoom script's names are the chart's: its plotting area, its menu's items and the facts
    /// `Chart::record_facts` writes under `tuning.chart`.
    #[test]
    fn the_zoom_scripts_names_exist() {
        zedgraph::assert_script_names(
            include_str!("../../../tests/gui/tuning-graph-zoom.gui"),
            CHART_ID,
            FACTS,
            &["tuning-show"],
            &[],
        );
    }

    /// Every field has a colour, including past the end of the table.
    #[test]
    fn the_colour_table_covers_every_field() {
        for index in 0..FIELDS.len() {
            let colour = TRACE_COLOURS
                .get(index % TRACE_COLOURS.len())
                .copied()
                .unwrap_or(theme::TEXT);
            assert_ne!(colour, 0, "field {index} has no colour");
        }
    }
}
