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

//! The demo pointer - the owner's Welcome-Demo-Sitl plugin (2026-10-05), not in the C#: a cursor
//! drawn over the window that moves to a control, or a place on the map, as a hand would, and
//! clicks it there. The click is a real one: a mouse down and up dispatched through the window,
//! which gpui hit-tests as it does a pilot's, so the demo drives the planner by the path a user
//! takes. Plugins ask for it through plugin.wit's demo calls (plugins_ui.rs serves them); the
//! planner's probe (probe.rs) says where each named control is.

// This module is internal to the binary; `pub` here documents intent rather than exporting API.
#![allow(unreachable_pub)]

use std::collections::VecDeque;

use gpui::{
    AnyElement, Context, KeyDownEvent, Keystroke, Modifiers, MouseButton, MouseDownEvent,
    MouseMoveEvent, MouseUpEvent, PathBuilder, PlatformInput, Window, canvas, div, point,
    prelude::*, px, rgb,
};
use web_time::{Duration, Instant};

use crate::MissionPlanner;

/// How long a click's ring is drawn after it.
const RING: Duration = Duration::from_millis(400);

/// A move under way: from where, to where, since when, for how long, and the button clicked at
/// its end.
#[derive(Debug, Clone, Copy)]
struct Gesture {
    from: (f32, f32),
    to: (f32, f32),
    started: Instant,
    took: Duration,
    button: MouseButton,
}

/// What the pointer's owner types once its move is done.
#[derive(Debug)]
enum Typed {
    /// Text, then Enter.
    Line(String),
    /// Text alone.
    Text(String),
    /// A key by its name.
    Key(String),
}

/// The pointer: where it is drawn, the move under way, and what to type after it.
#[derive(Debug, Default)]
pub struct DemoPointer {
    at: Option<(f32, f32)>,
    gesture: Option<Gesture>,
    typing: VecDeque<Typed>,
    clicked: Option<((f32, f32), Instant)>,
    /// The clicks asked for so far, and the last one's target: a control's name, or `map`.
    clicks: usize,
    last: Option<String>,
    /// The demo is over: the pointer goes once its last gesture and ring are done.
    ended: bool,
    /// User paused the demo via the top-right `[DEMO Running..]` / `[DEMO Paused.]` toggle.
    paused: bool,
    /// When the current pause began, so resuming shifts in-flight gesture and script clocks.
    paused_at: Option<Instant>,
}

impl DemoPointer {
    /// The pointer moves to `to`, window pixels, over `millis`, and clicks there on `target`
    /// (a control's name, or `map`). It starts from where it is, or at `to` the first time. The
    /// probe is switched on so the planner keeps measuring its controls for the next asks.
    pub fn click_at(&mut self, to: (f32, f32), target: &str, millis: u32, now: Instant) {
        self.move_to(to, target, millis, now, MouseButton::Left);
    }

    /// The same with the right button: what opens the map's menu where it lands.
    pub fn right_click_at(&mut self, to: (f32, f32), target: &str, millis: u32, now: Instant) {
        self.move_to(to, target, millis, now, MouseButton::Right);
    }

    /// The demo over: the pointer is drawn no more once its last gesture and its ring are done.
    pub fn end(&mut self) {
        self.ended = true;
        self.paused = false;
        self.paused_at = None;
    }

    /// Whether the demo has finished.
    #[must_use]
    pub const fn is_ended(&self) -> bool {
        self.ended
    }

    /// Whether any demo pointer move or click has started.
    #[must_use]
    pub const fn has_started(&self) -> bool {
        self.at.is_some() || self.clicks > 0
    }

    /// Whether the user has paused the demo.
    #[must_use]
    pub const fn is_paused(&self) -> bool {
        self.paused
    }

    /// Pauses or resumes the demo at `now`. When resuming, shifts any in-flight gesture and ring
    /// timestamps forward by the pause duration and returns that duration so `demo_script::Player`
    /// can shift its own step timers by the same amount.
    pub fn set_paused(&mut self, paused: bool, now: Instant) -> Option<Duration> {
        if paused == self.paused {
            return None;
        }
        if paused {
            self.paused = true;
            self.paused_at = Some(now);
            None
        } else {
            self.paused = false;
            let delta = self
                .paused_at
                .take()
                .map_or(Duration::ZERO, |at| now.saturating_duration_since(at));
            if let Some(gesture) = &mut self.gesture {
                gesture.started += delta;
            }
            if let Some((_, at)) = &mut self.clicked {
                *at += delta;
            }
            Some(delta)
        }
    }

    /// Toggles pause state at `now`, returning the elapsed pause duration when resuming.
    pub fn toggle_pause(&mut self, now: Instant) -> Option<Duration> {
        self.set_paused(!self.paused, now)
    }

    /// Whether the pointer is drawn at `now`.
    #[must_use]
    pub fn shown(&self, now: Instant) -> bool {
        self.at.is_some() && (!self.ended || self.active(now))
    }

    /// A move to `to` begun, ending in a click of `button`.
    fn move_to(
        &mut self,
        to: (f32, f32),
        target: &str,
        millis: u32,
        now: Instant,
        button: MouseButton,
    ) {
        crate::probe::enable();
        self.clicks += 1;
        self.last = Some(target.to_owned());
        let from = self.at.unwrap_or(to);
        self.gesture = Some(Gesture {
            from,
            to,
            started: now,
            took: Duration::from_millis(u64::from(millis)),
            button,
        });
        self.at = Some(from);
    }

    /// The pointer to the centre of the control the probe names `control`, and a click there;
    /// false when it is not on screen (the probe is switched on, so a later ask can find it).
    pub fn click_control(&mut self, control: &str, millis: u32, now: Instant) -> bool {
        match visible_centre(control) {
            Some(centre) => {
                self.click_at(centre, control, millis, now);
                true
            }
            None => false,
        }
    }

    /// `text`, then Enter, typed into what has the keyboard once the move under way is done.
    pub fn type_text(&mut self, text: String) {
        self.typing.push_back(Typed::Line(text));
    }

    /// `text` alone, with no Enter after it: the demo list's `type` (demo_script.rs).
    pub fn type_plain(&mut self, text: String) {
        self.typing.push_back(Typed::Text(text));
    }

    /// A key by its name - `Escape`, `Return`, `ctrl+f` - pressed once the move under way is
    /// done: the demo list's `key`.
    pub fn press_key(&mut self, name: String) {
        self.typing.push_back(Typed::Key(name));
    }

    /// Whether a move or typing is still to come, or the user paused the demo.
    ///
    /// Returning `true` while paused also pauses the `Welcome-Demo-Sitl` WASM plugin in place
    /// (its loop checks `host::demo_busy()` before advancing ticks or steps) without losing state
    /// or timing out any wait.
    #[must_use]
    pub fn busy(&self) -> bool {
        self.paused || self.gesture.is_some() || !self.typing.is_empty()
    }

    /// The clicks asked for so far, and the last one's target, for the facts.
    #[must_use]
    pub fn clicks(&self) -> (usize, Option<&str>) {
        (self.clicks, self.last.as_deref())
    }

    /// Whether anything is animating right now, so the window keeps painting.
    #[must_use]
    pub fn active(&self, now: Instant) -> bool {
        !self.paused
            && (self.gesture.is_some()
                || !self.typing.is_empty()
                || self
                    .clicked
                    .is_some_and(|(_, at)| now.saturating_duration_since(at) < RING))
    }

    /// Once a frame: the pointer moved along its gesture (eased in and out, as a hand moves), the
    /// click dispatched when it arrives, then any typing. Events go through the window after this
    /// update of the planner, whose own handlers they reach.
    pub fn tick(&mut self, now: Instant, window: &mut Window, cx: &mut Context<MissionPlanner>) {
        if self.paused {
            return;
        }
        if let Some(gesture) = self.gesture {
            let elapsed = now.saturating_duration_since(gesture.started);
            let done = gesture.took.is_zero() || elapsed >= gesture.took;
            let t = if done {
                1.0
            } else {
                elapsed.as_secs_f32() / gesture.took.as_secs_f32()
            };
            let eased = t * t * (3.0 - 2.0 * t);
            let at = (
                (gesture.to.0 - gesture.from.0).mul_add(eased, gesture.from.0),
                (gesture.to.1 - gesture.from.1).mul_add(eased, gesture.from.1),
            );
            self.at = Some(at);
            if done {
                self.gesture = None;
                self.clicked = Some((gesture.to, now));
                let position = point(px(gesture.to.0), px(gesture.to.1));
                let button = gesture.button;
                window.defer(cx, move |window, cx| click(position, button, window, cx));
            }
            return;
        }
        if let Some(typed) = self.typing.pop_front() {
            window.defer(cx, move |window, cx| match typed {
                Typed::Line(text) => type_keys(&text, true, window, cx),
                Typed::Text(text) => type_keys(&text, false, window, cx),
                Typed::Key(name) => press(&name, window, cx),
            });
        }
    }

    /// The cursor and a click's ring, drawn over everything, or nothing before the first move.
    #[must_use]
    pub fn cursor(&self, now: Instant) -> Option<AnyElement> {
        if !self.shown(now) {
            return None;
        }
        let (x, y) = self.at?;
        let ring = self
            .clicked
            .filter(|(_, at)| now.saturating_duration_since(*at) < RING)
            .map(|(centre, at)| {
                (
                    centre,
                    now.saturating_duration_since(at).as_secs_f32() / RING.as_secs_f32(),
                )
            });
        Some(
            div()
                .absolute()
                .top_0()
                .left_0()
                .size_full()
                .child(
                    canvas(
                        |_, _, _| (),
                        move |_bounds, (), window, _cx| paint_cursor(window, (x, y), ring),
                    )
                    .size_full(),
                )
                .into_any_element(),
        )
    }
}

/// Whether the control the probe names is on screen, some of it seen.
#[must_use]
pub fn visible(control: &str) -> bool {
    visible_centre(control).is_some()
}

/// The middle of what shows of a control, for a click there.
#[must_use]
pub fn centre(control: &str) -> Option<(f32, f32)> {
    visible_centre(control)
}

/// A point across and down a control's box, as parts of it - the demo list's `map@0.40x0.40`,
/// as `--record` writes a click in a map (click_log.rs) - when that point is on screen.
#[must_use]
pub fn part(control: &str, across: f32, down: f32) -> Option<(f32, f32)> {
    let (rect, seen) = crate::probe::placement(control)?;
    let at = (
        rect.width.mul_add(across, rect.x),
        rect.height.mul_add(down, rect.y),
    );
    let inside = at.0 >= seen.x
        && at.0 <= seen.x + seen.width
        && at.1 >= seen.y
        && at.1 <= seen.y + seen.height;
    inside.then_some(at)
}

/// The centre of what can be seen of a control the probe saw in its last frame: the control cut
/// to the window and the boxes that clip it, so a control half scrolled away is clicked on its
/// shown half.
fn visible_centre(control: &str) -> Option<(f32, f32)> {
    let (rect, seen) = crate::probe::placement(control)?;
    let left = rect.x.max(seen.x);
    let top = rect.y.max(seen.y);
    let right = (rect.x + rect.width).min(seen.x + seen.width);
    let bottom = (rect.y + rect.height).min(seen.y + seen.height);
    (right > left && bottom > top).then(|| ((left + right) / 2.0, (top + bottom) / 2.0))
}

/// A click of `button` at `position`: the pointer there, the button down and up, as a mouse gives
/// them.
fn click(
    position: gpui::Point<gpui::Pixels>,
    button: MouseButton,
    window: &mut Window,
    cx: &mut gpui::App,
) {
    let modifiers = Modifiers::default();
    window.dispatch_event(
        PlatformInput::MouseMove(MouseMoveEvent {
            position,
            pressed_button: None,
            modifiers,
        }),
        cx,
    );
    window.dispatch_event(
        PlatformInput::MouseDown(MouseDownEvent {
            button,
            position,
            modifiers,
            click_count: 1,
            first_mouse: false,
        }),
        cx,
    );
    window.dispatch_event(
        PlatformInput::MouseUp(MouseUpEvent {
            button,
            position,
            modifiers,
            click_count: 1,
        }),
        cx,
    );
}

/// A key's name as a list or `xdotool` writes it - `Escape`, `Return`, `ctrl+f` - as gpui's
/// keystroke: the key in lower case, `Return` its `enter`, the modifiers before a `+`.
fn keystroke(name: &str) -> Keystroke {
    let mut modifiers = Modifiers::default();
    let mut parts: Vec<&str> = name.split('+').collect();
    let key = parts.pop().unwrap_or_default();
    for modifier in parts {
        match modifier.to_ascii_lowercase().as_str() {
            "ctrl" | "control" => modifiers.control = true,
            "alt" => modifiers.alt = true,
            "shift" => modifiers.shift = true,
            "super" | "cmd" | "win" => modifiers.platform = true,
            _ => {}
        }
    }
    let key = match key.to_ascii_lowercase().as_str() {
        "return" | "kp_enter" => "enter".to_owned(),
        "esc" => "escape".to_owned(),
        "prior" => "pageup".to_owned(),
        "next" => "pagedown".to_owned(),
        other => other.to_owned(),
    };
    Keystroke {
        modifiers,
        key,
        key_char: None,
    }
}

/// A key by its name, pressed into what has the keyboard.
fn press(name: &str, window: &mut Window, cx: &mut gpui::App) {
    window.dispatch_event(
        PlatformInput::KeyDown(KeyDownEvent {
            keystroke: keystroke(name),
            is_held: false,
            prefer_character_input: false,
        }),
        cx,
    );
}

/// `text` a key at a time, and then Enter when `enter`, into what has the keyboard.
fn type_keys(text: &str, enter: bool, window: &mut Window, cx: &mut gpui::App) {
    let key = |key: String, key_char: Option<String>| {
        PlatformInput::KeyDown(KeyDownEvent {
            keystroke: Keystroke {
                modifiers: Modifiers::default(),
                key,
                key_char,
            },
            is_held: false,
            prefer_character_input: false,
        })
    };
    for c in text.chars() {
        window.dispatch_event(key(c.to_string(), Some(c.to_string())), cx);
    }
    if enter {
        window.dispatch_event(key("enter".to_owned(), None), cx);
    }
}

/// An arrow cursor at `tip`, white with a dark edge, and a widening ring where it last clicked.
fn paint_cursor(window: &mut Window, (x, y): (f32, f32), ring: Option<((f32, f32), f32)>) {
    if let Some(((cx, cy), progress)) = ring {
        let radius = 6.0 + 18.0 * progress;
        let mut path = PathBuilder::stroke(px(2.0));
        for step in 0..=32u8 {
            let angle = f32::from(step) / 32.0 * std::f32::consts::TAU;
            let p = point(
                px(radius.mul_add(angle.cos(), cx)),
                px(radius.mul_add(angle.sin(), cy)),
            );
            if step == 0 {
                path.move_to(p);
            } else {
                path.line_to(p);
            }
        }
        if let Ok(path) = path.build() {
            window.paint_path(
                path,
                gpui::Hsla::from(rgb(0x00_d4_ff)).opacity(1.0 - progress),
            );
        }
    }
    let arrow = [
        (0.0, 0.0),
        (0.0, 18.0),
        (4.5, 14.0),
        (7.5, 21.0),
        (10.5, 19.5),
        (7.5, 13.0),
        (13.0, 13.0),
    ];
    let shape = |builder: &mut PathBuilder, grow: f32| {
        for (i, (ax, ay)) in arrow.iter().enumerate() {
            let p = point(px(x + ax * grow), px(y + ay * grow));
            if i == 0 {
                builder.move_to(p);
            } else {
                builder.line_to(p);
            }
        }
        builder.close();
    };
    let mut edge = PathBuilder::fill();
    shape(&mut edge, 1.15);
    if let Ok(path) = edge.build() {
        window.paint_path(path, rgb(0x0d_11_17));
    }
    let mut body = PathBuilder::fill();
    shape(&mut body, 1.0);
    if let Ok(path) = body.build() {
        window.paint_path(path, rgb(0xff_ff_ff));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The pointer is drawn from its first move, and once the demo says it is over it goes when
    /// its last gesture and the click's ring are done - not before.
    #[test]
    fn the_pointer_goes_when_the_demo_ends() {
        let start = Instant::now();
        let mut pointer = DemoPointer::default();
        assert!(!pointer.shown(start));
        pointer.right_click_at((10.0, 10.0), "map", 100, start);
        assert!(pointer.shown(start));
        pointer.end();
        // The gesture still under way: drawn.
        assert!(pointer.shown(start));
        // Its click made (as `tick` makes it) and the ring drawing: drawn.
        pointer.gesture = None;
        pointer.clicked = Some(((10.0, 10.0), start));
        assert!(pointer.shown(start + Duration::from_millis(100)));
        // The ring done: gone.
        assert!(!pointer.shown(start + RING + Duration::from_millis(1)));
        assert!(
            pointer
                .cursor(start + RING + Duration::from_millis(1))
                .is_none()
        );
    }

    #[test]
    fn pausing_holds_busy_and_shifts_gesture_clock_on_resume() {
        let t0 = Instant::now();
        let mut pointer = DemoPointer::default();
        pointer.click_at((100.0, 200.0), "tab-plan", 1000, t0);
        assert!(!pointer.is_paused());
        assert!(pointer.busy());
        assert!(pointer.active(t0));

        // Pause 200 ms into a 1000 ms move.
        let t_pause = t0 + Duration::from_millis(200);
        assert_eq!(pointer.toggle_pause(t_pause), None);
        assert!(pointer.is_paused());
        // Still reports busy (so Welcome-Demo-Sitl waits), but does not animate while paused.
        assert!(pointer.busy());
        assert!(!pointer.active(t_pause));
        assert!(pointer.shown(t_pause));

        // Resume 5 seconds later: gesture start shifts forward by 5 s so it resumes smoothly.
        let t_resume = t_pause + Duration::from_secs(5);
        assert_eq!(pointer.toggle_pause(t_resume), Some(Duration::from_secs(5)));
        assert!(!pointer.is_paused());
        assert!(pointer.active(t_resume));
        let gesture = pointer.gesture.expect("gesture kept across pause");
        assert_eq!(gesture.started, t0 + Duration::from_secs(5));
    }
}
