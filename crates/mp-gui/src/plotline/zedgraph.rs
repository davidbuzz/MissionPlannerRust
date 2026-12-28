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

//! A `ZedGraphControl` on screen: [`mp_chart::zoom`]'s zoom, pan, stack and context menu wired to
//! the mouse, the rectangle a drag draws, the menu, the point value under the pointer, and Copy
//! and Save Image As... - one piece every graph here gets, each with its own control's settings.
//!
//! A graph keeps a [`Chart`] and hands [`attach`] its plotting area, what the area shows this
//! frame and how to reach the chart again from the window's state. From then on, as on every
//! `ZedGraphControl` in Mission Planner:
//!
//! * a left press starts a rectangle, Ctrl with it or the middle button a pan; the right button
//!   opens the menu; the second press of a double click is the screen's own, if it has one;
//! * the wheel zooms one step an event, by its sign;
//! * the menu's items do what [`mp_chart::zoom::Control::choose`] says, Copy putting a picture of
//!   the graph on the clipboard and saying "Image copied to clipboard", as `IsShowCopyMessage`
//!   has it, and Save Image As... asking for a file in the planner's own chooser
//!   ([`crate::config::firmware::path_box_in`]) with ZedGraph's filter, and writing the picture
//!   in the format chosen.
//!
//! The picture is the port's, not GDI+'s: a graph's plotting area with its curves, and its words
//! above and below, drawn by the software rasteriser the log map is drawn with (`tiny_skia`,
//! [`crate::log_map`]) in the planner's colours and `SystemFonts.DefaultFont` - where the C#'s
//! `MasterPane.GetImage` is the control as GDI+ paints it. The clipboard gets a PNG, where the
//! C# puts a bitmap. EMF, the dialog's first type, is a Windows metafile GDI+ records the drawing
//! into; there is no metafile to make here, so it is said on the status line that it is not
//! ported, quietly, and nothing is written - the dialog's other five types are. The dialog asks
//! no overwrite question (`OverwritePrompt`), and the picture is the graph as Save Image As...
//! found it, where the C#'s is drawn as the dialog closes.
//!
//! Escape during a drag (`ZedGraphControl_KeyDown`) is [`mp_chart::zoom::Control::cancel`]; no
//! graph here takes the keyboard, so nothing calls it yet.
//! `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:393-878, 1185-1210;
//! ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:98-433;
//! ExtLibs/ZedGraph/ZedGraph/ZedGraphLocale.resx`

// This module is internal to the binary; `pub` here documents intent rather than exporting API.
#![allow(unreachable_pub)]

use std::cell::Cell;
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::sync::atomic::Ordering;

use gpui::{
    AnyElement, Bounds, ClipboardItem, Context, Div, FocusHandle, Hsla, KeyDownEvent,
    MouseButton, Pixels, SharedString, Size, Stateful, Window, canvas, div, prelude::*, px,
    relative, rgb,
};
use mp_chart::Range;
use mp_chart::zoom::{Axes, Button, Chosen, Control, Keys, Kind, Settings};
use tiny_skia::{Color, FillRule, Paint, PathBuilder, Pixmap, Stroke, Transform};

use crate::MissionPlanner;
use crate::config::firmware::{BoxIds, PathBox};
use crate::textfield::KeyOutcome;
use crate::ui::theme;

/// Pixels a wheel notch is taken as; only the sign of a wheel event is read.
const WHEEL_NOTCH: f32 = 20.0;

/// `zoomborder`: the rectangle a drag draws, a dashed pen of `Color.Wheat`.
/// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:1185`
const WHEAT: u32 = 0xf5_de_b3;

/// `copied_to_clip`, what Copy says.
/// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:252-257;
/// ExtLibs/ZedGraph/ZedGraph/ZedGraphLocale.resx`
pub const COPIED: &str = "Image copied to clipboard";

/// `SaveAs`'s `_saveFileDialog.Filter`.
/// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:373-379`
pub const SAVE_FILTER: &str = "Emf Format (*.emf)|*.emf|PNG Format (*.png)|*.png|Gif Format (*.gif)|*.gif|Jpeg Format (*.jpg)|*.jpg|Tiff Format (*.tif)|*.tif|Bmp Format (*.bmp)|*.bmp";

/// The message box after Copy, and Save Image As...'s dialog: one of each can be up at a time,
/// over everything, so every graph's share these ids.
const COPIED_ID: &str = "chart-copied";
/// Its OK.
const COPIED_OK: &str = "chart-copied-ok";
/// Save Image As...'s dialog.
const SAVE_IDS: BoxIds = BoxIds {
    question: "chart-save-question",
    yes: "chart-save-question-yes",
    no: "chart-save-question-no",
    message: "chart-save-message",
    ok: "chart-save-message-ok",
    path: "chart-save",
    path_value: "chart-save-value",
    path_ok: "chart-save-ok",
    path_cancel: "chart-save-cancel",
};

/// The window's size before a graph has been laid out once: the size the scripts run at.
const FALLBACK_VIEWPORT: (f32, f32) = (1600.0, 1200.0);

/// The size words are written in on a picture: `SystemFonts.DefaultFont`, 8.25 points.
const WORD_PIXELS: f64 = 11.0;

/// A picture's edge round its plot and words, and the height of a line of words.
const PICTURE_MARGIN: f32 = 8.0;
/// A line of words on a picture.
const PICTURE_LINE: f32 = 16.0;

/// The types of Save Image As...'s filter, in its order, `FilterIndex` from 1.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    /// "Emf Format", `SaveEmfFile`: a GDI+ metafile, not ported.
    Emf,
    /// "PNG Format", `ImageFormat.Png`.
    Png,
    /// "Gif Format", `ImageFormat.Gif`.
    Gif,
    /// "Jpeg Format", `ImageFormat.Jpeg`.
    Jpeg,
    /// "Tiff Format", `ImageFormat.Tiff`.
    Tiff,
    /// "Bmp Format", `ImageFormat.Bmp`.
    Bmp,
}

impl Format {
    /// The filter's types, in order.
    pub const ALL: [Self; 6] = [
        Self::Emf,
        Self::Png,
        Self::Gif,
        Self::Jpeg,
        Self::Tiff,
        Self::Bmp,
    ];

    /// The type of the filter's entry `index`, from 0: `FilterIndex` less one. The C# writes PNG
    /// for an index past the six (`ImageFormat format = ImageFormat.Png`).
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:407-422`
    #[must_use]
    pub fn of_index(index: usize) -> Self {
        Self::ALL.get(index).copied().unwrap_or(Self::Png)
    }

    /// The extension the dialog adds to a name typed without one: the entry's pattern's.
    #[must_use]
    pub const fn extension(self) -> &'static str {
        match self {
            Self::Emf => "emf",
            Self::Png => "png",
            Self::Gif => "gif",
            Self::Jpeg => "jpg",
            Self::Tiff => "tif",
            Self::Bmp => "bmp",
        }
    }

    /// The entry's name, as the filter writes it.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Emf => "Emf Format",
            Self::Png => "PNG Format",
            Self::Gif => "Gif Format",
            Self::Jpeg => "Jpeg Format",
            Self::Tiff => "Tiff Format",
            Self::Bmp => "Bmp Format",
        }
    }

    /// What the `image` crate writes it as; none for EMF.
    #[must_use]
    pub const fn encoding(self) -> Option<image::ImageFormat> {
        match self {
            Self::Emf => None,
            Self::Png => Some(image::ImageFormat::Png),
            Self::Gif => Some(image::ImageFormat::Gif),
            Self::Jpeg => Some(image::ImageFormat::Jpeg),
            Self::Tiff => Some(image::ImageFormat::Tiff),
            Self::Bmp => Some(image::ImageFormat::Bmp),
        }
    }
}

/// What Copy and Save Image As... draw: a graph as this port shows it.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Picture {
    /// Pixels across.
    pub width: u32,
    /// Pixels down.
    pub height: u32,
    /// The plotting area: left, top, width and height, in the picture's pixels.
    pub plot: (f32, f32, f32, f32),
    /// Each curve: its points as fractions of the plot - x from the left, y from the top, beyond
    /// `0..=1` where it leaves - and its colour, `0xRRGGBB`.
    pub lines: Vec<(Vec<(f32, f32)>, u32)>,
    /// Each line of words: the text, its top-left in the picture's pixels, and its colour.
    pub words: Vec<(String, (f32, f32), u32)>,
}

impl Picture {
    /// A graph's picture: its plot `size` pixels with `lines` in it, `above` written over it and
    /// `below` under it, a line each.
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        clippy::cast_precision_loss
    )] // a picture's pixels, a few lines of words
    pub fn of(
        size: (f32, f32),
        lines: &[crate::plotline::Line],
        above: &[String],
        below: &[String],
    ) -> Self {
        let (width, height) = (size.0.max(1.0), size.1.max(1.0));
        let top = PICTURE_LINE.mul_add(above.len() as f32, PICTURE_MARGIN);
        let bottom = top + height + 4.0;
        let words = above
            .iter()
            .enumerate()
            .map(|(row, text)| {
                (
                    text.clone(),
                    (
                        PICTURE_MARGIN,
                        PICTURE_LINE.mul_add(row as f32, PICTURE_MARGIN),
                    ),
                    theme::TEXT,
                )
            })
            .chain(below.iter().enumerate().map(|(row, text)| {
                (
                    text.clone(),
                    (PICTURE_MARGIN, PICTURE_LINE.mul_add(row as f32, bottom)),
                    theme::TEXT,
                )
            }))
            .collect();
        Self {
            width: 2.0f32.mul_add(PICTURE_MARGIN, width).ceil() as u32,
            height: PICTURE_LINE
                .mul_add(below.len() as f32, bottom + PICTURE_MARGIN)
                .ceil() as u32,
            plot: (PICTURE_MARGIN, top, width, height),
            lines: lines
                .iter()
                .map(|line| (line.points.clone(), rgb_of(line.colour)))
                .collect(),
            words,
        }
    }
}

/// A colour as `0xRRGGBB`.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // 0 to 255
fn rgb_of(colour: Hsla) -> u32 {
    let rgba = colour.to_rgb();
    let byte = |channel: f32| (channel.clamp(0.0, 1.0) * 255.0).round() as u32;
    (byte(rgba.r) << 16) | (byte(rgba.g) << 8) | byte(rgba.b)
}

/// A colour for the rasteriser.
fn skia(colour: u32) -> Color {
    let [_, r, g, b] = colour.to_be_bytes();
    Color::from_rgba8(r, g, b, 255)
}

/// Draws a picture: the panel round it, the plot's ground and border, each curve clipped to the
/// plot as `IsClippedToChartRect` clips it, and the words. `None` for a picture of no size.
#[must_use]
pub fn render(picture: &Picture) -> Option<Pixmap> {
    let mut pixmap = Pixmap::new(picture.width, picture.height)?;
    pixmap.fill(skia(theme::PANEL));
    let mut paint = Paint {
        anti_alias: true,
        ..Paint::default()
    };
    let (left, top, width, height) = picture.plot;
    if let Some(rect) = tiny_skia::Rect::from_xywh(left, top, width, height) {
        paint.set_color(skia(theme::BG));
        pixmap.fill_rect(rect, &paint, Transform::identity(), None);
        let border = PathBuilder::from_rect(rect);
        let mut clip = tiny_skia::Mask::new(pixmap.width(), pixmap.height());
        if let Some(clip) = clip.as_mut() {
            clip.fill_path(&border, FillRule::Winding, false, Transform::identity());
        }
        let pen = Stroke {
            width: crate::plotline::PEN,
            ..Stroke::default()
        };
        for (points, colour) in &picture.lines {
            let mut path = PathBuilder::new();
            for (index, (x, y)) in points.iter().enumerate() {
                let (across, down) = (x.mul_add(width, left), y.mul_add(height, top));
                if index == 0 {
                    path.move_to(across, down);
                } else {
                    path.line_to(across, down);
                }
            }
            if let Some(path) = path.finish() {
                paint.set_color(skia(*colour));
                pixmap.stroke_path(&path, &paint, &pen, Transform::identity(), clip.as_ref());
            }
        }
        paint.set_color(skia(theme::BORDER));
        pixmap.stroke_path(&border, &paint, &Stroke::default(), Transform::identity(), None);
    }
    if !picture.words.is_empty()
        && let Some(font) = crate::log_map::default_font()
    {
        for (text, at, colour) in &picture.words {
            write_words(&mut pixmap, &font, text, *at, *colour);
        }
    }
    Some(pixmap)
}

/// A line of words at `at`, its top left, from the font's outlines ([`crate::glyph_text`]).
fn write_words(pixmap: &mut Pixmap, font: &[u8], text: &str, at: (f32, f32), colour: u32) {
    let Ok(segments) = crate::glyph_text::outline(font, text, WORD_PIXELS) else {
        return;
    };
    let mut path = PathBuilder::new();
    #[allow(clippy::cast_possible_truncation)] // pixels
    let to = |value: f64| value as f32;
    for segment in segments {
        match segment {
            mp_mission::text_mission::Segment::MoveTo(x, y) => path.move_to(to(x), to(y)),
            mp_mission::text_mission::Segment::LineTo(x, y) => path.line_to(to(x), to(y)),
            mp_mission::text_mission::Segment::QuadTo { control, end } => {
                path.quad_to(to(control.0), to(control.1), to(end.0), to(end.1));
            }
            mp_mission::text_mission::Segment::CurveTo {
                control1,
                control2,
                end,
            } => path.cubic_to(
                to(control1.0),
                to(control1.1),
                to(control2.0),
                to(control2.1),
                to(end.0),
                to(end.1),
            ),
            mp_mission::text_mission::Segment::Close => path.close(),
        }
    }
    let Some(path) = path.finish() else {
        return;
    };
    let mut paint = Paint {
        anti_alias: true,
        ..Paint::default()
    };
    paint.set_color(skia(colour));
    pixmap.fill_path(
        &path,
        &paint,
        FillRule::Winding,
        Transform::from_translate(at.0, at.1),
        None,
    );
}

/// A picture written in `format`, as `ImageRender().Save(stream, format)` writes the bitmap.
///
/// # Errors
///
/// A picture of no size, or one the encoder refuses, as its reason.
pub fn encode(picture: &Picture, format: image::ImageFormat) -> Result<Vec<u8>, String> {
    let pixmap = render(picture).ok_or_else(|| "the graph has nothing to draw".to_owned())?;
    let mut rgb = Vec::with_capacity(pixmap.pixels().len() * 3);
    for pixel in pixmap.pixels() {
        let colour = pixel.demultiply();
        rgb.extend_from_slice(&[colour.red(), colour.green(), colour.blue()]);
    }
    let image = image::RgbImage::from_raw(pixmap.width(), pixmap.height(), rgb)
        .ok_or_else(|| "the graph's picture is the wrong size".to_owned())?;
    let mut bytes = std::io::Cursor::new(Vec::new());
    image::DynamicImage::ImageRgb8(image)
        .write_to(&mut bytes, format)
        .map_err(|error| error.to_string())?;
    Ok(bytes.into_inner())
}

/// The file Save Image As...'s dialog answers for what its box holds, with `AddExtension`: the
/// file named - a relative name from `directory`, the folder the dialog lists - with the chosen
/// entry's extension added to a name typed without one. `None` while it names no file - nothing
/// typed, or a folder - for which the dialog asks again.
#[must_use]
pub fn saved_file(typed: &str, format: Format, directory: &Path) -> Option<PathBuf> {
    crate::plan::dialog_path(typed, format.extension(), directory)
}

/// A picture written to `file` as `format`: `SaveAs`'s `ImageRender().Save(myStream, format)`.
///
/// # Errors
///
/// EMF, which is not ported; a picture that cannot be made; a file that cannot be written.
/// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:402-428`
pub fn write_picture(picture: &Picture, format: Format, file: &Path) -> Result<(), String> {
    let Some(encoding) = format.encoding() else {
        return Err(format!("{} is not ported", format.name()));
    };
    let bytes = encode(picture, encoding)?;
    mp_os::fs::write(file, bytes).map_err(|error| format!("{}: {error}", file.display()))
}

/// Show Point Values' words for a graph of series on one y axis, the flight screen's tuning graph
/// and the Raw Sensor window's: the point nearest `pointer`, a fraction of a plot `size` pixels
/// showing `shown`, as `"( " + x + ", " + y + " )"`, each in `PointValueFormat`'s "G".
/// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:628-656, 706-792`
#[must_use]
pub fn series_point_text(
    series: &[mp_chart::Series],
    shown: &mp_chart::zoom::Plain,
    pointer: (f64, f64),
    size: (f32, f32),
) -> Option<String> {
    let range = shown.y_axis()?;
    let curves = series.iter().map(|series| {
        (
            series.samples().map(|sample| (sample.at, sample.value)),
            range,
        )
    });
    let (_, (x, y)) = mp_chart::zoom::nearest(curves, shown.x, pointer, size)?;
    Some(format!(
        "( {}, {} )",
        mp_mission::dotnet::general_f64(x),
        mp_mission::dotnet::general_f64(y)
    ))
}

/// A double click at a place on the plotting area: the control's `DoubleClick`, or
/// `MouseDoubleClick`, where the screen wires one.
pub type DoubleClick = fn(&mut MissionPlanner, (f64, f64));

/// What a screen does on top of ZedGraph's own handling.
#[derive(Debug, Clone, Copy, Default)]
pub struct Hooks {
    /// `ZoomEvent`'s subscriber: what the screen does after a zoom, a pan or a menu's undo.
    pub zoomed: Option<fn(&mut MissionPlanner)>,
    /// A double click at a place on the plotting area: the control's `DoubleClick`, or
    /// `MouseDoubleClick`, where the screen wires one.
    pub double_click: Option<DoubleClick>,
}

impl Hooks {
    /// No hooks: ZedGraph's behaviour alone.
    pub const NONE: Self = Self {
        zoomed: None,
        double_click: None,
    };
}

/// Save Image As...'s dialog, while it is open.
#[derive(Debug)]
struct Saving {
    /// The box, its filter and the entry chosen.
    path: PathBox,
    /// What holds the keyboard while it is up.
    focus: FocusHandle,
    /// The graph as Save Image As... found it.
    picture: Picture,
}

/// One graph's `ZedGraphControl`: the mouse and menu ([`Control`]), where its plotting area was
/// last laid out, and Copy's and Save Image As...'s boxes.
#[derive(Debug)]
pub struct Chart<A> {
    /// The mouse, the zoom and the menu.
    pub control: Control<A>,
    /// Where the plotting area was last laid out, in window coordinates.
    bounds: Rc<Cell<Option<Bounds<Pixels>>>>,
    /// The window's size then, for the boxes' backdrops.
    viewport: Rc<Cell<Option<Size<Pixels>>>>,
    /// Whether Save Image As...'s box held the keyboard then.
    focused: Rc<Cell<bool>>,
    /// Save Image As...'s dialog, while it is open.
    saving: Option<Saving>,
    /// `_saveFileDialog.FilterIndex` less one, which the one dialog of a control keeps from one
    /// Save Image As... to the next: the first, EMF, as it starts.
    filter_index: usize,
    /// `_saveFileDialog.FileName`, kept likewise.
    file_name: String,
    /// `MessageBox.Show(str)` after Copy, while it is up.
    message: Option<&'static str>,
    /// What Copy or Save Image As... last made, for the facts.
    made: Option<String>,
    /// How the last zoom, pan or undo changed the ranges: the new x span and the first y axis's
    /// over the old, in thousandths, for the facts.
    step: Option<(i64, i64)>,
}

impl<A> Default for Chart<A> {
    fn default() -> Self {
        Self::new(Settings::ZEDGRAPH)
    }
}

impl<A: Clone> Clone for Chart<A> {
    /// The same zoom and menu, with no box open: a box's keyboard is its window's.
    fn clone(&self) -> Self {
        Self {
            control: self.control.clone(),
            bounds: Rc::new(Cell::new(self.bounds.get())),
            viewport: Rc::new(Cell::new(self.viewport.get())),
            focused: Rc::new(Cell::new(false)),
            saving: None,
            filter_index: self.filter_index,
            file_name: self.file_name.clone(),
            message: self.message,
            made: self.made.clone(),
            step: self.step,
        }
    }
}

impl<A: PartialEq> PartialEq for Chart<A> {
    /// The zoom, the menu and what the boxes keep; not where it was laid out.
    fn eq(&self, other: &Self) -> bool {
        self.control == other.control
            && self.filter_index == other.filter_index
            && self.file_name == other.file_name
            && self.message == other.message
            && self.made == other.made
            && self.step == other.step
    }
}

impl<A> Chart<A> {
    /// A control as `new ZedGraphControl()` makes one, with `settings` set on it.
    #[must_use]
    pub fn new(settings: Settings) -> Self {
        Self {
            control: Control::new(settings),
            bounds: Rc::new(Cell::new(None)),
            viewport: Rc::new(Cell::new(None)),
            focused: Rc::new(Cell::new(false)),
            saving: None,
            filter_index: 0,
            file_name: String::new(),
            message: None,
            made: None,
            step: None,
        }
    }

    /// Where a window position is on the plotting area, as fractions across and down, as it was
    /// last laid out.
    #[must_use]
    pub fn point(&self, window_x: f32, window_y: f32) -> Option<(f64, f64)> {
        let bounds = self.bounds.get()?;
        let (width, height) = (f32::from(bounds.size.width), f32::from(bounds.size.height));
        (width > 0.0 && height > 0.0).then(|| {
            (
                f64::from((window_x - f32::from(bounds.origin.x)) / width),
                f64::from((window_y - f32::from(bounds.origin.y)) / height),
            )
        })
    }

    /// The plotting area's size in pixels, as last laid out.
    #[must_use]
    pub fn size(&self) -> (f32, f32) {
        self.bounds.get().map_or((0.0, 0.0), |bounds| {
            (f32::from(bounds.size.width), f32::from(bounds.size.height))
        })
    }

    /// Where the plotting area was laid out: a test's stand-in for what the frame's layout records.
    #[cfg(test)]
    pub fn set_bounds(&self, bounds: Option<Bounds<Pixels>>) {
        self.bounds.set(bounds);
    }

    /// The point under the pointer, if Show Point Values is on: where a screen looks for the
    /// point to show.
    #[must_use]
    pub const fn point_query(&self) -> Option<(f64, f64)> {
        if self.control.point_values() {
            self.control.pointer()
        } else {
            None
        }
    }

    /// What Copy said, while its box is up.
    #[cfg(test)]
    #[must_use]
    pub const fn message(&self) -> Option<&'static str> {
        self.message
    }

    /// Copy's box closed.
    pub const fn close_message(&mut self) {
        self.message = None;
    }

    /// Copy: the picture on the clipboard as a PNG, and "Image copied to clipboard" said, as
    /// `IsShowCopyMessage` has it.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:227-278`
    ///
    /// # Errors
    ///
    /// A picture that cannot be made.
    pub fn copy(&mut self, picture: &Picture, cx: &mut gpui::App) -> Result<(), String> {
        let bytes = self.copied(picture)?;
        cx.write_to_clipboard(ClipboardItem::new_image(&gpui::Image::from_bytes(
            gpui::ImageFormat::Png,
            bytes,
        )));
        Ok(())
    }

    /// Copy's part that needs no clipboard: the PNG made, and the message.
    fn copied(&mut self, picture: &Picture) -> Result<Vec<u8>, String> {
        let bytes = encode(picture, image::ImageFormat::Png)?;
        self.made = Some(format!("copy {}x{}", picture.width, picture.height));
        if self.control.settings().show_copy_message {
            self.message = Some(COPIED);
        }
        Ok(bytes)
    }

    /// Save Image As... chosen: the dialog opens with the filter, the entry and the name the last
    /// one was left with, holding the keyboard.
    /// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:337-402`
    pub fn open_save(&mut self, picture: Picture, window: &mut Window, cx: &mut gpui::App) {
        let mut path = PathBox::new("", SAVE_FILTER);
        path.caption = crate::joystick::SAVE_AS;
        path.field.set(self.file_name.clone());
        path.filter_index.store(self.filter_index, Ordering::Relaxed);
        let focus = cx.focus_handle();
        focus.focus(window, cx);
        self.focused.set(true);
        self.saving = Some(Saving {
            path,
            focus,
            picture,
        });
    }

    /// A key in the dialog's box: Enter is its OK and Escape its Cancel. `None` if the box did
    /// not take it; otherwise whether it answered the dialog, and how.
    fn save_key(&mut self, event: &KeyDownEvent) -> Option<Option<bool>> {
        let saving = self.saving.as_mut()?;
        match saving.path.field.key(event) {
            KeyOutcome::Submitted => Some(Some(true)),
            KeyOutcome::Cancelled => Some(Some(false)),
            KeyOutcome::Changed => Some(None),
            KeyOutcome::Ignored => None,
        }
    }

    /// The dialog answered. Cancel closes it; OK with a file named writes the picture there in
    /// the entry chosen and closes it; OK with nothing named, or a folder, leaves it open. The
    /// entry and the name are kept for the next time. The file written, if one was.
    ///
    /// # Errors
    ///
    /// EMF, which is not ported, and a file that cannot be written: the dialog closes, and what
    /// went wrong is for the status line.
    pub fn answer_save(&mut self, ok: bool, directory: &Path) -> Result<Option<PathBuf>, String> {
        let Some(saving) = self.saving.take() else {
            return Ok(None);
        };
        self.filter_index = saving.path.filter_index.load(Ordering::Relaxed);
        if !ok {
            return Ok(None);
        }
        let format = Format::of_index(self.filter_index);
        let Some(file) = saved_file(saving.path.field.value(), format, directory) else {
            self.saving = Some(saving);
            return Ok(None);
        };
        self.file_name = file.display().to_string();
        write_picture(&saving.picture, format, &file)?;
        self.made = Some(format!("file {}", file.display()));
        Ok(Some(file))
    }
}

impl<A: Axes> Chart<A> {
    /// The ranges a step left, against what was shown before it, in thousandths: x, then the
    /// first y axis.
    fn note_step(&mut self, before: Option<&A>) {
        let Some(before) = before else {
            return;
        };
        let after = self.control.scales(before.clone());
        let ratio = |new: f64, old: f64| -> i64 {
            #[allow(clippy::cast_possible_truncation)] // thousandths of a ratio
            let ratio = (new / old * 1000.0).round() as i64;
            if old == 0.0 || !old.is_finite() {
                0
            } else {
                ratio
            }
        };
        let span = |x: (f64, f64)| x.1 - x.0;
        let y_span = |axes: &A| first_y(axes).map_or(0.0, |range| range.high - range.low);
        self.step = Some((
            ratio(span(after.x()), span(before.x())),
            ratio(y_span(&after), y_span(before)),
        ));
    }

    /// What a script can see of the graph, under `prefix`: `.zoom.depth`; `.zoom.undo`, what
    /// Un-Zoom would undo (`Un-Zoom`, `Un-Pan`, `none`); `.zoom.x` and `.zoom.y`, the ranges a
    /// zoom set for the x axis and the first y axis (`min,max` to three places) or `auto`;
    /// `.zoom.step.x` and `.zoom.step.y`, the last step's new span over the old in thousandths,
    /// `none` before any; `.zoom.dragging`; `.menu`, whether the context menu is open;
    /// `.menu.items`, its enabled items' names; `.pointvalues`; `.message`, Copy's words while its
    /// box is up, else `none`; `.save`, whether Save Image As...'s dialog is open; `.image`, what
    /// Copy or Save Image As... last made (`copy WxH`, `file <path>`), else `none`.
    pub fn record_facts(&self, prefix: &str) {
        use crate::facts::record;
        let zoom = self.control.zoom();
        record(format!("{prefix}.zoom.depth"), zoom.depth());
        record(
            format!("{prefix}.zoom.undo"),
            zoom.top().map_or("none", Kind::undo_text),
        );
        let current = zoom.current();
        record(
            format!("{prefix}.zoom.x"),
            current.map_or_else(|| "auto".to_owned(), |axes| ends(axes.x())),
        );
        record(
            format!("{prefix}.zoom.y"),
            current
                .and_then(first_y)
                .map_or_else(|| "auto".to_owned(), |range| ends((range.low, range.high))),
        );
        let (step_x, step_y) = self.step.map_or_else(
            || ("none".to_owned(), "none".to_owned()),
            |(x, y)| (x.to_string(), y.to_string()),
        );
        record(format!("{prefix}.zoom.step.x"), step_x);
        record(format!("{prefix}.zoom.step.y"), step_y);
        record(format!("{prefix}.zoom.dragging"), self.control.dragging());
        record(format!("{prefix}.menu"), self.control.menu().is_some());
        record(
            format!("{prefix}.menu.items"),
            self.control
                .items()
                .iter()
                .filter(|item| item.enabled)
                .map(|item| item.name)
                .collect::<Vec<_>>()
                .join(","),
        );
        record(
            format!("{prefix}.pointvalues"),
            self.control.point_values(),
        );
        record(format!("{prefix}.message"), self.message.unwrap_or("none"));
        record(format!("{prefix}.save"), self.saving.is_some());
        record(
            format!("{prefix}.image"),
            self.made.as_deref().unwrap_or("none"),
        );
    }
}

/// What [`Chart::record_facts`] writes under its prefix, for a script's names to be checked
/// against.
#[cfg(test)]
pub const FACT_KEYS: [&str; 13] = [
    ".zoom.depth",
    ".zoom.undo",
    ".zoom.x",
    ".zoom.y",
    ".zoom.step.x",
    ".zoom.step.y",
    ".zoom.dragging",
    ".menu",
    ".menu.items",
    ".pointvalues",
    ".message",
    ".save",
    ".image",
];

/// A script's names checked against a graph's: each control it clicks, wheels or drags over is
/// the plotting area `area`, one of its menu's items or one of `others`, and each fact it expects
/// under `facts` is one [`Chart::record_facts`] writes, or one of `screen_facts`, the screen's own.
#[cfg(test)]
pub fn assert_script_names(
    script: &str,
    area: &str,
    facts: &str,
    others: &[&str],
    screen_facts: &[&str],
) {
    let items: Vec<String> = Control::<mp_chart::zoom::Plain>::default()
        .items()
        .iter()
        .map(|item| item_id(area, item.name))
        .collect();
    for line in script
        .lines()
        .map(str::trim)
        .filter(|line| !line.starts_with('#'))
    {
        let words: Vec<&str> = line.split_whitespace().collect();
        match words.as_slice() {
            ["click" | "scroll" | "drag", names @ ..] => {
                for &name in names.iter().take(2) {
                    let name = name.split(['@', ':']).next().unwrap_or(name);
                    if ["up", "down"].contains(&name) || name.parse::<u32>().is_ok() {
                        continue;
                    }
                    assert!(
                        name == area
                            || others.contains(&name)
                            || items.iter().any(|id| id == name),
                        "{line}"
                    );
                }
            }
            ["expect", key, ..] => {
                if let Some(rest) = key.strip_prefix(facts) {
                    assert!(
                        FACT_KEYS.contains(&rest) || screen_facts.contains(key),
                        "{line}"
                    );
                }
            }
            _ => {}
        }
    }
}

/// The first y axis's range.
fn first_y<A: Axes>(axes: &A) -> Option<Range> {
    let mut copy = axes.clone();
    let mut first = None;
    copy.each_y(&mut |range: &mut Range| {
        if first.is_none() {
            first = Some(*range);
        }
    });
    first
}

/// An axis's ends as the facts write them.
fn ends((low, high): (f64, f64)) -> String {
    format!("{low:.3},{high:.3}")
}

/// A menu item's id: `<prefix>-menu-<name>`, `name` its ZedGraph `Name`.
#[must_use]
pub fn item_id(prefix: &str, name: &str) -> String {
    format!("{prefix}-menu-{name}")
}

/// The modifier keys of a mouse event, as `Control.ModifierKeys` has them.
const fn keys_of(modifiers: &gpui::Modifiers) -> Keys {
    Keys {
        control: modifiers.control,
        shift: modifiers.shift,
        alt: modifiers.alt,
    }
}

/// The plotting area `area` as a `ZedGraphControl`'s: the mouse and the wheel wired to `chart`,
/// which `access` reaches from the window's state, against `shown`, what the area shows this frame
/// (`None` with nothing on it, when nothing zooms); and over it the rectangle being dragged, the
/// point value `tooltip` (the screen's words for [`Chart::point_query`]'s point), the menu and the
/// boxes. `prefix` names what a script clicks: the menu's items ([`item_id`]) and the tooltip.
/// `picture` makes the graph's picture, asked for only while the menu is open.
/// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:393-617, 670-704, 839-878`
#[allow(clippy::too_many_arguments, clippy::too_many_lines)] // one control's wiring
pub fn attach<A, F>(
    area: Stateful<Div>,
    chart: &Chart<A>,
    shown: Option<A>,
    tooltip: Option<String>,
    picture: impl FnOnce() -> Picture,
    prefix: &str,
    access: F,
    hooks: Hooks,
    cx: &mut Context<MissionPlanner>,
) -> Stateful<Div>
where
    A: Axes + 'static,
    F: for<'a> Fn(&'a mut MissionPlanner) -> Option<&'a mut Chart<A>> + Copy + 'static,
{
    let live = shown.is_some();
    // Where the area is laid out, the window's size and whether the dialog's box holds the
    // keyboard, kept for the events and the boxes.
    let recorder = {
        let bounds = Rc::clone(&chart.bounds);
        let viewport = Rc::clone(&chart.viewport);
        let focused = Rc::clone(&chart.focused);
        let focus = chart.saving.as_ref().map(|saving| saving.focus.clone());
        canvas(
            move |laid_out, window, _cx| {
                bounds.set(Some(laid_out));
                viewport.set(Some(window.viewport_size()));
                if let Some(focus) = focus.as_ref() {
                    focused.set(focus.is_focused(window));
                }
            },
            |_bounds, (), _window, _cx| {},
        )
        .absolute()
        .size_full()
    };
    let mut area = area.child(recorder);
    if let Some(band) = band_element(chart) {
        area = area.child(band);
    }
    if let (Some(text), Some(at)) = (tooltip, chart.point_query()) {
        area = area.child(tooltip_element(prefix, text, at));
    }
    // The menu and the boxes are drawn over everything wherever they hang; hung from a box of no
    // size at the area's corner, so the area is not measured as reaching to their backdrops (as
    // the window's own dialogs hang, main.rs's `overlay_layer`).
    let mut overlays = div().absolute().top_0().left_0().size_0();
    if let Some(at) = chart.control.menu() {
        overlays = overlays.child(menu_element(
            chart,
            at,
            prefix,
            Rc::new(picture()),
            shown.clone(),
            access,
            hooks,
            cx,
        ));
    }
    let area = area.child(overlays.children(dialogs(chart, access, cx)));

    let moved = {
        let shown = shown.clone();
        cx.listener(
            move |this: &mut MissionPlanner, event: &gpui::MouseMoveEvent, _window, cx| {
                let (x, y) = (f32::from(event.position.x), f32::from(event.position.y));
                let Some(chart) = access(this) else {
                    return;
                };
                let Some(at) = chart.point(x, y) else {
                    return;
                };
                chart.control.motion(shown.clone(), at);
                // Only what draws differently: a drag, or the point values following the pointer.
                if chart.control.dragging() || chart.control.point_values() {
                    cx.notify();
                }
            },
        )
    };
    let wheel = {
        let shown = shown.clone();
        cx.listener(
            move |this: &mut MissionPlanner, event: &gpui::ScrollWheelEvent, _window, cx| {
                if shown.is_none() {
                    return;
                }
                let delta = event.delta.pixel_delta(px(WHEEL_NOTCH));
                let (x, y) = (f32::from(event.position.x), f32::from(event.position.y));
                let zoomed = access(this).is_some_and(|chart| {
                    let at = chart.point(x, y).unwrap_or((0.5, 0.5));
                    let zoomed =
                        chart
                            .control
                            .wheel(shown.clone(), f64::from(f32::from(delta.y)), at);
                    if zoomed {
                        chart.note_step(shown.as_ref());
                    }
                    zoomed
                });
                if zoomed {
                    if let Some(zoom_event) = hooks.zoomed {
                        zoom_event(this);
                    }
                    cx.notify();
                }
                cx.stop_propagation();
            },
        )
    };
    let left = press_listener(Button::Left, live, access, hooks, cx);
    let middle = press_listener(Button::Middle, live, access, hooks, cx);
    let right = press_listener(Button::Right, live, access, hooks, cx);
    let up_left = release_listener(shown.clone(), access, hooks, cx);
    let up_middle = release_listener(shown.clone(), access, hooks, cx);
    let out_left = release_listener(shown.clone(), access, hooks, cx);
    let out_middle = release_listener(shown, access, hooks, cx);
    area.on_mouse_down(MouseButton::Left, left)
        .on_mouse_down(MouseButton::Middle, middle)
        .on_mouse_down(MouseButton::Right, right)
        .on_mouse_move(moved)
        .on_mouse_up(MouseButton::Left, up_left)
        .on_mouse_up(MouseButton::Middle, up_middle)
        .on_mouse_up_out(MouseButton::Left, out_left)
        .on_mouse_up_out(MouseButton::Middle, out_middle)
        .on_hover(cx.listener(move |this, hovered: &bool, _window, cx| {
            if *hovered {
                return;
            }
            if let Some(chart) = access(this) {
                let shown_values = chart.point_query().is_some();
                chart.control.leave();
                if shown_values {
                    cx.notify();
                }
            }
        }))
        .on_scroll_wheel(wheel)
}

/// Mouse press listener for [`attach`].
fn press_listener<A, F>(
    button: Button,
    live: bool,
    access: F,
    hooks: Hooks,
    cx: &Context<MissionPlanner>,
) -> impl Fn(&gpui::MouseDownEvent, &mut Window, &mut gpui::App) + 'static
where
    A: Axes + 'static,
    F: for<'a> Fn(&'a mut MissionPlanner) -> Option<&'a mut Chart<A>> + Copy + 'static,
{
    cx.listener(
        move |this: &mut MissionPlanner, event: &gpui::MouseDownEvent, _window, cx| {
            let (x, y) = (f32::from(event.position.x), f32::from(event.position.y));
            let Some(at) = access(this).and_then(|chart| chart.point(x, y)) else {
                return;
            };
            // `e.Clicks > 1`: the second press of a double click starts nothing; the
            // screen's own handler has it.
            if event.click_count == 2 && button == Button::Left {
                if let Some(chart) = access(this) {
                    chart.control.close_menu();
                }
                if let Some(double_click) = hooks.double_click {
                    double_click(this, at);
                }
                cx.notify();
                return;
            }
            if let Some(chart) = access(this) {
                if button == Button::Right {
                    chart.control.open_menu(at);
                } else if live {
                    chart.control.press(at, button, keys_of(&event.modifiers));
                } else {
                    chart.control.close_menu();
                }
            }
            cx.notify();
        },
    )
}

/// Mouse release listener for [`attach`].
fn release_listener<A, F>(
    shown: Option<A>,
    access: F,
    hooks: Hooks,
    cx: &Context<MissionPlanner>,
) -> impl Fn(&gpui::MouseUpEvent, &mut Window, &mut gpui::App) + 'static
where
    A: Axes + 'static,
    F: for<'a> Fn(&'a mut MissionPlanner) -> Option<&'a mut Chart<A>> + Copy + 'static,
{
    cx.listener(
        move |this: &mut MissionPlanner, _event: &gpui::MouseUpEvent, _window, cx| {
            if released(this, shown.clone(), access, hooks) {
                cx.notify();
            }
        },
    )
}

/// `ZedGraphControl_MouseUp`: a rectangle zooms, a pan ends, `ZoomEvent` raised for either that
/// changed the ranges. Whether anything was being dragged.
fn released<A, F>(this: &mut MissionPlanner, shown: Option<A>, access: F, hooks: Hooks) -> bool
where
    A: Axes,
    F: for<'a> Fn(&'a mut MissionPlanner) -> Option<&'a mut Chart<A>>,
{
    let zoomed = {
        let Some(chart) = access(this) else {
            return false;
        };
        if !chart.control.dragging() {
            return false;
        }
        let size = chart.size();
        let zoomed = chart.control.release(shown.clone(), size);
        if zoomed {
            chart.note_step(shown.as_ref());
        }
        zoomed
    };
    if zoomed && let Some(zoom_event) = hooks.zoomed {
        zoom_event(this);
    }
    true
}

/// The rectangle being dragged, dashed, as `HandleZoomDrag` draws `zoomborder`.
/// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:1185-1210`
fn band_element<A>(chart: &Chart<A>) -> Option<AnyElement> {
    let (from, to) = chart.control.band()?;
    #[allow(clippy::cast_possible_truncation)] // fractions of the plotting area
    let (left, top, right, bottom) = (
        from.0.min(to.0).clamp(0.0, 1.0) as f32,
        from.1.min(to.1).clamp(0.0, 1.0) as f32,
        from.0.max(to.0).clamp(0.0, 1.0) as f32,
        from.1.max(to.1).clamp(0.0, 1.0) as f32,
    );
    Some(
        div()
            .absolute()
            .left(relative(left))
            .top(relative(top))
            .w(relative(right - left))
            .h(relative(bottom - top))
            .border_1()
            .border_dashed()
            .border_color(rgb(WHEAT))
            .into_any_element(),
    )
}

/// `pointToolTip`: the point value's words beside the pointer.
/// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.Events.cs:706-792`
fn tooltip_element(prefix: &str, text: String, at: (f64, f64)) -> AnyElement {
    #[allow(clippy::cast_possible_truncation)] // a fraction of the plotting area
    let (left, top) = (at.0.clamp(0.0, 0.8) as f32, at.1.clamp(0.0, 0.9) as f32);
    crate::probe::measured(format!("{prefix}-tooltip"), div())
        .absolute()
        .left(relative(left))
        .top(relative(top))
        .ml(px(12.0))
        .mt(px(12.0))
        .px_1()
        .border_1()
        .border_color(rgb(theme::BORDER))
        .bg(rgb(theme::BG))
        .text_xs()
        .text_color(rgb(theme::TEXT))
        .whitespace_nowrap()
        .child(text)
        .into_any_element()
}

/// The context menu, as `contextMenuStrip1_Opening` builds it, where the right button went down:
/// over everything, kept inside the window, closed by a press outside it. Each item ticked or
/// dimmed as [`Control::items`] says, a click on an enabled one [`chosen`].
/// `// C#: ExtLibs/ZedGraph/ZedGraph/ZedGraphControl.ContextMenu.cs:98-219`
#[allow(clippy::too_many_arguments)] // one menu's wiring
fn menu_element<A, F>(
    chart: &Chart<A>,
    at: (f64, f64),
    prefix: &str,
    picture: Rc<Picture>,
    shown: Option<A>,
    access: F,
    hooks: Hooks,
    cx: &mut Context<MissionPlanner>,
) -> AnyElement
where
    A: Axes + 'static,
    F: for<'a> Fn(&'a mut MissionPlanner) -> Option<&'a mut Chart<A>> + Copy + 'static,
{
    let mut menu = div()
        .flex()
        .flex_col()
        .border_1()
        .border_color(rgb(theme::BORDER))
        .bg(rgb(theme::PANEL));
    for item in chart.control.items() {
        let id = item_id(prefix, item.name);
        let name = item.name;
        let mut row = crate::probe::measured(id.clone(), div())
            .id(SharedString::from(id))
            .flex()
            .items_center()
            .gap_1()
            .px_2()
            .py(px(2.0))
            .text_xs()
            .whitespace_nowrap()
            .text_color(rgb(if item.enabled {
                theme::TEXT
            } else {
                theme::DIM
            }))
            // `item.Checked`: a tick beside Show Point Values while it is on.
            .child(div().size_2().rounded_sm().bg(rgb(if item.checked {
                theme::ACCENT
            } else {
                theme::PANEL
            })))
            .child(item.text);
        if item.enabled {
            let picture = Rc::clone(&picture);
            let shown = shown.clone();
            row = row
                .cursor_pointer()
                .hover(|style| style.bg(rgb(theme::BORDER)))
                .on_click(cx.listener(move |this, _event, window, cx| {
                    chosen(this, name, &picture, shown.as_ref(), access, hooks, window, cx);
                    cx.notify();
                }));
        }
        menu = menu.child(row);
    }
    #[allow(clippy::cast_possible_truncation)] // a fraction of the plotting area
    let (across, down) = (at.0 as f32, at.1 as f32);
    // Where that is in the window.
    let (x, y) = chart.bounds.get().map_or((0.0, 0.0), |bounds| {
        (
            across.mul_add(f32::from(bounds.size.width), f32::from(bounds.origin.x)),
            down.mul_add(f32::from(bounds.size.height), f32::from(bounds.origin.y)),
        )
    });
    gpui::deferred(
        gpui::anchored()
            .position(gpui::point(px(x), px(y)))
            .snap_to_window()
            .child(
                div()
                    .id(SharedString::from(format!("{prefix}-menu")))
                    .occlude()
                    .on_mouse_down_out(cx.listener(
                        move |this, _event: &gpui::MouseDownEvent, _window, cx| {
                            if let Some(chart) = access(this) {
                                chart.control.close_menu();
                            }
                            cx.notify();
                        },
                    ))
                    .child(menu),
            ),
    )
    .with_priority(3)
    .into_any_element()
}

/// A menu item chosen: the control's handler ([`Control::choose`]), then `ZoomEvent` for a change
/// of the ranges, the clipboard for Copy - what goes wrong said on the status line - and the
/// dialog for Save Image As....
#[allow(clippy::too_many_arguments)] // one item's handling
fn chosen<A, F>(
    this: &mut MissionPlanner,
    name: &str,
    picture: &Picture,
    shown: Option<&A>,
    access: F,
    hooks: Hooks,
    window: &mut Window,
    cx: &mut Context<MissionPlanner>,
) where
    A: Axes,
    F: for<'a> Fn(&'a mut MissionPlanner) -> Option<&'a mut Chart<A>>,
{
    let Some(chart) = access(this) else {
        return;
    };
    match chart.control.choose(name) {
        Chosen::Nothing => {}
        Chosen::Zoomed => {
            chart.note_step(shown);
            if let Some(zoom_event) = hooks.zoomed {
                zoom_event(this);
            }
        }
        Chosen::Copy => {
            if let Err(why) = chart.copy(picture, cx) {
                this.file_status = Some(why);
            }
        }
        Chosen::SaveAs => chart.open_save(picture.clone(), window, cx),
    }
}

/// Copy's message box and Save Image As...'s dialog, while either is up, over the window as it
/// was last laid out.
fn dialogs<A, F>(chart: &Chart<A>, access: F, cx: &mut Context<MissionPlanner>) -> Vec<AnyElement>
where
    A: 'static,
    F: for<'a> Fn(&'a mut MissionPlanner) -> Option<&'a mut Chart<A>> + Copy + 'static,
{
    let viewport = chart
        .viewport
        .get()
        .unwrap_or_else(|| gpui::size(px(FALLBACK_VIEWPORT.0), px(FALLBACK_VIEWPORT.1)));
    let mut shown = Vec::new();
    if let Some(saving) = chart.saving.as_ref() {
        shown.push(crate::config::firmware::path_box_in(
            SAVE_IDS,
            &saving.path,
            &saving.focus,
            chart.focused.get(),
            viewport,
            move |this, event| save_key(this, event, access),
            move |this, ok| save_answered(this, ok, access),
            cx,
        ));
    }
    if let Some(text) = chart.message {
        let on_ok = crate::box_keys::answer(move |this, _window, _cx| {
            if let Some(chart) = access(this) {
                chart.close_message();
            }
        });
        let ok = crate::ui::action(
            COPIED_OK,
            "OK",
            theme::ACCENT,
            true,
            crate::box_keys::click(&on_ok, cx),
        );
        // `MessageBox.Show(str)`: no caption.
        shown.push(crate::config::servo_output::modal_in(
            COPIED_ID,
            "",
            text,
            false,
            vec![ok],
            crate::box_keys::BoxKeys::ok(&on_ok),
            viewport,
        ));
    }
    shown
}

/// A key in Save Image As...'s box. Whether the box took it.
fn save_key<A, F>(this: &mut MissionPlanner, event: &KeyDownEvent, access: F) -> bool
where
    F: for<'a> Fn(&'a mut MissionPlanner) -> Option<&'a mut Chart<A>>,
{
    let Some(answer) = access(this).and_then(|chart| chart.save_key(event)) else {
        return false;
    };
    if let Some(ok) = answer {
        save_answered(this, ok, access);
    }
    true
}

/// Save Image As...'s dialog answered, from the folder the planner's dialogs list
/// ([`crate::file_list::start_folder`]); what went wrong on the status line.
fn save_answered<A, F>(this: &mut MissionPlanner, ok: bool, access: F)
where
    F: for<'a> Fn(&'a mut MissionPlanner) -> Option<&'a mut Chart<A>>,
{
    let result =
        access(this).map(|chart| chart.answer_save(ok, &crate::file_list::start_folder()));
    if let Some(Err(why)) = result {
        this.file_status = Some(why);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mp_os::fs::FsExt as _;

    fn scratch(name: &str) -> PathBuf {
        let dir = mp_os::temp_dir().join(format!("mp-zedgraph-{name}-{}", mp_os::process_id()));
        let _ = mp_os::fs::remove_dir_all(&dir);
        mp_os::fs::create_dir_all(&dir).expect("a scratch folder");
        dir
    }

    /// A red line across the middle of a 40 by 20 plot.
    fn red_line() -> Picture {
        let line = crate::plotline::Line {
            points: vec![(0.0, 0.5), (1.0, 0.5)],
            colour: rgb(0xff_00_00).into(),
            diamonds: false,
        };
        Picture::of((40.0, 20.0), &[line], &[], &[])
    }

    /// The picture is the plot inside its margin, each curve in its colour, clipped to the plot.
    #[test]
    fn the_picture_draws_each_curve_in_its_colour() {
        let picture = red_line();
        assert_eq!((picture.width, picture.height), (56, 40));
        assert_eq!(picture.plot, (8.0, 8.0, 40.0, 20.0));
        assert_eq!(picture.lines.first().map(|line| line.1), Some(0xff_00_00));
        let pixmap = render(&picture).expect("a picture");
        let at = |x: u32, y: u32| {
            pixmap
                .pixel(x, y)
                .map(|pixel| {
                    let colour = pixel.demultiply();
                    (colour.red(), colour.green(), colour.blue())
                })
                .expect("inside")
        };
        // The line through the plot's middle, y = 8 + 10, on the rows either side of it.
        let reddish = |(r, g, b): (u8, u8, u8)| r > 120 && g < 80 && b < 80;
        assert!(
            reddish(at(28, 17)) || reddish(at(28, 18)),
            "{:?} {:?}",
            at(28, 17),
            at(28, 18)
        );
        // Off the plot, the panel.
        let [_, pr, pg, pb] = theme::PANEL.to_be_bytes();
        assert_eq!(at(2, 2), (pr, pg, pb));
        // In the plot away from the line, its ground.
        let [_, gr, gg, gb] = theme::BG.to_be_bytes();
        assert_eq!(at(20, 11), (gr, gg, gb));
        // A line that runs off the plot is cut at its edge.
        let mut beyond = red_line();
        beyond.lines = vec![(vec![(-1.0, 0.5), (2.0, 0.5)], 0xff_00_00)];
        let pixmap = render(&beyond).expect("a picture");
        for y in [17, 18] {
            let colour = pixmap.pixel(3, y).expect("inside").demultiply();
            assert_eq!(
                (colour.red(), colour.green(), colour.blue()),
                (pr, pg, pb),
                "nothing drawn left of the plot"
            );
        }
        assert!(render(&Picture::default()).is_none(), "no size, no picture");
    }

    /// Each type of the filter is written as its own format; EMF is not ported and writes
    /// nothing.
    #[test]
    fn each_type_is_written_in_its_format() {
        let picture = red_line();
        let starts = |format: image::ImageFormat| encode(&picture, format).expect("written");
        assert!(starts(image::ImageFormat::Png).starts_with(b"\x89PNG"));
        assert!(starts(image::ImageFormat::Jpeg).starts_with(&[0xff, 0xd8]));
        assert!(starts(image::ImageFormat::Gif).starts_with(b"GIF8"));
        let tiff = starts(image::ImageFormat::Tiff);
        assert!(tiff.starts_with(b"II*\0") || tiff.starts_with(b"MM\0*"));
        assert!(starts(image::ImageFormat::Bmp).starts_with(b"BM"));

        let dir = scratch("formats");
        let png = dir.join("graph.png");
        write_picture(&picture, Format::Png, &png).expect("written");
        assert!(
            mp_os::fs::read(&png)
                .expect("read back")
                .starts_with(b"\x89PNG")
        );
        let emf = dir.join("graph.emf");
        assert_eq!(
            write_picture(&picture, Format::Emf, &emf),
            Err("Emf Format is not ported".to_owned())
        );
        assert!(!emf.os_is_file());
        let _ = mp_os::fs::remove_dir_all(dir);
    }

    /// The filter is ZedGraph's six, in its order; an index past them writes PNG; a name typed
    /// without an extension takes the entry's, one with an extension keeps it, and nothing or a
    /// folder names no file.
    #[test]
    fn the_dialog_names_its_file_as_the_platform_does() {
        let filter = crate::file_list::Filter::parse(SAVE_FILTER);
        let names: Vec<&str> = filter
            .entries()
            .iter()
            .map(|entry| entry.description.as_str())
            .collect();
        assert_eq!(
            names,
            [
                "Emf Format (*.emf)",
                "PNG Format (*.png)",
                "Gif Format (*.gif)",
                "Jpeg Format (*.jpg)",
                "Tiff Format (*.tif)",
                "Bmp Format (*.bmp)"
            ]
        );
        for (index, format) in Format::ALL.iter().enumerate() {
            assert_eq!(Format::of_index(index), *format);
            let entry = filter.entries().get(index).expect("an entry");
            assert_eq!(entry.patterns, [format!("*.{}", format.extension())]);
            assert!(entry.description.starts_with(format.name()));
        }
        assert_eq!(Format::of_index(9), Format::Png);
        let dir = scratch("names");
        assert_eq!(
            saved_file("tune", Format::Png, &dir),
            Some(dir.join("tune.png"))
        );
        assert_eq!(
            saved_file("tune.bmp", Format::Png, &dir),
            Some(dir.join("tune.bmp"))
        );
        assert_eq!(saved_file("", Format::Png, &dir), None);
        assert_eq!(saved_file(&dir.display().to_string(), Format::Png, &dir), None);
        let _ = mp_os::fs::remove_dir_all(dir);
    }

    /// Copy makes a PNG of the picture and says so, as `IsShowCopyMessage` has it; a control
    /// with it off says nothing.
    #[test]
    fn copy_makes_a_png_and_says_so() {
        let mut chart = Chart::<mp_chart::zoom::Plain>::default();
        let bytes = chart.copied(&red_line()).expect("a picture");
        assert!(bytes.starts_with(b"\x89PNG"));
        assert_eq!(chart.message(), Some(COPIED));
        assert_eq!(chart.made.as_deref(), Some("copy 56x40"));
        chart.close_message();
        assert_eq!(chart.message(), None);
        let mut quiet = Chart::<mp_chart::zoom::Plain>::new(Settings {
            show_copy_message: false,
            ..Settings::ZEDGRAPH
        });
        quiet.copied(&red_line()).expect("a picture");
        assert_eq!(quiet.message(), None);
    }

    /// The menu's ids are the prefix's: what the scripts click.
    #[test]
    fn the_menus_items_are_named_under_the_prefix() {
        assert_eq!(item_id("tuning-chart", "unzoom"), "tuning-chart-menu-unzoom");
        assert_eq!(
            item_id("inspector-graph-0-plot", "set_default"),
            "inspector-graph-0-plot-menu-set_default"
        );
    }

    /// A window position becomes a fraction of the plotting area as it was laid out; before it
    /// is laid out, nothing.
    #[test]
    fn a_position_is_a_fraction_of_the_area() {
        let chart = Chart::<mp_chart::zoom::Plain>::default();
        assert_eq!(chart.point(10.0, 10.0), None);
        assert_eq!(chart.size(), (0.0, 0.0));
        chart.set_bounds(Some(Bounds {
            origin: gpui::point(px(100.0), px(50.0)),
            size: gpui::size(px(400.0), px(200.0)),
        }));
        assert_eq!(chart.point(300.0, 100.0), Some((0.5, 0.25)));
        assert_eq!(chart.size(), (400.0, 200.0));
    }

    /// A step's facts: the new span over the old in thousandths - a wheel in 900, out 1100.
    #[test]
    fn a_step_is_noted_in_thousandths() {
        let shown = mp_chart::zoom::Plain::new(
            (0.0, 10.0),
            Range {
                low: -1.0,
                high: 1.0,
            },
        );
        let mut chart = Chart::<mp_chart::zoom::Plain>::default();
        assert!(chart.control.wheel(Some(shown.clone()), 1.0, (0.5, 0.5)));
        chart.note_step(Some(&shown));
        assert_eq!(chart.step, Some((900, 900)));
        let zoomed = chart.control.scales(shown);
        assert!(chart.control.wheel(Some(zoomed.clone()), -1.0, (0.5, 0.5)));
        chart.note_step(Some(&zoomed));
        assert_eq!(chart.step, Some((1100, 1100)));
    }
}
