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

//! The font behind the planner's Text entry: `new Font("1CamBam_Stick_3", size * 1.35f)` and
//! `GraphicsPath.AddString(text, family, style, emSize, PointF(0, 0), StringFormat)`, read here
//! from the font file itself with Google Fonts' readers, `read-fonts` and `skrifa`.
//! `// C#: GCSViews/FlightPlanner.cs:6836-6855`
//!
//! **Where this differs from GDI+, and why.** GDI+ lays the string out with the font's own metrics
//! and, on Windows, falls back to Microsoft Sans Serif when `1CamBam_Stick_3` is not installed;
//! mono's libgdiplus lays it out with cairo and falls back to whatever fontconfig gives. So the
//! C# itself gives different waypoints on different machines. This port asks fontconfig for the
//! family the C# names (`fc-match`, which answers with its fallback when the family is missing) -
//! on Windows, which has no fontconfig, the installed font's file or GDI+'s fallback, Microsoft
//! Sans Serif - and lays the glyphs out itself: each at the pen, advanced by the glyph's horizontal advance,
//! no kerning (GDI+ applies none by default), the baseline `ascender` below the top, everything
//! scaled by `emSize / unitsPerEm`. GDI+'s layout padding and hinting are not reproduced.
//!
//! **The reading kept from `ttf-parser`.** The port read the font with `ttf-parser` until it went
//! unmaintained (RUSTSEC-2026-0192, 2026, no upgrade). Every point of the outline is a waypoint
//! (`text_mission::path_points`), so the outline is still the one it gave, point for point - held
//! by its own outlines of the planner's fonts (`testdata/planner/glyph-outline.txt`). read-fonts
//! parses the tables; what `ttf-parser` decided from them is decided here as it decided: a face
//! needs `head`, `hhea` and `maxp`; a character's glyph is the first Unicode `cmap` subtable's
//! that maps it; the ascender is `hhea`'s unless OS/2 says otherwise; the advance is `hmtx`'s;
//! and a TrueType contour is turned into lines and quadratics as `ttf-parser` turned it, closed
//! with a line back to its start when it starts and ends on a point on the curve. skrifa's own
//! TrueType drawing leaves that line out, and each one is a waypoint back to where a stroke
//! began, so a TrueType glyph is drawn here from read-fonts' points. A CFF or CFF2 glyph (an
//! OpenType fallback font) is drawn by skrifa, where `ttf-parser` had a CFF interpreter of its
//! own: skrifa's numbers are whole font units, and it leaves out lines of no length and a last
//! line back to a contour's start, which the old reader kept as the glyph's program drew them.
//! A variable font is read at its default instance, as the old reader read it. Two odd fonts read
//! otherwise: a component placed by matching points sits at no offset, as the old reader meant,
//! where it misread the bytes after one; and a `cmap` format 2 subtable (a multi-byte legacy
//! encoding, which it used only under a Unicode record) maps nothing, read-fonts having no lookup
//! for one. A font broken in other ways may stop being read at another place than it did.

use std::path::{Path, PathBuf};

use mp_mission::text_mission::Segment;
use skrifa::instance::{LocationRef, Size};
use skrifa::outline::{DrawSettings, OutlineGlyphFormat, OutlinePen};
use skrifa::raw::tables::cmap::{Cmap, CmapSubtable, PlatformId};
use skrifa::raw::tables::glyf::{Anchor, Component, Glyf, Glyph};
use skrifa::raw::tables::loca::Loca;
use skrifa::raw::tables::os2::{Os2, SelectionFlags};
use skrifa::raw::types::{BigEndian, Version16Dot16};
use skrifa::raw::{FontData, FontRead, TableProvider};
use skrifa::{FontRef, GlyphId, OutlineGlyphCollection, Tag};

/// `"1CamBam_Stick_3"`, the family the handler asks for.
pub(crate) const FAMILY: &str = "1CamBam_Stick_3";

/// How deep components may nest before `ttf-parser` gave a glyph up: its `MAX_COMPONENTS`.
const MAX_COMPONENTS: u8 = 32;

/// Why the outline could not be made.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum FontError {
    /// fontconfig gave no file for the family, or the file could not be read.
    NoFont(String),
    /// The file is not a font, or not one with the `head`, `hhea` and `maxp` tables a face is
    /// read from.
    NotAFont,
}

impl std::fmt::Display for FontError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NoFont(why) => write!(f, "no font for {FAMILY}: {why}"),
            Self::NotAFont => write!(f, "the file fontconfig gave for {FAMILY} is not a font"),
        }
    }
}

impl std::error::Error for FontError {}

/// The font file for [`FAMILY`]: the font itself where it is installed, a fallback where it is
/// not - as GDI+ falls back to a default family. fontconfig's answer, or on Windows
/// [`windows_font_file`]'s.
///
/// # Errors
///
/// `fc-match` is not there or gives nothing; on Windows, neither font is installed.
pub(crate) fn font_file() -> Result<PathBuf, FontError> {
    if cfg!(windows) {
        let folder = |name: &str| std::env::var_os(name).map(PathBuf::from);
        return windows_font_file(
            folder("WINDIR").as_deref(),
            folder("LOCALAPPDATA").as_deref(),
            Path::is_file,
        );
    }
    let output = std::process::Command::new("fc-match")
        .args(["-f", "%{file}", FAMILY])
        .output()
        .map_err(|err| FontError::NoFont(err.to_string()))?;
    let path = String::from_utf8_lossy(&output.stdout).trim().to_owned();
    if path.is_empty() {
        return Err(FontError::NoFont("fc-match gave no file".to_owned()));
    }
    Ok(PathBuf::from(path))
}

/// Where GDI+ finds [`FAMILY`] on Windows: its file among the machine's fonts, then among the
/// user's (`%WINDIR%\Fonts`, `%LOCALAPPDATA%\Microsoft\Windows\Fonts`) - CamBam's stick fonts
/// install as `1CamBam_Stick_<n>.ttf` - else Microsoft Sans Serif (`micross.ttf`), the family GDI+
/// gives for one that is not installed. Windows has no fontconfig: `fc-match` failed there and the
/// Text entry said "Error" (the Windows GUI suite's `plan-text.gui`, 2026-09-26).
///
/// # Errors
///
/// Neither file is there.
fn windows_font_file(
    windows: Option<&Path>,
    local_app_data: Option<&Path>,
    exists: impl Fn(&Path) -> bool,
) -> Result<PathBuf, FontError> {
    let file = format!("{FAMILY}.ttf");
    let machine = windows.map(|folder| folder.join("Fonts"));
    let user = local_app_data.map(|folder| folder.join("Microsoft").join("Windows").join("Fonts"));
    let fallback = machine.as_ref().map(|fonts| fonts.join("micross.ttf"));
    [machine.map(|fonts| fonts.join(&file)), user.map(|fonts| fonts.join(&file)), fallback]
        .into_iter()
        .flatten()
        .find(|path| exists(path))
        .ok_or_else(|| {
            FontError::NoFont(format!("neither {file} nor Microsoft Sans Serif is installed"))
        })
}

/// The outline of `text` in a font's bytes at `em_size` units an em, laid out from (0, 0) at the
/// top left with y down, as `AddString` builds a path: every glyph's contours in order, each
/// glyph advanced by its horizontal advance.
///
/// # Errors
///
/// The bytes are not a font.
pub(crate) fn outline(font: &[u8], text: &str, em_size: f64) -> Result<Vec<Segment>, FontError> {
    let face = Face::parse(font)?;
    let scale = em_size / f64::from(face.units_per_em);
    let baseline = f64::from(face.ascender) * scale;
    let mut pen = 0.0;
    let mut segments = Vec::new();
    for character in text.chars() {
        let Some(glyph) = face.glyph_index(character) else {
            // No glyph: GDI+ draws the font's missing-glyph box; the advance is what moves on.
            pen += f64::from(face.advance(0).unwrap_or(0)) * scale;
            continue;
        };
        let mut builder = Builder {
            segments: &mut segments,
            scale,
            pen,
            baseline,
        };
        face.draw(glyph, &mut builder);
        pen += f64::from(face.advance(glyph).unwrap_or(0)) * scale;
    }
    Ok(segments)
}

/// A font as the Text entry reads it: what `ttf-parser`'s `Face` took from the file, read with
/// read-fonts.
pub(crate) struct Face<'a> {
    units_per_em: u16,
    ascender: i16,
    cmap: Option<Cmap<'a>>,
    advances: Option<Advances<'a>>,
    outlines: Outlines<'a>,
}

/// Where a font's outlines are: `glyf` first, then `CFF`, then `CFF2`, as `ttf-parser` looked.
enum Outlines<'a> {
    TrueType(TrueType<'a>),
    PostScript(Box<OutlineGlyphCollection<'a>>),
    None,
}

impl<'a> Face<'a> {
    /// The first face in a font file - its only one, or a collection's first - with the tables
    /// `ttf-parser` read no face without: `head`, with 16 to 16384 units an em and a known `loca`
    /// format; `hhea`; and `maxp`, version 0.5 or 1.0, with a glyph.
    ///
    /// # Errors
    ///
    /// [`FontError::NotAFont`]: the bytes are not a font, or one of those is not there.
    pub(crate) fn parse(data: &'a [u8]) -> Result<Self, FontError> {
        let font = FontRef::from_index(data, 0).map_err(|_| FontError::NotAFont)?;
        let head = font.head().map_err(|_| FontError::NotAFont)?;
        let hhea = font.hhea().map_err(|_| FontError::NotAFont)?;
        let maxp = font.maxp().map_err(|_| FontError::NotAFont)?;
        let units_per_em = head.units_per_em();
        let long_offsets = match head.index_to_loc_format() {
            0 => false,
            1 => true,
            _ => return Err(FontError::NotAFont),
        };
        let glyph_count = maxp.num_glyphs();
        let maxp_version = maxp.version();
        if !(16..=16384).contains(&units_per_em)
            || ![Version16Dot16::VERSION_0_5, Version16Dot16::VERSION_1_0].contains(&maxp_version)
            || glyph_count == 0
        {
            return Err(FontError::NotAFont);
        }
        // `ttf-parser` read OS/2 versions 0 to 5, and no other.
        let os2 = font.os2().ok().filter(|os2| os2.version() <= 5);
        let outlines = match (font.loca(long_offsets), font.glyf()) {
            (Ok(loca), Ok(glyf)) => Outlines::TrueType(TrueType {
                loca,
                glyf,
                glyph_count,
            }),
            _ => OutlineGlyphCollection::with_format(&font, OutlineGlyphFormat::Cff)
                .or_else(|| OutlineGlyphCollection::with_format(&font, OutlineGlyphFormat::Cff2))
                .map_or(Outlines::None, |outlines| Outlines::PostScript(Box::new(outlines))),
        };
        Ok(Self {
            units_per_em,
            ascender: ascender(hhea.ascender().to_i16(), os2.as_ref()),
            cmap: font.cmap().ok(),
            advances: Advances::new(
                font.table_data(Tag::new(b"hmtx")),
                hhea.number_of_h_metrics(),
                glyph_count,
            ),
            outlines,
        })
    }

    /// The glyph for a character, if the font maps it: [`glyph_in`] its `cmap`.
    pub(crate) fn glyph_index(&self, character: char) -> Option<u16> {
        self.cmap
            .as_ref()
            .and_then(|cmap| glyph_in(cmap, character))
    }

    /// A glyph's horizontal advance in font units, if `hmtx` has one for it.
    fn advance(&self, glyph: u16) -> Option<u16> {
        self.advances.and_then(|advances| advances.of(glyph))
    }

    /// A glyph's outline to the pen in font units, y up from the baseline. Where the old reader
    /// gave a glyph up part way - a component nested too deep, a glyph it could not read - what
    /// it had drawn stays drawn, as it did.
    fn draw(&self, glyph: u16, pen: &mut impl OutlinePen) {
        match &self.outlines {
            Outlines::TrueType(outlines) => {
                if let Some(data) = outlines.glyph_data(glyph) {
                    let _ = outlines.draw(data, Transform::IDENTITY, 0, pen);
                }
            }
            Outlines::PostScript(outlines) => {
                if let Some(outline) = outlines.get(GlyphId::new(u32::from(glyph))) {
                    let settings = DrawSettings::unhinted(Size::unscaled(), LocationRef::default());
                    let _ = outline.draw(settings, pen);
                }
            }
            Outlines::None => {}
        }
    }
}

/// `ttf-parser`'s ascender at a font's default instance: OS/2's typographic ascender where OS/2
/// (version 4 on) says to use its typographic metrics, else `hhea`'s - and where that is 0,
/// OS/2's typographic ascender, or where that is 0 too, its Windows one, read as signed.
fn ascender(hhea: i16, os2: Option<&Os2<'_>>) -> i16 {
    let Some(os2) = os2 else {
        return hhea;
    };
    if os2.version() >= 4 && os2.fs_selection().contains(SelectionFlags::USE_TYPO_METRICS) {
        return os2.s_typo_ascender();
    }
    if hhea != 0 {
        return hhea;
    }
    match os2.s_typo_ascender() {
        0 => os2.us_win_ascent().cast_signed(),
        typographic => typographic,
    }
}

/// The glyph `cmap` gives a character, as `ttf-parser` looked it up: the first of its subtables,
/// in the table's order, that is Unicode - the Unicode platform's, the Windows platform's BMP
/// one, or its full-repertoire one in format 12 or 13 - and maps the character. A subtable it
/// could not read, or a record of a platform it did not know, ended the search; a format 0
/// subtable's glyph 0 and a glyph past 65535 were no answer, and the search went on.
fn glyph_in(cmap: &Cmap<'_>, character: char) -> Option<u16> {
    for record in cmap.encoding_records() {
        let platform = record.platform_id();
        if platform == PlatformId::Unknown {
            return None;
        }
        let subtable = record.subtable(cmap.offset_data()).ok()?;
        let unicode = match platform {
            PlatformId::Unicode => true,
            PlatformId::Windows => match record.encoding_id() {
                1 => true,
                10 => matches!(
                    subtable,
                    CmapSubtable::Format12(_) | CmapSubtable::Format13(_)
                ),
                _ => false,
            },
            _ => false,
        };
        if !unicode {
            continue;
        }
        let format0 = matches!(subtable, CmapSubtable::Format0(_));
        let glyph = subtable
            .map_codepoint(character)
            .filter(|glyph| !(format0 && glyph.to_u32() == 0))
            .and_then(|glyph| u16::try_from(glyph.to_u32()).ok());
        if glyph.is_some() {
            return glyph;
        }
    }
    None
}

/// `hmtx`'s advances, as `ttf-parser` read them: `hhea`'s count of long metrics, an advance and a
/// side bearing each, the last one's advance for every glyph after them, and none past the
/// greater of that count and `maxp`'s.
#[derive(Clone, Copy)]
struct Advances<'a> {
    data: FontData<'a>,
    long_metrics: u16,
    glyphs: u16,
}

impl<'a> Advances<'a> {
    /// None where `ttf-parser` had no `hmtx`: no table, no long metrics, or fewer than `hhea`
    /// counts. A table short of its side bearings is read, as it was.
    fn new(data: Option<FontData<'a>>, long_metrics: u16, glyphs: u16) -> Option<Self> {
        let data = data?;
        let whole = long_metrics != 0 && data.len() >= usize::from(long_metrics) * 4;
        whole.then_some(Self {
            data,
            long_metrics,
            glyphs,
        })
    }

    /// A glyph's advance.
    fn of(&self, glyph: u16) -> Option<u16> {
        if glyph >= self.glyphs.max(self.long_metrics) {
            return None;
        }
        let metric = glyph.min(self.long_metrics - 1);
        self.data.read_at::<u16>(usize::from(metric) * 4).ok()
    }
}

/// A TrueType font's outlines: `loca`'s offsets into `glyf`, and `maxp`'s count of glyphs.
struct TrueType<'a> {
    loca: Loca<'a>,
    glyf: Glyf<'a>,
    glyph_count: u16,
}

impl<'a> TrueType<'a> {
    /// A glyph's bytes, where `loca` places them as `ttf-parser` read `loca`: none for a glyph
    /// past `maxp`'s count or past the offsets the table holds, nor for an empty range or one
    /// that runs backwards.
    fn glyph_data(&self, glyph: u16) -> Option<FontData<'a>> {
        // `ttf-parser` read one offset more than `maxp`'s count of glyphs, and 65535 at most.
        if glyph >= self.glyph_count.min(u16::MAX - 1) {
            return None;
        }
        let start = self.loca.get_raw(usize::from(glyph))?;
        let end = self.loca.get_raw(usize::from(glyph) + 1)?;
        if start >= end {
            return None;
        }
        self.glyf
            .offset_data()
            .slice(usize::try_from(start).ok()?..usize::try_from(end).ok()?)
    }

    /// `ttf-parser`'s `glyf` outline: a simple glyph's points through a [`Contour`], a
    /// composite's components in turn, each under its own transform after its parent's, an empty
    /// one left out. `None` where it gave the glyph up: nested [`MAX_COMPONENTS`] deep, or a glyph
    /// it could not read.
    fn draw(
        &self,
        data: FontData<'a>,
        transform: Transform,
        depth: u8,
        pen: &mut impl OutlinePen,
    ) -> Option<()> {
        if depth >= MAX_COMPONENTS {
            return None;
        }
        if data.read_at::<i16>(0).ok()? == 0 {
            // No contours: an empty glyph.
            return Some(());
        }
        match Glyph::read(data).ok()? {
            Glyph::Simple(glyph) => {
                let total = glyph.num_points();
                // A glyph of a single point has no outline.
                if total == 1 {
                    return Some(());
                }
                let mut ends = Endpoints::new(glyph.end_pts_of_contours())?;
                let mut contour = Contour::new(transform, pen);
                let mut read = 0;
                for point in glyph.points() {
                    read += 1;
                    let at = (f32::from(point.x), f32::from(point.y));
                    contour.push(at, point.on_curve, ends.next_ends());
                }
                // read-fonts gives no points for a glyph whose points do not fit its bytes,
                // which `ttf-parser` gave up.
                (read == total).then_some(())
            }
            Glyph::Composite(glyph) => {
                for component in glyph.components() {
                    if let Some(data) = self.glyph_data(component.glyph.to_u16()) {
                        let placed = transform.combine(Transform::of(&component));
                        self.draw(data, placed, depth + 1, pen)?;
                    }
                }
                Some(())
            }
        }
    }
}

/// Which points end a contour, as `ttf-parser` read a glyph's `endPtsOfContours` (its
/// `EndpointsIter`): 2, 4, 7 end the third, fifth and eighth points; a list that does not
/// increase is followed as it followed one.
struct Endpoints<'a> {
    ends: &'a [BigEndian<u16>],
    index: usize,
    left: u16,
}

impl<'a> Endpoints<'a> {
    fn new(ends: &'a [BigEndian<u16>]) -> Option<Self> {
        Some(Self {
            left: ends.first()?.get(),
            ends,
            index: 1,
        })
    }

    /// Whether the next point ends a contour.
    fn next_ends(&mut self) -> bool {
        if self.left > 0 {
            self.left -= 1;
            return false;
        }
        if let Some(end) = self.ends.get(self.index) {
            let previous = self.ends.get(self.index - 1).map_or(0, BigEndian::get);
            self.left = end.get().saturating_sub(previous).saturating_sub(1);
        }
        self.index = self.index.saturating_add(1);
        true
    }
}

/// `ttf-parser`'s TrueType contour builder (its `glyf::Builder`): a contour's points into moves,
/// lines and quadratics - starting at its first point on the curve, or at the midpoint of its
/// first two off it; a point off the curve a quadratic's control, two together a quadratic to
/// their midpoint; closed back to the start through any controls left, and with a line when it
/// starts and ends on the curve - each through the glyph's transform to the pen.
struct Contour<'p, P> {
    pen: &'p mut P,
    transform: Transform,
    first_on_curve: Option<(f32, f32)>,
    first_off_curve: Option<(f32, f32)>,
    last_off_curve: Option<(f32, f32)>,
}

impl<'p, P: OutlinePen> Contour<'p, P> {
    fn new(transform: Transform, pen: &'p mut P) -> Self {
        Self {
            pen,
            transform,
            first_on_curve: None,
            first_off_curve: None,
            last_off_curve: None,
        }
    }

    fn move_to(&mut self, point: (f32, f32)) {
        let (x, y) = self.transform.apply(point);
        self.pen.move_to(x, y);
    }

    fn line_to(&mut self, point: (f32, f32)) {
        let (x, y) = self.transform.apply(point);
        self.pen.line_to(x, y);
    }

    fn quad_to(&mut self, control: (f32, f32), end: (f32, f32)) {
        let (cx, cy) = self.transform.apply(control);
        let (x, y) = self.transform.apply(end);
        self.pen.quad_to(cx, cy, x, y);
    }

    /// The contour's next point; `last` closes it.
    fn push(&mut self, point: (f32, f32), on_curve: bool, last: bool) {
        if self.first_on_curve.is_none() {
            if on_curve {
                self.first_on_curve = Some(point);
                self.move_to(point);
            } else if let Some(off_curve) = self.first_off_curve {
                let start = midpoint(off_curve, point);
                self.first_on_curve = Some(start);
                self.last_off_curve = Some(point);
                self.move_to(start);
            } else {
                self.first_off_curve = Some(point);
            }
        } else {
            match (self.last_off_curve, on_curve) {
                (Some(off_curve), true) => {
                    self.last_off_curve = None;
                    self.quad_to(off_curve, point);
                }
                (Some(off_curve), false) => {
                    self.last_off_curve = Some(point);
                    self.quad_to(off_curve, midpoint(off_curve, point));
                }
                (None, true) => self.line_to(point),
                (None, false) => self.last_off_curve = Some(point),
            }
        }
        if last {
            self.finish();
        }
    }

    fn finish(&mut self) {
        if let (Some(first), Some(last)) = (self.first_off_curve, self.last_off_curve) {
            self.last_off_curve = None;
            self.quad_to(last, midpoint(last, first));
        }
        match (
            self.first_on_curve,
            self.first_off_curve,
            self.last_off_curve,
        ) {
            (Some(start), Some(first), _) => self.quad_to(first, start),
            (Some(start), None, Some(last)) => self.quad_to(last, start),
            (Some(start), None, None) => self.line_to(start),
            (None, ..) => {}
        }
        self.first_on_curve = None;
        self.first_off_curve = None;
        self.last_off_curve = None;
        self.pen.close();
    }
}

/// `ttf-parser`'s midpoint of two points: `a + 0.5 (b - a)`, in f32.
fn midpoint(a: (f32, f32), b: (f32, f32)) -> (f32, f32) {
    (a.0 + 0.5 * (b.0 - a.0), a.1 + 0.5 * (b.1 - a.1))
}

/// Where a component's points go, as `ttf-parser` held it: `x' = a x + c y + e`,
/// `y' = b x + d y + f`, in f32.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Transform {
    a: f32,
    b: f32,
    c: f32,
    d: f32,
    e: f32,
    f: f32,
}

impl Transform {
    const IDENTITY: Self = Self {
        a: 1.0,
        b: 0.0,
        c: 0.0,
        d: 1.0,
        e: 0.0,
        f: 0.0,
    };

    /// A component's own: its 2 by 2 and its offset, the offset not scaled whatever its flags say
    /// and none for a component placed by matching points, as `ttf-parser` placed them.
    fn of(component: &Component) -> Self {
        let (e, f) = match component.anchor {
            Anchor::Offset { x, y } => (f32::from(x), f32::from(y)),
            Anchor::Point { .. } => (0.0, 0.0),
        };
        let matrix = component.transform;
        Self {
            a: matrix.xx.to_f32(),
            b: matrix.yx.to_f32(),
            c: matrix.xy.to_f32(),
            d: matrix.yy.to_f32(),
            e,
            f,
        }
    }

    /// `inner` then this, `ttf-parser`'s `Transform::combine(self, inner)`.
    fn combine(self, inner: Self) -> Self {
        Self {
            a: self.a * inner.a + self.c * inner.b,
            b: self.b * inner.a + self.d * inner.b,
            c: self.a * inner.c + self.c * inner.d,
            d: self.b * inner.c + self.d * inner.d,
            e: self.a * inner.e + self.c * inner.f + self.e,
            f: self.b * inner.e + self.d * inner.f + self.f,
        }
    }

    /// A point through the transform; the identity leaves it as it is, as `ttf-parser` did not
    /// apply one.
    fn apply(&self, (x, y): (f32, f32)) -> (f32, f32) {
        if *self == Self::IDENTITY {
            return (x, y);
        }
        (
            self.a * x + self.c * y + self.e,
            self.b * x + self.d * y + self.f,
        )
    }
}

/// Collects a glyph's contours, scaled and placed: font units are y up from the baseline, the
/// path is y down from the top.
struct Builder<'a> {
    segments: &'a mut Vec<Segment>,
    scale: f64,
    pen: f64,
    baseline: f64,
}

impl Builder<'_> {
    fn at(&self, x: f32, y: f32) -> (f64, f64) {
        (
            self.pen + f64::from(x) * self.scale,
            self.baseline - f64::from(y) * self.scale,
        )
    }
}

impl OutlinePen for Builder<'_> {
    fn move_to(&mut self, x: f32, y: f32) {
        let (x, y) = self.at(x, y);
        self.segments.push(Segment::MoveTo(x, y));
    }

    fn line_to(&mut self, x: f32, y: f32) {
        let (x, y) = self.at(x, y);
        self.segments.push(Segment::LineTo(x, y));
    }

    fn quad_to(&mut self, cx0: f32, cy0: f32, x: f32, y: f32) {
        self.segments.push(Segment::QuadTo {
            control: self.at(cx0, cy0),
            end: self.at(x, y),
        });
    }

    fn curve_to(&mut self, cx0: f32, cy0: f32, cx1: f32, cy1: f32, x: f32, y: f32) {
        self.segments.push(Segment::CurveTo {
            control1: self.at(cx0, cy0),
            control2: self.at(cx1, cy1),
            end: self.at(x, y),
        });
    }

    fn close(&mut self) {
        self.segments.push(Segment::Close);
    }
}

/// The fixture of the old reader's outlines, `testdata/planner/glyph-outline.txt`, and the test
/// that wrote it. This module asks only for [`outline`] and [`Segment`], which the old reader's
/// `glyph_text.rs` had too: the fixture was made by adding it to that file (the tree at d22a96c,
/// which read the font with ttf-parser 0.25.1) and running the ignored test there.
#[cfg(test)]
mod fixture {
    use mp_mission::text_mission::Segment;

    /// Where it is committed.
    pub(super) fn path() -> std::path::PathBuf {
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../testdata/planner/glyph-outline.txt")
    }

    /// The fonts it holds outlines in, each with its em and its text: the planner's own fonts
    /// (`fonts/`, which a web page draws with and draws `log_map`'s text pictures in through
    /// [`super::outline`]) - in IBM Plex Sans every letter and digit, the symbols the HUD writes,
    /// three accented letters (glyphs made of components, as its colon is) and a character it has
    /// not got (its missing glyph's advance); in the DejaVu subset the triangles, check boxes,
    /// cross and warning sign the screens draw. Each at an em of the font's own units per em, so
    /// every number is in font units: x from where the text starts, y down from the ascender.
    pub(super) const RUNS: [(&str, &[u8], f64, &str); 2] = [
        (
            "IBMPlexSans-Regular.ttf",
            include_bytes!("../fonts/IBMPlexSans-Regular.ttf"),
            1000.0,
            "ABCDEFGHIJKLMNOPQRSTUVWXYZ abcdefghijklmnopqrstuvwxyz 0123456789 :./%-+,()° éÜñ ▲",
        ),
        (
            "DejaVuSans-Symbols.ttf",
            include_bytes!("../fonts/DejaVuSans-Symbols.ttf"),
            2048.0,
            "▲▼☐☑✕⚠",
        ),
    ];

    /// The fixture's head.
    const HEADER: &str = concat!(
        "# glyph_text's outlines of the planner's own fonts (crates/mp-gui/fonts), held by\n",
        "# glyph_text::tests::the_outlines_are_the_old_readers. Made once by the ignored test\n",
        "# glyph_text::fixture::write_the_outline_fixture on the old reader - ttf-parser 0.25.1,\n",
        "# glyph_text.rs at d22a96c - and not to be remade on the reader that replaced it, whose\n",
        "# outlines it holds to the old reader's. Each font at an em of its own units per em, so\n",
        "# every number is in font units: x from where the text starts, y down from the ascender.\n",
        "# A segment a line: M x y, L x y, Q cx cy x y, C c1x c1y c2x c2y x y, Z.\n",
    );

    /// A segment as a fixture line: Rust's shortest form of each number, which reads back as the
    /// same `f64`.
    fn line(segment: &Segment) -> String {
        match *segment {
            Segment::MoveTo(x, y) => format!("M {x} {y}"),
            Segment::LineTo(x, y) => format!("L {x} {y}"),
            Segment::QuadTo { control, end } => {
                format!("Q {} {} {} {}", control.0, control.1, end.0, end.1)
            }
            Segment::CurveTo {
                control1,
                control2,
                end,
            } => format!(
                "C {} {} {} {} {} {}",
                control1.0, control1.1, control2.0, control2.1, end.0, end.1
            ),
            Segment::Close => "Z".to_owned(),
        }
    }

    /// Writes the fixture from [`super::outline`]: run once, on the old reader, to make it. Run
    /// on the reader that replaced it, it would write down that reader's own outlines and the
    /// fixture would hold nothing.
    #[test]
    #[ignore = "writes testdata/planner/glyph-outline.txt; made once on the old reader"]
    fn write_the_outline_fixture() {
        let mut fixture = String::from(HEADER);
        for (font, bytes, em, text) in RUNS {
            fixture.push_str(&format!("font {font}\nem {em}\ntext {text}\n"));
            for segment in super::outline(bytes, text, em).expect("a font") {
                fixture.push_str(&line(&segment));
                fixture.push('\n');
            }
        }
        mp_os::fs::write(path(), fixture).expect("write the fixture");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use skrifa::outline::pen::PathElement;
    use skrifa::raw::tables::glyf::{self, CompositeGlyphFlags};
    use skrifa::raw::types::{F2Dot14, GlyphId16};

    /// On Windows the font's own file, the machine's before the user's, and Microsoft Sans Serif
    /// where it is installed in neither - GDI+'s fallback; nothing at all is an error, not a panic.
    #[test]
    fn windows_finds_the_installed_font_or_gdi_plus_fallback() {
        let windows = Path::new("C:/Windows");
        let local = Path::new("C:/Users/u/AppData/Local");
        let machine = windows.join("Fonts").join("1CamBam_Stick_3.ttf");
        let user = local
            .join("Microsoft")
            .join("Windows")
            .join("Fonts")
            .join("1CamBam_Stick_3.ttf");
        let sans = windows.join("Fonts").join("micross.ttf");
        let with = |present: Vec<PathBuf>| {
            windows_font_file(Some(windows), Some(local), move |path| {
                present.iter().any(|one| one == path)
            })
        };
        assert_eq!(
            with(vec![machine.clone(), user.clone(), sans.clone()]),
            Ok(machine)
        );
        assert_eq!(with(vec![user.clone(), sans.clone()]), Ok(user));
        assert_eq!(with(vec![sans.clone()]), Ok(sans));
        assert!(matches!(with(Vec::new()), Err(FontError::NoFont(_))));
        assert!(windows_font_file(None, None, |_| true).is_err());
    }

    /// Whatever fontconfig answers, it is a font this reader takes, and a glyph has contours.
    #[test]
    fn the_family_fontconfig_gives_outlines_a_letter() {
        let Ok(path) = font_file() else {
            eprintln!("no fontconfig here; skipped");
            return;
        };
        let bytes = mp_os::fs::read(&path).expect("the font file fontconfig named");
        let segments = outline(&bytes, "I", 10.0 * 1.35).expect("a font");
        assert!(
            segments
                .iter()
                .any(|segment| matches!(segment, Segment::MoveTo(..))),
            "an I has a contour: {segments:?}"
        );
        let points = mp_mission::text_mission::path_points(&segments);
        // Every point of a 13.5-unit I sits inside its em box, y down from the top.
        assert!(
            points
                .iter()
                .all(|(x, y)| *x >= -1.0 && *x < 13.5 && *y >= -1.0 && *y <= 20.0),
            "{points:?}"
        );
        // Two letters: the second starts to the right of the first.
        let two =
            mp_mission::text_mission::path_points(&outline(&bytes, "II", 13.5).expect("a font"));
        let first_max = points.iter().map(|(x, _)| *x).fold(f64::MIN, f64::max);
        assert!(two.iter().any(|(x, _)| *x > first_max));
        assert!(outline(b"not a font", "I", 13.5).is_err());
    }

    /// One font's text as the fixture holds it.
    struct Run {
        font: String,
        em: f64,
        text: String,
        segments: Vec<Segment>,
    }

    /// The fixture read back; a line it does not know is a panic that names it.
    fn read_fixture(fixture: &str) -> Vec<Run> {
        let mut runs: Vec<Run> = Vec::new();
        for line in fixture.lines() {
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            if let Some(font) = line.strip_prefix("font ") {
                runs.push(Run {
                    font: font.to_owned(),
                    em: 0.0,
                    text: String::new(),
                    segments: Vec::new(),
                });
                continue;
            }
            let run = runs.last_mut().expect("a font line first");
            if let Some(em) = line.strip_prefix("em ") {
                run.em = em.parse().expect("an em");
                continue;
            }
            if let Some(text) = line.strip_prefix("text ") {
                text.clone_into(&mut run.text);
                continue;
            }
            let mut words = line.split_whitespace();
            let tag = words.next();
            let numbers: Vec<f64> = words.map(|word| word.parse().expect(line)).collect();
            run.segments.push(match (tag, numbers.as_slice()) {
                (Some("M"), &[x, y]) => Segment::MoveTo(x, y),
                (Some("L"), &[x, y]) => Segment::LineTo(x, y),
                (Some("Q"), &[cx, cy, x, y]) => Segment::QuadTo {
                    control: (cx, cy),
                    end: (x, y),
                },
                (Some("C"), &[ax, ay, bx, by, x, y]) => Segment::CurveTo {
                    control1: (ax, ay),
                    control2: (bx, by),
                    end: (x, y),
                },
                (Some("Z"), &[]) => Segment::Close,
                _ => panic!("not a fixture line: {line:?}"),
            });
        }
        runs
    }

    /// The outlines of the planner's own fonts are, point for point, the ones the old reader
    /// gave (`testdata/planner/glyph-outline.txt`, made with ttf-parser 0.25.1): every segment's
    /// kind, order and numbers, in font units, so a number that differs at all shows - the lines
    /// back to a contour's start among them, each a waypoint in the Text entry's mission.
    #[test]
    fn the_outlines_are_the_old_readers() {
        let committed = mp_os::fs::read_to_string(fixture::path()).expect(
            "testdata/planner/glyph-outline.txt, made by fixture::write_the_outline_fixture on \
             the old reader",
        );
        let runs = read_fixture(&committed);
        assert_eq!(runs.len(), fixture::RUNS.len(), "a run for each font");
        for (run, (font, bytes, em, text)) in runs.iter().zip(fixture::RUNS) {
            assert_eq!(
                (run.font.as_str(), run.em, run.text.as_str()),
                (font, em, text),
                "the fixture is of these fonts and texts"
            );
            let face = Face::parse(bytes).expect("a font");
            assert_eq!(
                f64::from(face.units_per_em),
                em,
                "{font}: an em of its own units per em, every number in font units"
            );
            let ours = outline(bytes, text, em).expect("a font");
            if let Some(at) = ours
                .iter()
                .zip(&run.segments)
                .position(|(new, old)| new != old)
            {
                panic!(
                    "{font}: segment {at} is {:?}; the old reader's is {:?}",
                    ours[at], run.segments[at]
                );
            }
            assert_eq!(
                ours.len(),
                run.segments.len(),
                "{font}: as many segments as the old reader's"
            );
            // The contours close, some with a line back to where they began: the fixture is the
            // old reader's, not one remade by a drawing that leaves those lines out.
            assert!(run.segments.contains(&Segment::Close), "{font}");
            assert!(
                run.segments
                    .windows(2)
                    .any(|pair| matches!(pair, [Segment::LineTo(..), Segment::Close])),
                "{font}"
            );
        }
    }

    /// A contour's points become the segments the old reader made of them (ttf-parser 0.25.1's
    /// `glyf::Builder`): from the first point on the curve, or the midpoint of the first two off
    /// it; a point off the curve a quadratic's control, two together a quadratic to their
    /// midpoint; closed back to the start through the controls left, and with a line when the
    /// contour starts and ends on the curve - the line skrifa's own TrueType drawing leaves out.
    /// Neither shipped font starts a contour off the curve, so those are held here.
    #[test]
    fn a_contour_becomes_the_segments_the_old_reader_made() {
        fn drawn(points: &[(f32, f32, bool)], transform: Transform) -> Vec<PathElement> {
            let mut path = Vec::new();
            let mut contour = Contour::new(transform, &mut path);
            let last = points.len().saturating_sub(1);
            for (at, &(x, y, on_curve)) in points.iter().enumerate() {
                contour.push((x, y), on_curve, at == last);
            }
            path
        }
        fn m(x: f32, y: f32) -> PathElement {
            PathElement::MoveTo { x, y }
        }
        fn l(x: f32, y: f32) -> PathElement {
            PathElement::LineTo { x, y }
        }
        fn q(cx0: f32, cy0: f32, x: f32, y: f32) -> PathElement {
            PathElement::QuadTo { cx0, cy0, x, y }
        }
        let z = PathElement::Close;
        let same = Transform::IDENTITY;

        // On the curve throughout: a line back to the start before the close.
        let triangle = [(0.0, 0.0, true), (10.0, 0.0, true), (10.0, 10.0, true)];
        assert_eq!(
            drawn(&triangle, same),
            [m(0.0, 0.0), l(10.0, 0.0), l(10.0, 10.0), l(0.0, 0.0), z]
        );
        // Ending off the curve: a quadratic back to the start, no line.
        let ends_off = [(0.0, 0.0, true), (10.0, 0.0, true), (10.0, 10.0, false)];
        assert_eq!(
            drawn(&ends_off, same),
            [m(0.0, 0.0), l(10.0, 0.0), q(10.0, 10.0, 0.0, 0.0), z]
        );
        // Starting off the curve: from the second point, the first the last control.
        let starts_off = [
            (0.0, 10.0, false),
            (0.0, 0.0, true),
            (10.0, 0.0, true),
            (10.0, 10.0, true),
        ];
        assert_eq!(
            drawn(&starts_off, same),
            [
                m(0.0, 0.0),
                l(10.0, 0.0),
                l(10.0, 10.0),
                q(0.0, 10.0, 0.0, 0.0),
                z,
            ]
        );
        // Off the curve throughout: from the first two's midpoint, through every midpoint.
        let all_off = [
            (0.0, 0.0, false),
            (10.0, 0.0, false),
            (10.0, 10.0, false),
            (0.0, 10.0, false),
        ];
        assert_eq!(
            drawn(&all_off, same),
            [
                m(5.0, 0.0),
                q(10.0, 0.0, 10.0, 5.0),
                q(10.0, 10.0, 5.0, 10.0),
                q(0.0, 10.0, 0.0, 5.0),
                q(0.0, 0.0, 5.0, 0.0),
                z,
            ]
        );
        // A contour of one point: a move, a line to itself, a close.
        assert_eq!(
            drawn(&[(3.0, 3.0, true)], same),
            [m(3.0, 3.0), l(3.0, 3.0), z]
        );
        // A component's contour, through its transform.
        let doubled = Transform {
            a: 2.0,
            d: 2.0,
            e: 100.0,
            ..Transform::IDENTITY
        };
        assert_eq!(
            drawn(&triangle, doubled),
            [
                m(100.0, 0.0),
                l(120.0, 0.0),
                l(120.0, 20.0),
                l(100.0, 0.0),
                z,
            ]
        );
    }

    /// The contours' ends as the old reader read them: 2, 4, 7 end the third, fifth and eighth
    /// points (ttf-parser's own example).
    #[test]
    fn the_contours_end_where_the_old_reader_ended_them() {
        let ends: Vec<BigEndian<u16>> = [2u16, 4, 7].into_iter().map(BigEndian::from).collect();
        let mut endpoints = Endpoints::new(&ends).expect("ends");
        let ended: Vec<bool> = (0..8).map(|_| endpoints.next_ends()).collect();
        assert_eq!(ended, [false, false, true, false, true, false, false, true]);
        assert!(Endpoints::new(&[]).is_none());
    }

    /// A component is placed as the old reader placed it: its own 2 by 2 then its offset, inside
    /// its parent's; the offset as written whatever the flags say, and none for one placed by
    /// matching points.
    #[test]
    fn components_are_placed_as_the_old_reader_placed_them() {
        let component = |anchor| Component {
            flags: CompositeGlyphFlags::ARGS_ARE_XY_VALUES
                | CompositeGlyphFlags::SCALED_COMPONENT_OFFSET,
            glyph: GlyphId16::new(3),
            anchor,
            transform: glyf::Transform {
                xx: F2Dot14::from_f32(0.5),
                yx: F2Dot14::from_f32(0.0),
                xy: F2Dot14::from_f32(0.25),
                yy: F2Dot14::from_f32(-1.0),
            },
        };
        let own = Transform {
            a: 0.5,
            b: 0.0,
            c: 0.25,
            d: -1.0,
            e: 120.0,
            f: -40.0,
        };
        assert_eq!(
            Transform::of(&component(Anchor::Offset { x: 120, y: -40 })),
            own
        );
        assert_eq!(
            Transform::of(&component(Anchor::Point {
                base: 1,
                component: 2,
            })),
            Transform {
                e: 0.0,
                f: 0.0,
                ..own
            }
        );
        // A child's offset in its own space, then the parent's scale and offset.
        let parent = Transform {
            a: 2.0,
            d: 2.0,
            e: 100.0,
            ..Transform::IDENTITY
        };
        let child = Transform {
            e: 5.0,
            f: 5.0,
            ..Transform::IDENTITY
        };
        assert_eq!(parent.combine(child).apply((1.0, 1.0)), (112.0, 12.0));
        // The order shows with a skew and a turn: the child turns (0, 2) to (-2, 0), the parent
        // skews that to (-2, -1).
        let skew = Transform {
            b: 0.5,
            ..Transform::IDENTITY
        };
        let turn = Transform {
            a: 0.0,
            b: 1.0,
            c: -1.0,
            d: 0.0,
            ..Transform::IDENTITY
        };
        assert_eq!(skew.combine(turn).apply((0.0, 2.0)), (-2.0, -1.0));
        assert_eq!(Transform::IDENTITY.apply((7.5, -3.0)), (7.5, -3.0));
    }

    /// A `cmap` of the subtables given, in order.
    fn cmap_table(records: &[(u16, u16, Vec<u8>)]) -> Vec<u8> {
        let mut table = Vec::new();
        table.extend(0u16.to_be_bytes());
        table.extend(u16::try_from(records.len()).unwrap().to_be_bytes());
        let mut offset = 4 + 8 * records.len();
        for (platform, encoding, subtable) in records {
            table.extend(platform.to_be_bytes());
            table.extend(encoding.to_be_bytes());
            table.extend(u32::try_from(offset).unwrap().to_be_bytes());
            offset += subtable.len();
        }
        for (_, _, subtable) in records {
            table.extend(subtable);
        }
        table
    }

    /// A format 0 subtable mapping the codes given.
    fn format0(map: &[(u8, u8)]) -> Vec<u8> {
        // Format 0, 262 bytes long, language 0.
        let mut subtable = vec![0, 0, 1, 6, 0, 0];
        let mut glyphs = [0u8; 256];
        for &(code, glyph) in map {
            glyphs[usize::from(code)] = glyph;
        }
        subtable.extend(glyphs);
        subtable
    }

    /// A format 6 subtable mapping the codes from `first` on.
    fn format6(first: u16, glyphs: &[u16]) -> Vec<u8> {
        let count = u16::try_from(glyphs.len()).unwrap();
        let mut subtable = Vec::new();
        for value in [6, 10 + 2 * count, 0, first, count] {
            subtable.extend(value.to_be_bytes());
        }
        for glyph in glyphs {
            subtable.extend(glyph.to_be_bytes());
        }
        subtable
    }

    /// A character's glyph is the old reader's: the first Unicode subtable, in the table's order,
    /// that maps it - not a Macintosh one, not a format 0 one's glyph 0, not the Windows full
    /// repertoire's unless in format 12 or 13 - and none once a record of an unknown platform is
    /// reached.
    #[test]
    fn a_character_maps_to_the_old_readers_glyph() {
        let table = cmap_table(&[
            (1, 0, format0(&[(b'A', 5)])),
            (0, 3, format0(&[(b'A', 0), (b'B', 9)])),
            (3, 1, format6(u16::from(b'A'), &[7, 8])),
            (3, 10, format6(u16::from(b'C'), &[11])),
        ]);
        let cmap = Cmap::read(FontData::new(&table)).unwrap();
        assert_eq!(glyph_in(&cmap, 'A'), Some(7));
        assert_eq!(glyph_in(&cmap, 'B'), Some(9));
        assert_eq!(glyph_in(&cmap, 'C'), None);
        assert_eq!(glyph_in(&cmap, 'Z'), None);
        let unknown = cmap_table(&[
            (7, 0, format6(u16::from(b'A'), &[4])),
            (3, 1, format6(u16::from(b'A'), &[7])),
        ]);
        let cmap = Cmap::read(FontData::new(&unknown)).unwrap();
        assert_eq!(glyph_in(&cmap, 'A'), None);
    }

    /// The advances are the old reader's: a long metric's, the last one's after them, none past
    /// the font's glyphs, and no table where it had none.
    #[test]
    fn the_advances_are_the_old_readers() {
        // Two long metrics, 500 and 600 wide.
        let hmtx: [u8; 8] = [0x01, 0xf4, 0, 0, 0x02, 0x58, 0, 0];
        let four = Advances::new(Some(FontData::new(&hmtx)), 2, 4).unwrap();
        let advances: Vec<Option<u16>> = (0..5).map(|glyph| four.of(glyph)).collect();
        assert_eq!(advances, [Some(500), Some(600), Some(600), Some(600), None]);
        // More long metrics than glyphs: the metrics count.
        let one = Advances::new(Some(FontData::new(&hmtx)), 2, 1).unwrap();
        assert_eq!((one.of(1), one.of(2)), (Some(600), None));
        assert!(Advances::new(Some(FontData::new(&hmtx)), 3, 4).is_none());
        assert!(Advances::new(Some(FontData::new(&hmtx)), 0, 4).is_none());
        assert!(Advances::new(None, 2, 4).is_none());
    }

    /// An OS/2 table of the version given, with these flags and ascenders.
    fn os2_table(version: u16, selection: u16, typographic: i16, windows: u16) -> Vec<u8> {
        let mut table = vec![0u8; 100];
        table[0..2].copy_from_slice(&version.to_be_bytes());
        table[62..64].copy_from_slice(&selection.to_be_bytes());
        table[68..70].copy_from_slice(&typographic.to_be_bytes());
        table[74..76].copy_from_slice(&windows.to_be_bytes());
        table
    }

    /// The ascender is the old reader's: OS/2's typographic one when OS/2 (version 4 on) says to
    /// use it, else `hhea`'s, then the typographic one, then the Windows one read as signed; and
    /// the shipped fonts' are `hhea`'s.
    #[test]
    fn the_ascender_is_the_old_readers() {
        let with = |hhea: i16, table: Vec<u8>| {
            let os2 = Os2::read(FontData::new(&table)).unwrap();
            ascender(hhea, Some(&os2))
        };
        assert_eq!(with(900, os2_table(4, 0x80, 800, 1000)), 800);
        assert_eq!(with(900, os2_table(3, 0x80, 800, 1000)), 900);
        assert_eq!(with(900, os2_table(4, 0, 800, 1000)), 900);
        assert_eq!(with(0, os2_table(4, 0, 800, 1000)), 800);
        assert_eq!(with(0, os2_table(1, 0, 0, 1000)), 1000);
        assert_eq!(with(0, os2_table(1, 0, 0, 40000)), -25536);
        assert_eq!(ascender(0, None), 0);
        assert_eq!(ascender(900, None), 900);
        let plex = Face::parse(fixture::RUNS[0].1).expect("Plex");
        assert_eq!((plex.units_per_em, plex.ascender), (1000, 1025));
        let symbols = Face::parse(fixture::RUNS[1].1).expect("the symbols");
        assert_eq!((symbols.units_per_em, symbols.ascender), (2048, 1901));
    }

    /// What is not a font is refused as the old reader refused it: bytes that are not one, and a
    /// font's header without its tables.
    #[test]
    fn what_is_not_a_font_is_refused() {
        assert!(matches!(
            Face::parse(b"not a font"),
            Err(FontError::NotAFont)
        ));
        assert!(matches!(
            Face::parse(&fixture::RUNS[0].1[..12]),
            Err(FontError::NotAFont)
        ));
        assert_eq!(outline(b"", "I", 13.5), Err(FontError::NotAFont));
    }
}
