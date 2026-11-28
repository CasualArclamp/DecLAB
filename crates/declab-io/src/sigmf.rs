// made by CasualArclamp
//! SigMF recordings (Signal Metadata Format, <https://github.com/sigmf/SigMF>,
//! spec v1.2.0): a headerless dataset `X.sigmf-data` beside a JSON metadata
//! file `X.sigmf-meta`, or both in one tar archive `X.sigmf`.
//!
//! Read: the global object's `core:datatype`, `core:sample_rate`,
//! `core:num_channels`, `core:dataset`, `core:trailing_bytes`,
//! `core:metadata_only`, and each capture's `core:sample_start`,
//! `core:frequency` and `core:header_bytes` (spec "Global Object" and
//! "Captures Array"). Only complex types are read; the real ones (`rf32_le`,
//! `ri16_le`, …) are refused, since every decoder wants IQ.
//!
//! Write: [`SigmfOut`] keeps a recording's metadata and rewrites the small
//! `.sigmf-meta` when the tuning changes, so an interrupted recording still
//! has a correct one.
//!
//! No JSON or tar crate: a small JSON reader and a ustar walker below do the
//! job, and keep `declab-io`'s dependencies as they were.

use std::fs::File;
use std::io::{Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};

use declab_core::{Result, SampleFormat};

fn invalid(msg: impl std::fmt::Display) -> declab_core::Error {
    std::io::Error::new(std::io::ErrorKind::InvalidData, format!("SigMF: {msg}")).into()
}

/// Metadata files bigger than this are refused (annotations can be long,
/// but not this long).
const MAX_META_BYTES: u64 = 64 << 20;

/// The SigMF version this writer follows.
pub const SIGMF_VERSION: &str = "1.2.0";

/// `.sigmf-meta`, `.sigmf-data` or `.sigmf` (archive).
pub fn is_sigmf_path(path: &Path) -> bool {
    matches!(
        ext(path).as_deref(),
        Some("sigmf-meta" | "sigmf-data" | "sigmf")
    )
}

fn ext(path: &Path) -> Option<String> {
    Some(path.extension()?.to_str()?.to_ascii_lowercase())
}

/// The metadata file of a SigMF pair, whichever of its names is given.
pub fn meta_path(path: &Path) -> PathBuf {
    path.with_extension("sigmf-meta")
}

/// The dataset file of a SigMF pair, whichever of its names is given.
pub fn data_path(path: &Path) -> PathBuf {
    path.with_extension("sigmf-data")
}

/// A SigMF `core:datatype` as DecLAB's sample format, and whether its
/// multi-byte values are big-endian (the reader swaps them).
///
/// Spec "Dataset Format": `<c|r><f|i|u><bits>[_le|_be]`, no suffix for
/// 8-bit types.
pub fn parse_datatype(dt: &str) -> Result<(SampleFormat, bool)> {
    let dt = dt.trim().to_ascii_lowercase();
    if dt.starts_with('r') {
        return Err(invalid(format!(
            "datatype {dt} is real-valued; DecLAB reads complex (IQ) recordings only"
        )));
    }
    Ok(match dt.as_str() {
        "ci8" => (SampleFormat::Cs8, false),
        "cu8" => (SampleFormat::Cu8, false),
        "ci16_le" => (SampleFormat::Cs16, false),
        "ci16_be" => (SampleFormat::Cs16, true),
        "cf32_le" => (SampleFormat::Cf32, false),
        "cf32_be" => (SampleFormat::Cf32, true),
        _ => {
            return Err(invalid(format!(
                "datatype {dt} is not supported (ci8, cu8, ci16_le, ci16_be, cf32_le, cf32_be)"
            )));
        }
    })
}

/// The SigMF `core:datatype` DecLAB writes for a format (little-endian).
pub fn datatype_name(fmt: SampleFormat) -> Option<&'static str> {
    match fmt {
        SampleFormat::Cs8 => Some("ci8"),
        SampleFormat::Cu8 => Some("cu8"),
        SampleFormat::Cs16 => Some("ci16_le"),
        SampleFormat::Cf32 => Some("cf32_le"),
        // SigMF has no 24-bit type.
        SampleFormat::Cs24 => None,
    }
}

/// One entry of the `captures` array.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SigmfCapture {
    pub sample_start: u64,
    pub frequency: Option<f64>,
}

/// What a SigMF recording says about itself, and where its samples are.
#[derive(Debug, Clone, PartialEq)]
pub struct SigmfInfo {
    /// `core:datatype` as written.
    pub datatype: String,
    pub format: SampleFormat,
    /// Multi-byte values are big-endian.
    pub big_endian: bool,
    pub sample_rate: Option<f64>,
    pub captures: Vec<SigmfCapture>,
    pub description: Option<String>,
    /// The file the samples are in (the archive itself for a `.sigmf`).
    pub data_file: PathBuf,
    /// Where the first capture's samples start in that file, and how many
    /// bytes of samples follow.
    pub data_offset: u64,
    pub data_len: u64,
}

impl SigmfInfo {
    /// The first capture's centre frequency.
    pub fn center_freq(&self) -> Option<f64> {
        self.captures.first().and_then(|c| c.frequency)
    }

    /// A short note for `describe()`: the datatype, and the other captures'
    /// frequencies (DecLAB tunes to the first one only).
    pub fn note(&self) -> String {
        let mut s = format!("SigMF {}", self.datatype);
        if self.captures.len() > 1 {
            let rest: Vec<String> = self.captures[1..]
                .iter()
                .map(|c| match c.frequency {
                    Some(f) => format!("{:.3} MHz at sample {}", f / 1e6, c.sample_start),
                    None => format!("sample {}", c.sample_start),
                })
                .collect();
            s += &format!(
                ", {} captures, first one used; also {}",
                self.captures.len(),
                rest.join(", ")
            );
        }
        s
    }
}

/// The parts of a `.sigmf-meta` that DecLAB uses.
#[derive(Debug, Clone, PartialEq)]
struct Meta {
    datatype: String,
    format: SampleFormat,
    big_endian: bool,
    sample_rate: Option<f64>,
    dataset: Option<String>,
    trailing_bytes: u64,
    captures: Vec<SigmfCapture>,
    /// `core:header_bytes` of the first capture.
    header_bytes: u64,
    description: Option<String>,
}

fn parse_meta(text: &str) -> Result<Meta> {
    let root = Json::parse(text).map_err(|e| invalid(format!("metadata is not JSON: {e}")))?;
    let global = root
        .get("global")
        .ok_or_else(|| invalid("metadata has no \"global\" object"))?;
    let datatype = global
        .get("core:datatype")
        .and_then(Json::as_str)
        .ok_or_else(|| invalid("metadata has no core:datatype"))?
        .to_string();
    let (format, big_endian) = parse_datatype(&datatype)?;
    let channels = global
        .get("core:num_channels")
        .and_then(Json::as_f64)
        .unwrap_or(1.0);
    if channels != 1.0 {
        return Err(invalid(format!(
            "{channels} interleaved channels; DecLAB reads one channel only"
        )));
    }
    if global.get("core:metadata_only").and_then(Json::as_bool) == Some(true) {
        return Err(invalid("metadata_only: the recording has no samples"));
    }
    let uint = |v: Option<&Json>| {
        v.and_then(Json::as_f64)
            .filter(|x| *x >= 0.0)
            .map(|x| x as u64)
    };
    let captures: Vec<SigmfCapture> = root
        .get("captures")
        .and_then(Json::as_arr)
        .unwrap_or(&[])
        .iter()
        .map(|c| SigmfCapture {
            sample_start: uint(c.get("core:sample_start")).unwrap_or(0),
            frequency: c.get("core:frequency").and_then(Json::as_f64),
        })
        .collect();
    let header_bytes = root
        .get("captures")
        .and_then(Json::as_arr)
        .and_then(|a| a.first())
        .and_then(|c| uint(c.get("core:header_bytes")))
        .unwrap_or(0);
    Ok(Meta {
        datatype,
        format,
        big_endian,
        sample_rate: global
            .get("core:sample_rate")
            .and_then(Json::as_f64)
            .filter(|r| *r > 0.0),
        dataset: global
            .get("core:dataset")
            .and_then(Json::as_str)
            .map(str::to_string),
        trailing_bytes: uint(global.get("core:trailing_bytes")).unwrap_or(0),
        captures,
        header_bytes,
        description: global
            .get("core:description")
            .and_then(Json::as_str)
            .map(str::to_string),
    })
}

impl Meta {
    /// Byte offset of the first capture's samples within the dataset.
    fn first_byte(&self) -> u64 {
        let start = self.captures.first().map_or(0, |c| c.sample_start);
        start * self.format.bytes_per_sample() as u64 + self.header_bytes
    }

    /// Fill in where the samples are, given the dataset's place in its file.
    fn into_info(self, data_file: PathBuf, base: u64, size: u64) -> Result<SigmfInfo> {
        let first = self.first_byte();
        let end = size.saturating_sub(self.trailing_bytes);
        if first > end {
            return Err(invalid(
                "the first capture starts after the end of the dataset",
            ));
        }
        Ok(SigmfInfo {
            datatype: self.datatype,
            format: self.format,
            big_endian: self.big_endian,
            sample_rate: self.sample_rate,
            captures: self.captures,
            description: self.description,
            data_file,
            data_offset: base + first,
            data_len: end - first,
        })
    }
}

/// If `path` names a SigMF recording (`.sigmf-meta`, `.sigmf-data` or a
/// `.sigmf` archive), read its metadata and find its samples. `None` for
/// any other file.
pub fn probe(path: &Path) -> Result<Option<SigmfInfo>> {
    match ext(path).as_deref() {
        Some("sigmf") => probe_archive(path).map(Some),
        Some("sigmf-meta" | "sigmf-data") => probe_pair(path).map(Some),
        _ => Ok(None),
    }
}

fn probe_pair(path: &Path) -> Result<SigmfInfo> {
    let meta_file = meta_path(path);
    let text = read_text(&meta_file)
        .map_err(|e| invalid(format!("cannot read {}: {e}", meta_file.display())))?;
    let meta = parse_meta(&text)?;
    // `core:dataset` names a non-conforming dataset beside the metadata.
    let data_file = match &meta.dataset {
        Some(name) => meta_file.with_file_name(name),
        None => data_path(path),
    };
    let size = std::fs::metadata(&data_file)
        .map_err(|e| invalid(format!("data file {} not found: {e}", data_file.display())))?
        .len();
    meta.into_info(data_file, 0, size)
}

fn read_text(path: &Path) -> Result<String> {
    let f = File::open(path)?;
    if f.metadata()?.len() > MAX_META_BYTES {
        return Err(invalid("metadata file too big"));
    }
    let mut s = String::new();
    (&f).read_to_string(&mut s)?;
    Ok(s)
}

/// A `.sigmf` archive: a tar holding `name/name.sigmf-meta` and
/// `name/name.sigmf-data` (spec "SigMF Archives"). The first metadata file
/// and its dataset are used.
fn probe_archive(path: &Path) -> Result<SigmfInfo> {
    let mut f = File::open(path)?;
    let entries = tar_entries(&mut f)?;
    let meta_entry = entries
        .iter()
        .find(|e| e.name.to_ascii_lowercase().ends_with(".sigmf-meta"))
        .ok_or_else(|| invalid("the archive holds no .sigmf-meta file"))?;
    if meta_entry.size > MAX_META_BYTES {
        return Err(invalid("metadata file too big"));
    }
    let mut raw = vec![0u8; meta_entry.size as usize];
    f.seek(SeekFrom::Start(meta_entry.offset))?;
    f.read_exact(&mut raw)?;
    let text = String::from_utf8(raw).map_err(|_| invalid("metadata is not UTF-8"))?;
    let meta = parse_meta(&text)?;
    let stem = &meta_entry.name[..meta_entry.name.len() - "meta".len()];
    let want = match &meta.dataset {
        Some(name) => match meta_entry.name.rfind('/') {
            Some(slash) => format!("{}{name}", &meta_entry.name[..=slash]),
            None => name.clone(),
        },
        None => format!("{stem}data"),
    };
    let data = entries
        .iter()
        .find(|e| e.name.eq_ignore_ascii_case(&want))
        .ok_or_else(|| invalid(format!("the archive holds no data file {want}")))?;
    meta.into_info(path.to_path_buf(), data.offset, data.size)
}

/// A regular file inside a tar archive.
#[derive(Debug)]
struct TarEntry {
    name: String,
    /// Where its bytes start in the archive.
    offset: u64,
    size: u64,
}

/// Walk a tar archive's headers (POSIX ustar, with GNU long names, GNU
/// base-256 sizes and pax `path`/`size` records), listing its regular files.
fn tar_entries(f: &mut File) -> Result<Vec<TarEntry>> {
    let file_len = f.metadata()?.len();
    let mut out = Vec::new();
    let mut pos = 0u64;
    let mut next_name: Option<String> = None;
    let mut next_size: Option<u64> = None;
    let mut h = [0u8; 512];
    while pos + 512 <= file_len {
        f.seek(SeekFrom::Start(pos))?;
        f.read_exact(&mut h)?;
        if h.iter().all(|&b| b == 0) {
            break; // end-of-archive block
        }
        let size = match next_size.take() {
            Some(s) => s,
            None => tar_number(&h[124..136]).ok_or_else(|| invalid("not a tar archive"))?,
        };
        let body = pos + 512;
        if body + size > file_len {
            return Err(invalid("the archive is cut short"));
        }
        let typeflag = h[156];
        match typeflag {
            // GNU long name: the body is the next entry's name.
            b'L' => next_name = Some(tar_text(&read_body(f, body, size)?)),
            // pax extended header for the next entry.
            b'x' => {
                let rec = read_body(f, body, size)?;
                for (k, v) in pax_records(&rec) {
                    match k.as_str() {
                        "path" => next_name = Some(v),
                        "size" => next_size = v.parse().ok(),
                        _ => {}
                    }
                }
            }
            b'0' | 0 | b'7' => {
                let name = next_name.take().unwrap_or_else(|| {
                    let name = tar_text(&h[0..100]);
                    let prefix = if &h[257..262] == b"ustar" {
                        tar_text(&h[345..500])
                    } else {
                        String::new()
                    };
                    if prefix.is_empty() {
                        name
                    } else {
                        format!("{prefix}/{name}")
                    }
                });
                out.push(TarEntry {
                    name: name.trim_start_matches("./").to_string(),
                    offset: body,
                    size,
                });
            }
            _ => {
                next_name = None;
            }
        }
        pos = body + size.div_ceil(512) * 512;
    }
    Ok(out)
}

fn read_body(f: &mut File, at: u64, size: u64) -> Result<Vec<u8>> {
    if size > MAX_META_BYTES {
        return Err(invalid("tar header record too big"));
    }
    let mut v = vec![0u8; size as usize];
    f.seek(SeekFrom::Start(at))?;
    f.read_exact(&mut v)?;
    Ok(v)
}

/// A NUL-terminated header field as text.
fn tar_text(b: &[u8]) -> String {
    let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    String::from_utf8_lossy(&b[..end]).into_owned()
}

/// A numeric header field: octal digits, or GNU base-256 when the top bit
/// of the first byte is set (sizes of 8 GiB and more).
fn tar_number(b: &[u8]) -> Option<u64> {
    if b[0] & 0x80 != 0 {
        return Some(
            b[1..]
                .iter()
                .fold(u64::from(b[0] & 0x7f), |n, &c| (n << 8) | u64::from(c)),
        );
    }
    let s = tar_text(b);
    let s = s.trim_matches(|c: char| c == ' ' || c == '\0');
    if s.is_empty() {
        return Some(0);
    }
    u64::from_str_radix(s, 8).ok()
}

/// pax records: `"<len> <key>=<value>\n"`, one after another.
fn pax_records(b: &[u8]) -> Vec<(String, String)> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        let Some(sp) = b[i..].iter().position(|&c| c == b' ') else {
            break;
        };
        let Some(len) = std::str::from_utf8(&b[i..i + sp])
            .ok()
            .and_then(|s| s.parse::<usize>().ok())
        else {
            break;
        };
        if len == 0 || i + len > b.len() {
            break;
        }
        let rec = String::from_utf8_lossy(&b[i + sp + 1..i + len]);
        if let Some((k, v)) = rec.trim_end_matches('\n').split_once('=') {
            out.push((k.to_string(), v.to_string()));
        }
        i += len;
    }
    out
}

// ---- Writing --------------------------------------------------------------

/// A recording's metadata, kept while the recording runs and written to its
/// `.sigmf-meta` (whole, each time it changes: the file is a few hundred
/// bytes).
#[derive(Debug, Clone)]
pub struct SigmfOut {
    meta_file: PathBuf,
    datatype: &'static str,
    sample_rate: f64,
    datetime: String,
    /// (sample_start, frequency) of each capture.
    captures: Vec<(u64, f64)>,
}

impl SigmfOut {
    /// Metadata for a recording of `fmt` at `path` (either name of the
    /// pair). A rate or frequency of 0 means "not known yet": it is left
    /// out until [`SigmfOut::set_tuning`] gives it.
    pub fn create(
        path: &Path,
        fmt: SampleFormat,
        sample_rate: f64,
        center_hz: f64,
    ) -> Result<Self> {
        let datatype =
            datatype_name(fmt).ok_or_else(|| invalid(format!("no SigMF datatype for {fmt:?}")))?;
        let out = SigmfOut {
            meta_file: meta_path(path),
            datatype,
            sample_rate,
            datetime: iso8601_utc(std::time::SystemTime::now()),
            captures: vec![(0, center_hz)],
        };
        out.write()?;
        Ok(out)
    }

    /// The rate and centre frequency at sample `at` of the recording. A new
    /// frequency starts a new capture; the metadata file is rewritten only
    /// when something changed.
    pub fn set_tuning(&mut self, at: u64, sample_rate: f64, center_hz: f64) -> Result<()> {
        let mut changed = false;
        if sample_rate != self.sample_rate {
            self.sample_rate = sample_rate;
            changed = true;
        }
        let last = self
            .captures
            .last_mut()
            .expect("one capture from the start");
        if last.1 != center_hz {
            if last.0 == at {
                last.1 = center_hz;
            } else {
                self.captures.push((at, center_hz));
            }
            changed = true;
        }
        if changed { self.write() } else { Ok(()) }
    }

    fn write(&self) -> Result<()> {
        std::fs::write(&self.meta_file, self.json())?;
        Ok(())
    }

    /// The metadata as JSON (spec "Global Object", "Captures Array").
    pub fn json(&self) -> String {
        let hw = json_string(&format!("DecLAB v{}", env!("CARGO_PKG_VERSION")));
        let mut s = String::from("{\n  \"global\": {\n");
        s += &format!("    \"core:datatype\": \"{}\",\n", self.datatype);
        if self.sample_rate > 0.0 {
            s += &format!(
                "    \"core:sample_rate\": {},\n",
                json_number(self.sample_rate)
            );
        }
        s += &format!("    \"core:version\": \"{SIGMF_VERSION}\",\n");
        s += &format!("    \"core:recorder\": {hw},\n");
        s += &format!("    \"core:hw\": {hw},\n");
        s += &format!("    \"core:description\": {hw}\n");
        s += "  },\n  \"captures\": [\n";
        for (k, (start, hz)) in self.captures.iter().enumerate() {
            s += &format!("    {{\n      \"core:sample_start\": {start},\n");
            if *hz != 0.0 {
                s += &format!("      \"core:frequency\": {},\n", json_number(*hz));
            }
            s += &format!("      \"core:datetime\": \"{}\"\n    }}", self.datetime);
            s += if k + 1 < self.captures.len() {
                ",\n"
            } else {
                "\n"
            };
        }
        s += "  ],\n  \"annotations\": []\n}\n";
        s
    }
}

/// A JSON number: whole values without a fraction, others in full.
fn json_number(x: f64) -> String {
    if x.fract() == 0.0 && x.abs() < 1e15 {
        format!("{}", x as i64)
    } else {
        format!("{x}")
    }
}

fn json_string(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out += "\\\"",
            '\\' => out += "\\\\",
            '\n' => out += "\\n",
            '\r' => out += "\\r",
            '\t' => out += "\\t",
            c if (c as u32) < 0x20 => out += &format!("\\u{:04x}", c as u32),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// ISO 8601 UTC with milliseconds, `2026-11-28T09:30:00.000Z` (spec
/// `core:datetime`). Days to a civil date by Howard Hinnant's
/// `civil_from_days` algorithm (public domain).
pub fn iso8601_utc(t: std::time::SystemTime) -> String {
    let d = t.duration_since(std::time::UNIX_EPOCH).unwrap_or_default();
    let secs = d.as_secs();
    let (days, rem) = ((secs / 86_400) as i64, secs % 86_400);
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!(
        "{year:04}-{month:02}-{day:02}T{:02}:{:02}:{:02}.{:03}Z",
        rem / 3600,
        rem / 60 % 60,
        rem % 60,
        d.subsec_millis()
    )
}

// ---- A small JSON reader ----------------------------------------------------

/// A parsed JSON value. Objects keep their keys in file order (a `Vec`, not
/// a map: they are small, and a linear search is quick).
#[derive(Debug, Clone, PartialEq)]
enum Json {
    Null,
    Bool(bool),
    Num(f64),
    Str(String),
    Arr(Vec<Json>),
    Obj(Vec<(String, Json)>),
}

impl Json {
    fn parse(s: &str) -> std::result::Result<Json, String> {
        let mut p = JsonParser {
            b: s.as_bytes(),
            i: 0,
        };
        let v = p.value(0)?;
        p.ws();
        if p.i != p.b.len() {
            return Err(format!("text after the value at byte {}", p.i));
        }
        Ok(v)
    }

    fn get(&self, key: &str) -> Option<&Json> {
        match self {
            Json::Obj(m) => m.iter().find(|(k, _)| k == key).map(|(_, v)| v),
            _ => None,
        }
    }

    fn as_f64(&self) -> Option<f64> {
        match self {
            Json::Num(x) => Some(*x),
            _ => None,
        }
    }

    fn as_str(&self) -> Option<&str> {
        match self {
            Json::Str(s) => Some(s),
            _ => None,
        }
    }

    fn as_bool(&self) -> Option<bool> {
        match self {
            Json::Bool(b) => Some(*b),
            _ => None,
        }
    }

    fn as_arr(&self) -> Option<&[Json]> {
        match self {
            Json::Arr(a) => Some(a),
            _ => None,
        }
    }
}

struct JsonParser<'a> {
    b: &'a [u8],
    i: usize,
}

/// Deeper nesting than this is refused, so a hostile file cannot overflow
/// the stack.
const MAX_DEPTH: usize = 64;

impl JsonParser<'_> {
    fn ws(&mut self) {
        while self.i < self.b.len() && matches!(self.b[self.i], b' ' | b'\t' | b'\n' | b'\r') {
            self.i += 1;
        }
    }

    fn err(&self, what: &str) -> String {
        format!("{what} at byte {}", self.i)
    }

    fn eat(&mut self, c: u8) -> std::result::Result<(), String> {
        self.ws();
        if self.b.get(self.i) == Some(&c) {
            self.i += 1;
            Ok(())
        } else {
            Err(self.err(&format!("expected '{}'", c as char)))
        }
    }

    fn value(&mut self, depth: usize) -> std::result::Result<Json, String> {
        if depth > MAX_DEPTH {
            return Err(self.err("nested too deep"));
        }
        self.ws();
        match self.b.get(self.i) {
            None => Err(self.err("unexpected end")),
            Some(b'{') => {
                self.i += 1;
                let mut m = Vec::new();
                self.ws();
                if self.b.get(self.i) == Some(&b'}') {
                    self.i += 1;
                    return Ok(Json::Obj(m));
                }
                loop {
                    self.ws();
                    let k = self.string()?;
                    self.eat(b':')?;
                    m.push((k, self.value(depth + 1)?));
                    self.ws();
                    match self.b.get(self.i) {
                        Some(b',') => self.i += 1,
                        Some(b'}') => {
                            self.i += 1;
                            return Ok(Json::Obj(m));
                        }
                        _ => return Err(self.err("expected ',' or '}'")),
                    }
                }
            }
            Some(b'[') => {
                self.i += 1;
                let mut a = Vec::new();
                self.ws();
                if self.b.get(self.i) == Some(&b']') {
                    self.i += 1;
                    return Ok(Json::Arr(a));
                }
                loop {
                    a.push(self.value(depth + 1)?);
                    self.ws();
                    match self.b.get(self.i) {
                        Some(b',') => self.i += 1,
                        Some(b']') => {
                            self.i += 1;
                            return Ok(Json::Arr(a));
                        }
                        _ => return Err(self.err("expected ',' or ']'")),
                    }
                }
            }
            Some(b'"') => Ok(Json::Str(self.string()?)),
            Some(b't') => self.word("true", Json::Bool(true)),
            Some(b'f') => self.word("false", Json::Bool(false)),
            Some(b'n') => self.word("null", Json::Null),
            Some(_) => self.number(),
        }
    }

    fn word(&mut self, w: &str, v: Json) -> std::result::Result<Json, String> {
        if self.b[self.i..].starts_with(w.as_bytes()) {
            self.i += w.len();
            Ok(v)
        } else {
            Err(self.err("unknown word"))
        }
    }

    fn number(&mut self) -> std::result::Result<Json, String> {
        let start = self.i;
        while self.i < self.b.len()
            && matches!(
                self.b[self.i],
                b'0'..=b'9' | b'-' | b'+' | b'.' | b'e' | b'E'
            )
        {
            self.i += 1;
        }
        // The bytes are all ASCII, so the slice is valid UTF-8.
        std::str::from_utf8(&self.b[start..self.i])
            .ok()
            .and_then(|s| s.parse::<f64>().ok())
            .map(Json::Num)
            .ok_or_else(|| self.err("bad number"))
    }

    fn hex4(&mut self) -> std::result::Result<u32, String> {
        let h = self
            .b
            .get(self.i..self.i + 4)
            .ok_or_else(|| self.err("short \\u escape"))?;
        let v = std::str::from_utf8(h)
            .ok()
            .and_then(|s| u32::from_str_radix(s, 16).ok())
            .ok_or_else(|| self.err("bad \\u escape"))?;
        self.i += 4;
        Ok(v)
    }

    fn string(&mut self) -> std::result::Result<String, String> {
        if self.b.get(self.i) != Some(&b'"') {
            return Err(self.err("expected a string"));
        }
        self.i += 1;
        // Raw bytes are copied as they are (the input is valid UTF-8, and a
        // multi-byte character never contains '"' or '\\'), escapes decoded.
        let mut out: Vec<u8> = Vec::new();
        loop {
            let c = *self
                .b
                .get(self.i)
                .ok_or_else(|| self.err("unterminated string"))?;
            self.i += 1;
            match c {
                b'"' => break,
                b'\\' => {
                    let e = *self
                        .b
                        .get(self.i)
                        .ok_or_else(|| self.err("unterminated string"))?;
                    self.i += 1;
                    let ch = match e {
                        b'"' => '"',
                        b'\\' => '\\',
                        b'/' => '/',
                        b'b' => '\u{8}',
                        b'f' => '\u{c}',
                        b'n' => '\n',
                        b'r' => '\r',
                        b't' => '\t',
                        b'u' => {
                            let hi = self.hex4()?;
                            let cp = if (0xD800..0xDC00).contains(&hi)
                                && self.b[self.i..].starts_with(b"\\u")
                            {
                                // A surrogate pair: two escapes, one character.
                                self.i += 2;
                                let lo = self.hex4()?;
                                0x10000 + ((hi - 0xD800) << 10) + lo.wrapping_sub(0xDC00)
                            } else {
                                hi
                            };
                            char::from_u32(cp).unwrap_or('\u{FFFD}')
                        }
                        _ => return Err(self.err("bad escape")),
                    };
                    let mut buf = [0u8; 4];
                    out.extend_from_slice(ch.encode_utf8(&mut buf).as_bytes());
                }
                c => out.push(c),
            }
        }
        String::from_utf8(out).map_err(|_| self.err("bad UTF-8"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn json_reader() {
        let v = Json::parse(r#" {"a": [1, -2.5e3, true, null], "b": "x\"é😀", "c": {}} "#).unwrap();
        assert_eq!(
            v.get("a").unwrap().as_arr().unwrap(),
            &[
                Json::Num(1.0),
                Json::Num(-2500.0),
                Json::Bool(true),
                Json::Null
            ]
        );
        assert_eq!(v.get("b").unwrap().as_str(), Some("x\"\u{e9}\u{1F600}"));
        assert!(Json::parse("{\"a\": 1,}").is_err());
        assert!(Json::parse("[1] x").is_err());
        assert!(Json::parse(&"[".repeat(1000)).is_err());
    }

    #[test]
    fn datatypes() {
        assert_eq!(
            parse_datatype("ci16_be").unwrap(),
            (SampleFormat::Cs16, true)
        );
        assert_eq!(
            parse_datatype("CF32_LE").unwrap(),
            (SampleFormat::Cf32, false)
        );
        let e = parse_datatype("rf32_le").unwrap_err().to_string();
        assert!(e.contains("real-valued"), "{e}");
        assert!(parse_datatype("ci32_le").is_err());
    }

    #[test]
    fn dates() {
        let t = std::time::UNIX_EPOCH + std::time::Duration::from_millis(1_795_858_200_123);
        assert_eq!(iso8601_utc(t), "2026-11-28T09:30:00.123Z");
        assert_eq!(
            iso8601_utc(std::time::UNIX_EPOCH),
            "1970-01-01T00:00:00.000Z"
        );
        let leap = std::time::UNIX_EPOCH + std::time::Duration::from_secs(951_782_400);
        assert_eq!(iso8601_utc(leap), "2000-02-29T00:00:00.000Z");
    }

    #[test]
    fn written_metadata_reads_back() {
        let path = std::env::temp_dir().join("declab-sigmf-meta-only.sigmf-meta");
        let mut out = SigmfOut::create(&path, SampleFormat::Cf32, 0.0, 0.0).unwrap();
        out.set_tuning(0, 72_000.0, 446.05e6).unwrap();
        out.set_tuning(1000, 72_000.0, 446.1e6).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(text.contains("\"core:version\": \"1.2.0\""), "{text}");
        assert!(text.contains("DecLAB v"), "{text}");
        let m = parse_meta(&text).unwrap();
        assert_eq!(m.format, SampleFormat::Cf32);
        assert_eq!(m.sample_rate, Some(72_000.0));
        assert_eq!(
            m.captures,
            vec![
                SigmfCapture {
                    sample_start: 0,
                    frequency: Some(446.05e6)
                },
                SigmfCapture {
                    sample_start: 1000,
                    frequency: Some(446.1e6)
                }
            ]
        );
        let _ = std::fs::remove_file(&path);
    }

    use crate::{IqFileReader, IqFileWriter, IqSource};
    use declab_core::Iq;

    fn tmp(name: &str) -> PathBuf {
        std::env::temp_dir().join(name)
    }

    /// Everything the reader gives, with the wrong arguments on purpose:
    /// the metadata must win.
    fn read_all(path: &Path) -> (IqFileReader, Vec<Iq>) {
        let mut r = IqFileReader::open(path, SampleFormat::Cs8, 1.0, 5).unwrap();
        let (mut all, mut buf) = (Vec::new(), Vec::new());
        while r.read(&mut buf).unwrap() > 0 {
            all.extend_from_slice(&buf);
        }
        (r, all)
    }

    fn test_samples() -> Vec<Iq> {
        (0..23)
            .map(|k| Iq::new(k as f32 / 32.0 - 0.3, 0.5 - k as f32 / 25.0))
            .collect()
    }

    fn remove_pair(path: &Path) {
        let _ = std::fs::remove_file(meta_path(path));
        let _ = std::fs::remove_file(data_path(path));
    }

    #[test]
    fn round_trip_every_written_datatype() {
        let want = test_samples();
        for (fmt, tol) in [
            (SampleFormat::Cs8, 1.0 / 128.0),
            (SampleFormat::Cu8, 1.0 / 128.0),
            (SampleFormat::Cs16, 1.0 / 16384.0),
            (SampleFormat::Cf32, 0.0),
        ] {
            // Either name of the pair works for writing and reading.
            let path = tmp(&format!("declab-sigmf-rt-{fmt:?}.sigmf-meta"));
            let mut w = IqFileWriter::create_recording(&path, fmt, 2.4e6, 98.8e6).unwrap();
            w.set_tuning(2.4e6, 98.8e6).unwrap();
            w.write(&want).unwrap();
            w.finish().unwrap();
            for open in [meta_path(&path), data_path(&path)] {
                let (r, got) = read_all(&open);
                assert_eq!(r.format(), fmt);
                assert_eq!(r.sample_rate(), 2.4e6);
                assert_eq!(r.center_freq(), 98.8e6);
                assert_eq!(got.len(), want.len(), "{fmt:?}");
                for (a, b) in got.iter().zip(&want) {
                    assert!((a - b).norm() <= tol * 1.5, "{fmt:?}: {a} against {b}");
                }
            }
            let text = std::fs::read_to_string(meta_path(&path)).unwrap();
            assert!(text.contains(&format!(
                "\"core:datatype\": \"{}\"",
                datatype_name(fmt).unwrap()
            )));
            assert!(text.contains("\"core:datetime\": \"20"), "{text}");
            remove_pair(&path);
        }
    }

    fn meta_text(datatype: &str, extra_global: &str, captures: &str) -> String {
        format!(
            r#"{{"global": {{"core:datatype": "{datatype}", "core:version": "1.2.0"{extra_global}}},
               "captures": [{captures}], "annotations": []}}"#
        )
    }

    #[test]
    fn big_endian_datatypes() {
        let want = [Iq::new(0.5, -0.25), Iq::new(-1.0, 0.125)];
        let cases: [(&str, Vec<u8>); 2] = [
            (
                "ci16_be",
                want.iter()
                    .flat_map(|s| [s.re, s.im])
                    .flat_map(|v| ((v * 32768.0) as i16).to_be_bytes())
                    .collect(),
            ),
            (
                "cf32_be",
                want.iter()
                    .flat_map(|s| [s.re, s.im])
                    .flat_map(f32::to_be_bytes)
                    .collect(),
            ),
        ];
        for (dt, bytes) in cases {
            let path = tmp(&format!("declab-sigmf-{dt}.sigmf-data"));
            std::fs::write(&path, &bytes).unwrap();
            std::fs::write(
                meta_path(&path),
                meta_text(
                    dt,
                    r#", "core:sample_rate": 48000"#,
                    r#"{"core:sample_start": 0, "core:frequency": 1.5e9}"#,
                ),
            )
            .unwrap();
            let (r, got) = read_all(&path);
            assert_eq!(got, want, "{dt}");
            assert_eq!((r.sample_rate(), r.center_freq()), (48_000.0, 1.5e9));
            assert!(r.describe().contains(dt), "{}", r.describe());
            remove_pair(&path);
        }
    }

    #[test]
    fn metadata_with_only_a_sample_rate() {
        let path = tmp("declab-sigmf-rate-only.sigmf-meta");
        std::fs::write(
            &path,
            r#"{"global": {"core:datatype": "ci8", "core:sample_rate": 250000}}"#,
        )
        .unwrap();
        std::fs::write(data_path(&path), [64u8, 192, 0, 0]).unwrap();
        let (r, got) = read_all(&path);
        assert_eq!(got, vec![Iq::new(0.5, -0.5), Iq::new(0.0, 0.0)]);
        assert_eq!((r.sample_rate(), r.center_freq()), (250_000.0, 0.0));
        // No rate at all: the caller's rate stands.
        std::fs::write(&path, r#"{"global": {"core:datatype": "ci8"}}"#).unwrap();
        let r = IqFileReader::open(&path, SampleFormat::Cf32, 1e6, 4).unwrap();
        assert_eq!((r.format(), r.sample_rate()), (SampleFormat::Cs8, 1e6));
        remove_pair(&path);
    }

    #[test]
    fn missing_files_and_refused_types() {
        let path = tmp("declab-sigmf-missing.sigmf-meta");
        std::fs::write(&path, meta_text("ci8", "", "")).unwrap();
        let _ = std::fs::remove_file(data_path(&path));
        let e = IqFileReader::open(&path, SampleFormat::Cs8, 1e6, 4)
            .err()
            .unwrap()
            .to_string();
        assert!(e.contains("data file") && e.contains("not found"), "{e}");
        // A dataset without its metadata.
        let lone = tmp("declab-sigmf-lone.sigmf-data");
        std::fs::write(&lone, [0u8; 4]).unwrap();
        let _ = std::fs::remove_file(meta_path(&lone));
        let e = probe(&lone).unwrap_err().to_string();
        assert!(e.contains("sigmf-meta"), "{e}");
        std::fs::write(&path, meta_text("rf32_le", "", "")).unwrap();
        std::fs::write(data_path(&path), [0u8; 8]).unwrap();
        let e = probe(&path).unwrap_err().to_string();
        assert!(e.contains("real-valued"), "{e}");
        std::fs::write(&path, meta_text("ci8", r#", "core:num_channels": 2"#, "")).unwrap();
        assert!(probe(&path).is_err());
        assert_eq!(probe(Path::new("x.cs8")).unwrap(), None);
        remove_pair(&path);
        let _ = std::fs::remove_file(&lone);
    }

    #[test]
    fn several_captures_tune_to_the_first() {
        let path = tmp("declab-sigmf-captures.sigmf-meta");
        std::fs::write(
            &path,
            meta_text(
                "ci8",
                r#", "core:sample_rate": 1e6"#,
                r#"{"core:sample_start": 1, "core:frequency": 100e6, "core:header_bytes": 2},
                   {"core:sample_start": 2, "core:frequency": 101e6}"#,
            ),
        )
        .unwrap();
        // 2 header bytes, then sample 0 (skipped: before the first capture),
        // then samples 1 and 2.
        std::fs::write(data_path(&path), [9u8, 9, 1, 1, 64, 64, 192, 192]).unwrap();
        let (r, got) = read_all(&path);
        assert_eq!(got, vec![Iq::new(0.5, 0.5), Iq::new(-0.5, -0.5)]);
        assert_eq!(r.center_freq(), 100e6);
        let d = r.describe();
        assert!(d.contains("2 captures") && d.contains("101.000 MHz"), "{d}");
        remove_pair(&path);
    }

    /// A ustar header block for a regular file.
    fn tar_header(name: &str, size: usize) -> [u8; 512] {
        let mut h = [0u8; 512];
        h[..name.len()].copy_from_slice(name.as_bytes());
        h[100..107].copy_from_slice(b"0000644");
        h[124..135].copy_from_slice(format!("{size:011o}").as_bytes());
        h[156] = b'0';
        h[257..263].copy_from_slice(b"ustar\0");
        h[263..265].copy_from_slice(b"00");
        h[148..156].copy_from_slice(b"        ");
        let sum: u32 = h.iter().map(|&b| u32::from(b)).sum();
        h[148..155].copy_from_slice(format!("{sum:06o}\0").as_bytes());
        h
    }

    fn tar_add(out: &mut Vec<u8>, name: &str, body: &[u8]) {
        out.extend_from_slice(&tar_header(name, body.len()));
        out.extend_from_slice(body);
        out.resize(out.len().div_ceil(512) * 512, 0);
    }

    #[test]
    fn archive() {
        let mut tar = Vec::new();
        tar.extend_from_slice(&{
            let mut h = tar_header("rec/", 0);
            h[156] = b'5'; // a directory entry, skipped
            h
        });
        let samples: Vec<u8> = [0.25f32, -0.5, 0.75, 1.0]
            .iter()
            .flat_map(|v| v.to_le_bytes())
            .collect();
        // The data first: the reader must not depend on the order.
        tar_add(&mut tar, "rec/rec.sigmf-data", &samples);
        let meta = meta_text(
            "cf32_le",
            r#", "core:sample_rate": 2e6"#,
            r#"{"core:sample_start": 0, "core:frequency": 433.92e6}"#,
        );
        tar_add(&mut tar, "rec/rec.sigmf-meta", meta.as_bytes());
        tar.extend_from_slice(&[0u8; 1024]);
        let path = tmp("declab-sigmf-archive.sigmf");
        std::fs::write(&path, &tar).unwrap();
        let (mut r, got) = read_all(&path);
        assert_eq!(got, vec![Iq::new(0.25, -0.5), Iq::new(0.75, 1.0)]);
        assert_eq!((r.sample_rate(), r.center_freq()), (2e6, 433.92e6));
        r.rewind().unwrap();
        let mut buf = Vec::new();
        r.read(&mut buf).unwrap();
        assert_eq!(buf[0], got[0]);
        let info = crate::probe_capture(&path).unwrap();
        assert_eq!(info.format, Some(SampleFormat::Cf32));
        // An archive without metadata.
        let mut bare = Vec::new();
        tar_add(&mut bare, "rec/rec.sigmf-data", &samples);
        bare.extend_from_slice(&[0u8; 1024]);
        std::fs::write(&path, &bare).unwrap();
        assert!(probe(&path).is_err());
        let _ = std::fs::remove_file(&path);
    }
}
