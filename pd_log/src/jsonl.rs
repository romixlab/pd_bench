//! JSON lines in and out: one [`Line`] per line, so a log concatenates and greps like a plain text file.

use std::io::{BufRead, Write};

use crate::Line;

/// A line that didn't read back: either the line itself couldn't be read, or it read but didn't parse as a
/// [`Line`].
#[derive(Debug)]
pub enum JsonlError {
    /// The underlying reader or writer failed.
    Io(std::io::Error),
    /// The line wasn't valid `Line` JSON.
    Json(serde_json::Error),
}

impl std::fmt::Display for JsonlError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            JsonlError::Io(e) => write!(f, "{e}"),
            JsonlError::Json(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for JsonlError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            JsonlError::Io(e) => Some(e),
            JsonlError::Json(e) => Some(e),
        }
    }
}

impl From<std::io::Error> for JsonlError {
    fn from(e: std::io::Error) -> Self {
        Self::Io(e)
    }
}

impl From<serde_json::Error> for JsonlError {
    fn from(e: serde_json::Error) -> Self {
        Self::Json(e)
    }
}

/// Read every line of a `pd_log` JSON lines file, skipping blank lines.
pub fn read_lines(reader: impl BufRead) -> impl Iterator<Item = Result<Line, JsonlError>> {
    reader.lines().filter_map(|line| match line {
        Ok(line) if line.trim().is_empty() => None,
        Ok(line) => Some(serde_json::from_str(&line).map_err(JsonlError::from)),
        Err(e) => Some(Err(JsonlError::from(e))),
    })
}

/// Append one line to a `pd_log` JSON lines file.
pub fn write_line(writer: &mut impl Write, line: &Line) -> Result<(), JsonlError> {
    serde_json::to_writer(&mut *writer, line)?;
    writer.write_all(b"\n")?;
    Ok(())
}
