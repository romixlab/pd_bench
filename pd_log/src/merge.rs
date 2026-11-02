//! Line two or more logs up by host time.

use crate::Line;

/// Merge several logs (each already in its own order) into one, stable-sorted by
/// [`crate::Record::host_time_us`]: for equal timestamps, lines keep the relative order they came in with,
/// across logs in the order `logs` lists them.
///
/// Logs are files captured during one bench run, not open-ended streams, so a sort over everything in memory is
/// enough; there's no need for a k-way streaming merge.
pub fn merge_logs(logs: impl IntoIterator<Item = impl IntoIterator<Item = Line>>) -> Vec<Line> {
    let mut all: Vec<Line> = logs.into_iter().flatten().collect();
    all.sort_by_key(|line| line.record.host_time_us);
    all
}
