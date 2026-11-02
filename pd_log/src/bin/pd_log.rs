//! `pd-log`: print or merge `pd_log` JSON lines files.
//!
//! Shell completions, produced by the binary itself when the shell calls it with `COMPLETE=<shell>` set
//! (clap_complete's dynamic completion):
//!
//! ```sh
//! echo 'source <(COMPLETE=bash pd-log)' >> ~/.bashrc
//! echo 'source <(COMPLETE=zsh pd-log)' >> ~/.zshrc
//! echo 'COMPLETE=fish pd-log | source' >> ~/.config/fish/config.fish
//! ```

use std::fs::File;
use std::io::{BufReader, BufWriter, Write as _};
use std::path::{Path, PathBuf};

use anstream::{eprintln, println};
use anstyle::{AnsiColor, Style};
use anyhow::{Context, Result};
use clap::{CommandFactory, Parser, Subcommand};
use pd_log::{Decoder, Direction, Line, Outcome};

const VERSION: &str = concat!(
    env!("CARGO_PKG_VERSION"),
    " (",
    env!("GIT_SHA"),
    ", built ",
    env!("BUILD_TIME"),
    ")"
);

#[derive(Parser)]
#[command(name = "pd-log", version = VERSION, color = clap::ColorChoice::Auto)]
#[command(about = "USB PD message logs: print or merge pd_log JSON lines files")]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Decode and print one or more logs, each in its own order.
    Print {
        /// `pd_log` JSON lines files.
        #[arg(required = true)]
        files: Vec<PathBuf>,
    },
    /// Line two or more logs up by host time and print (or write) the merged result.
    Merge {
        /// `pd_log` JSON lines files, at least two.
        #[arg(required = true, num_args = 2..)]
        files: Vec<PathBuf>,
        /// Write the merged lines as JSON lines to this file instead of printing them.
        #[arg(long, value_name = "FILE")]
        out: Option<PathBuf>,
    },
}

fn main() {
    clap_complete::CompleteEnv::with_factory(<Cli as CommandFactory>::command).complete();
    let cli = Cli::parse();
    if let Err(e) = run(cli) {
        let bold_red = Style::new().fg_color(Some(AnsiColor::Red.into())).bold();
        eprintln!("{}error:{} {e:#}", bold_red.render(), bold_red.render_reset());
        std::process::exit(1);
    }
}

fn run(cli: Cli) -> Result<()> {
    let mut decoder = Decoder::new();
    match cli.cmd {
        Cmd::Print { files } => {
            for path in &files {
                for line in read_log(path)? {
                    print_line(&redecode(line, &mut decoder));
                }
            }
        }
        Cmd::Merge { files, out } => {
            let logs: Vec<Vec<Line>> = files.iter().map(|p| read_log(p)).collect::<Result<_>>()?;
            let merged: Vec<Line> = pd_log::merge_logs(logs)
                .into_iter()
                .map(|l| redecode(l, &mut decoder))
                .collect();
            match out {
                Some(path) => {
                    let mut writer =
                        BufWriter::new(File::create(&path).with_context(|| format!("creating {}", path.display()))?);
                    for line in &merged {
                        pd_log::write_line(&mut writer, line)?;
                    }
                    writer.flush()?;
                }
                None => {
                    for line in &merged {
                        print_line(line);
                    }
                }
            }
        }
    }
    Ok(())
}

fn read_log(path: &Path) -> Result<Vec<Line>> {
    let file = File::open(path).with_context(|| format!("opening {}", path.display()))?;
    pd_log::read_lines(BufReader::new(file))
        .collect::<Result<Vec<_>, _>>()
        .with_context(|| format!("reading {}", path.display()))
}

/// Re-decode from the raw bytes, so a log written by an older decoder (or with no decode at all) prints with
/// today's parser.
fn redecode(line: Line, decoder: &mut Decoder) -> Line {
    Line::decode(line.record, decoder)
}

fn print_line(line: &Line) {
    let r = &line.record;
    let dir_style = Style::new().fg_color(Some(match r.direction {
        Direction::Rx => AnsiColor::Cyan.into(),
        Direction::Tx => AnsiColor::Yellow.into(),
    }));
    let outcome_style = match r.outcome {
        Outcome::Ok => Style::new(),
        Outcome::RetryFail | Outcome::Discarded | Outcome::HardReset => {
            Style::new().fg_color(Some(AnsiColor::Red.into())).bold()
        }
    };
    let dir = match r.direction {
        Direction::Rx => "rx",
        Direction::Tx => "tx",
    };
    let what = match &line.message {
        Some(m) => format!("{:?}", m.header.message_type()),
        None => "undecoded".to_string(),
    };
    println!(
        "{} {:<10} {}{dir:<2}{} {}{:<10}{} {what}",
        format_time_us(r.host_time_us),
        r.source,
        dir_style.render(),
        dir_style.render_reset(),
        outcome_style.render(),
        format!("{:?}", r.outcome),
        outcome_style.render_reset(),
    );
}

/// "2026-11-02 19:30:00.123456 UTC", without a date crate (Howard Hinnant's civil-from-days algorithm).
fn format_time_us(us: u64) -> String {
    let secs = (us / 1_000_000) as i64;
    let micros = us % 1_000_000;
    let (days, rest) = (secs.div_euclid(86400), secs.rem_euclid(86400));
    let z = days + 719468;
    let era = z.div_euclid(146097);
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!(
        "{year:04}-{month:02}-{day:02} {:02}:{:02}:{:02}.{micros:06} UTC",
        rest / 3600,
        rest % 3600 / 60,
        rest % 60
    )
}
