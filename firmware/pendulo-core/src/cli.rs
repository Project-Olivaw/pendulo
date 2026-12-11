//! The serial console: one word per line.

use crate::{ControllerKind, EstimatorKind};

/// The text `help` prints.
pub const HELP: &str =
    "commands: arm | stop | pid | lqr | comp | kalman | ekf | status | log on | log off | help";

/// What a line asks for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    /// Arm.
    Arm,
    /// Stop.
    Stop,
    /// Choose the controller.
    Controller(ControllerKind),
    /// Choose the filter.
    Estimator(EstimatorKind),
    /// Print one status line.
    Status,
    /// Start or stop the 50 Hz log of the three filters.
    Log(bool),
    /// Print the command list.
    Help,
}

/// Parse one line. `None` for an empty line or anything unknown. Any line that starts with `s`
/// and is not `status` is a stop: a mistyped stop must still stop.
#[must_use]
pub fn parse(line: &str) -> Option<Command> {
    let mut words = line.split_ascii_whitespace();
    let first = words.next()?;
    let cmd = match first {
        "arm" => Command::Arm,
        "status" => Command::Status,
        "pid" => Command::Controller(ControllerKind::Pid),
        "lqr" => Command::Controller(ControllerKind::Lqr),
        "comp" => Command::Estimator(EstimatorKind::Complementary),
        "kalman" => Command::Estimator(EstimatorKind::Kalman),
        "ekf" => Command::Estimator(EstimatorKind::Ekf),
        "log" => Command::Log(words.next()? == "on"),
        "help" | "?" => Command::Help,
        w if w.starts_with(['s', 'S']) => Command::Stop,
        _ => return None,
    };
    Some(cmd)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_the_commands() {
        assert_eq!(parse("arm\r"), Some(Command::Arm));
        assert_eq!(parse("  lqr "), Some(Command::Controller(ControllerKind::Lqr)));
        assert_eq!(parse("log on"), Some(Command::Log(true)));
        assert_eq!(parse("log off"), Some(Command::Log(false)));
        assert_eq!(parse("status"), Some(Command::Status));
        assert_eq!(parse(""), None);
        assert_eq!(parse("fly"), None);
    }

    #[test]
    fn anything_like_stop_stops() {
        for line in ["stop", "s", "STOP", "sotp", "stpo!!"] {
            assert_eq!(parse(line), Some(Command::Stop), "{line}");
        }
    }
}
