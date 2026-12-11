//! Drive frames: `"<left>,<right>"` in per-mille, as text.

/// Full stick.
pub const STICK_MAX: i16 = 1000;

/// What the app's two virtual tracks ask for, per-mille.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Stick {
    /// Left side, `-1000 ..= 1000`.
    pub left: i16,
    /// Right side.
    pub right: i16,
}

impl Stick {
    /// Forward part, `-1.0 ..= 1.0`.
    #[must_use]
    pub fn forward(self) -> f32 {
        f32::from(self.left + self.right) / (2.0 * f32::from(STICK_MAX))
    }

    /// Turning part, `-1.0 ..= 1.0`, positive to the left (the right side runs faster).
    #[must_use]
    pub fn turn(self) -> f32 {
        f32::from(self.right - self.left) / (2.0 * f32::from(STICK_MAX))
    }
}

/// Why a drive frame was rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriveError {
    /// Not UTF-8 text.
    NotUtf8,
    /// Not `<left>,<right>`.
    Malformed,
    /// A value outside `-1000 ..= 1000`.
    OutOfRange,
}

/// Parse one frame. A trailing `\n` or `\r\n` is allowed.
///
/// # Errors
///
/// [`DriveError`]. A rejected frame changes nothing: it does not feed the command watchdog.
pub fn parse_drive(frame: &[u8]) -> Result<Stick, DriveError> {
    let text = core::str::from_utf8(frame).map_err(|_| DriveError::NotUtf8)?;
    let text = text.trim_end_matches(['\r', '\n', '\0']).trim();
    let (left, right) = text.split_once(',').ok_or(DriveError::Malformed)?;
    let left: i16 = left.trim().parse().map_err(|_| DriveError::Malformed)?;
    let right: i16 = right.trim().parse().map_err(|_| DriveError::Malformed)?;
    if left.abs() > STICK_MAX || right.abs() > STICK_MAX {
        return Err(DriveError::OutOfRange);
    }
    Ok(Stick { left, right })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_what_the_app_sends() {
        assert_eq!(
            parse_drive(b"250,-250"),
            Ok(Stick {
                left: 250,
                right: -250
            })
        );
        assert_eq!(
            parse_drive(b"-1000,1000\r\n"),
            Ok(Stick {
                left: -1000,
                right: 1000
            })
        );
        assert_eq!(parse_drive(b" 0 , 0 \n"), Ok(Stick::default()));
    }

    #[test]
    fn rejects_everything_else() {
        assert_eq!(parse_drive(b"1001,0"), Err(DriveError::OutOfRange));
        assert_eq!(parse_drive(b"0,-1001"), Err(DriveError::OutOfRange));
        for bad in [
            &b""[..],
            b"12",
            b"a,b",
            b"1,2,3",
            b"1;2",
            b"1.5,2",
            b"99999999,1",
            b",",
        ] {
            assert_eq!(parse_drive(bad), Err(DriveError::Malformed), "{bad:?}");
        }
        assert_eq!(parse_drive(&[0xFF, 0xFE, b','][..]), Err(DriveError::NotUtf8));
    }

    #[test]
    fn stick_mixing() {
        let s = Stick {
            left: 1000,
            right: 1000,
        };
        assert_eq!((s.forward(), s.turn()), (1.0, 0.0));
        let s = Stick {
            left: -1000,
            right: 1000,
        };
        assert_eq!((s.forward(), s.turn()), (0.0, 1.0));
    }
}
