//! The record of every vehicle's messages, and how their times are written.

use std::io::Write;
use std::sync::{Arc, Mutex, PoisonError};
use std::time::SystemTime;

use chrono::{DateTime, Utc};

/// Where every vehicle's messages are recorded, if anywhere.
pub type FlightLog = Arc<Mutex<dyn Write + Send>>;

/// A line for a window's log, with the time of day in UTC: the date is in the flight log.
pub(crate) fn stamped(time: SystemTime, line: &str) -> String {
    let time = DateTime::<Utc>::from(time).format("%T");
    format!("{time}Z {line}")
}

/// Adds a line to the flight log, with the date and time in UTC and the vehicle it is about.
pub(crate) fn write_record(
    log: &FlightLog,
    time: SystemTime,
    name: &str,
    line: &str,
) -> std::io::Result<()> {
    let time = DateTime::<Utc>::from(time).format("%F %T");
    let mut log = log.lock().unwrap_or_else(PoisonError::into_inner);
    writeln!(log, "{time}Z {name}: {line}")?;
    log.flush()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, UNIX_EPOCH};

    /// A writer whose contents can be read back.
    #[derive(Default)]
    struct Written(Vec<u8>, Arc<Mutex<Vec<u8>>>);

    impl Write for Written {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            self.0.write(bytes)
        }

        fn flush(&mut self) -> std::io::Result<()> {
            self.1.lock().expect("not poisoned").append(&mut self.0);
            Ok(())
        }
    }

    fn at(seconds: u64) -> SystemTime {
        UNIX_EPOCH + Duration::from_secs(seconds)
    }

    #[test]
    fn a_window_line_has_the_time_of_day() {
        assert_eq!(stamped(at(3_661), "LINK OK"), "01:01:01Z LINK OK");
    }

    #[test]
    fn a_record_has_the_date_and_the_vehicle_and_is_flushed() {
        let written = Written::default();
        let flushed = Arc::clone(&written.1);
        let log: FlightLog = Arc::new(Mutex::new(written));

        write_record(&log, at(951_827_696), "alpha", "LINK OK").expect("written");

        let flushed = flushed.lock().expect("not poisoned");
        assert_eq!(flushed.as_slice(), b"2000-02-29 12:34:56Z alpha: LINK OK\n");
    }
}
