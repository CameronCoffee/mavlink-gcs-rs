//! MAVLink framing over any byte stream. The `mavlink` crate does the parsing and CRC checks.

use std::io::{self, Read, Write};

use mavlink::dialects::ardupilotmega::MavMessage;
use mavlink::error::{MessageReadError, MessageWriteError};
use mavlink::{MavHeader, MavlinkReader};

/// The ids a ground station conventionally uses.
const SYSTEM_ID: u32 = 255;
const COMPONENT_ID: u8 = 190;

struct LinkImpl<S> {
    reader: MavlinkReader<S>,
    sequence: u8,
}

/// MAVLink messages to and from the vehicle.
pub trait Link {
    /// The next message, or `None` if none is complete before the stream's read timeout.
    /// A part-received message is kept for the next call. An error means the connection is gone.
    fn receive(&mut self) -> io::Result<Option<(MavHeader, MavMessage)>>;

    fn send(&mut self, message: &MavMessage) -> io::Result<()>;
}

pub fn make_link<'a>(stream: impl Read + Write + 'a) -> Box<dyn Link + 'a> {
    Box::new(LinkImpl::new(stream))
}

impl<S: Read + Write> LinkImpl<S> {
    fn new(stream: S) -> Self {
        Self {
            reader: MavlinkReader::new(stream),
            sequence: 0,
        }
    }
}

impl<S: Read + Write> Link for LinkImpl<S> {
    /// The next message, or `None` if none is complete before the stream's read timeout.
    /// A part-received message is kept for the next call. An error means the connection is gone.
    fn receive(&mut self) -> io::Result<Option<(MavHeader, MavMessage)>> {
        match self.reader.read_any_message::<MavMessage>() {
            Ok(received) => Ok(Some(received)),
            Err(MessageReadError::Io(error)) => match error.kind() {
                io::ErrorKind::WouldBlock
                | io::ErrorKind::TimedOut
                | io::ErrorKind::Interrupted => Ok(None),
                _ => Err(error),
            },
            // A well-framed message we can't decode (e.g. an unknown enum value): skip it.
            Err(MessageReadError::Parse(_)) => Ok(None),
        }
    }

    fn send(&mut self, message: &MavMessage) -> io::Result<()> {
        let header = MavHeader {
            system_id: SYSTEM_ID,
            component_id: COMPONENT_ID,
            sequence: self.sequence,
        };
        self.sequence = self.sequence.wrapping_add(1);
        match mavlink::write_v2_msg(self.reader.get_mut(), header, message) {
            Ok(_) => Ok(()),
            Err(MessageWriteError::Io(error)) => Err(error),
            Err(other) => Err(io::Error::other(format!("{other:?}"))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::HEARTBEAT_DATA;
    use std::collections::VecDeque;

    /// Reads hand out the scripted chunks, with a timeout between them. Writes are captured.
    #[derive(Default)]
    struct FakeStream {
        chunks: VecDeque<Option<Vec<u8>>>,
        written: Vec<u8>,
    }

    impl Read for FakeStream {
        fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            match self.chunks.pop_front() {
                Some(Some(chunk)) => {
                    buffer[..chunk.len()].copy_from_slice(&chunk);
                    Ok(chunk.len())
                }
                Some(None) => Err(io::ErrorKind::WouldBlock.into()),
                None => Ok(0), // end of stream
            }
        }
    }

    impl Write for FakeStream {
        fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
            self.written.extend_from_slice(bytes);
            Ok(bytes.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    fn encoded_heartbeat() -> Vec<u8> {
        let mut link = LinkImpl::new(FakeStream::default());
        link.send(&MavMessage::HEARTBEAT(HEARTBEAT_DATA::default()))
            .expect("write to memory");
        link.reader.get_ref().written.clone()
    }

    #[test]
    fn a_message_split_by_a_timeout_arrives_once() {
        let bytes = encoded_heartbeat();
        let (first, rest) = bytes.split_at(5);
        let mut link = LinkImpl::new(FakeStream {
            chunks: [Some(first.to_vec()), None, Some(rest.to_vec()), None].into(),
            ..Default::default()
        });

        assert!(link.receive().expect("timeout").is_none());
        let (header, message) = link.receive().expect("read").expect("message");
        assert_eq!(header.system_id, SYSTEM_ID);
        assert!(matches!(message, MavMessage::HEARTBEAT(_)));
        assert!(link.receive().expect("timeout").is_none());
    }

    #[test]
    fn a_closed_stream_is_an_error() {
        let mut link = LinkImpl::new(FakeStream::default());
        assert!(link.receive().is_err());
    }

    /// The MAVLink checksum (CRC-16/MCRF4XX).
    fn checksum(bytes: &[u8]) -> u16 {
        bytes.iter().fold(0xFFFF, |crc, &byte| {
            let mut mixed = byte ^ (crc & 0xFF) as u8;
            mixed ^= mixed << 4;
            let mixed = u16::from(mixed);
            (crc >> 8) ^ (mixed << 8) ^ (mixed << 3) ^ (mixed >> 4)
        })
    }

    #[test]
    fn a_well_framed_message_that_cannot_be_decoded_is_skipped() {
        const HEARTBEAT_CRC_EXTRA: u8 = 50;
        // A heartbeat whose autopilot value (200) does not exist.
        let mut frame = vec![0xFD, 9, 0, 0, 0, 1, 1, 0, 0, 0];
        frame.extend([0, 0, 0, 0, 2, 200, 0, 0, 3]);
        let mut checked = frame[1..].to_vec();
        checked.push(HEARTBEAT_CRC_EXTRA);
        frame.extend(checksum(&checked).to_le_bytes());
        let mut link = LinkImpl::new(FakeStream {
            chunks: [Some(frame), Some(encoded_heartbeat())].into(),
            ..Default::default()
        });

        assert!(link.receive().expect("skipped").is_none());
        assert!(link.receive().expect("read").is_some());
    }
}
