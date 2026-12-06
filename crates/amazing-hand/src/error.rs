use thiserror::Error;

/// Errors from the driver.
#[derive(Debug, Error)]
pub enum Error {
    /// The serial port could not be opened or used.
    #[error("serial port: {0}")]
    Serial(#[from] serialport::Error),
    /// Reading or writing failed.
    #[error("I/O: {0}")]
    Io(#[from] std::io::Error),
    /// A servo did not answer in time.
    #[error("no reply from servo {id} (check power, wiring, ID and baud rate)")]
    Timeout {
        /// ID of the servo that was addressed.
        id: u8,
    },
    /// The reply could not be decoded.
    #[error("bad reply from servo {id}: {source}")]
    Protocol {
        /// ID of the servo that was addressed.
        id: u8,
        /// What was wrong with the reply.
        source: feetech::Error,
    },
    /// The servo reported a fault in its status byte.
    #[error("servo {id} reports error flags 0x{flags:02X}")]
    ServoFault {
        /// ID of the servo.
        id: u8,
        /// Raw status byte.
        flags: u8,
    },
    /// The nRF54L15 firmware rejected a command.
    #[error("firmware: {0}")]
    Firmware(String),
    /// A configuration or gesture file is invalid.
    #[error("config: {0}")]
    Config(String),
    /// A request was not valid (bad ID, unknown gesture, ...).
    #[error("{0}")]
    Invalid(String),
}

impl From<toml::de::Error> for Error {
    fn from(e: toml::de::Error) -> Self {
        Error::Config(e.to_string())
    }
}
