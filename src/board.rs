//! The NeuroPawn Knight and Knight IMU drivers.
//!
//! Both stream over USB serial at 115 200 baud in fixed-length frames that
//! start with `0xA0` and end with `0xC0`:
//!
//! | Knight (21 bytes) | Knight IMU (57 bytes) |
//! |---|---|
//! | `A0`, counter | `A0`, counter |
//! | 8 × EXG, 16-bit big-endian | 8 × EXG, 16-bit big-endian |
//! | LOFF STATP, LOFF STATN | LOFF STATP, LOFF STATN |
//! | `C0` | 9 × IMU `f32` little-endian (accel, gyro, mag), `C0` |
//!
//! (The Knight IMU firmware comment calls the EXG samples little-endian;
//! they are decoded big-endian, which is what the device sends.)

use std::io::{Read, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

use crate::core::{cast_16bit_to_int32, timestamp, Board, Buffers, Error, InputParams, Result};
use crate::descr::{self, BoardDescr, Preset};

/// Start byte of a frame.
pub const START_BYTE: u8 = 0xA0;
/// End byte of a frame.
pub const END_BYTE: u8 = 0xC0;
/// The serial speed the boards stream at.
pub const BAUD_RATE: u32 = 115_200;
/// `4 Vref / (2^15 - 1) / gain / 79.57 * 1e6` → µV, gain fixed at 12.
pub const EEG_SCALE: f64 = 4.0 / (32768.0 - 1.0) / 12.0 / 79.57 * 1_000_000.0;

const EXG_CHANNELS: usize = 8;
const IMU_CHANNELS: usize = 9;

/// Which Knight.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KnightBoard {
    /// Knight: 8 EXG channels at 125 Hz.
    Knight,
    /// Knight IMU: the Knight plus a 9-axis IMU.
    KnightImu,
}

impl KnightBoard {
    pub fn board_id(self) -> i32 {
        match self {
            Self::Knight => descr::KNIGHT_ID,
            Self::KnightImu => descr::KNIGHTIMU_ID,
        }
    }

    pub fn presets(self) -> &'static [(Preset, BoardDescr)] {
        match self {
            Self::Knight => descr::KNIGHT,
            Self::KnightImu => descr::KNIGHTIMU,
        }
    }

    /// Bytes after the start byte, end byte included.
    pub fn payload_size(self) -> usize {
        match self {
            // Counter, EXG, two LOFF bytes, end: 20 bytes.
            Self::Knight => 1 + EXG_CHANNELS * 2 + 2 + 1,
            Self::KnightImu => 1 + EXG_CHANNELS * 2 + 2 + IMU_CHANNELS * 4 + 1,
        }
    }
}

/// One default-preset row from a frame's payload (the bytes after `0xA0`),
/// or `None` when its last byte is not the end byte. Timestamp left at 0.
pub fn decode_frame(board: KnightBoard, b: &[u8], d: &BoardDescr) -> Option<Vec<f64>> {
    if b.len() != board.payload_size() || b[b.len() - 1] != END_BYTE {
        return None;
    }
    let mut row = vec![0.0; d.num_rows];
    if let Some(pn) = d.package_num_channel {
        row[pn] = f64::from(b[0]);
    }
    for (i, &ch) in d.eeg_channels.iter().enumerate().take(EXG_CHANNELS) {
        row[ch] = EEG_SCALE * f64::from(cast_16bit_to_int32(&b[1 + 2 * i..]));
    }
    match board {
        KnightBoard::Knight => {
            // The LOFF bytes are at 17 and 18 here.
            row[d.other_channels[0]] = f64::from(b[17]);
            row[d.other_channels[1]] = f64::from(b[18]);
        }
        KnightBoard::KnightImu => {
            let loff = 1 + EXG_CHANNELS * 2;
            row[d.other_channels[0]] = f64::from(b[loff]);
            row[d.other_channels[1]] = f64::from(b[loff + 1]);
            let imu = loff + 2;
            for i in 0..IMU_CHANNELS {
                if 2 + i >= d.other_channels.len() {
                    break;
                }
                let o = imu + 4 * i;
                let f = f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
                row[d.other_channels[2 + i]] = f64::from(f);
            }
        }
    }
    Some(row)
}

type Port = Box<dyn serialport::SerialPort>;

/// A Knight on a serial port (`params.serial_port`).
pub struct Knight {
    board: KnightBoard,
    params: InputParams,
    buffers: Buffers,
    port: Option<Arc<Mutex<Port>>>,
    keep_alive: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Knight {
    pub fn new(board: KnightBoard, params: InputParams) -> Self {
        Self {
            board,
            params,
            buffers: Buffers::new(board.presets()),
            port: None,
            keep_alive: Arc::new(AtomicBool::new(false)),
            thread: None,
        }
    }

    pub fn board(&self) -> KnightBoard {
        self.board
    }

    fn port(&self) -> Result<&Arc<Mutex<Port>>> {
        self.port
            .as_ref()
            .ok_or(Error::BoardNotReady("session is not prepared".into()))
    }

    fn send(&self, msg: &str) -> Result<()> {
        log::debug!("sending {msg} to the board");
        let mut port = self.port()?.lock().expect("port lock");
        port.write_all(msg.as_bytes())
            .map_err(|e| Error::BoardWrite(e.to_string()))
    }

    /// Everything the board sends until a read times out (at most 4095 bytes).
    fn read_response(&self) -> Result<String> {
        let mut port = self.port()?.lock().expect("port lock");
        let mut out = Vec::new();
        let mut byte = [0u8; 1];
        while let Ok(1) = port.read(&mut byte) {
            if out.len() < 4095 {
                out.push(byte[0]);
            } else {
                let _ = port.clear(serialport::ClearBuffer::Input);
                break;
            }
        }
        Ok(String::from_utf8_lossy(&out).into_owned())
    }
}

impl Board for Knight {
    fn board_id(&self) -> i32 {
        self.board.board_id()
    }

    fn buffers(&self) -> &Buffers {
        &self.buffers
    }

    fn is_prepared(&self) -> bool {
        self.port.is_some()
    }

    fn prepare_session(&mut self) -> Result<()> {
        if self.is_prepared() {
            log::info!("Session already prepared");
            return Ok(());
        }
        if self.params.serial_port.is_empty() {
            return Err(Error::InvalidArguments("serial port is empty".into()));
        }
        log::info!("openning port {}", self.params.serial_port);
        let port = serialport::new(&self.params.serial_port, BAUD_RATE)
            .timeout(Duration::from_millis(1000))
            .open()
            .map_err(|e| Error::UnableToOpenPort(format!("{}: {e}", self.params.serial_port)))?;
        self.port = Some(Arc::new(Mutex::new(port)));
        Ok(())
    }

    fn start_stream(&mut self, buffer_size: usize, streamer_params: &str) -> Result<()> {
        if self.thread.is_some() {
            return Err(Error::StreamAlreadyRunning);
        }
        let port = Arc::clone(self.port()?);
        self.buffers.prepare(buffer_size, streamer_params)?;
        let _ = port
            .lock()
            .expect("port lock")
            .clear(serialport::ClearBuffer::Input);

        self.keep_alive.store(true, Ordering::SeqCst);
        let keep_alive = Arc::clone(&self.keep_alive);
        let buffers = self.buffers.clone();
        let board = self.board;
        let d = self.buffers.descr(Preset::Default).expect("default preset");
        self.thread = Some(std::thread::spawn(move || {
            let mut b = vec![0u8; board.payload_size()];
            while keep_alive.load(Ordering::SeqCst) {
                // Held per frame, so `config_board` can write between frames.
                let mut port = port.lock().expect("port lock");
                let mut start = [0u8; 1];
                match port.read(&mut start) {
                    Ok(1) if start[0] == START_BYTE => {}
                    Ok(_) => continue,
                    Err(e) => {
                        log::debug!("unable to read 1 byte, {e}");
                        continue;
                    }
                }
                let mut pos = 0;
                while pos < b.len() && keep_alive.load(Ordering::SeqCst) {
                    if let Ok(n) = port.read(&mut b[pos..]) {
                        pos += n;
                    }
                }
                drop(port);
                if pos < b.len() {
                    break;
                }
                match decode_frame(board, &b, d) {
                    Some(mut row) => {
                        row[d.timestamp_channel] = timestamp();
                        buffers.push_package(&mut row, Preset::Default);
                    }
                    None => log::warn!("Wrong end byte {}", b[b.len() - 1]),
                }
            }
        }));
        Ok(())
    }

    fn stop_stream(&mut self) -> Result<()> {
        let thread = self.thread.take().ok_or(Error::StreamThreadNotRunning)?;
        self.keep_alive.store(false, Ordering::SeqCst);
        let _ = thread.join();
        Ok(())
    }

    fn release_session(&mut self) -> Result<()> {
        if self.thread.is_some() {
            let _ = self.stop_stream();
        }
        self.buffers.free();
        self.port = None;
        Ok(())
    }

    /// Writes `config` as is. While streaming the answer is not read (it would
    /// be mixed with data), so the result is empty.
    fn config_board(&mut self, config: &str) -> Result<String> {
        if !self.is_prepared() {
            return Err(Error::BoardNotReady("session is not prepared".into()));
        }
        if self.thread.is_some() {
            log::warn!(
                "You are changing board params during streaming, it may lead to sync mismatch \
                 between data acquisition thread and device"
            );
            self.send(config)?;
            Ok(String::new())
        } else {
            self.send(config)?;
            self.read_response()
        }
    }
}

impl Drop for Knight {
    fn drop(&mut self) {
        let _ = self.release_session();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scale() {
        assert_eq!(EEG_SCALE, 4.0 / 32767.0 / 12.0 / 79.57 * 1e6);
    }

    #[test]
    fn knight_frame() {
        let d = &descr::KNIGHT[0].1;
        let mut b = vec![0u8; KnightBoard::Knight.payload_size()];
        assert_eq!(b.len(), 20);
        b[0] = 9;
        b[1] = 0x00;
        b[2] = 0x01; // channel 1 = 1
        b[15] = 0xFF;
        b[16] = 0xFF; // channel 8 = -1
        b[17] = 0x0F;
        b[18] = 0xF0;
        b[19] = END_BYTE;
        let row = decode_frame(KnightBoard::Knight, &b, d).unwrap();
        assert_eq!(row[0], 9.0);
        assert_eq!(row[1], EEG_SCALE);
        assert_eq!(row[8], -EEG_SCALE);
        assert_eq!((row[9], row[10]), (15.0, 240.0));
    }

    #[test]
    fn knight_imu_frame() {
        let d = &descr::KNIGHTIMU[0].1;
        let mut b = vec![0u8; KnightBoard::KnightImu.payload_size()];
        assert_eq!(b.len(), 56);
        b[0] = 1;
        b[17] = 3;
        b[18] = 4;
        for i in 0..IMU_CHANNELS {
            b[19 + 4 * i..23 + 4 * i].copy_from_slice(&(i as f32 + 0.5).to_le_bytes());
        }
        b[55] = END_BYTE;
        let row = decode_frame(KnightBoard::KnightImu, &b, d).unwrap();
        assert_eq!((row[9], row[10]), (3.0, 4.0));
        assert_eq!(row[11], 0.5);
        assert_eq!(row[19], 8.5);
    }

    #[test]
    fn wrong_end_byte_is_dropped() {
        let d = &descr::KNIGHT[0].1;
        assert!(decode_frame(KnightBoard::Knight, &[0u8; 20], d).is_none());
    }
}
