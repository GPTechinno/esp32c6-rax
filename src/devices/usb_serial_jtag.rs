//! The USB Serial/JTAG controller (0x6000_F000), its CDC-ACM port as a host
//! on the other end of the cable would see it: the bytes the firmware writes
//! to EP1 go out at once ([`UsbSerialJtag::take_output`]), the bytes the
//! host sends ([`UsbSerialJtag::send`]) wait in EP1 to be read.
//!
//! The host is attached: SOF frames arrive every millisecond (INT_RAW's
//! SOF bit, FRAM_NUM), which is how a firmware tells the port is in use.

use std::collections::VecDeque;

use super::regfile::RegFile;

const EP1: u32 = 0x00;
const EP1_CONF: u32 = 0x04;
const INT_RAW: u32 = 0x08;
const INT_ST: u32 = 0x0C;
const INT_ENA: u32 = 0x10;
const INT_CLR: u32 = 0x14;
const FRAM_NUM: u32 = 0x24;
const DATE: u32 = 0x80;

/// INT_RAW bits.
const SOF: u32 = 1 << 1;
const SERIAL_OUT_RECV_PKT: u32 = 1 << 2;
const SERIAL_IN_EMPTY: u32 = 1 << 3;

/// EP1_CONF bits: the IN endpoint takes data, the OUT endpoint has some.
const IN_EP_DATA_FREE: u32 = 1 << 1;
const OUT_EP_DATA_AVAIL: u32 = 1 << 2;

const PS_PER_MS: u64 = 1_000_000_000;

pub struct UsbSerialJtag {
    output: Vec<u8>,
    input: VecDeque<u8>,
    int_raw: u32,
    int_ena: u32,
    regs: RegFile,
}

impl Default for UsbSerialJtag {
    fn default() -> Self {
        Self::new()
    }
}

impl UsbSerialJtag {
    pub fn new() -> Self {
        Self {
            output: Vec::new(),
            input: VecDeque::new(),
            int_raw: SOF | SERIAL_IN_EMPTY,
            int_ena: 0,
            regs: RegFile::default(),
        }
    }

    pub fn reset(&mut self) {
        self.input.clear();
        self.int_raw = SOF | SERIAL_IN_EMPTY;
        self.int_ena = 0;
        self.regs = RegFile::default();
    }

    /// What the firmware wrote since the last call.
    pub fn take_output(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.output)
    }

    /// Bytes from the host to the firmware.
    pub fn send(&mut self, bytes: &[u8]) {
        self.input.extend(bytes);
        if !self.input.is_empty() {
            self.int_raw |= SERIAL_OUT_RECV_PKT;
        }
    }

    pub fn irq(&self) -> bool {
        self.int_raw & self.int_ena != 0
    }

    pub fn read(&mut self, offset: u32, now: u64) -> u32 {
        match offset {
            EP1 => {
                let byte = self.input.pop_front().unwrap_or(0);
                u32::from(byte)
            }
            EP1_CONF => {
                IN_EP_DATA_FREE
                    | if self.input.is_empty() {
                        0
                    } else {
                        OUT_EP_DATA_AVAIL
                    }
            }
            INT_RAW => self.int_raw,
            INT_ST => self.int_raw & self.int_ena,
            INT_ENA => self.int_ena,
            FRAM_NUM => ((now / PS_PER_MS) & 0x7FF) as u32,
            DATE => 0x0220_0721,
            o => self.regs.get(o),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        match offset {
            EP1 => self.output.push(value as u8),
            // WR_DONE: what was written goes out (it already has)
            EP1_CONF => self.int_raw |= SERIAL_IN_EMPTY,
            INT_ENA => self.int_ena = value,
            INT_CLR => {
                // SOF keeps coming
                self.int_raw &= !(value & !SOF);
                if !self.input.is_empty() {
                    self.int_raw |= SERIAL_OUT_RECV_PKT;
                }
            }
            INT_RAW | INT_ST | FRAM_NUM | DATE => {}
            o => self.regs.set(o, value),
        }
    }
}

/// What a firmware printing defmt through esp-println sends: plain text,
/// and defmt frames, each after the marker 0xFF 0x00 (and a zero) and
/// ending with the zero of its rzCOBS encoding.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Chunk {
    Text(Vec<u8>),
    /// One rzCOBS-encoded frame, its terminating zero included.
    Defmt(Vec<u8>),
}

/// Splits a byte stream into [`Chunk`]s.
#[derive(Default)]
pub struct Frames {
    state: State,
    buf: Vec<u8>,
}

#[derive(Default, PartialEq, Eq)]
enum State {
    #[default]
    Text,
    /// A 0xFF seen, maybe a marker.
    Marker,
    Frame,
}

impl Frames {
    pub fn feed(&mut self, bytes: &[u8]) -> Vec<Chunk> {
        let mut out = Vec::new();
        let mut text = Vec::new();
        for &b in bytes {
            match self.state {
                State::Text if b == 0xFF => self.state = State::Marker,
                State::Text => text.push(b),
                State::Marker if b == 0x00 => {
                    if !text.is_empty() {
                        out.push(Chunk::Text(std::mem::take(&mut text)));
                    }
                    self.state = State::Frame;
                }
                State::Marker => {
                    text.push(0xFF);
                    if b == 0xFF {
                        continue;
                    }
                    text.push(b);
                    self.state = State::Text;
                }
                // a zero opening the frame (the encoder's sync) is no frame
                State::Frame if b == 0 && self.buf.is_empty() => {}
                State::Frame => {
                    self.buf.push(b);
                    if b == 0 {
                        out.push(Chunk::Defmt(std::mem::take(&mut self.buf)));
                        self.state = State::Text;
                    }
                }
            }
        }
        if !text.is_empty() {
            out.push(Chunk::Text(text));
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn text_and_frames_come_apart() {
        let mut f = Frames::default();
        let mut chunks = f.feed(b"boot\n\xFF\x00\x05\x01");
        chunks.extend(f.feed(&[0x02, 0x00, b'!']));
        assert_eq!(
            chunks,
            [
                Chunk::Text(b"boot\n".to_vec()),
                Chunk::Defmt(vec![0x05, 0x01, 0x02, 0x00]),
                Chunk::Text(b"!".to_vec()),
            ]
        );
    }
}
