use core::fmt;

pub const DAC_FRAME_SIZE: usize = 23;
pub const DAC_FRAME_HEADER: u16 = 0x55AA;
pub const DAC_FRAME_TRAILER: u16 = 0xAA55;
pub const DAC_ETHERTYPE: u16 = 0x88B5;

pub const DAC_CONTROL_OUTPUT_ENABLE: u16 = 0x0001;
pub const DAC_CONTROL_COMPENSATION_ENABLE: u16 = 0x0002;

pub const DAC_VOLTAGE_MIN: f64 = -10.0;
pub const DAC_VOLTAGE_MAX: f64 = 10.0;

#[inline]
pub fn crc8_maxim(data: &[u8]) -> u8 {
    let mut crc: u8 = 0x00;
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            if crc & 0x01 != 0 {
                crc = (crc >> 1) ^ 0x8C;
            } else {
                crc >>= 1;
            }
        }
    }
    crc
}

#[inline]
fn voltage_to_duty(voltage: f64) -> u16 {
    let v = voltage.clamp(DAC_VOLTAGE_MIN, DAC_VOLTAGE_MAX);
    let norm = (v - DAC_VOLTAGE_MIN) / (DAC_VOLTAGE_MAX - DAC_VOLTAGE_MIN);
    (norm * 65535.0) as u16
}

#[repr(C, packed(1))]
#[derive(Clone, Copy)]
pub struct DACControlFrame {
    pub header: u16,
    pub frame_seq: u16,
    pub timestamp_low: u16,
    pub duty_cycles: [u16; 6],
    pub control_word: u16,
    pub crc8: u8,
    pub trailer: u16,
}

impl Default for DACControlFrame {
    fn default() -> Self {
        Self::new()
    }
}

impl DACControlFrame {
    pub fn new() -> Self {
        Self {
            header: DAC_FRAME_HEADER,
            frame_seq: 0,
            timestamp_low: 0,
            duty_cycles: [0; 6],
            control_word: 0,
            crc8: 0,
            trailer: DAC_FRAME_TRAILER,
        }
    }

    pub fn encode(
        &mut self,
        voltages: &[f64; 6],
        timestamp_ns: u64,
        frame_seq: u16,
        enable: bool,
    ) -> [u8; DAC_FRAME_SIZE] {
        self.header = DAC_FRAME_HEADER;
        self.trailer = DAC_FRAME_TRAILER;
        self.frame_seq = frame_seq;
        self.timestamp_low = (timestamp_ns & 0xFFFF) as u16;

        for i in 0..6 {
            self.duty_cycles[i] = voltage_to_duty(voltages[i]);
        }

        self.control_word = if enable {
            DAC_CONTROL_OUTPUT_ENABLE | DAC_CONTROL_COMPENSATION_ENABLE
        } else {
            0
        };

        self.crc8 = 0;

        let bytes = self.as_bytes();
        let crc = crc8_maxim(&bytes[..DAC_FRAME_SIZE - 3]);
        self.crc8 = crc;

        self.as_bytes()
    }

    pub fn as_bytes(&self) -> [u8; DAC_FRAME_SIZE] {
        let mut out = [0u8; DAC_FRAME_SIZE];
        let src = self as *const _ as *const u8;
        unsafe {
            core::ptr::copy_nonoverlapping(src, out.as_mut_ptr(), DAC_FRAME_SIZE);
        }
        out
    }

    pub fn to_hex_string(&self) -> String {
        let bytes = self.as_bytes();
        let mut s = String::with_capacity(DAC_FRAME_SIZE * 2);
        for b in bytes {
            s.push_str(&format!("{:02X}", b));
        }
        s
    }
}

impl fmt::Debug for DACControlFrame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let bytes = self.as_bytes();
        write!(f, "DACFrame(")?;
        for (i, b) in bytes.iter().enumerate() {
            if i > 0 {
                write!(f, " ")?;
            }
            write!(f, "{:02X}", b)?;
        }
        write!(f, ")")
    }
}

#[derive(Clone, Copy, Debug)]
pub struct MacAddress(pub [u8; 6]);

impl MacAddress {
    pub const BROADCAST: Self = Self([0xFF; 6]);

    pub fn from_str(s: &str) -> Option<Self> {
        let parts: Vec<&str> = s.split(':').collect();
        if parts.len() != 6 {
            return None;
        }
        let mut addr = [0u8; 6];
        for i in 0..6 {
            addr[i] = u8::from_str_radix(parts[i], 16).ok()?;
        }
        Some(Self(addr))
    }

    pub fn as_bytes(&self) -> &[u8; 6] {
        &self.0
    }
}

impl Default for MacAddress {
    fn default() -> Self {
        Self::BROADCAST
    }
}
