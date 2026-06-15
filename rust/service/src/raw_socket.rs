use crate::dac_encoder::{DACControlFrame, DAC_FRAME_SIZE, DAC_ETHERTYPE, MacAddress};
use std::io;

pub const ETHERNET_HEADER_SIZE: usize = 14;
pub const ETHERNET_FRAME_SIZE: usize = ETHERNET_HEADER_SIZE + DAC_FRAME_SIZE;

pub struct EthernetFrame {
    pub bytes: [u8; ETHERNET_FRAME_SIZE],
}

impl EthernetFrame {
    pub fn new(
        dst_mac: &MacAddress,
        src_mac: &MacAddress,
        dac_frame: &DACControlFrame,
    ) -> Self {
        let mut bytes = [0u8; ETHERNET_FRAME_SIZE];
        bytes[0..6].copy_from_slice(dst_mac.as_bytes());
        bytes[6..12].copy_from_slice(src_mac.as_bytes());
        bytes[12] = (DAC_ETHERTYPE >> 8) as u8;
        bytes[13] = (DAC_ETHERTYPE & 0xFF) as u8;

        let dac_bytes = dac_frame.as_bytes();
        bytes[14..14 + DAC_FRAME_SIZE].copy_from_slice(&dac_bytes);

        Self { bytes }
    }

    pub fn as_bytes(&self) -> &[u8; ETHERNET_FRAME_SIZE] {
        &self.bytes
    }
}

#[cfg(target_os = "linux")]
pub struct RawSocket {
    fd: i32,
    if_index: i32,
    src_mac: MacAddress,
    dst_mac: MacAddress,
    frame_seq: u16,
}

#[cfg(target_os = "linux")]
impl RawSocket {
    pub fn open(interface_name: &str, dst_mac: MacAddress) -> io::Result<Self> {
        unsafe {
            let fd = libc::socket(
                libc::AF_PACKET,
                libc::SOCK_RAW | libc::SOCK_NONBLOCK,
                (DAC_ETHERTYPE as u16).to_be() as i32,
            );
            if fd < 0 {
                return Err(io::Error::last_os_error());
            }

            let if_index = Self::get_if_index(fd, interface_name)?;
            let src_mac = Self::get_if_mac(fd, interface_name)?;

            let mut sll: libc::sockaddr_ll = std::mem::zeroed();
            sll.sll_family = libc::AF_PACKET as u16;
            sll.sll_protocol = (DAC_ETHERTYPE as u16).to_be();
            sll.sll_ifindex = if_index;
            sll.sll_halen = 6;
            sll.sll_addr[0] = dst_mac.0[0];
            sll.sll_addr[1] = dst_mac.0[1];
            sll.sll_addr[2] = dst_mac.0[2];
            sll.sll_addr[3] = dst_mac.0[3];
            sll.sll_addr[4] = dst_mac.0[4];
            sll.sll_addr[5] = dst_mac.0[5];

            let rc = libc::bind(
                fd,
                &sll as *const _ as *const libc::sockaddr,
                std::mem::size_of::<libc::sockaddr_ll>() as u32,
            );
            if rc < 0 {
                libc::close(fd);
                return Err(io::Error::last_os_error());
            }

            let priority: i32 = 6;
            libc::setsockopt(
                fd,
                libc::SOL_SOCKET,
                libc::SO_PRIORITY,
                &priority as *const _ as *const libc::c_void,
                std::mem::size_of::<i32>() as u32,
            );

            Ok(Self {
                fd,
                if_index,
                src_mac,
                dst_mac,
                frame_seq: 0,
            })
        }
    }

    unsafe fn get_if_index(fd: i32, name: &str) -> io::Result<i32> {
        let mut ifr: libc::ifreq = std::mem::zeroed();
        let c_name = std::ffi::CString::new(name).map_err(|e| {
            io::Error::new(io::ErrorKind::InvalidInput, e.to_string())
        })?;
        let name_bytes = c_name.as_bytes();
        if name_bytes.len() >= libc::IFNAMSIZ {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "Interface name too long",
            ));
        }
        for (i, &b) in name_bytes.iter().enumerate() {
            ifr.ifr_name[i] = b as i8;
        }

        let rc = libc::ioctl(fd, libc::SIOCGIFINDEX, &mut ifr);
        if rc < 0 {
            return Err(io::Error::last_os_error());
        }

        Ok(ifr.ifr_ifru.ifru_ifindex)
    }

    unsafe fn get_if_mac(fd: i32, name: &str) -> io::Result<MacAddress> {
        let mut ifr: libc::ifreq = std::mem::zeroed();
        let c_name = std::ffi::CString::new(name).map_err(|e| {
            io::Error::new(io::ErrorKind::InvalidInput, e.to_string())
        })?;
        let name_bytes = c_name.as_bytes();
        if name_bytes.len() >= libc::IFNAMSIZ {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "Interface name too long",
            ));
        }
        for (i, &b) in name_bytes.iter().enumerate() {
            ifr.ifr_name[i] = b as i8;
        }

        let rc = libc::ioctl(fd, libc::SIOCGIFHWADDR, &mut ifr);
        if rc < 0 {
            return Err(io::Error::last_os_error());
        }

        let hwaddr = ifr.ifr_ifru.ifru_hwaddr.sa_data;
        Ok(MacAddress([
            hwaddr[0] as u8,
            hwaddr[1] as u8,
            hwaddr[2] as u8,
            hwaddr[3] as u8,
            hwaddr[4] as u8,
            hwaddr[5] as u8,
        ]))
    }

    pub fn send_frame(
        &mut self,
        dac_frame: &mut DACControlFrame,
        voltages: &[f64; 6],
        timestamp_ns: u64,
    ) -> io::Result<usize> {
        self.frame_seq = self.frame_seq.wrapping_add(1);
        dac_frame.encode(
            voltages,
            timestamp_ns,
            self.frame_seq,
            true,
        );

        let eth_frame = EthernetFrame::new(&self.dst_mac, &self.src_mac, dac_frame);

        unsafe {
            let mut sll: libc::sockaddr_ll = std::mem::zeroed();
            sll.sll_family = libc::AF_PACKET as u16;
            sll.sll_protocol = (DAC_ETHERTYPE as u16).to_be();
            sll.sll_ifindex = self.if_index;
            sll.sll_halen = 6;
            sll.sll_addr[0] = self.dst_mac.0[0];
            sll.sll_addr[1] = self.dst_mac.0[1];
            sll.sll_addr[2] = self.dst_mac.0[2];
            sll.sll_addr[3] = self.dst_mac.0[3];
            sll.sll_addr[4] = self.dst_mac.0[4];
            sll.sll_addr[5] = self.dst_mac.0[5];

            let n = libc::sendto(
                self.fd,
                eth_frame.as_bytes().as_ptr() as *const libc::c_void,
                ETHERNET_FRAME_SIZE,
                0,
                &sll as *const _ as *const libc::sockaddr,
                std::mem::size_of::<libc::sockaddr_ll>() as u32,
            );

            if n < 0 {
                Err(io::Error::last_os_error())
            } else {
                Ok(n as usize)
            }
        }
    }
}

#[cfg(target_os = "linux")]
impl Drop for RawSocket {
    fn drop(&mut self) {
        unsafe {
            libc::close(self.fd);
        }
    }
}

#[cfg(not(target_os = "linux"))]
pub struct RawSocket {
    dst_mac: MacAddress,
    frame_seq: u16,
    enabled: bool,
}

#[cfg(not(target_os = "linux"))]
impl RawSocket {
    pub fn open(interface_name: &str, dst_mac: MacAddress) -> io::Result<Self> {
        log::warn!(
            "Raw Socket DAC control not available on this platform (interface={}, mac={:?}). \
            Frame encoding will still be active for simulation/monitoring.",
            interface_name, dst_mac
        );
        Ok(Self {
            dst_mac,
            frame_seq: 0,
            enabled: false,
        })
    }

    pub fn send_frame(&mut self, dac_frame: &mut DACControlFrame, timestamp_ns: u64) -> io::Result<usize> {
        self.frame_seq = self.frame_seq.wrapping_add(1);
        dac_frame.encode(
            &[0.0; 6],
            timestamp_ns,
            self.frame_seq,
            self.enabled,
        );

        if self.enabled {
            log::debug!("DAC HEX: {}", dac_frame.to_hex_string());
        }

        Ok(ETHERNET_FRAME_SIZE)
    }
}
