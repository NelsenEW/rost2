//! `ros2 multicast send|receive` (ros2multicast): one UDP multicast datagram,
//! default group 225.0.0.1, port 49150.

use crate::ctx::{Ctx, println};
use anyhow::{Result, anyhow};
use clap::{Args, Subcommand};
use std::net::{Ipv4Addr, SocketAddr, ToSocketAddrs, UdpSocket};
use std::time::Duration;

pub const DEFAULT_GROUP: &str = "225.0.0.1";
pub const DEFAULT_PORT: u16 = 49150;

#[derive(Subcommand, Debug)]
pub enum MulticastCmd {
    /// Receive a single UDP multicast packet
    Receive(ReceiveArgs),
    /// Send a single UDP multicast packet
    Send(SendArgs),
}

#[derive(Args, Debug)]
pub struct ReceiveArgs {
    /// The multicast group address
    #[arg(long, default_value = DEFAULT_GROUP)]
    pub group: String,
    /// The multicast port
    #[arg(long, default_value_t = DEFAULT_PORT)]
    pub port: u16,
}

#[derive(Args, Debug)]
pub struct SendArgs {
    /// The multicast group address
    #[arg(long, default_value = DEFAULT_GROUP)]
    pub group: String,
    /// The multicast port
    #[arg(long, default_value_t = DEFAULT_PORT)]
    pub port: u16,
    /// The multicast TTL
    #[arg(long)]
    pub ttl: Option<i64>,
}

pub fn run(_ctx: &Ctx, c: MulticastCmd) -> Result<i32> {
    match c {
        MulticastCmd::Send(a) => {
            println("Sending one UDP multicast datagram...");
            let s = sender(a.ttl)?;
            send_to(&s, b"Hello World!", &a.group, a.port)?;
            Ok(0)
        }
        MulticastCmd::Receive(a) => {
            println("Waiting for UDP multicast datagram...");
            // KeyboardInterrupt: Python prints nothing more and exits 0.
            let _ = ctrlc::set_handler(|| std::process::exit(0));
            let s = receiver(&a.group, a.port, None)?;
            let mut buf = [0u8; 4096];
            let (n, from) = s.recv_from(&mut buf)?;
            leave(&s, &a.group);
            println(&format!("Received from {}:{}: '{}'", from.ip(), from.port(), String::from_utf8_lossy(&buf[..n])));
            Ok(0)
        }
    }
}

/// UDP socket for sending, with `IP_MULTICAST_TTL` if given
/// (Python packs the TTL with `struct.pack('b', ttl)`).
pub fn sender(ttl: Option<i64>) -> Result<UdpSocket> {
    let s = UdpSocket::bind("0.0.0.0:0")?;
    if let Some(t) = ttl {
        if !(-128..=127).contains(&t) {
            return Err(anyhow!("byte format requires -128 <= number <= 127"));
        }
        s.set_multicast_ttl_v4(t as u8 as u32)?;
    }
    Ok(s)
}

pub fn send_to(s: &UdpSocket, data: &[u8], group: &str, port: u16) -> Result<()> {
    let addr: SocketAddr = (group, port).to_socket_addrs()?.find(|a| a.is_ipv4()).ok_or_else(|| anyhow!("[Errno -2] Name or service not known"))?;
    s.send_to(data, addr)?;
    Ok(())
}

/// Socket bound to `('', port)` with SO_REUSEADDR/SO_REUSEPORT, joined to
/// `group` on INADDR_ANY.
pub fn receiver(group: &str, port: u16, timeout: Option<Duration>) -> Result<UdpSocket> {
    let grp: Ipv4Addr = group.parse().map_err(|_| anyhow!("illegal IP address string passed to inet_aton"))?;
    unsafe {
        let fd = libc::socket(libc::AF_INET, libc::SOCK_DGRAM, libc::IPPROTO_UDP);
        if fd < 0 {
            return Err(std::io::Error::last_os_error().into());
        }
        let one: libc::c_int = 1;
        let sz = std::mem::size_of::<libc::c_int>() as libc::socklen_t;
        libc::setsockopt(fd, libc::SOL_SOCKET, libc::SO_REUSEADDR, &one as *const _ as *const libc::c_void, sz);
        libc::setsockopt(fd, libc::SOL_SOCKET, libc::SO_REUSEPORT, &one as *const _ as *const libc::c_void, sz);
        let mut sa: libc::sockaddr_in = std::mem::zeroed();
        sa.sin_family = libc::AF_INET as libc::sa_family_t;
        sa.sin_port = port.to_be();
        sa.sin_addr.s_addr = 0;
        if libc::bind(fd, &sa as *const _ as *const libc::sockaddr, std::mem::size_of::<libc::sockaddr_in>() as libc::socklen_t) != 0 {
            let e = std::io::Error::last_os_error();
            libc::close(fd);
            return Err(e.into());
        }
        use std::os::fd::FromRawFd;
        let s = UdpSocket::from_raw_fd(fd);
        s.set_read_timeout(timeout)?;
        s.join_multicast_v4(&grp, &Ipv4Addr::UNSPECIFIED)?;
        Ok(s)
    }
}

pub fn leave(s: &UdpSocket, group: &str) {
    if let Ok(g) = group.parse::<Ipv4Addr>() {
        let _ = s.leave_multicast_v4(&g, &Ipv4Addr::UNSPECIFIED);
    }
}
