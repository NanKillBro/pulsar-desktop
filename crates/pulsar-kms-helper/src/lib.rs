//! Shared IPC protocol and privilege utilities for `pulsar-kms-helper`.
//!
//! `pulsar` (unprivileged GUI process) spawns `pulsar-kms-helper` (tiny binary carrying
//! `cap_sys_admin+ep`) connected via a `SOCK_SEQPACKET` Unix socketpair. Primary scanout
//! and hardware cursor DMA-BUF file descriptors travel over `SCM_RIGHTS`.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

pub const PROTO_VERSION: u32 = 1;
pub const MAX_PLANES: usize = 4;
pub const MAX_FDS: usize = MAX_PLANES + 1; // up to 4 primary planes + 1 cursor plane

/// Message tags from parent (`pulsar`) to helper (`pulsar-kms-helper`).
pub const CMD_START: u32 = 1;
pub const CMD_FORCE_SNAPSHOT: u32 = 2;
pub const CMD_STOP: u32 = 3;

/// Message tags from helper to parent.
pub const MSG_FRAME: u32 = 10;
pub const MSG_ERROR: u32 = 11;
pub const MSG_READY: u32 = 12;

/// Start-capture request sent by `pulsar` over the socketpair.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StartRequest {
	pub version: u32,
	pub cmd: u32,
	/// Monitor index (matches `displays::list()` order) when `connector_name` is empty.
	pub display_idx: u32,
	/// Maximum capture rate in Hz (caps vblank/poll delivery).
	pub max_fps: u32,
	/// Non-zero to also inspect and export the DRM hardware cursor plane.
	pub want_cursor: u32,
	/// Optional NUL-terminated DRM connector name (e.g. "eDP-1", "DP-1").
	pub connector_name: [u8; 32],
}

impl StartRequest {
	pub fn new(display_idx: u32, max_fps: u32, want_cursor: bool, connector: Option<&str>) -> Self {
		let mut connector_name = [0u8; 32];
		if let Some(name) = connector {
			let bytes = name.as_bytes();
			let n = bytes.len().min(connector_name.len() - 1);
			connector_name[..n].copy_from_slice(&bytes[..n]);
		}
		Self {
			version: PROTO_VERSION,
			cmd: CMD_START,
			display_idx,
			max_fps: max_fps.max(1),
			want_cursor: u32::from(want_cursor),
			connector_name,
		}
	}

	pub fn connector_str(&self) -> Option<&str> {
		let end = self
			.connector_name
			.iter()
			.position(|&b| b == 0)
			.unwrap_or(self.connector_name.len());
		if end == 0 {
			return None;
		}
		std::str::from_utf8(&self.connector_name[..end]).ok()
	}

	pub fn to_bytes(&self) -> [u8; 52] {
		let mut buf = [0u8; 52];
		buf[0..4].copy_from_slice(&self.version.to_le_bytes());
		buf[4..8].copy_from_slice(&self.cmd.to_le_bytes());
		buf[8..12].copy_from_slice(&self.display_idx.to_le_bytes());
		buf[12..16].copy_from_slice(&self.max_fps.to_le_bytes());
		buf[16..20].copy_from_slice(&self.want_cursor.to_le_bytes());
		buf[20..52].copy_from_slice(&self.connector_name);
		buf
	}

	pub fn from_bytes(buf: &[u8]) -> Option<Self> {
		if buf.len() < 52 {
			return None;
		}
		let mut connector_name = [0u8; 32];
		connector_name.copy_from_slice(&buf[20..52]);
		Some(Self {
			version: u32::from_le_bytes(buf[0..4].try_into().ok()?),
			cmd: u32::from_le_bytes(buf[4..8].try_into().ok()?),
			display_idx: u32::from_le_bytes(buf[8..12].try_into().ok()?),
			max_fps: u32::from_le_bytes(buf[12..16].try_into().ok()?),
			want_cursor: u32::from_le_bytes(buf[16..20].try_into().ok()?),
			connector_name,
		})
	}
}

/// Cursor plane state attached to a `FrameMsg`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CursorMeta {
	/// 1 if hardware cursor plane is visible (has valid FB), 0 if hidden or software-composited.
	pub visible: u8,
	/// 1 if a new cursor DMA-BUF fd is attached as the last fd in `SCM_RIGHTS`.
	pub has_fd: u8,
	pub width: u32,
	pub height: u32,
	pub stride: u32,
	pub fourcc: u32,
	pub fb_id: u32,
	pub x: i32,
	pub y: i32,
	pub hot_x: i32,
	pub hot_y: i32,
	pub modifier: u64,
}

/// Metadata accompanying a captured scanout frame over `SOCK_SEQPACKET`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FrameMsg {
	pub msg_type: u32,
	pub width: u32,
	pub height: u32,
	pub fourcc: u32,
	pub modifier: u64,
	pub num_planes: u32,
	pub fb_id: u32,
	pub strides: [u32; MAX_PLANES],
	pub offsets: [u32; MAX_PLANES],
	pub pts_ns: u64,
	/// DRM card index (e.g. 0 for `/dev/dri/card0`), used to match render node.
	pub card_idx: u32,
	/// 1 if the primary scanout framebuffer changed (or was requested), 0 if cursor-only update.
	pub has_primary_fd: u8,
	pub cursor: CursorMeta,
}

impl FrameMsg {
	pub const WIRE_LEN: usize = 128;

	pub fn to_bytes(&self) -> [u8; Self::WIRE_LEN] {
		let mut b = [0u8; Self::WIRE_LEN];
		b[0..4].copy_from_slice(&self.msg_type.to_le_bytes());
		b[4..8].copy_from_slice(&self.width.to_le_bytes());
		b[8..12].copy_from_slice(&self.height.to_le_bytes());
		b[12..16].copy_from_slice(&self.fourcc.to_le_bytes());
		b[16..24].copy_from_slice(&self.modifier.to_le_bytes());
		b[24..28].copy_from_slice(&self.num_planes.to_le_bytes());
		b[28..32].copy_from_slice(&self.fb_id.to_le_bytes());
		for i in 0..MAX_PLANES {
			let s = 32 + i * 4;
			b[s..s + 4].copy_from_slice(&self.strides[i].to_le_bytes());
			let o = 48 + i * 4;
			b[o..o + 4].copy_from_slice(&self.offsets[i].to_le_bytes());
		}
		b[64..72].copy_from_slice(&self.pts_ns.to_le_bytes());
		b[72..76].copy_from_slice(&self.card_idx.to_le_bytes());
		b[76] = self.has_primary_fd;
		b[77] = self.cursor.visible;
		b[78] = self.cursor.has_fd;
		b[80..84].copy_from_slice(&self.cursor.width.to_le_bytes());
		b[84..88].copy_from_slice(&self.cursor.height.to_le_bytes());
		b[88..92].copy_from_slice(&self.cursor.stride.to_le_bytes());
		b[92..96].copy_from_slice(&self.cursor.fourcc.to_le_bytes());
		b[96..100].copy_from_slice(&self.cursor.fb_id.to_le_bytes());
		b[100..104].copy_from_slice(&self.cursor.x.to_le_bytes());
		b[104..108].copy_from_slice(&self.cursor.y.to_le_bytes());
		b[108..112].copy_from_slice(&self.cursor.hot_x.to_le_bytes());
		b[112..116].copy_from_slice(&self.cursor.hot_y.to_le_bytes());
		b[116..124].copy_from_slice(&self.cursor.modifier.to_le_bytes());
		b
	}

	pub fn from_bytes(b: &[u8]) -> Option<Self> {
		if b.len() < Self::WIRE_LEN {
			return None;
		}
		let mut strides = [0u32; MAX_PLANES];
		let mut offsets = [0u32; MAX_PLANES];
		for i in 0..MAX_PLANES {
			let s = 32 + i * 4;
			strides[i] = u32::from_le_bytes(b[s..s + 4].try_into().ok()?);
			let o = 48 + i * 4;
			offsets[i] = u32::from_le_bytes(b[o..o + 4].try_into().ok()?);
		}
		Some(Self {
			msg_type: u32::from_le_bytes(b[0..4].try_into().ok()?),
			width: u32::from_le_bytes(b[4..8].try_into().ok()?),
			height: u32::from_le_bytes(b[8..12].try_into().ok()?),
			fourcc: u32::from_le_bytes(b[12..16].try_into().ok()?),
			modifier: u64::from_le_bytes(b[16..24].try_into().ok()?),
			num_planes: u32::from_le_bytes(b[24..28].try_into().ok()?),
			fb_id: u32::from_le_bytes(b[28..32].try_into().ok()?),
			strides,
			offsets,
			pts_ns: u64::from_le_bytes(b[64..72].try_into().ok()?),
			card_idx: u32::from_le_bytes(b[72..76].try_into().ok()?),
			has_primary_fd: b[76],
			cursor: CursorMeta {
				visible: b[77],
				has_fd: b[78],
				width: u32::from_le_bytes(b[80..84].try_into().ok()?),
				height: u32::from_le_bytes(b[84..88].try_into().ok()?),
				stride: u32::from_le_bytes(b[88..92].try_into().ok()?),
				fourcc: u32::from_le_bytes(b[92..96].try_into().ok()?),
				fb_id: u32::from_le_bytes(b[96..100].try_into().ok()?),
				x: i32::from_le_bytes(b[100..104].try_into().ok()?),
				y: i32::from_le_bytes(b[104..108].try_into().ok()?),
				hot_x: i32::from_le_bytes(b[108..112].try_into().ok()?),
				hot_y: i32::from_le_bytes(b[112..116].try_into().ok()?),
				modifier: u64::from_le_bytes(b[116..124].try_into().ok()?),
			},
		})
	}
}

/// Bit 21 in Linux `CapEff` is `CAP_SYS_ADMIN`.
pub const CAP_SYS_ADMIN_BIT: u32 = 21;

/// Parse `CapEff:` from `/proc/self/status` contents and test `CAP_SYS_ADMIN`.
pub fn parse_cap_sys_admin(proc_status: &str) -> bool {
	for line in proc_status.lines() {
		if let Some(rest) = line.strip_prefix("CapEff:") {
			if let Ok(mask) = u64::from_str_radix(rest.trim(), 16) {
				return (mask & (1u64 << CAP_SYS_ADMIN_BIT)) != 0;
			}
		}
	}
	false
}

/// Whether the current process has effective `CAP_SYS_ADMIN`.
#[cfg(target_os = "linux")]
pub fn has_cap_sys_admin() -> bool {
	std::fs::read_to_string("/proc/self/status")
		.map(|s| parse_cap_sys_admin(&s))
		.unwrap_or(false)
}

#[cfg(target_os = "linux")]
pub mod ipc {
	use std::io;
	use std::os::fd::{FromRawFd, OwnedFd, RawFd};

	use super::MAX_FDS;

	/// Create a `SOCK_SEQPACKET` Unix socketpair. `fd_a` has `CLOEXEC`; `fd_b` does NOT
	/// so it can be inherited by the spawned helper binary (pass its number via `--socket-fd`).
	pub fn socketpair_for_child() -> io::Result<(OwnedFd, OwnedFd)> {
		let mut fds = [-1 as libc::c_int; 2];
		let rc = unsafe { libc::socketpair(libc::AF_UNIX, libc::SOCK_SEQPACKET, 0, fds.as_mut_ptr()) };
		if rc != 0 {
			return Err(io::Error::last_os_error());
		}
		unsafe {
			// Parent end: close-on-exec so the child does not inherit it.
			libc::fcntl(fds[0], libc::F_SETFD, libc::FD_CLOEXEC);
			Ok((OwnedFd::from_raw_fd(fds[0]), OwnedFd::from_raw_fd(fds[1])))
		}
	}

	/// Send a datagram payload with optional `SCM_RIGHTS` file descriptors over `SOCK_SEQPACKET`.
	pub fn send_with_fds(sock: RawFd, payload: &[u8], fds: &[RawFd]) -> io::Result<()> {
		if fds.len() > MAX_FDS {
			return Err(io::Error::new(io::ErrorKind::InvalidInput, "too many fds"));
		}
		let mut iov = libc::iovec {
			iov_base: payload.as_ptr() as *mut libc::c_void,
			iov_len: payload.len(),
		};
		let fd_bytes = std::mem::size_of_val(fds);
		let mut cmsg_buf = vec![0u8; unsafe { libc::CMSG_SPACE(fd_bytes as u32) } as usize];
		let mut msg: libc::msghdr = unsafe { std::mem::zeroed() };
		msg.msg_iov = &mut iov;
		msg.msg_iovlen = 1;
		if !fds.is_empty() {
			msg.msg_control = cmsg_buf.as_mut_ptr() as *mut libc::c_void;
			msg.msg_controllen = cmsg_buf.len();
			unsafe {
				let cmsg = libc::CMSG_FIRSTHDR(&msg);
				(*cmsg).cmsg_level = libc::SOL_SOCKET;
				(*cmsg).cmsg_type = libc::SCM_RIGHTS;
				(*cmsg).cmsg_len = libc::CMSG_LEN(fd_bytes as u32) as usize;
				std::ptr::copy_nonoverlapping(
					fds.as_ptr() as *const u8,
					libc::CMSG_DATA(cmsg),
					fd_bytes,
				);
			}
		}
		let n = unsafe { libc::sendmsg(sock, &msg, libc::MSG_NOSIGNAL) };
		if n < 0 {
			return Err(io::Error::last_os_error());
		}
		Ok(())
	}

	/// Receive a datagram payload and any attached `SCM_RIGHTS` file descriptors (`MSG_CMSG_CLOEXEC`).
	pub fn recv_with_fds(sock: RawFd, buf: &mut [u8]) -> io::Result<(usize, Vec<OwnedFd>)> {
		let mut iov = libc::iovec {
			iov_base: buf.as_mut_ptr() as *mut libc::c_void,
			iov_len: buf.len(),
		};
		let max_fd_bytes = MAX_FDS * std::mem::size_of::<RawFd>();
		let mut cmsg_buf = vec![0u8; unsafe { libc::CMSG_SPACE(max_fd_bytes as u32) } as usize];
		let mut msg: libc::msghdr = unsafe { std::mem::zeroed() };
		msg.msg_iov = &mut iov;
		msg.msg_iovlen = 1;
		msg.msg_control = cmsg_buf.as_mut_ptr() as *mut libc::c_void;
		msg.msg_controllen = cmsg_buf.len();

		let n = unsafe { libc::recvmsg(sock, &mut msg, libc::MSG_CMSG_CLOEXEC) };
		if n < 0 {
			return Err(io::Error::last_os_error());
		}
		let mut out_fds = Vec::new();
		unsafe {
			let mut cmsg = libc::CMSG_FIRSTHDR(&msg);
			while !cmsg.is_null() {
				if (*cmsg).cmsg_level == libc::SOL_SOCKET && (*cmsg).cmsg_type == libc::SCM_RIGHTS {
					let data_len = (*cmsg).cmsg_len - libc::CMSG_LEN(0) as usize;
					let count = data_len / std::mem::size_of::<RawFd>();
					let data_ptr = libc::CMSG_DATA(cmsg) as *const RawFd;
					for i in 0..count {
						let fd = std::ptr::read_unaligned(data_ptr.add(i));
						if fd >= 0 {
							out_fds.push(OwnedFd::from_raw_fd(fd));
						}
					}
				}
				cmsg = libc::CMSG_NXTHDR(&msg, cmsg);
			}
		}
		Ok((n as usize, out_fds))
	}
}

#[cfg(test)]
mod tests {
	use super::*;

	#[test]
	fn start_request_roundtrip() {
		let req = StartRequest::new(1, 120, true, Some("eDP-1"));
		let raw = req.to_bytes();
		let dec = StartRequest::from_bytes(&raw).unwrap();
		assert_eq!(dec, req);
		assert_eq!(dec.connector_str(), Some("eDP-1"));
	}

	#[test]
	fn frame_msg_roundtrip() {
		let msg = FrameMsg {
			msg_type: MSG_FRAME,
			width: 1920,
			height: 1080,
			fourcc: u32::from_le_bytes(*b"AR24"),
			modifier: 0x0100_0000_0000_0002,
			num_planes: 1,
			fb_id: 99,
			strides: [7680, 0, 0, 0],
			offsets: [0, 0, 0, 0],
			pts_ns: 123_456_789,
			card_idx: 0,
			has_primary_fd: 1,
			cursor: CursorMeta {
				visible: 1,
				has_fd: 1,
				width: 64,
				height: 64,
				stride: 256,
				fourcc: u32::from_le_bytes(*b"AR24"),
				fb_id: 42,
				x: 500,
				y: 300,
				hot_x: 4,
				hot_y: 4,
				modifier: 0,
			},
		};
		let raw = msg.to_bytes();
		let dec = FrameMsg::from_bytes(&raw).unwrap();
		assert_eq!(dec, msg);
	}

	#[test]
	fn cap_eff_parser() {
		assert!(!parse_cap_sys_admin("CapEff:\t0000000000000000\n"));
		assert!(parse_cap_sys_admin("Name:\ttest\nCapEff:\t0000000000200000\n"));
		assert!(parse_cap_sys_admin("CapEff:\t000001ffffffffff\n"));
	}

	#[cfg(target_os = "linux")]
	#[test]
	fn seqpacket_scm_rights_roundtrip() {
		use std::io::{Read, Write};
		use std::os::fd::{AsRawFd, FromRawFd};

		let (a, b) = ipc::socketpair_for_child().unwrap();
		// Create a memfd-like pipe pair to pass an actual readable fd over SCM_RIGHTS.
		let mut p = [-1 as libc::c_int; 2];
		assert_eq!(unsafe { libc::pipe(p.as_mut_ptr()) }, 0);
		let (r_end, mut w_end) = unsafe {
			(
				std::fs::File::from(std::os::fd::OwnedFd::from_raw_fd(p[0])),
				std::fs::File::from(std::os::fd::OwnedFd::from_raw_fd(p[1])),
			)
		};
		w_end.write_all(b"dmabuf-ok").unwrap();
		drop(w_end);

		let frame = FrameMsg {
			msg_type: MSG_FRAME,
			width: 1920,
			height: 1080,
			fourcc: u32::from_le_bytes(*b"XR24"),
			modifier: 0,
			num_planes: 1,
			fb_id: 7,
			strides: [7680, 0, 0, 0],
			offsets: [0, 0, 0, 0],
			pts_ns: 42,
			card_idx: 0,
			has_primary_fd: 1,
			cursor: CursorMeta::default(),
		};
		ipc::send_with_fds(a.as_raw_fd(), &frame.to_bytes(), &[r_end.as_raw_fd()]).unwrap();
		drop(r_end);

		let mut buf = [0u8; 256];
		let (n, fds) = ipc::recv_with_fds(b.as_raw_fd(), &mut buf).unwrap();
		assert_eq!(n, FrameMsg::WIRE_LEN);
		assert_eq!(FrameMsg::from_bytes(&buf[..n]).unwrap(), frame);
		assert_eq!(fds.len(), 1);
		let mut recv_file = std::fs::File::from(fds.into_iter().next().unwrap());
		let mut content = String::new();
		recv_file.read_to_string(&mut content).unwrap();
		assert_eq!(content, "dmabuf-ok");
	}
}
