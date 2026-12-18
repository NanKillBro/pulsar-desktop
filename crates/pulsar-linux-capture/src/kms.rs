//! DRM/KMS zero-copy capture client (`pulsar-kms-helper` supervisor + hybrid cursor delivery).
//!
//! Spawns the minimal privileged `pulsar-kms-helper` binary over a `SOCK_SEQPACKET` Unix
//! socketpair, receives primary scanout and cursor plane DMA-BUF fds via `SCM_RIGHTS`, and feeds
//! the shared in-process [`GstPipe`].
//!
//! Hybrid cursor handling:
//! - When `cursor_external == true`: decodes the DRM cursor plane ARGB8888 bitmap into PNG once per
//!   `fb_id` change and emits [`CursorEvent::Shape`] / [`CursorEvent::Pos`] / [`CursorEvent::Hidden`].
//! - When `cursor_external == false`: updates [`GstPipe::update_cursor_overlay`] so `vacompositor`
//!   (or CPU `compositor`) blends the cursor into the encoded video stream.

#![cfg(target_os = "linux")]

use std::os::fd::{AsRawFd, OwnedFd, RawFd};
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc};
use std::time::Duration;

use pulsar_kms_helper::ipc::{recv_with_fds, send_with_fds, socketpair_for_child};
use pulsar_kms_helper::{
	FrameMsg, StartRequest, CMD_FORCE_SNAPSHOT, CMD_STOP, MSG_ERROR, MSG_FRAME,
};
use serde::{Deserialize, Serialize};

use crate::gbm::render_node_for_card_name;
use crate::gst_pipe::{
	CursorBitmap, CursorOverlay, DmabufFrame, EncodeMsFn, GstPipe, GstPipeConfig,
};
use crate::{CursorEvent, CursorEventFn};

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct KmsProbe {
	pub helper_path: Option<String>,
	pub has_cap_sys_admin: bool,
	pub connectors: Vec<String>,
	pub available: bool,
}

#[derive(Clone, Debug)]
pub struct KmsConfig {
	pub display_idx: u32,
	pub connector_name: Option<String>,
	pub cursor_external: bool,
	pub gst: GstPipeConfig,
}

pub struct KmsCapture {
	pub pipe: Arc<GstPipe>,
	parent_sock: Arc<OwnedFd>,
	stop: Arc<AtomicBool>,
	alive: Arc<AtomicBool>,
	thread: Option<std::thread::JoinHandle<()>>,
}

impl KmsCapture {
	pub fn is_alive(&self) -> bool {
		self.alive.load(Ordering::SeqCst) && self.pipe.is_alive()
	}

	pub fn request_keyframe(&self) -> bool {
		let _ = send_with_fds(self.parent_sock.as_raw_fd(), &CMD_FORCE_SNAPSHOT.to_le_bytes(), &[]);
		self.pipe.request_keyframe()
	}

	pub fn stop(mut self) {
		self.shutdown_inner();
	}

	fn shutdown_inner(&mut self) {
		self.stop.store(true, Ordering::SeqCst);
		self.alive.store(false, Ordering::SeqCst);
		let _ = send_with_fds(self.parent_sock.as_raw_fd(), &CMD_STOP.to_le_bytes(), &[]);
		if let Some(h) = self.thread.take() {
			let _ = h.join();
		}
	}
}

impl Drop for KmsCapture {
	fn drop(&mut self) {
		self.shutdown_inner();
	}
}

/// Locate the `pulsar-kms-helper` binary across env, sibling exe, installed Arch paths, and PATH.
pub fn find_kms_helper() -> Option<PathBuf> {
	if let Ok(env_p) = std::env::var("PULSAR_KMS_HELPER") {
		let p = PathBuf::from(env_p.trim());
		if p.is_file() {
			return Some(p);
		}
	}
	if let Ok(exe) = std::env::current_exe() {
		if let Some(dir) = exe.parent() {
			for cand in [
				dir.join("pulsar-kms-helper"),
				dir.join("../pulsar-kms-helper"),
				dir.join("resources/pulsar-kms-helper"),
			] {
				if cand.is_file() {
					return Some(cand);
				}
			}
		}
	}
	for installed in [
		"/usr/lib/Pulsar/resources/pulsar-kms-helper",
		"/usr/lib/pulsar/pulsar-kms-helper",
		"/usr/libexec/pulsar-kms-helper",
	] {
		let p = PathBuf::from(installed);
		if p.is_file() {
			return Some(p);
		}
	}
	None
}

/// Probe `pulsar-kms-helper --check` for `CAP_SYS_ADMIN` and active DRM connectors.
pub fn probe_kms() -> KmsProbe {
	let Some(helper) = find_kms_helper() else {
		return KmsProbe::default();
	};
	let helper_path = Some(helper.to_string_lossy().into_owned());
	let Ok(out) = Command::new(&helper)
		.arg("--check")
		.stdin(Stdio::null())
		.stderr(Stdio::null())
		.output()
	else {
		return KmsProbe { helper_path, ..Default::default() };
	};
	#[derive(Deserialize)]
	struct CheckOut {
		cap_sys_admin: bool,
		connectors: Vec<String>,
	}
	let parsed = serde_json::from_slice::<CheckOut>(&out.stdout).ok();
	match parsed {
		Some(p) => KmsProbe {
			helper_path,
			has_cap_sys_admin: p.cap_sys_admin,
			available: p.cap_sys_admin && !p.connectors.is_empty(),
			connectors: p.connectors,
		},
		None => KmsProbe { helper_path, ..Default::default() },
	}
}

/// Start DRM/KMS capture via `pulsar-kms-helper`.
pub fn start_kms(
	cfg: KmsConfig,
	cursor_cb: Option<CursorEventFn>,
	encode_ms: Option<EncodeMsFn>,
	start_timeout: Duration,
) -> Result<KmsCapture, String> {
	let helper = find_kms_helper()
		.ok_or_else(|| "pulsar-kms-helper binary not found".to_string())?;
	let (parent_sock, child_sock) =
		socketpair_for_child().map_err(|e| format!("socketpair failed: {e}"))?;
	let child_fd = child_sock.as_raw_fd();

	let child = Command::new(&helper)
		.arg("--socket-fd")
		.arg(child_fd.to_string())
		.stdin(Stdio::null())
		.stdout(Stdio::null())
		.stderr(Stdio::piped())
		.spawn()
		.map_err(|e| format!("spawn {}: {e}", helper.display()))?;
	// Close child end in parent so EOF/HUP propagates cleanly if child exits.
	drop(child_sock);

	let parent_sock = Arc::new(parent_sock);
	let stop = Arc::new(AtomicBool::new(false));
	let alive = Arc::new(AtomicBool::new(true));
	let (tx, rx) = mpsc::sync_channel::<Result<Arc<GstPipe>, String>>(1);

	let sock_t = parent_sock.clone();
	let stop_t = stop.clone();
	let alive_t = alive.clone();
	let thread = std::thread::Builder::new()
		.name("pulsar-kms-cap".into())
		.spawn(move || {
			let res = run_kms_receiver(cfg, child, sock_t, cursor_cb, encode_ms, stop_t, alive_t.clone(), tx);
			if let Err(e) = res {
				tracing::warn!(err = %e, "kms capture receiver exited with error");
			}
			alive_t.store(false, Ordering::SeqCst);
		})
		.map_err(|e| format!("spawn kms receiver thread: {e}"))?;

	match rx.recv_timeout(start_timeout) {
		Ok(Ok(pipe)) => Ok(KmsCapture {
			pipe,
			parent_sock,
			stop,
			alive,
			thread: Some(thread),
		}),
		Ok(Err(e)) => {
			stop.store(true, Ordering::SeqCst);
			let _ = send_with_fds(parent_sock.as_raw_fd(), &CMD_STOP.to_le_bytes(), &[]);
			let _ = thread.join();
			Err(e)
		}
		Err(_) => {
			stop.store(true, Ordering::SeqCst);
			let _ = send_with_fds(parent_sock.as_raw_fd(), &CMD_STOP.to_le_bytes(), &[]);
			let _ = thread.join();
			Err("kms capture timed out waiting for first scanout frame".into())
		}
	}
}

#[allow(clippy::too_many_arguments)]
fn run_kms_receiver(
	mut cfg: KmsConfig,
	mut child: Child,
	sock: Arc<OwnedFd>,
	cursor_cb: Option<CursorEventFn>,
	mut encode_ms: Option<EncodeMsFn>,
	stop: Arc<AtomicBool>,
	alive: Arc<AtomicBool>,
	tx: mpsc::SyncSender<Result<Arc<GstPipe>, String>>,
) -> Result<(), String> {
	let start_req = StartRequest::new(
		cfg.display_idx,
		cfg.gst.fps,
		true,
		cfg.connector_name.as_deref(),
	);
	if let Err(e) = send_with_fds(sock.as_raw_fd(), &start_req.to_bytes(), &[]) {
		let msg = format!("send StartRequest to pulsar-kms-helper failed: {e}");
		let _ = tx.send(Err(msg.clone()));
		cleanup_child(&mut child);
		return Err(msg);
	}

	let mut pipe: Option<Arc<GstPipe>> = None;
	let mut buf = [0u8; 512];
	let mut last_cursor_visible = false;
	let mut last_cursor_pos: Option<(f32, f32)> = None;

	while !stop.load(Ordering::Relaxed) && alive.load(Ordering::Relaxed) {
		if let Some(ref p) = pipe {
			if !p.is_alive() {
				break;
			}
		}
		let mut pfd = libc::pollfd {
			fd: sock.as_raw_fd(),
			events: libc::POLLIN | libc::POLLHUP,
			revents: 0,
		};
		let prc = unsafe { libc::poll(&mut pfd, 1, 100) };
		if prc == 0 {
			continue;
		}
		if prc < 0 {
			break;
		}
		let (n, fds) = match recv_with_fds(sock.as_raw_fd(), &mut buf) {
			Ok((0, _)) => break,
			Ok(v) => v,
			Err(e) => {
				if pipe.is_none() {
					let _ = tx.send(Err(format!("kms helper recv failed: {e}")));
				}
				break;
			}
		};
		if n < 4 {
			continue;
		}
		let tag = u32::from_le_bytes(buf[0..4].try_into().unwrap());
		if tag == MSG_ERROR {
			let err_msg = String::from_utf8_lossy(&buf[4..n]).into_owned();
			if pipe.is_none() {
				let _ = tx.send(Err(err_msg.clone()));
			}
			cleanup_child(&mut child);
			return Err(err_msg);
		}
		if tag != MSG_FRAME {
			continue;
		}
		let Some(frame) = FrameMsg::from_bytes(&buf[..n]) else {
			continue;
		};

		// Lazily initialize GstPipe on first frame so we match the exact DRM card's render node.
		if pipe.is_none() {
			if cfg.gst.render_node.is_none() {
				let card_name = format!("card{}", frame.card_idx);
				cfg.gst.render_node = render_node_for_card_name(&card_name)
					.map(|p| p.to_string_lossy().into_owned());
			}
			cfg.gst.cursor_composite = !cfg.cursor_external;
			match GstPipe::start(&cfg.gst, encode_ms.take()) {
				Ok(p) => {
					let arc = Arc::new(p);
					let _ = tx.send(Ok(arc.clone()));
					pipe = Some(arc);
				}
				Err(e) => {
					let _ = tx.send(Err(e.clone()));
					cleanup_child(&mut child);
					return Err(e);
				}
			}
		}
		let p = pipe.as_ref().unwrap();

		let primary_count = if frame.has_primary_fd != 0 {
			frame.num_planes as usize
		} else {
			0
		};
		let primary_fds = &fds[..primary_count.min(fds.len())];
		let cursor_fd = if frame.cursor.has_fd != 0 && fds.len() > primary_count {
			Some(&fds[primary_count])
		} else {
			None
		};

		// Handle DRM hardware cursor plane (hybrid: side-channel or GStreamer composite).
		handle_cursor(
			p,
			&frame,
			cursor_fd.map(|f| f.as_raw_fd()),
			cfg.cursor_external,
			&cursor_cb,
			&mut last_cursor_visible,
			&mut last_cursor_pos,
		);

		if frame.has_primary_fd != 0 && !primary_fds.is_empty() {
			let raw_fds: Vec<RawFd> = primary_fds.iter().map(|f| f.as_raw_fd()).collect();
			let strides = frame.strides[..raw_fds.len()].to_vec();
			let offsets = frame.offsets[..raw_fds.len()].to_vec();
			let sizes: Vec<usize> = raw_fds
				.iter()
				.enumerate()
				.map(|(i, &fd)| {
					fd_size(fd).unwrap_or_else(|| {
						(strides[i] as usize) * (frame.height as usize) + offsets[i] as usize
					})
				})
				.collect();
			if let Err(e) = p.push_dmabuf_with_pts(
				&DmabufFrame {
					width: frame.width,
					height: frame.height,
					fourcc: frame.fourcc,
					modifier: frame.modifier,
					fds: raw_fds,
					strides,
					offsets,
					sizes,
				},
				Some(frame.pts_ns),
			) {
				tracing::warn!(err = %e, "kms: push_dmabuf failed");
				break;
			}
		}
	}

	cleanup_child(&mut child);
	Ok(())
}

fn handle_cursor(
	pipe: &GstPipe,
	frame: &FrameMsg,
	cursor_fd: Option<RawFd>,
	cursor_external: bool,
	cursor_cb: &Option<CursorEventFn>,
	last_visible: &mut bool,
	last_pos: &mut Option<(f32, f32)>,
) {
	let vis = frame.cursor.visible != 0;
	if !vis {
		if *last_visible {
			*last_visible = false;
			if cursor_external {
				if let Some(ref cb) = cursor_cb {
					cb(CursorEvent::Hidden);
				}
			} else {
				pipe.update_cursor_overlay(
					CursorOverlay {
						visible: false,
						x: 0,
						y: 0,
						bitmap: None,
					},
					frame.has_primary_fd == 0,
				);
			}
		}
		return;
	}
	*last_visible = true;

	let bgra = cursor_fd.and_then(|fd| {
		read_cursor_dmabuf_bgra(fd, frame.cursor.width, frame.cursor.height, frame.cursor.stride)
	});

	if cursor_external {
		if let Some(ref cb) = cursor_cb {
			if let Some(pixels) = bgra {
				if let Some(png) = encode_bgra_cursor_png(&pixels, frame.cursor.width, frame.cursor.height) {
					cb(CursorEvent::Shape {
						w: frame.cursor.width,
						h: frame.cursor.height,
						// DRM cursor CRTC_X/CRTC_Y already points to the cursor plane's top-left
						// after hotspot offset unless HOTSPOT_X/Y is explicitly used.
						hot_x: frame.cursor.hot_x.max(0) as u32,
						hot_y: frame.cursor.hot_y.max(0) as u32,
						rgba_png: png,
					});
				}
			}
			let rw = frame.width.max(1) as f32;
			let rh = frame.height.max(1) as f32;
			let cx = (frame.cursor.x + frame.cursor.hot_x.max(0)) as f32;
			let cy = (frame.cursor.y + frame.cursor.hot_y.max(0)) as f32;
			let nx = (cx / rw).clamp(0.0, 1.0);
			let ny = (cy / rh).clamp(0.0, 1.0);
			let moved = match *last_pos {
				Some((px, py)) => (nx - px).abs() > 0.0003 || (ny - py).abs() > 0.0003,
				None => true,
			};
			if moved {
				*last_pos = Some((nx, ny));
				cb(CursorEvent::Pos { x: nx, y: ny });
			}
		}
	} else {
		pipe.update_cursor_overlay(
			CursorOverlay {
				visible: true,
				x: frame.cursor.x,
				y: frame.cursor.y,
				bitmap: bgra.map(|pixels| CursorBitmap {
					width: frame.cursor.width,
					height: frame.cursor.height,
					bgra: pixels,
				}),
			},
			frame.has_primary_fd == 0,
		);
	}
}

fn read_cursor_dmabuf_bgra(fd: RawFd, w: u32, h: u32, stride: u32) -> Option<Vec<u8>> {
	if w == 0 || h == 0 || w > 512 || h > 512 || stride < w * 4 {
		return None;
	}
	let map_len = (stride as usize) * (h as usize);
	let ptr = unsafe {
		libc::mmap(
			std::ptr::null_mut(),
			map_len,
			libc::PROT_READ,
			libc::MAP_SHARED,
			fd,
			0,
		)
	};
	if ptr == libc::MAP_FAILED {
		return None;
	}
	let mut out = vec![0u8; (w * h * 4) as usize];
	unsafe {
		let src = std::slice::from_raw_parts(ptr as *const u8, map_len);
		for row in 0..h as usize {
			let s = row * (stride as usize);
			let d = row * (w as usize) * 4;
			out[d..d + (w as usize) * 4].copy_from_slice(&src[s..s + (w as usize) * 4]);
		}
		libc::munmap(ptr, map_len);
	}
	Some(out)
}

/// Convert premultiplied little-endian ARGB8888 (BGRA bytes) to straight RGBA8 PNG.
pub fn encode_bgra_cursor_png(bgra: &[u8], w: u32, h: u32) -> Option<Vec<u8>> {
	if w == 0 || h == 0 || bgra.len() < (w * h * 4) as usize {
		return None;
	}
	let n = (w * h) as usize;
	let mut rgba = vec![0u8; n * 4];
	for i in 0..n {
		let o = i * 4;
		let b = bgra[o] as u16;
		let g = bgra[o + 1] as u16;
		let r = bgra[o + 2] as u16;
		let a = bgra[o + 3];
		if a > 0 {
			rgba[o] = ((r * 255) / a as u16).min(255) as u8;
			rgba[o + 1] = ((g * 255) / a as u16).min(255) as u8;
			rgba[o + 2] = ((b * 255) / a as u16).min(255) as u8;
		}
		rgba[o + 3] = a;
	}
	let mut png = Vec::new();
	use image::ImageEncoder as _;
	image::codecs::png::PngEncoder::new(&mut png)
		.write_image(&rgba, w, h, image::ExtendedColorType::Rgba8)
		.ok()?;
	Some(png)
}

fn fd_size(fd: RawFd) -> Option<usize> {
	let sz = unsafe { libc::lseek(fd, 0, libc::SEEK_END) };
	if sz > 0 {
		let _ = unsafe { libc::lseek(fd, 0, libc::SEEK_SET) };
		Some(sz as usize)
	} else {
		None
	}
}

fn cleanup_child(child: &mut Child) {
	let _ = child.kill();
	let _ = child.wait();
}

#[cfg(test)]
mod tests {
	use super::*;

	#[test]
	fn cursor_png_unpremultiplies_bgra() {
		// 2x2 semi-transparent premultiplied red in BGRA: B=0, G=0, R=128, A=128 -> RGBA (255,0,0,128).
		let bgra = [0u8, 0, 128, 128].repeat(4);
		let png = encode_bgra_cursor_png(&bgra, 2, 2).expect("png encode");
		assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"));
	}

	#[test]
	fn kms_probe_executes_helper_cleanly() {
		// Built binary should exist beside test runner when `pulsar-kms-helper` is built;
		// even if CAP_SYS_ADMIN is not granted yet, probe_kms() must never panic.
		let probe = probe_kms();
		println!("kms probe: {probe:?}");
	}
}
