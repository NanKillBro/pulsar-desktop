//! Wayland wlroots capture backend:
//! 1. Preferred: `ext-image-copy-capture-v1` + `ext-image-capture-source-v1` (Hyprland, modern
//!    Sway, COSMIC, Niri, labwc) with explicit DRM device + modifier negotiation and session-level
//!    3-slot GBM DMA-BUF pool reuse.
//! 2. Fallback: `zwlr_screencopy_manager_v1` v3 (older wlroots compositors) with 3-slot linear
//!    GBM DMA-BUF or `wl_shm` pool reuse.
//!
//! Both paths use `paint_cursors` / `overlay_cursor = 1` (compositor paints the cursor), direct
//! `wl_output` monitor selection, and non-blocking `poll()` dispatch so teardown is immediate even
//! on a static 0 Hz desktop.

#![cfg(target_os = "linux")]

use std::collections::{HashMap, HashSet};
use std::os::fd::{AsFd, AsRawFd, FromRawFd, OwnedFd};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc};
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use wayland_client::protocol::{wl_buffer, wl_output, wl_registry, wl_shm, wl_shm_pool};
use wayland_client::{Connection, Dispatch, EventQueue, QueueHandle, WEnum};
use wayland_protocols::ext::image_capture_source::v1::client::{
	ext_image_capture_source_v1, ext_output_image_capture_source_manager_v1,
};
use wayland_protocols::ext::image_copy_capture::v1::client::{
	ext_image_copy_capture_frame_v1, ext_image_copy_capture_manager_v1,
	ext_image_copy_capture_session_v1,
};
use wayland_protocols::wp::linux_dmabuf::zv1::client::{
	zwp_linux_buffer_params_v1, zwp_linux_dmabuf_v1,
};
use wayland_protocols::xdg::xdg_output::zv1::client::{zxdg_output_manager_v1, zxdg_output_v1};
use wayland_protocols_wlr::screencopy::v1::client::{
	zwlr_screencopy_frame_v1, zwlr_screencopy_manager_v1,
};

use crate::drm_fourcc::{
	self, gst_drm_format_string, va_dma_drm_alias, wl_shm_to_drm_fourcc, DRM_FORMAT_ABGR8888,
	DRM_FORMAT_ARGB8888, DRM_FORMAT_MOD_INVALID, DRM_FORMAT_MOD_LINEAR, DRM_FORMAT_XBGR8888,
	DRM_FORMAT_XRGB8888,
};
use crate::gbm::{resolve_render_node_from_dev_t, GbmBo, GbmDevice};
use crate::gst_pipe::{
	va_supported_drm_formats, DmabufFrame, EncodeMsFn, GstPipe, GstPipeConfig, ShmFrame,
};
use crate::ActiveBackend;

// 6-slot DMA-BUF ring guarantees Hyprland never overwrites a slot while `queue` (2) +
// `vapostproc` + `last_buf` still hold a reference to an older slot.
const POOL_SLOTS: usize = 6;

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct WlrootsProbe {
	pub available: bool,
	pub has_ext_capture: bool,
	pub has_wlr_screencopy: bool,
	pub has_linux_dmabuf: bool,
	pub outputs: Vec<WlOutputInfo>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct WlOutputInfo {
	pub name: String,
	pub x: i32,
	pub y: i32,
	pub width: i32,
	pub height: i32,
}

#[derive(Clone, Debug)]
pub struct WlrootsConfig {
	pub display_idx: u32,
	pub gst: GstPipeConfig,
	/// Optional override to force legacy `zwlr_screencopy_manager_v1` (for testing).
	pub force_legacy_screencopy: bool,
}

pub struct WlrootsCapture {
	pub backend: ActiveBackend,
	pub pipe: Arc<GstPipe>,
	stop: Arc<AtomicBool>,
	alive: Arc<AtomicBool>,
	thread: Option<std::thread::JoinHandle<()>>,
}

impl WlrootsCapture {
	pub fn is_alive(&self) -> bool {
		self.alive.load(Ordering::SeqCst) && self.pipe.is_alive()
	}

	pub fn stop(mut self) {
		self.shutdown_inner();
	}

	fn shutdown_inner(&mut self) {
		self.stop.store(true, Ordering::SeqCst);
		self.alive.store(false, Ordering::SeqCst);
		if let Some(h) = self.thread.take() {
			let _ = h.join();
		}
	}
}

impl Drop for WlrootsCapture {
	fn drop(&mut self) {
		self.shutdown_inner();
	}
}

/// Probe whether the running Wayland compositor exposes wlroots/ext screen capture globals.
pub fn probe_wlroots() -> WlrootsProbe {
	let Ok(conn) = Connection::connect_to_env() else {
		return WlrootsProbe::default();
	};
	let mut eq: EventQueue<WlState> = conn.new_event_queue();
	let qh = eq.handle();
	let mut st = WlState::default();
	let _reg = conn.display().get_registry(&qh, ());
	if eq.roundtrip(&mut st).is_err() {
		return WlrootsProbe::default();
	}
	// Second roundtrip populates xdg_output names & positions.
	st.bind_xdg_outputs(&qh);
	let _ = eq.roundtrip(&mut st);

	let has_ext = st.ext_capture_mgr.is_some() && st.ext_output_source_mgr.is_some();
	let has_wlr = st.wlr_screencopy_mgr.is_some();
	let outputs = st
		.ordered_outputs()
		.into_iter()
		.map(|o| WlOutputInfo {
			name: o.name.clone(),
			x: o.x,
			y: o.y,
			width: o.width,
			height: o.height,
		})
		.collect();
	WlrootsProbe {
		available: (has_ext || has_wlr) && !st.outputs.is_empty(),
		has_ext_capture: has_ext,
		has_wlr_screencopy: has_wlr,
		has_linux_dmabuf: st.linux_dmabuf.is_some(),
		outputs,
	}
}

/// Start wlroots capture (trying `ext-image-copy-capture-v1` first, then `zwlr_screencopy_manager_v1`).
/// Waits up to `start_timeout` for the capture session + GStreamer pipeline to initialize.
pub fn start_wlroots(
	cfg: WlrootsConfig,
	encode_ms: Option<EncodeMsFn>,
	start_timeout: Duration,
) -> Result<WlrootsCapture, String> {
	let force_legacy = cfg.force_legacy_screencopy
		|| std::env::var("PULSAR_WLR_LEGACY").as_deref() == Ok("1");
	let stop = Arc::new(AtomicBool::new(false));
	let alive = Arc::new(AtomicBool::new(true));
	let (tx, rx) = mpsc::sync_channel::<Result<(ActiveBackend, Arc<GstPipe>), String>>(1);

	let stop_t = stop.clone();
	let alive_t = alive.clone();
	let thread = std::thread::Builder::new()
		.name("pulsar-wlroots-cap".into())
		.spawn(move || {
			let res = run_wlroots_thread(cfg, force_legacy, encode_ms, stop_t, alive_t.clone(), tx);
			if let Err(e) = res {
				tracing::warn!(err = %e, "wlroots capture thread exited with error");
			}
			alive_t.store(false, Ordering::SeqCst);
		})
		.map_err(|e| format!("spawn wlroots thread: {e}"))?;

	match rx.recv_timeout(start_timeout) {
		Ok(Ok((backend, pipe))) => Ok(WlrootsCapture {
			backend,
			pipe,
			stop,
			alive,
			thread: Some(thread),
		}),
		Ok(Err(e)) => {
			stop.store(true, Ordering::SeqCst);
			let _ = thread.join();
			Err(e)
		}
		Err(_) => {
			stop.store(true, Ordering::SeqCst);
			let _ = thread.join();
			Err("wlroots capture timed out during initialization".into())
		}
	}
}

struct OutputRec {
	global_name: u32,
	wl: wl_output::WlOutput,
	xdg: Option<zxdg_output_v1::ZxdgOutputV1>,
	name: String,
	x: i32,
	y: i32,
	width: i32,
	height: i32,
	refresh_mhz: i32,
}

struct ShmSlot {
	_fd: OwnedFd,
	ptr: *mut u8,
	size: usize,
	stride: u32,
	width: u32,
	height: u32,
	fourcc: u32,
	pool: wl_shm_pool::WlShmPool,
	wl_buf: wl_buffer::WlBuffer,
}

impl ShmSlot {
	fn create(
		shm: &wl_shm::WlShm,
		qh: &QueueHandle<WlState>,
		width: u32,
		height: u32,
		fourcc: u32,
		wl_shm_fmt: wl_shm::Format,
		stride: u32,
	) -> Result<Self, String> {
		let size = (stride as usize) * (height as usize);
		let raw_fd = unsafe {
			libc::memfd_create(b"pulsar-wl-shm\0".as_ptr() as *const libc::c_char, libc::MFD_CLOEXEC)
		};
		if raw_fd < 0 {
			return Err(format!("memfd_create: {}", std::io::Error::last_os_error()));
		}
		let fd = unsafe { OwnedFd::from_raw_fd(raw_fd) };
		if unsafe { libc::ftruncate(fd.as_raw_fd(), size as libc::off_t) } != 0 {
			return Err(format!("ftruncate: {}", std::io::Error::last_os_error()));
		}
		let ptr = unsafe {
			libc::mmap(
				std::ptr::null_mut(),
				size,
				libc::PROT_READ | libc::PROT_WRITE,
				libc::MAP_SHARED,
				fd.as_raw_fd(),
				0,
			)
		};
		if ptr == libc::MAP_FAILED {
			return Err(format!("mmap: {}", std::io::Error::last_os_error()));
		}
		let pool = shm.create_pool(fd.as_fd(), size as i32, qh, ());
		let wl_buf = pool.create_buffer(0, width as i32, height as i32, stride as i32, wl_shm_fmt, qh, ());
		Ok(Self {
			_fd: fd,
			ptr: ptr as *mut u8,
			size,
			stride,
			width,
			height,
			fourcc,
			pool,
			wl_buf,
		})
	}

	fn slice(&self) -> &[u8] {
		unsafe { std::slice::from_raw_parts(self.ptr, self.size) }
	}
}

impl Drop for ShmSlot {
	fn drop(&mut self) {
		self.wl_buf.destroy();
		self.pool.destroy();
		unsafe {
			libc::munmap(self.ptr as *mut libc::c_void, self.size);
		}
	}
}

struct DmaSlot {
	bo: GbmBo,
	wl_buf: wl_buffer::WlBuffer,
}

impl Drop for DmaSlot {
	fn drop(&mut self) {
		self.wl_buf.destroy();
	}
}

enum BufferPool {
	// `slots` MUST be declared before `_gbm` so every `GbmBo` is destroyed before `gbm_device_destroy`.
	Dmabuf { slots: Vec<DmaSlot>, _gbm: GbmDevice },
	Shm { slots: Vec<ShmSlot> },
}

impl BufferPool {
	fn len(&self) -> usize {
		match self {
			Self::Dmabuf { slots, .. } => slots.len(),
			Self::Shm { slots } => slots.len(),
		}
	}

	fn wl_buffer(&self, idx: usize) -> &wl_buffer::WlBuffer {
		match self {
			Self::Dmabuf { slots, .. } => &slots[idx].wl_buf,
			Self::Shm { slots } => &slots[idx].wl_buf,
		}
	}

	fn push_to_pipe(&self, idx: usize, pipe: &GstPipe, pts_hint_ns: Option<u64>) -> Result<(), String> {
		match self {
			Self::Dmabuf { slots, .. } => {
				let bo = &slots[idx].bo;
				pipe.push_dmabuf_with_pts(
					&DmabufFrame {
						width: bo.width,
						height: bo.height,
						fourcc: bo.fourcc,
						modifier: bo.modifier,
						fds: bo.raw_fds(),
						strides: bo.strides.clone(),
						offsets: bo.offsets.clone(),
						sizes: bo.sizes.clone(),
					},
					pts_hint_ns,
				)
			}
			Self::Shm { slots } => {
				let s = &slots[idx];
				pipe.push_shm_with_pts(
					&ShmFrame {
						width: s.width,
						height: s.height,
						fourcc: s.fourcc,
						stride: s.stride,
						data: s.slice(),
					},
					pts_hint_ns,
				)
			}
		}
	}
}

#[derive(Default)]
struct ExtSessionParams {
	width: u32,
	height: u32,
	dmabuf_device: Option<Vec<u8>>,
	dmabuf_formats: HashMap<u32, Vec<u64>>,
	shm_formats: Vec<u32>,
	ready_done: bool,
	stopped: bool,
}

#[derive(Default)]
struct WlrFrameParams {
	shm: Option<(u32, u32, u32, u32)>,     // (wl_shm_fmt, w, h, stride)
	dmabuf: Option<(u32, u32, u32)>,       // (drm_fourcc, w, h)
	buffer_done: bool,
	ready: bool,
	failed: bool,
}

#[derive(Default)]
struct WlState {
	shm: Option<wl_shm::WlShm>,
	linux_dmabuf: Option<zwp_linux_dmabuf_v1::ZwpLinuxDmabufV1>,
	xdg_output_mgr: Option<zxdg_output_manager_v1::ZxdgOutputManagerV1>,
	ext_capture_mgr: Option<ext_image_copy_capture_manager_v1::ExtImageCopyCaptureManagerV1>,
	ext_output_source_mgr:
		Option<ext_output_image_capture_source_manager_v1::ExtOutputImageCaptureSourceManagerV1>,
	wlr_screencopy_mgr: Option<zwlr_screencopy_manager_v1::ZwlrScreencopyManagerV1>,
	outputs: Vec<OutputRec>,

	ext_params: ExtSessionParams,
	ext_frame_ready: bool,
	ext_frame_pts_ns: Option<u64>,
	ext_frame_failed: Option<ext_image_copy_capture_frame_v1::FailureReason>,

	wlr_frame: WlrFrameParams,
}

impl WlState {
	fn bind_xdg_outputs(&mut self, qh: &QueueHandle<Self>) {
		let Some(ref mgr) = self.xdg_output_mgr else {
			return;
		};
		for o in &mut self.outputs {
			if o.xdg.is_none() {
				let xdg = mgr.get_xdg_output(&o.wl, qh, o.global_name);
				o.xdg = Some(xdg);
			}
		}
	}

	/// Order outputs identically to `pulsar_core::displays::list()` (origin `(0, 0)` first).
	fn ordered_outputs(&self) -> Vec<&OutputRec> {
		let mut list: Vec<&OutputRec> = self.outputs.iter().collect();
		list.sort_by_key(|o| (if o.x == 0 && o.y == 0 { 0u8 } else { 1u8 }, o.x, o.y, o.global_name));
		list
	}
}

fn run_wlroots_thread(
	cfg: WlrootsConfig,
	force_legacy: bool,
	encode_ms: Option<EncodeMsFn>,
	stop: Arc<AtomicBool>,
	alive: Arc<AtomicBool>,
	tx: mpsc::SyncSender<Result<(ActiveBackend, Arc<GstPipe>), String>>,
) -> Result<(), String> {
	let conn = match Connection::connect_to_env() {
		Ok(c) => c,
		Err(e) => {
			let msg = format!("Wayland connect_to_env failed: {e}");
			let _ = tx.send(Err(msg.clone()));
			return Err(msg);
		}
	};
	let mut eq: EventQueue<WlState> = conn.new_event_queue();
	let qh = eq.handle();
	let mut st = WlState::default();
	let _reg = conn.display().get_registry(&qh, ());
	if let Err(e) = eq.roundtrip(&mut st) {
		let msg = format!("Wayland initial roundtrip failed: {e}");
		let _ = tx.send(Err(msg.clone()));
		return Err(msg);
	}
	st.bind_xdg_outputs(&qh);
	let _ = eq.roundtrip(&mut st);

	let (chosen_global, output_refresh_mhz) = {
		let ordered = st.ordered_outputs();
		if ordered.is_empty() {
			let msg = "no Wayland wl_output found".to_string();
			let _ = tx.send(Err(msg.clone()));
			return Err(msg);
		}
		let idx = (cfg.display_idx as usize).min(ordered.len() - 1);
		tracing::info!(
			requested = cfg.display_idx,
			picked = idx,
			name = %ordered[idx].name,
			pos = ?(ordered[idx].x, ordered[idx].y),
			refresh_mhz = ordered[idx].refresh_mhz,
			"wlroots: selected Wayland output"
		);
		(ordered[idx].global_name, ordered[idx].refresh_mhz)
	};
	let output = st
		.outputs
		.iter()
		.find(|o| o.global_name == chosen_global)
		.unwrap()
		.wl
		.clone();

	let use_ext = !force_legacy
		&& st.ext_capture_mgr.is_some()
		&& st.ext_output_source_mgr.is_some();
	let use_wlr = st.wlr_screencopy_mgr.is_some();

	if use_ext {
		run_ext_capture(&conn, &mut eq, &qh, &mut st, &output, output_refresh_mhz, cfg, encode_ms, stop, alive, tx)
	} else if use_wlr {
		run_wlr_screencopy(&conn, &mut eq, &qh, &mut st, &output, output_refresh_mhz, cfg, encode_ms, stop, alive, tx)
	} else {
		let msg = "compositor exposes neither ext-image-copy-capture-v1 nor zwlr-screencopy-v1"
			.to_string();
		let _ = tx.send(Err(msg.clone()));
		Err(msg)
	}
}

#[allow(clippy::too_many_arguments)]
fn run_ext_capture(
	conn: &Connection,
	eq: &mut EventQueue<WlState>,
	qh: &QueueHandle<WlState>,
	st: &mut WlState,
	output: &wl_output::WlOutput,
	output_refresh_mhz: i32,
	mut cfg: WlrootsConfig,
	encode_ms: Option<EncodeMsFn>,
	stop: Arc<AtomicBool>,
	alive: Arc<AtomicBool>,
	tx: mpsc::SyncSender<Result<(ActiveBackend, Arc<GstPipe>), String>>,
) -> Result<(), String> {
	let src_mgr = st.ext_output_source_mgr.clone().unwrap();
	let cap_mgr = st.ext_capture_mgr.clone().unwrap();
	let source = src_mgr.create_source(output, qh, ());
	let session = cap_mgr.create_session(
		&source,
		ext_image_copy_capture_manager_v1::Options::PaintCursors,
		qh,
		(),
	);

	// Wait for initial buffer constraints (`Session::Done`).
	let deadline = Instant::now() + Duration::from_secs(3);
	while !st.ext_params.ready_done && !st.ext_params.stopped && !stop.load(Ordering::Relaxed) {
		if Instant::now() >= deadline {
			session.destroy();
			source.destroy();
			let msg = "ext-image-copy-capture timed out waiting for session constraints".to_string();
			let _ = tx.send(Err(msg.clone()));
			return Err(msg);
		}
		dispatch_poll(conn, eq, st, 50)?;
	}
	if st.ext_params.stopped || st.ext_params.width == 0 || st.ext_params.height == 0 {
		session.destroy();
		source.destroy();
		let msg = "ext-image-copy-capture session stopped before constraints arrived".to_string();
		let _ = tx.send(Err(msg.clone()));
		return Err(msg);
	}

	let resolved_node = st
		.ext_params
		.dmabuf_device
		.as_deref()
		.and_then(resolve_render_node_from_dev_t)
		.map(|p| p.to_string_lossy().into_owned())
		.or_else(|| cfg.gst.render_node.clone());
	cfg.gst.render_node = resolved_node.clone();

	let va_formats = if cfg.gst.use_va_zero_copy {
		va_supported_drm_formats(resolved_node.as_deref())
	} else {
		HashSet::new()
	};

	let mut pool = match build_ext_pool(st, qh, resolved_node.as_deref(), cfg.gst.use_va_zero_copy, &va_formats) {
		Ok(p) => p,
		Err(e) => {
			session.destroy();
			source.destroy();
			let _ = tx.send(Err(e.clone()));
			return Err(e);
		}
	};

	let pipe = match GstPipe::start(&cfg.gst, encode_ms) {
		Ok(p) => Arc::new(p),
		Err(e) => {
			session.destroy();
			source.destroy();
			let _ = tx.send(Err(e.clone()));
			return Err(e);
		}
	};

	let _ = tx.send(Ok((ActiveBackend::WlrootsExt, pipe.clone())));

	let mut pacer = FramePacer::new(cfg.gst.fps, output_refresh_mhz);
	let mut slot_idx = 0usize;
	let mut stats_at = Instant::now();
	let mut stats_ready = 0u64;
	let mut stats_pushed = 0u64;
	let mut stats_paced_drops = 0u64;
	let mut stats_enc_base = pipe.frames_encoded();

	let mut cur_frame = submit_ext_frame(&session, &pool, slot_idx, qh, st.ext_params.width, st.ext_params.height);
	let _ = conn.flush();

	while !stop.load(Ordering::Relaxed) && alive.load(Ordering::Relaxed) && pipe.is_alive() {
		if st.ext_params.stopped {
			tracing::warn!("ext-image-copy-capture session stopped by compositor");
			break;
		}
		if st.ext_frame_ready {
			st.ext_frame_ready = false;
			let pts_hint = st.ext_frame_pts_ns.take();
			cur_frame.destroy();
			stats_ready += 1;

			// Re-arm the NEXT capture into the next ring slot and flush to Hyprland BEFORE
			// pushing the completed slot to GStreamer, minimizing vblank turnaround latency.
			let ready_slot = slot_idx;
			slot_idx = (slot_idx + 1) % pool.len();
			cur_frame = submit_ext_frame(&session, &pool, slot_idx, qh, st.ext_params.width, st.ext_params.height);
			let _ = conn.flush();

			if pacer.allow(Instant::now()) {
				if let Err(e) = pool.push_to_pipe(ready_slot, &pipe, pts_hint) {
					tracing::warn!(err = %e, "wlroots ext: push frame failed");
					break;
				}
				stats_pushed += 1;
			} else {
				stats_paced_drops += 1;
			}

			if stats_at.elapsed() >= Duration::from_secs(2) {
				let ms = stats_at.elapsed().as_millis() as u64;
				let enc_now = pipe.frames_encoded();
				tracing::info!(
					window_ms = ms,
					ready_frames = stats_ready,
					pushed_frames = stats_pushed,
					paced_drops = stats_paced_drops,
					encoded_frames = enc_now.saturating_sub(stats_enc_base),
					"wlroots ext capture throughput"
				);
				stats_at = Instant::now();
				stats_ready = 0;
				stats_pushed = 0;
				stats_paced_drops = 0;
				stats_enc_base = enc_now;
			}
			continue;
		}
		if let Some(reason) = st.ext_frame_failed.take() {
			cur_frame.destroy();
			match reason {
				ext_image_copy_capture_frame_v1::FailureReason::BufferConstraints => {
					tracing::info!("wlroots ext: buffer constraints changed, reallocating pool");
					// Wait briefly for refreshed Done if not yet received.
					st.ext_params.ready_done = false;
					let _ = dispatch_poll(conn, eq, st, 100);
					match build_ext_pool(st, qh, cfg.gst.render_node.as_deref(), cfg.gst.use_va_zero_copy, &va_formats) {
						Ok(new_pool) => {
							pool = new_pool;
							slot_idx = 0;
							cur_frame = submit_ext_frame(
								&session,
								&pool,
								slot_idx,
								qh,
								st.ext_params.width,
								st.ext_params.height,
							);
							let _ = conn.flush();
							continue;
						}
						Err(e) => {
							tracing::error!(err = %e, "wlroots ext: pool reallocation failed");
							break;
						}
					}
				}
				ext_image_copy_capture_frame_v1::FailureReason::Stopped => break,
				_ => {
					// Transient failure — retry after a tiny pause.
					std::thread::sleep(Duration::from_millis(8));
					cur_frame = submit_ext_frame(
						&session,
						&pool,
						slot_idx,
						qh,
						st.ext_params.width,
						st.ext_params.height,
					);
					let _ = conn.flush();
					continue;
				}
			}
		}
		if let Err(e) = dispatch_poll(conn, eq, st, 50) {
			tracing::warn!(err = %e, "wlroots ext: Wayland dispatch error");
			break;
		}
	}

	cur_frame.destroy();
	session.destroy();
	source.destroy();
	let _ = conn.flush();
	Ok(())
}

fn submit_ext_frame(
	session: &ext_image_copy_capture_session_v1::ExtImageCopyCaptureSessionV1,
	pool: &BufferPool,
	slot_idx: usize,
	qh: &QueueHandle<WlState>,
	width: u32,
	height: u32,
) -> ext_image_copy_capture_frame_v1::ExtImageCopyCaptureFrameV1 {
	let frame = session.create_frame(qh, ());
	frame.attach_buffer(pool.wl_buffer(slot_idx));
	// Mark the rotated ring-buffer slot as fully damaged so every slot receives a complete copy
	// once the compositor observes source damage (still 0 Hz while screen is static).
	frame.damage_buffer(0, 0, width as i32, height as i32);
	frame.capture();
	frame
}

fn build_ext_pool(
	st: &WlState,
	qh: &QueueHandle<WlState>,
	render_node: Option<&str>,
	use_va_zero_copy: bool,
	va_formats: &HashSet<String>,
) -> Result<BufferPool, String> {
	let w = st.ext_params.width;
	let h = st.ext_params.height;
	if let Some(ref dmabuf) = st.linux_dmabuf {
		if let Some((fourcc, modifiers)) =
			pick_ext_dmabuf_format(&st.ext_params.dmabuf_formats, use_va_zero_copy, va_formats)
		{
			let node = PathBuf::from(render_node.unwrap_or("/dev/dri/renderD128"));
			match build_dmabuf_pool(dmabuf, qh, &node, w, h, fourcc, &modifiers) {
				Ok(pool) => {
					tracing::info!(
						w,
						h,
						fourcc = %drm_fourcc::fourcc_to_str(fourcc),
						node = %node.display(),
						"wlroots ext: allocated 3-slot GBM DMA-BUF zero-copy pool"
					);
					return Ok(pool);
				}
				Err(e) => {
					tracing::warn!(err = %e, "wlroots ext: GBM DMA-BUF pool failed, falling back to wl_shm");
				}
			}
		}
	}
	let shm = st
		.shm
		.as_ref()
		.ok_or_else(|| "neither linux_dmabuf nor wl_shm available".to_string())?;
	let (shm_fmt, drm_fourcc) = pick_shm_format(&st.ext_params.shm_formats);
	let stride = w * 4;
	let mut slots = Vec::with_capacity(POOL_SLOTS);
	for _ in 0..POOL_SLOTS {
		slots.push(ShmSlot::create(shm, qh, w, h, drm_fourcc, shm_fmt, stride)?);
	}
	tracing::info!(w, h, fourcc = %drm_fourcc::fourcc_to_str(drm_fourcc), "wlroots ext: allocated 3-slot wl_shm pool");
	Ok(BufferPool::Shm { slots })
}

fn build_dmabuf_pool(
	dmabuf: &zwp_linux_dmabuf_v1::ZwpLinuxDmabufV1,
	qh: &QueueHandle<WlState>,
	render_node: &std::path::Path,
	width: u32,
	height: u32,
	fourcc: u32,
	modifiers: &[u64],
) -> Result<BufferPool, String> {
	let gbm = GbmDevice::open(render_node)?;
	let mut slots = Vec::with_capacity(POOL_SLOTS);
	for _ in 0..POOL_SLOTS {
		let bo = if modifiers.is_empty() || modifiers == [DRM_FORMAT_MOD_LINEAR] {
			gbm.alloc_linear(width, height, fourcc)?
		} else {
			gbm.alloc_with_modifiers(width, height, fourcc, modifiers)?
		};
		let params = dmabuf.create_params(qh, ());
		let mod_hi = (bo.modifier >> 32) as u32;
		let mod_lo = (bo.modifier & 0xffff_ffff) as u32;
		for plane in 0..bo.fds.len() {
			params.add(
				bo.fds[plane].as_fd(),
				plane as u32,
				bo.offsets[plane],
				bo.strides[plane],
				mod_hi,
				mod_lo,
			);
		}
		let wl_buf = params.create_immed(
			width as i32,
			height as i32,
			fourcc,
			zwp_linux_buffer_params_v1::Flags::empty(),
			qh,
			(),
		);
		params.destroy();
		slots.push(DmaSlot { bo, wl_buf });
	}
	Ok(BufferPool::Dmabuf { slots, _gbm: gbm })
}

fn pick_ext_dmabuf_format(
	offered: &HashMap<u32, Vec<u64>>,
	use_va_zero_copy: bool,
	va_formats: &HashSet<String>,
) -> Option<(u32, Vec<u64>)> {
	let preferred = [
		DRM_FORMAT_ARGB8888,
		DRM_FORMAT_XRGB8888,
		DRM_FORMAT_ABGR8888,
		DRM_FORMAT_XBGR8888,
	];
	if use_va_zero_copy && !va_formats.is_empty() {
		// Pass 1: exact (fourcc, modifier) intersection with vapostproc's DMA_DRM caps.
		for &fmt in &preferred {
			if let Some(mods) = offered.get(&fmt) {
				let matched: Vec<u64> = mods
					.iter()
					.copied()
					.filter(|&m| {
						let s = gst_drm_format_string(fmt, m);
						if va_formats.contains(&s) {
							return true;
						}
						va_dma_drm_alias(fmt)
							.is_some_and(|a| va_formats.contains(&gst_drm_format_string(a, m)))
					})
					.collect();
				if !matched.is_empty() {
					return Some((fmt, matched));
				}
			}
		}
	}
	// Pass 2: linear modifier (works for both VA and CPU-mapped/linear fallback).
	for &fmt in &preferred {
		if let Some(mods) = offered.get(&fmt) {
			if mods.contains(&DRM_FORMAT_MOD_LINEAR) || mods.contains(&DRM_FORMAT_MOD_INVALID) {
				return Some((fmt, vec![DRM_FORMAT_MOD_LINEAR]));
			}
		}
	}
	// Pass 3: if VA zero-copy, let GBM try any offered modifier.
	if use_va_zero_copy {
		for &fmt in &preferred {
			if let Some(mods) = offered.get(&fmt) {
				if !mods.is_empty() {
					return Some((fmt, mods.clone()));
				}
			}
		}
	}
	None
}

/// Extract DRM modifiers supported by `vapostproc` for `fourcc` (or its opaque alias),
/// falling back to linear (`0`) when none are advertised or VA zero-copy is off.
fn va_modifiers_for_fourcc(fourcc: u32, use_va: bool, va_formats: &HashSet<String>) -> Vec<u64> {
	if !use_va || va_formats.is_empty() {
		return vec![DRM_FORMAT_MOD_LINEAR];
	}
	let mut prefixes = vec![format!("{}:0x", drm_fourcc::fourcc_to_str(fourcc))];
	if let Some(alias) = va_dma_drm_alias(fourcc) {
		prefixes.push(format!("{}:0x", drm_fourcc::fourcc_to_str(alias)));
	}
	let mut mods = Vec::new();
	for entry in va_formats {
		for p in &prefixes {
			if let Some(hex) = entry.strip_prefix(p.as_str()) {
				if let Ok(m) = u64::from_str_radix(hex, 16) {
					if !mods.contains(&m) {
						mods.push(m);
					}
				}
			}
		}
	}
	if mods.is_empty() {
		mods.push(DRM_FORMAT_MOD_LINEAR);
	}
	mods
}

fn pick_shm_format(offered: &[u32]) -> (wl_shm::Format, u32) {
	for &raw in offered {
		let drm = wl_shm_to_drm_fourcc(raw);
		if drm == DRM_FORMAT_XRGB8888 {
			return (wl_shm::Format::Xrgb8888, DRM_FORMAT_XRGB8888);
		}
		if drm == DRM_FORMAT_ARGB8888 {
			return (wl_shm::Format::Argb8888, DRM_FORMAT_ARGB8888);
		}
	}
	(wl_shm::Format::Xrgb8888, DRM_FORMAT_XRGB8888)
}

#[allow(clippy::too_many_arguments)]
fn run_wlr_screencopy(
	conn: &Connection,
	eq: &mut EventQueue<WlState>,
	qh: &QueueHandle<WlState>,
	st: &mut WlState,
	output: &wl_output::WlOutput,
	output_refresh_mhz: i32,
	cfg: WlrootsConfig,
	encode_ms: Option<EncodeMsFn>,
	stop: Arc<AtomicBool>,
	alive: Arc<AtomicBool>,
	tx: mpsc::SyncSender<Result<(ActiveBackend, Arc<GstPipe>), String>>,
) -> Result<(), String> {
	let mgr = st.wlr_screencopy_mgr.clone().unwrap();
	let pipe = match GstPipe::start(&cfg.gst, encode_ms) {
		Ok(p) => Arc::new(p),
		Err(e) => {
			let _ = tx.send(Err(e.clone()));
			return Err(e);
		}
	};
	let _ = tx.send(Ok((ActiveBackend::WlrootsScreencopy, pipe.clone())));

	let va_formats = if cfg.gst.use_va_zero_copy {
		va_supported_drm_formats(cfg.gst.render_node.as_deref())
	} else {
		HashSet::new()
	};
	let mut pacer = FramePacer::new(cfg.gst.fps, output_refresh_mhz);
	let mut pool: Option<(u32, u32, u32, BufferPool)> = None;
	let mut dmabuf_disabled = false;
	let mut slot_idx = 0usize;
	let mut first_frame = true;

	while !stop.load(Ordering::Relaxed) && alive.load(Ordering::Relaxed) && pipe.is_alive() {
		st.wlr_frame = WlrFrameParams::default();
		let frame = mgr.capture_output(1 /* overlay_cursor */, output, qh, ());
		let _ = conn.flush();

		// Wait for BufferDone.
		let deadline = Instant::now() + Duration::from_secs(2);
		while !st.wlr_frame.buffer_done && !st.wlr_frame.failed && !stop.load(Ordering::Relaxed) {
			if Instant::now() >= deadline {
				frame.destroy();
				return Err("zwlr_screencopy timed out waiting for buffer_done".into());
			}
			dispatch_poll(conn, eq, st, 50)?;
		}
		if stop.load(Ordering::Relaxed) || st.wlr_frame.failed {
			frame.destroy();
			if st.wlr_frame.failed {
				std::thread::sleep(Duration::from_millis(8));
				continue;
			}
			break;
		}

		// Ensure buffer pool matches current dimensions/format.
		let wanted = if let (false, Some(dmabuf), Some((fmt, w, h))) =
			(dmabuf_disabled, st.linux_dmabuf.as_ref(), st.wlr_frame.dmabuf)
		{
			let need_rebuild = pool
				.as_ref()
				.map_or(true, |(pw, ph, pf, _)| *pw != w || *ph != h || *pf != fmt);
			if need_rebuild {
				let node = PathBuf::from(cfg.gst.render_node.as_deref().unwrap_or("/dev/dri/renderD128"));
				let mods = va_modifiers_for_fourcc(fmt, cfg.gst.use_va_zero_copy, &va_formats);
				if let Ok(p) = build_dmabuf_pool(dmabuf, qh, &node, w, h, fmt, &mods) {
					pool = Some((w, h, fmt, p));
					slot_idx = 0;
				} else {
					dmabuf_disabled = true;
				}
			}
			pool.is_some() && !dmabuf_disabled
		} else {
			false
		};

		if !wanted {
			let Some((shm_raw, w, h, stride)) = st.wlr_frame.shm else {
				frame.destroy();
				return Err("zwlr_screencopy offered neither dmabuf nor shm".into());
			};
			let drm_fmt = wl_shm_to_drm_fourcc(shm_raw);
			let need_rebuild = pool
				.as_ref()
				.map_or(true, |(pw, ph, pf, _)| *pw != w || *ph != h || *pf != drm_fmt);
			if need_rebuild {
				let shm = st
					.shm
					.as_ref()
					.ok_or_else(|| "wl_shm missing for zwlr_screencopy".to_string())?;
				let wl_fmt = if drm_fmt == DRM_FORMAT_ARGB8888 {
					wl_shm::Format::Argb8888
				} else {
					wl_shm::Format::Xrgb8888
				};
				let mut slots = Vec::with_capacity(POOL_SLOTS);
				for _ in 0..POOL_SLOTS {
					slots.push(ShmSlot::create(shm, qh, w, h, drm_fmt, wl_fmt, stride)?);
				}
				pool = Some((w, h, drm_fmt, BufferPool::Shm { slots }));
				slot_idx = 0;
			}
		}

		let (_, _, _, ref p) = pool.as_ref().unwrap();
		if first_frame {
			frame.copy(p.wl_buffer(slot_idx));
			first_frame = false;
		} else {
			frame.copy_with_damage(p.wl_buffer(slot_idx));
		}
		let _ = conn.flush();

		while !st.wlr_frame.ready && !st.wlr_frame.failed && !stop.load(Ordering::Relaxed) && pipe.is_alive() {
			dispatch_poll(conn, eq, st, 50)?;
		}
		frame.destroy();

		if st.wlr_frame.failed {
			if matches!(pool.as_ref().map(|p| &p.3), Some(BufferPool::Dmabuf { .. })) {
				tracing::warn!("zwlr_screencopy: DMA-BUF copy failed, falling back to wl_shm");
				dmabuf_disabled = true;
				pool = None;
				first_frame = true;
				continue;
			}
		}
		if st.wlr_frame.ready {
			if pacer.allow(Instant::now()) {
				let (_, _, _, ref p) = pool.as_ref().unwrap();
				if let Err(e) = p.push_to_pipe(slot_idx, &pipe, None) {
					tracing::warn!(err = %e, "zwlr_screencopy push failed");
					break;
				}
			}
			let len = pool.as_ref().unwrap().3.len();
			slot_idx = (slot_idx + 1) % len;
		}
	}

	let _ = conn.flush();
	Ok(())
}

/// Phase-accumulating frame pacer that NEVER drops compositor vblanks when the requested
/// `target_fps` matches or exceeds the monitor's refresh rate (e.g. 120 FPS on a 120.213 Hz
/// panel), and absorbs ±2 ms Wayland arrival jitter when down-pacing (e.g. 60 FPS on 120 Hz).
pub(crate) struct FramePacer {
	interval: Option<Duration>,
	next_due: Option<Instant>,
}

impl FramePacer {
	pub(crate) fn new(target_fps: u32, output_refresh_mhz: i32) -> Self {
		let target_mhz = (target_fps.max(1) as i64) * 1000;
		// When target_fps is at or above the panel's refresh rate (within 3 Hz), the compositor's
		// own vblank cadence IS the pacer — never drop frames due to inter-frame arrival jitter.
		if output_refresh_mhz <= 0 || target_mhz + 3000 >= output_refresh_mhz as i64 {
			return Self {
				interval: None,
				next_due: None,
			};
		}
		Self {
			interval: Some(Duration::from_nanos(1_000_000_000u64 / target_fps.max(1) as u64)),
			next_due: None,
		}
	}

	pub(crate) fn allow(&mut self, now: Instant) -> bool {
		let Some(interval) = self.interval else {
			return true;
		};
		// 2 ms early-arrival tolerance prevents jittery drops right before a phase tick.
		let slack = Duration::from_millis(2);
		match self.next_due {
			None => {
				self.next_due = Some(now + interval);
				true
			}
			Some(due) if now + slack >= due => {
				let next = due + interval;
				self.next_due = Some(if next < now { now + interval } else { next });
				true
			}
			Some(_) => false,
		}
	}
}

fn dispatch_poll(
	conn: &Connection,
	eq: &mut EventQueue<WlState>,
	st: &mut WlState,
	timeout_ms: i32,
) -> Result<(), String> {
	eq.dispatch_pending(st)
		.map_err(|e| format!("dispatch_pending: {e}"))?;
	let _ = conn.flush();
	if let Some(guard) = eq.prepare_read() {
		let fd = guard.connection_fd().as_raw_fd();
		let mut pfd = libc::pollfd {
			fd,
			events: libc::POLLIN,
			revents: 0,
		};
		let rc = unsafe { libc::poll(&mut pfd, 1, timeout_ms) };
		if rc > 0 {
			guard.read().map_err(|e| format!("wayland read: {e}"))?;
		} else {
			drop(guard);
		}
	}
	eq.dispatch_pending(st)
		.map_err(|e| format!("dispatch_pending(after): {e}"))?;
	Ok(())
}

// --- Wayland Dispatch implementations ---

impl Dispatch<wl_registry::WlRegistry, ()> for WlState {
	fn event(
		state: &mut Self,
		reg: &wl_registry::WlRegistry,
		event: wl_registry::Event,
		_: &(),
		_: &Connection,
		qh: &QueueHandle<Self>,
	) {
		if let wl_registry::Event::Global { name, interface, version } = event {
			match interface.as_str() {
				"wl_shm" => {
					state.shm = Some(reg.bind::<wl_shm::WlShm, _, _>(name, version.min(1), qh, ()));
				}
				"zwp_linux_dmabuf_v1" => {
					state.linux_dmabuf = Some(reg.bind::<zwp_linux_dmabuf_v1::ZwpLinuxDmabufV1, _, _>(
						name,
						version.min(4),
						qh,
						(),
					));
				}
				"zxdg_output_manager_v1" => {
					state.xdg_output_mgr = Some(
						reg.bind::<zxdg_output_manager_v1::ZxdgOutputManagerV1, _, _>(
							name,
							version.min(3),
							qh,
							(),
						),
					);
				}
				"ext_image_copy_capture_manager_v1" => {
					state.ext_capture_mgr = Some(
						reg.bind::<ext_image_copy_capture_manager_v1::ExtImageCopyCaptureManagerV1, _, _>(
							name,
							version.min(1),
							qh,
							(),
						),
					);
				}
				"ext_output_image_capture_source_manager_v1" => {
					state.ext_output_source_mgr = Some(
						reg.bind::<ext_output_image_capture_source_manager_v1::ExtOutputImageCaptureSourceManagerV1, _, _>(
							name,
							version.min(1),
							qh,
							(),
						),
					);
				}
				"zwlr_screencopy_manager_v1" if version >= 3 => {
					state.wlr_screencopy_mgr = Some(
						reg.bind::<zwlr_screencopy_manager_v1::ZwlrScreencopyManagerV1, _, _>(
							name,
							3,
							qh,
							(),
						),
					);
				}
				"wl_output" => {
					let wl = reg.bind::<wl_output::WlOutput, _, _>(name, version.min(4), qh, name);
					state.outputs.push(OutputRec {
						global_name: name,
						wl,
						xdg: None,
						name: String::new(),
						x: 0,
						y: 0,
						width: 0,
						height: 0,
						refresh_mhz: 0,
					});
				}
				_ => {}
			}
		}
	}
}

impl Dispatch<wl_output::WlOutput, u32> for WlState {
	fn event(
		state: &mut Self,
		_: &wl_output::WlOutput,
		event: wl_output::Event,
		global_name: &u32,
		_: &Connection,
		_: &QueueHandle<Self>,
	) {
		let Some(o) = state.outputs.iter_mut().find(|o| o.global_name == *global_name) else {
			return;
		};
		match event {
			wl_output::Event::Name { name } => {
				if o.name.is_empty() {
					o.name = name;
				}
			}
			wl_output::Event::Mode { flags, width, height, refresh } => {
				if let WEnum::Value(f) = flags {
					if f.contains(wl_output::Mode::Current) {
						o.width = width;
						o.height = height;
						o.refresh_mhz = refresh;
					}
				}
			}
			_ => {}
		}
	}
}

impl Dispatch<zxdg_output_v1::ZxdgOutputV1, u32> for WlState {
	fn event(
		state: &mut Self,
		_: &zxdg_output_v1::ZxdgOutputV1,
		event: zxdg_output_v1::Event,
		global_name: &u32,
		_: &Connection,
		_: &QueueHandle<Self>,
	) {
		let Some(o) = state.outputs.iter_mut().find(|o| o.global_name == *global_name) else {
			return;
		};
		match event {
			zxdg_output_v1::Event::Name { name } => o.name = name,
			zxdg_output_v1::Event::LogicalPosition { x, y } => {
				o.x = x;
				o.y = y;
			}
			_ => {}
		}
	}
}

impl Dispatch<ext_image_copy_capture_session_v1::ExtImageCopyCaptureSessionV1, ()> for WlState {
	fn event(
		state: &mut Self,
		_: &ext_image_copy_capture_session_v1::ExtImageCopyCaptureSessionV1,
		event: ext_image_copy_capture_session_v1::Event,
		_: &(),
		_: &Connection,
		_: &QueueHandle<Self>,
	) {
		use ext_image_copy_capture_session_v1::Event;
		match event {
			Event::BufferSize { width, height } => {
				state.ext_params.width = width;
				state.ext_params.height = height;
			}
			Event::ShmFormat { format } => {
				let raw = match format {
					WEnum::Value(f) => f as u32,
					WEnum::Unknown(v) => v,
				};
				state.ext_params.shm_formats.push(raw);
			}
			Event::DmabufDevice { device } => {
				state.ext_params.dmabuf_device = Some(device);
			}
			Event::DmabufFormat { format, modifiers } => {
				let entry = state.ext_params.dmabuf_formats.entry(format).or_default();
				for chunk in modifiers.chunks_exact(8) {
					entry.push(u64::from_ne_bytes(chunk.try_into().unwrap()));
				}
			}
			Event::Done => {
				state.ext_params.ready_done = true;
			}
			Event::Stopped => {
				state.ext_params.stopped = true;
			}
			_ => {}
		}
	}
}

impl Dispatch<ext_image_copy_capture_frame_v1::ExtImageCopyCaptureFrameV1, ()> for WlState {
	fn event(
		state: &mut Self,
		_: &ext_image_copy_capture_frame_v1::ExtImageCopyCaptureFrameV1,
		event: ext_image_copy_capture_frame_v1::Event,
		_: &(),
		_: &Connection,
		_: &QueueHandle<Self>,
	) {
		use ext_image_copy_capture_frame_v1::Event;
		match event {
			Event::PresentationTime { tv_sec_hi, tv_sec_lo, tv_nsec } => {
				let sec = ((tv_sec_hi as u64) << 32) | (tv_sec_lo as u64);
				state.ext_frame_pts_ns = Some(
					sec.saturating_mul(1_000_000_000)
						.saturating_add(tv_nsec as u64),
				);
			}
			Event::Ready => state.ext_frame_ready = true,
			Event::Failed { reason } => {
				state.ext_frame_pts_ns = None;
				state.ext_frame_failed = match reason {
					WEnum::Value(r) => Some(r),
					WEnum::Unknown(_) => Some(ext_image_copy_capture_frame_v1::FailureReason::Unknown),
				};
			}
			_ => {}
		}
	}
}

impl Dispatch<zwlr_screencopy_frame_v1::ZwlrScreencopyFrameV1, ()> for WlState {
	fn event(
		state: &mut Self,
		_: &zwlr_screencopy_frame_v1::ZwlrScreencopyFrameV1,
		event: zwlr_screencopy_frame_v1::Event,
		_: &(),
		_: &Connection,
		_: &QueueHandle<Self>,
	) {
		use zwlr_screencopy_frame_v1::Event;
		match event {
			Event::Buffer { format, width, height, stride } => {
				let raw = match format {
					WEnum::Value(f) => f as u32,
					WEnum::Unknown(v) => v,
				};
				state.wlr_frame.shm = Some((raw, width, height, stride));
			}
			Event::LinuxDmabuf { format, width, height } => {
				state.wlr_frame.dmabuf = Some((format, width, height));
			}
			Event::BufferDone => {
				state.wlr_frame.buffer_done = true;
			}
			Event::Ready { .. } => {
				state.wlr_frame.ready = true;
			}
			Event::Failed => {
				state.wlr_frame.failed = true;
			}
			_ => {}
		}
	}
}

wayland_client::delegate_noop!(WlState: ignore wl_shm::WlShm);
wayland_client::delegate_noop!(WlState: ignore wl_shm_pool::WlShmPool);
wayland_client::delegate_noop!(WlState: ignore wl_buffer::WlBuffer);
wayland_client::delegate_noop!(WlState: ignore zwp_linux_dmabuf_v1::ZwpLinuxDmabufV1);
wayland_client::delegate_noop!(WlState: ignore zwp_linux_buffer_params_v1::ZwpLinuxBufferParamsV1);
wayland_client::delegate_noop!(WlState: ignore zxdg_output_manager_v1::ZxdgOutputManagerV1);
wayland_client::delegate_noop!(WlState: ignore ext_image_copy_capture_manager_v1::ExtImageCopyCaptureManagerV1);
wayland_client::delegate_noop!(WlState: ignore ext_output_image_capture_source_manager_v1::ExtOutputImageCaptureSourceManagerV1);
wayland_client::delegate_noop!(WlState: ignore ext_image_capture_source_v1::ExtImageCaptureSourceV1);
wayland_client::delegate_noop!(WlState: ignore zwlr_screencopy_manager_v1::ZwlrScreencopyManagerV1);

#[cfg(test)]
mod tests {
	use super::*;
	use crate::gst_pipe::{ensure_gst_init, PipeSink};
	use gstreamer as gst;

	#[test]
	fn pacing_never_drops_jittery_120_213hz_frames() {
		let mut pacer = FramePacer::new(120, 120_213);
		let t0 = Instant::now();
		// Even with heavy jitter (7.0 ms gap), 120 FPS on 120.213 Hz must allow every vblank.
		assert!(pacer.allow(t0));
		assert!(pacer.allow(t0 + Duration::from_micros(7_000)));
		assert!(pacer.allow(t0 + Duration::from_micros(15_000)));

		// Down-pacing 60 FPS on a 120.213 Hz panel drops every other vblank cleanly.
		let mut p60 = FramePacer::new(60, 120_213);
		assert!(p60.allow(t0));
		assert!(!p60.allow(t0 + Duration::from_micros(8_318)));
		assert!(p60.allow(t0 + Duration::from_micros(16_636)));
	}

	#[test]
	fn live_hyprland_wlroots_ext_and_legacy_zero_copy_capture() {
		if std::env::var_os("WAYLAND_DISPLAY").is_none() {
			return;
		}
		let probe = probe_wlroots();
		println!("wlroots probe: {probe:?}");
		if !probe.available {
			return;
		}
		ensure_gst_init().unwrap();
		let (use_va, frag) = if gst::ElementFactory::find("vah265lpenc").is_some()
			&& gst::ElementFactory::find("vapostproc").is_some()
		{
			(
				true,
				"vah265lpenc rate-control=cbr bitrate=12000 target-usage=7 b-frames=0 key-int-max=600"
					.to_string(),
			)
		} else {
			(
				false,
				"x264enc tune=zerolatency speed-preset=ultrafast bitrate=4000 key-int-max=600"
					.to_string(),
			)
		};

		// Test primary path (`ext-image-copy-capture-v1` on Hyprland).
		if probe.has_ext_capture {
			let cap = start_wlroots(
				WlrootsConfig {
					display_idx: 0,
					gst: GstPipeConfig {
						fps: 120,
						scale_size: None,
						encoder_fragment: frag.clone(),
						use_va_zero_copy: use_va,
						render_node: None,
						cursor_composite: false,
						sink: PipeSink::TestAppSink,
					},
					force_legacy_screencopy: false,
				},
				None,
				Duration::from_secs(5),
			)
			.expect("start_wlroots ext-image-copy-capture");
			assert_eq!(cap.backend, ActiveBackend::WlrootsExt);
			let first = cap
				.pipe
				.pull_test_sample(Duration::from_secs(3))
				.expect("ext-image-copy-capture must emit an initial encoded frame");
			println!("wlroots ext first encoded frame: {} bytes (key={})", first.size, first.is_keyframe);
			assert!(first.size > 0);
			assert!(cap.pipe.set_bitrate(15_000));
			assert!(cap.pipe.request_keyframe());
			assert!(cap.is_alive());
			cap.stop();
		}

		// Also verify legacy `zwlr_screencopy_manager_v1` fallback on the same compositor.
		if probe.has_wlr_screencopy {
			let cap = start_wlroots(
				WlrootsConfig {
					display_idx: 0,
					gst: GstPipeConfig {
						fps: 120,
						scale_size: None,
						encoder_fragment: frag,
						use_va_zero_copy: use_va,
						render_node: None,
						cursor_composite: false,
						sink: PipeSink::TestAppSink,
					},
					force_legacy_screencopy: true,
				},
				None,
				Duration::from_secs(5),
			)
			.expect("start_wlroots zwlr_screencopy");
			assert_eq!(cap.backend, ActiveBackend::WlrootsScreencopy);
			let first = cap
				.pipe
				.pull_test_sample(Duration::from_secs(3))
				.expect("zwlr_screencopy must emit an initial encoded frame");
			println!(
				"wlroots legacy screencopy first encoded frame: {} bytes (key={})",
				first.size, first.is_keyframe
			);
			assert!(first.size > 0);
			assert!(cap.is_alive());
			cap.stop();
		}
	}
}
