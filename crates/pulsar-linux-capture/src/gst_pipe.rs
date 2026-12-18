//! Shared in-process GStreamer `appsrc` pipeline for wlroots and KMS capture.
//!
//! Accepts either zero-copy DMA-BUF fds (`memory:DMABuf`) or system-memory SHM frames,
//! runs hardware VA-API color conversion / scaling (`vapostproc` or `vacompositor` for KMS
//! cursor blending), encodes with Pulsar's validated GStreamer encoder (`vah265lpenc`,
//! `vah264lpenc`, `vah265enc`, `nvh265enc`, `x264enc`, etc.), and packets RTP to UDP.
//!
//! Frame pacing follows the benchmarked Way 3 model:
//! - `appsrc` caps ALWAYS declare `framerate=eff_fps/1` (never `0/1`, which causes 4× CBR
//!   overshoot on Intel `vah265lpenc`).
//! - Pure damage-driven (0 Hz idle) with instant cached-frame re-push on `request_keyframe()`.

#![cfg(target_os = "linux")]

use std::collections::HashSet;
use std::os::fd::RawFd;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

use gstreamer as gst;
use gstreamer::prelude::*;
use gstreamer_allocators as gst_alloc;
use gstreamer_allocators::DmaBufAllocatorExtManual;
use gstreamer_app as gst_app;
use gstreamer_video as gst_video;

use crate::drm_fourcc::{
	fourcc_to_gst_video_format, gst_drm_format_string, va_dma_drm_alias, DRM_FORMAT_MOD_INVALID,
	DRM_FORMAT_MOD_LINEAR,
};

static GST_INIT: OnceLock<Result<(), String>> = OnceLock::new();

pub fn ensure_gst_init() -> Result<(), String> {
	GST_INIT
		.get_or_init(|| gst::init().map_err(|e| format!("gst::init failed: {e}")))
		.clone()
}

/// Optional encode-time callback (ms per encoded frame, reported ~1 Hz).
pub type EncodeMsFn = Box<dyn Fn(f32) + Send + Sync + 'static>;

/// Where the encoded stream goes: UDP RTP in production, or in-memory `appsink` in self-tests.
#[derive(Clone, Debug)]
pub enum PipeSink {
	Udp { host: String, port: u16 },
	/// Test-only: replaces `udpsink` with an internal `appsink` so self-tests can inspect
	/// encoded buffers, IDR flags, sizes, and frame counts directly.
	TestAppSink,
}

#[derive(Clone, Debug)]
pub struct GstPipeConfig {
	/// Target encoded framerate (declared in `appsrc` caps `framerate=fps/1`).
	pub fps: u32,
	/// Optional output resolution scaling (None = keep capture native size).
	pub scale_size: Option<(u32, u32)>,
	/// Encoder + payloader fragment from `pulsar_core::pipeline::gst::encoder_fragment_with`
	/// (already rewritten to `vah265lpenc`/`vah264lpenc` if applicable).
	pub encoder_fragment: String,
	/// Enable `vapostproc` / `vacompositor` zero-copy `VAMemory` path.
	pub use_va_zero_copy: bool,
	/// Optional DRM render node path (e.g. `"/dev/dri/renderD128"`) for multi-GPU VA matching.
	pub render_node: Option<String>,
	/// Enable a secondary `appsrc` cursor pad composited onto the video (`vacompositor` /
	/// `compositor`) for KMS when the client does not draw `cursor_external`.
	pub cursor_composite: bool,
	pub sink: PipeSink,
}

/// Describes a DMA-BUF frame to push into [`GstPipe`].
#[derive(Clone, Debug)]
pub struct DmabufFrame {
	pub width: u32,
	pub height: u32,
	pub fourcc: u32,
	pub modifier: u64,
	/// Plane file descriptors (duplicated internally; caller keeps ownership).
	pub fds: Vec<RawFd>,
	pub strides: Vec<u32>,
	pub offsets: Vec<u32>,
	/// Total byte size for each plane fd (falls back to `stride * height` if 0).
	pub sizes: Vec<usize>,
}

/// Describes a CPU-memory (e.g. `wl_shm` or linear mmap) frame to push into [`GstPipe`].
#[derive(Clone, Debug)]
pub struct ShmFrame<'a> {
	pub width: u32,
	pub height: u32,
	pub fourcc: u32,
	pub stride: u32,
	pub data: &'a [u8],
}

/// Cursor bitmap + position update for hardware/software compositing (`cursor_composite = true`).
#[derive(Clone, Debug)]
pub struct CursorOverlay {
	pub visible: bool,
	pub x: i32,
	pub y: i32,
	/// When `Some`, updates the cached RGBA8888 (straight or premultiplied BGRA) cursor pixels.
	pub bitmap: Option<CursorBitmap>,
}

#[derive(Clone, Debug)]
pub struct CursorBitmap {
	pub width: u32,
	pub height: u32,
	/// Raw BGRA8888 bytes (`width * height * 4`).
	pub bgra: Vec<u8>,
}

/// Encoded packet summary returned by [`GstPipe::pull_test_sample`].
#[derive(Clone, Debug)]
pub struct TestSample {
	pub size: usize,
	pub is_keyframe: bool,
	pub pts_ns: u64,
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct ActiveCapsKey {
	width: u32,
	height: u32,
	fourcc: u32,
	modifier: u64,
	dmabuf: bool,
}

struct CachedCursor {
	visible: bool,
	x: i32,
	y: i32,
	width: u32,
	height: u32,
	buf: gst::Buffer,
	caps_applied: bool,
}

struct PushState {
	active_caps: Option<ActiveCapsKey>,
	last_buf: Option<gst::Buffer>,
	last_push_at: Option<Instant>,
	pts_origin_ns: Option<u64>,
	last_pts_ns: u64,
	cursor: CachedCursor,
}

/// Resolve the GStreamer VA element name for a given render node (e.g. `vapostproc` vs
/// `varenderD129postproc`). Falls back to the default `va<suffix>` when no per-node factory exists.
pub fn va_element_for_node(render_node: Option<&str>, suffix: &str) -> String {
	if let Some(node) = render_node {
		if let Some(base) = node.rsplit('/').next() {
			if base.starts_with("renderD") && base != "renderD128" {
				let cand = format!("va{base}{suffix}");
				if gst::ElementFactory::find(&cand).is_some() {
					return cand;
				}
			}
		}
	}
	format!("va{suffix}")
}

/// Query the set of `drm-format` strings advertised on `vapostproc`'s `memory:DMABuf` sink pad
/// (e.g. `"AR24:0x0100000000000002"`, `"AB24:0x0100000000000002"`, `"XB24"`).
pub fn va_supported_drm_formats(render_node: Option<&str>) -> HashSet<String> {
	let mut out = HashSet::new();
	if ensure_gst_init().is_err() {
		return out;
	}
	let elem_name = va_element_for_node(render_node, "postproc");
	let Some(factory) = gst::ElementFactory::find(&elem_name) else {
		return out;
	};
	for tpl in factory.static_pad_templates() {
		if tpl.direction() != gst::PadDirection::Sink {
			continue;
		}
		let caps = tpl.caps();
		for i in 0..caps.size() {
			let Some(feats) = caps.features(i) else { continue };
			if !feats.contains("memory:DMABuf") {
				continue;
			}
			let Some(s) = caps.structure(i) else { continue };
			if s.get::<&str>("format").ok() != Some("DMA_DRM") {
				continue;
			}
			if let Ok(single) = s.get::<&str>("drm-format") {
				out.insert(single.to_string());
			} else if let Ok(list) = s.get::<gst::List>("drm-format") {
				for val in list.iter() {
					if let Ok(fmt) = val.get::<&str>() {
						out.insert(fmt.to_string());
					}
				}
			}
		}
	}
	out
}

/// Rewrite encoder element names inside a GStreamer fragment to match a non-default render node
/// (e.g. `vah265lpenc` -> `varenderD129h265lpenc`) if that factory exists.
fn adapt_encoder_fragment_for_node(fragment: &str, render_node: Option<&str>) -> String {
	let Some(node) = render_node else {
		return fragment.to_string();
	};
	let Some(base) = node.rsplit('/').next() else {
		return fragment.to_string();
	};
	if !base.starts_with("renderD") || base == "renderD128" {
		return fragment.to_string();
	}
	for suffix in ["h265lpenc", "h264lpenc", "h265enc", "h264enc", "av1enc"] {
		let orig = format!("va{suffix}");
		if fragment.contains(&orig) {
			let cand = format!("va{base}{suffix}");
			if gst::ElementFactory::find(&cand).is_some() {
				return fragment.replacen(&orig, &cand, 1);
			}
		}
	}
	fragment.to_string()
}

/// Expand short 1 s `key-int-max=<fps>` in Pulsar's default GStreamer encoder fragments to an
/// ~8.5–10 s safety GOP (`(fps * 10).min(1024)` — `1024` is the GStreamer `va*` encoder property
/// ceiling) for in-process pipelines that already support live `request_keyframe()` on NACK and
/// the 500 ms `short_gop` timer. Eliminates the 1 Hz ~21 ms IDR pacer stall on 120 Hz streams.
pub(crate) fn expand_key_int_max(fragment: &str, fps: u32) -> String {
	const VA_MAX_KEY_INT: u32 = 1024;
	let target_gop = fps.max(1).saturating_mul(10).min(VA_MAX_KEY_INT);
	let mut out = String::with_capacity(fragment.len() + 8);
	let mut rest = fragment;
	while let Some(pos) = rest.find("key-int-max=") {
		out.push_str(&rest[..pos]);
		let after_key = &rest[pos + "key-int-max=".len()..];
		let num_len = after_key
			.bytes()
			.take_while(|b| b.is_ascii_digit())
			.count();
		if num_len > 0 {
			if let Ok(val) = after_key[..num_len].parse::<u32>() {
				let chosen = val.max(target_gop).min(VA_MAX_KEY_INT);
				out.push_str(&format!("key-int-max={chosen}"));
			} else {
				out.push_str(&rest[pos..pos + "key-int-max=".len() + num_len]);
			}
			rest = &after_key[num_len..];
		} else {
			out.push_str("key-int-max=");
			rest = after_key;
		}
	}
	out.push_str(rest);
	out
}

/// Live in-process GStreamer `appsrc` pipeline handle.
pub struct GstPipe {
	pipeline: gst::Pipeline,
	src: gst_app::AppSrc,
	cursor_src: Option<gst_app::AppSrc>,
	cursor_pad: Option<gst::Pad>,
	encoder: Option<gst::Element>,
	test_sink: Option<gst_app::AppSink>,
	dmabuf_alloc: gst_alloc::DmaBufAllocator,
	va_drm_formats: HashSet<String>,
	use_va_zero_copy: bool,
	fps: u32,
	started_at: Instant,
	alive: Arc<AtomicBool>,
	frames_encoded: Arc<AtomicU64>,
	short_gop: Arc<AtomicBool>,
	push_state: Arc<Mutex<PushState>>,
	stop_flag: Arc<AtomicBool>,
	bus_thread: Option<std::thread::JoinHandle<()>>,
	gop_thread: Option<std::thread::JoinHandle<()>>,
}

impl GstPipe {
	pub fn start(cfg: &GstPipeConfig, encode_ms: Option<EncodeMsFn>) -> Result<Self, String> {
		ensure_gst_init()?;
		let fps = cfg.fps.max(1);
		let render_node = cfg.render_node.as_deref();
		let va_drm_formats = if cfg.use_va_zero_copy {
			va_supported_drm_formats(render_node)
		} else {
			HashSet::new()
		};
		let enc_frag = if cfg.use_va_zero_copy {
			adapt_encoder_fragment_for_node(&cfg.encoder_fragment, render_node)
		} else {
			cfg.encoder_fragment.clone()
		};
		let enc_frag = expand_key_int_max(&enc_frag, fps);

		let scale_caps = match cfg.scale_size {
			Some((w, h)) if w >= 16 && h >= 16 => format!(",width={},height={}", w & !1, h & !1),
			_ => String::new(),
		};

		let sink_frag = match &cfg.sink {
			PipeSink::Udp { host, port } => {
				format!("udpsink name=vsink host={host} port={port} sync=false async=false")
			}
			PipeSink::TestAppSink => {
				"appsink name=vsink sync=false emit-signals=false max-buffers=32 drop=false".into()
			}
		};

		let desc = if cfg.use_va_zero_copy && cfg.cursor_composite {
			let comp = va_element_for_node(render_node, "compositor");
			format!(
				"appsrc name=src is-live=true format=time do-timestamp=false block=false max-buffers=0 ! \
				 queue leaky=downstream max-size-buffers=2 max-size-bytes=0 max-size-time=0 ! \
				 {comp} name=comp ! video/x-raw(memory:VAMemory),format=NV12,colorimetry=bt709{scale_caps} ! \
				 {enc_frag} ! {sink_frag} \
				 appsrc name=csrc is-live=true format=time do-timestamp=false block=false max-buffers=0 ! \
				 comp.sink_1"
			)
		} else if cfg.use_va_zero_copy {
			let postproc = va_element_for_node(render_node, "postproc");
			format!(
				"appsrc name=src is-live=true format=time do-timestamp=false block=false max-buffers=0 ! \
				 queue leaky=downstream max-size-buffers=2 max-size-bytes=0 max-size-time=0 ! \
				 {postproc} ! video/x-raw(memory:VAMemory),format=NV12,colorimetry=bt709{scale_caps} ! \
				 {enc_frag} ! {sink_frag}"
			)
		} else if cfg.cursor_composite {
			let scale_el = if scale_caps.is_empty() {
				String::new()
			} else {
				" ! videoscale".into()
			};
			format!(
				"appsrc name=src is-live=true format=time do-timestamp=false block=false max-buffers=0 ! \
				 queue leaky=downstream max-size-buffers=2 max-size-bytes=0 max-size-time=0 ! \
				 compositor name=comp ! videoconvert n-threads=0{scale_el} ! \
				 video/x-raw,format=NV12,colorimetry=bt709{scale_caps} ! \
				 {enc_frag} ! {sink_frag} \
				 appsrc name=csrc is-live=true format=time do-timestamp=false block=false max-buffers=0 ! \
				 comp.sink_1"
			)
		} else {
			let scale_el = if scale_caps.is_empty() {
				String::new()
			} else {
				" ! videoscale".into()
			};
			format!(
				"appsrc name=src is-live=true format=time do-timestamp=false block=false max-buffers=0 ! \
				 queue leaky=downstream max-size-buffers=2 max-size-bytes=0 max-size-time=0 ! \
				 videoconvert n-threads=0{scale_el} ! video/x-raw,format=NV12,colorimetry=bt709{scale_caps} ! \
				 {enc_frag} ! {sink_frag}"
			)
		};

		tracing::info!(
			use_va = cfg.use_va_zero_copy,
			cursor_composite = cfg.cursor_composite,
			fps,
			va_drm_formats = va_drm_formats.len(),
			desc = %desc,
			"linux-capture: building GStreamer appsrc pipeline"
		);

		let element =
			gst::parse::launch(&desc).map_err(|e| format!("gst::parse::launch failed: {e}"))?;
		let pipeline = element
			.downcast::<gst::Pipeline>()
			.map_err(|_| "parsed GStreamer element is not a Pipeline".to_string())?;

		let src = pipeline
			.by_name("src")
			.ok_or_else(|| "missing appsrc `src`".to_string())?
			.downcast::<gst_app::AppSrc>()
			.map_err(|_| "`src` is not an AppSrc".to_string())?;

		let (cursor_src, cursor_pad) = if cfg.cursor_composite {
			let csrc = pipeline
				.by_name("csrc")
				.ok_or_else(|| "missing cursor appsrc `csrc`".to_string())?
				.downcast::<gst_app::AppSrc>()
				.map_err(|_| "`csrc` is not an AppSrc".to_string())?;
			let cpad = pipeline
				.by_name("comp")
				.and_then(|comp| comp.static_pad("sink_1"));
			if let Some(ref pad) = cpad {
				pad.set_property("alpha", 0.0f64);
			}
			(Some(csrc), cpad)
		} else {
			(None, None)
		};

		let test_sink = if matches!(cfg.sink, PipeSink::TestAppSink) {
			pipeline
				.by_name("vsink")
				.and_then(|e| e.downcast::<gst_app::AppSink>().ok())
		} else {
			None
		};

		let encoder = find_encoder_element(&pipeline);
		let frames_encoded = Arc::new(AtomicU64::new(0));
		if let Some(ref enc) = encoder {
			attach_encode_meter(enc, frames_encoded.clone(), encode_ms);
		}

		pipeline
			.set_state(gst::State::Playing)
			.map_err(|e| format!("pipeline set_state(Playing) failed: {e}"))?;

		let alive = Arc::new(AtomicBool::new(true));
		let stop_flag = Arc::new(AtomicBool::new(false));
		let short_gop = Arc::new(AtomicBool::new(false));

		// Bus watcher thread: marks `alive = false` on EOS / Error.
		let bus = pipeline.bus();
		let alive_bus = alive.clone();
		let stop_bus = stop_flag.clone();
		let bus_thread = std::thread::Builder::new()
			.name("pulsar-gst-bus".into())
			.spawn(move || {
				let Some(bus) = bus else { return };
				while !stop_bus.load(Ordering::Relaxed) {
					if let Some(msg) = bus.timed_pop(gst::ClockTime::from_mseconds(100)) {
						match msg.view() {
							gst::MessageView::Error(err) => {
								tracing::error!(
									src = ?err.src().map(|s| s.path_string()),
									err = %err.error(),
									debug = ?err.debug(),
									"linux-capture: GStreamer bus error"
								);
								alive_bus.store(false, Ordering::SeqCst);
								break;
							}
							gst::MessageView::Eos(_) => {
								alive_bus.store(false, Ordering::SeqCst);
								break;
							}
							_ => {}
						}
					}
				}
			})
			.ok();

		// Transparent 1x1 initial cursor buffer so `vacompositor` never blocks when hidden.
		let mut init_cursor_buf = gst::Buffer::with_size(4).map_err(|e| format!("cursor buf: {e}"))?;
		{
			let mut map = init_cursor_buf.make_mut().map_writable().map_err(|e| format!("{e}"))?;
			map.copy_from_slice(&[0u8; 4]);
		}
		let push_state = Arc::new(Mutex::new(PushState {
			active_caps: None,
			last_buf: None,
			last_push_at: None,
			pts_origin_ns: None,
			last_pts_ns: 0,
			cursor: CachedCursor {
				visible: false,
				x: 0,
				y: 0,
				width: 1,
				height: 1,
				buf: init_cursor_buf,
				caps_applied: false,
			},
		}));

		// Short-GOP keyframe timer thread (500 ms interval while loss recovery is active).
		let gop_stop = stop_flag.clone();
		let gop_flag = short_gop.clone();
		let gop_alive = alive.clone();
		let gop_src = src.clone();
		let gop_thread = std::thread::Builder::new()
			.name("pulsar-gst-shortgop".into())
			.spawn(move || {
				while !gop_stop.load(Ordering::Relaxed) && gop_alive.load(Ordering::Relaxed) {
					std::thread::sleep(Duration::from_millis(500));
					if gop_flag.load(Ordering::Relaxed)
						&& !gop_stop.load(Ordering::Relaxed)
						&& gop_alive.load(Ordering::Relaxed)
					{
						send_force_key_unit(&gop_src);
					}
				}
			})
			.ok();

		Ok(Self {
			pipeline,
			src,
			cursor_src,
			cursor_pad,
			encoder,
			test_sink,
			dmabuf_alloc: gst_alloc::DmaBufAllocator::new(),
			va_drm_formats,
			use_va_zero_copy: cfg.use_va_zero_copy,
			fps,
			started_at: Instant::now(),
			alive,
			frames_encoded,
			short_gop,
			push_state,
			stop_flag,
			bus_thread,
			gop_thread,
		})
	}

	pub fn is_alive(&self) -> bool {
		self.alive.load(Ordering::SeqCst)
	}

	pub fn frames_encoded(&self) -> u64 {
		self.frames_encoded.load(Ordering::Relaxed)
	}

	pub fn va_drm_formats(&self) -> &HashSet<String> {
		&self.va_drm_formats
	}

	/// Update the cached cursor bitmap/position for composited mode (`cursor_composite = true`).
	/// If the cursor moved while the primary screen is static, optionally re-pushes the last
	/// primary frame so the cursor remains fluid on a static desktop.
	pub fn update_cursor_overlay(&self, overlay: CursorOverlay, push_if_static: bool) {
		if self.cursor_src.is_none() {
			return;
		}
		let mut st = self.push_state.lock().unwrap();
		st.cursor.visible = overlay.visible;
		st.cursor.x = overlay.x;
		st.cursor.y = overlay.y;
		if let Some(bmp) = overlay.bitmap {
			if bmp.width > 0 && bmp.height > 0 && bmp.bgra.len() >= (bmp.width * bmp.height * 4) as usize {
				if let Ok(mut buf) = gst::Buffer::with_size((bmp.width * bmp.height * 4) as usize) {
					if let Ok(mut map) = buf.make_mut().map_writable() {
						map.copy_from_slice(&bmp.bgra[..(bmp.width * bmp.height * 4) as usize]);
					}
					let changed = st.cursor.width != bmp.width || st.cursor.height != bmp.height;
					st.cursor.width = bmp.width;
					st.cursor.height = bmp.height;
					st.cursor.buf = buf;
					if changed {
						st.cursor.caps_applied = false;
					}
				}
			}
		}
		if let Some(ref pad) = self.cursor_pad {
			pad.set_property("xpos", st.cursor.x);
			pad.set_property("ypos", st.cursor.y);
			pad.set_property("alpha", if st.cursor.visible { 1.0f64 } else { 0.0f64 });
		}
		if push_if_static {
			let stale = st
				.last_push_at
				.is_some_and(|t| t.elapsed() >= Duration::from_millis(8));
			if stale {
				if let Some(last) = st.last_buf.clone() {
					let _ = self.push_prepared_locked(&mut st, last, None);
				}
			}
		}
	}

	/// Push a zero-copy DMA-BUF frame into the pipeline.
	pub fn push_dmabuf(&self, frame: &DmabufFrame) -> Result<(), String> {
		self.push_dmabuf_with_pts(frame, None)
	}

	/// Push a zero-copy DMA-BUF frame with an optional compositor presentation timestamp (ns).
	pub fn push_dmabuf_with_pts(
		&self,
		frame: &DmabufFrame,
		pts_hint_ns: Option<u64>,
	) -> Result<(), String> {
		if !self.is_alive() {
			return Err("pipeline is not alive".into());
		}
		if frame.fds.is_empty() || frame.fds.len() != frame.strides.len() || frame.fds.len() != frame.offsets.len() {
			return Err("invalid DMA-BUF plane metadata".into());
		}

		let linear = frame.modifier == DRM_FORMAT_MOD_LINEAR || frame.modifier == DRM_FORMAT_MOD_INVALID;
		let (use_dma_drm, resolved_fourcc) = if self.use_va_zero_copy {
			let exact = gst_drm_format_string(frame.fourcc, frame.modifier);
			if self.va_drm_formats.contains(&exact) {
				(true, frame.fourcc)
			} else if let Some(alias) = va_dma_drm_alias(frame.fourcc) {
				let alias_str = gst_drm_format_string(alias, frame.modifier);
				if self.va_drm_formats.contains(&alias_str) {
					(true, alias)
				} else if linear {
					(false, frame.fourcc)
				} else {
					(true, frame.fourcc)
				}
			} else if linear {
				(false, frame.fourcc)
			} else {
				(true, frame.fourcc)
			}
		} else if linear {
			(false, frame.fourcc)
		} else {
			return Err(format!(
				"non-linear DMA-BUF modifier 0x{:016x} requires VA zero-copy",
				frame.modifier
			));
		};

		let caps_key = ActiveCapsKey {
			width: frame.width,
			height: frame.height,
			fourcc: resolved_fourcc,
			modifier: if use_dma_drm { frame.modifier } else { 0 },
			dmabuf: true,
		};

		let mut buf = gst::Buffer::new();
		{
			let buf_mut = buf.make_mut();
			let mut offsets = Vec::with_capacity(frame.fds.len());
			let mut strides = Vec::with_capacity(frame.fds.len());
			for i in 0..frame.fds.len() {
				let dup_fd = unsafe { libc::fcntl(frame.fds[i], libc::F_DUPFD_CLOEXEC, 0) };
				if dup_fd < 0 {
					return Err(format!("F_DUPFD_CLOEXEC failed: {}", std::io::Error::last_os_error()));
				}
				let size = frame
					.sizes
					.get(i)
					.copied()
					.filter(|&s| s > 0)
					.unwrap_or_else(|| (frame.strides[i] as usize) * (frame.height as usize) + frame.offsets[i] as usize);
				let mem = unsafe {
					self.dmabuf_alloc
						.alloc_dmabuf_with_flags(dup_fd, size, gst_alloc::FdMemoryFlags::NONE)
				}
				.map_err(|e| {
					unsafe { libc::close(dup_fd) };
					format!("DmaBufAllocator::alloc_with_flags failed: {e}")
				})?;
				buf_mut.append_memory(mem);
				offsets.push(frame.offsets[i] as usize);
				strides.push(frame.strides[i] as i32);
			}
			let vfmt = if use_dma_drm {
				gst_video::VideoFormat::DmaDrm
			} else {
				fourcc_to_gst_video_format(resolved_fourcc)
					.ok_or_else(|| format!("unsupported DRM fourcc 0x{:08x}", resolved_fourcc))?
			};
			gst_video::VideoMeta::add_full(
				buf_mut,
				gst_video::VideoFrameFlags::empty(),
				vfmt,
				frame.width,
				frame.height,
				&offsets,
				&strides,
			)
			.map_err(|e| format!("VideoMeta::add_full failed: {e}"))?;
		}

		let mut st = self.push_state.lock().unwrap();
		if st.active_caps.as_ref() != Some(&caps_key) {
			let caps = build_dmabuf_caps(
				frame.width,
				frame.height,
				self.fps,
				resolved_fourcc,
				frame.modifier,
				use_dma_drm,
				self.use_va_zero_copy,
			)?;
			tracing::info!(%caps, "linux-capture: setting DMA-BUF appsrc caps");
			self.src.set_caps(Some(&caps));
			st.active_caps = Some(caps_key);
		}
		self.push_prepared_locked(&mut st, buf, pts_hint_ns)
	}

	/// Push a CPU-memory (`wl_shm` or linear fallback) frame into the pipeline.
	pub fn push_shm(&self, frame: &ShmFrame<'_>) -> Result<(), String> {
		self.push_shm_with_pts(frame, None)
	}

	/// Push a CPU-memory frame with an optional compositor presentation timestamp (ns).
	pub fn push_shm_with_pts(
		&self,
		frame: &ShmFrame<'_>,
		pts_hint_ns: Option<u64>,
	) -> Result<(), String> {
		if !self.is_alive() {
			return Err("pipeline is not alive".into());
		}
		let vfmt = fourcc_to_gst_video_format(frame.fourcc)
			.ok_or_else(|| format!("unsupported SHM fourcc 0x{:08x}", frame.fourcc))?;
		let needed = (frame.stride as usize) * (frame.height as usize);
		if frame.data.len() < needed {
			return Err("SHM frame buffer too small".into());
		}

		let mut buf = gst::Buffer::with_size(needed).map_err(|e| format!("gst::Buffer::with_size: {e}"))?;
		{
			let buf_mut = buf.make_mut();
			{
				let mut map = buf_mut.map_writable().map_err(|e| format!("map_writable: {e}"))?;
				map.copy_from_slice(&frame.data[..needed]);
			}
			gst_video::VideoMeta::add_full(
				buf_mut,
				gst_video::VideoFrameFlags::empty(),
				vfmt,
				frame.width,
				frame.height,
				&[0],
				&[frame.stride as i32],
			)
			.map_err(|e| format!("VideoMeta::add_full: {e}"))?;
		}

		let caps_key = ActiveCapsKey {
			width: frame.width,
			height: frame.height,
			fourcc: frame.fourcc,
			modifier: 0,
			dmabuf: false,
		};

		let mut st = self.push_state.lock().unwrap();
		if st.active_caps.as_ref() != Some(&caps_key) {
			let caps = gst_video::VideoInfo::builder(vfmt, frame.width, frame.height)
				.fps(gst::Fraction::new(self.fps as i32, 1))
				.build()
				.map_err(|e| format!("VideoInfo::build: {e}"))?
				.to_caps()
				.map_err(|e| format!("VideoInfo::to_caps: {e}"))?;
			tracing::info!(%caps, "linux-capture: setting SHM appsrc caps");
			self.src.set_caps(Some(&caps));
			st.active_caps = Some(caps_key);
		}
		self.push_prepared_locked(&mut st, buf, pts_hint_ns)
	}

	fn push_prepared_locked(
		&self,
		st: &mut PushState,
		mut buf: gst::Buffer,
		pts_hint_ns: Option<u64>,
	) -> Result<(), String> {
		let pts_ns = compute_monotonic_pts(
			&mut st.pts_origin_ns,
			&mut st.last_pts_ns,
			pts_hint_ns,
			st.last_push_at,
			self.started_at.elapsed().as_nanos() as u64,
		);
		let pts = gst::ClockTime::from_nseconds(pts_ns);
		let dur = gst::ClockTime::from_nseconds(1_000_000_000u64 / self.fps as u64);
		{
			let bm = buf.make_mut();
			bm.set_pts(pts);
			bm.set_duration(dur);
		}
		// Keep a refcount-only clone for instant static-screen keyframe re-push (Way 3).
		st.last_buf = Some(buf.clone());
		st.last_push_at = Some(Instant::now());

		if let Some(ref csrc) = self.cursor_src {
			if !st.cursor.caps_applied {
				let ccaps = gst_video::VideoInfo::builder(
					gst_video::VideoFormat::Bgra,
					st.cursor.width,
					st.cursor.height,
				)
				.fps(gst::Fraction::new(self.fps as i32, 1))
				.build()
				.map_err(|e| format!("cursor VideoInfo: {e}"))?
				.to_caps()
				.map_err(|e| format!("cursor caps: {e}"))?;
				csrc.set_caps(Some(&ccaps));
				st.cursor.caps_applied = true;
			}
			let mut cbuf = st.cursor.buf.clone();
			{
				let cm = cbuf.make_mut();
				cm.set_pts(pts);
				cm.set_duration(dur);
			}
			let _ = csrc.push_buffer(cbuf);
		}

		self.src
			.push_buffer(buf)
			.map(|_| ())
			.map_err(|e| format!("appsrc push_buffer failed: {e}"))
	}

	/// Change the encoder's target bitrate live (kbps).
	pub fn set_bitrate(&self, kbps: u32) -> bool {
		let Some(ref enc) = self.encoder else {
			return false;
		};
		let kbps = kbps.max(200);
		if enc.has_property("bitrate") {
			enc.set_property("bitrate", kbps);
			return true;
		}
		if enc.has_property("bps") {
			enc.set_property("bps", kbps.saturating_mul(1000));
			return true;
		}
		false
	}

	/// Force an immediate IDR keyframe. Under Way 3 (0 Hz static screen), immediately re-pushes
	/// the last cached frame if the screen has been idle >15 ms so recovery heals in ~7.5 ms.
	pub fn request_keyframe(&self) -> bool {
		if !self.is_alive() {
			return false;
		}
		let ok = send_force_key_unit(&self.src);
		let mut st = self.push_state.lock().unwrap();
		let idle = st
			.last_push_at
			.is_some_and(|t| t.elapsed() >= Duration::from_millis(15));
		if idle {
			if let Some(last) = st.last_buf.clone() {
				let _ = self.push_prepared_locked(&mut st, last, None);
			}
		}
		ok
	}

	/// Toggle short-GOP (500 ms forced keyframe) loss-recovery mode.
	pub fn set_short_gop(&self, active: bool) {
		self.short_gop.store(active, Ordering::Relaxed);
	}

	/// Self-test helper: pull one encoded sample from `PipeSink::TestAppSink`.
	pub fn pull_test_sample(&self, timeout: Duration) -> Option<TestSample> {
		let sink = self.test_sink.as_ref()?;
		let sample = sink.try_pull_sample(gst::ClockTime::from_nseconds(timeout.as_nanos() as u64))?;
		let buf = sample.buffer()?;
		Some(TestSample {
			size: buf.size(),
			is_keyframe: !buf.flags().contains(gst::BufferFlags::DELTA_UNIT),
			pts_ns: buf.pts().map(|t| t.nseconds()).unwrap_or(0),
		})
	}

	pub fn stop(mut self) {
		self.shutdown_inner();
	}

	fn shutdown_inner(&mut self) {
		if self.stop_flag.swap(true, Ordering::SeqCst) {
			return;
		}
		self.alive.store(false, Ordering::SeqCst);
		let _ = self.src.end_of_stream();
		if let Some(ref csrc) = self.cursor_src {
			let _ = csrc.end_of_stream();
		}
		let _ = self.pipeline.set_state(gst::State::Null);
		if let Some(h) = self.bus_thread.take() {
			let _ = h.join();
		}
		if let Some(h) = self.gop_thread.take() {
			let _ = h.join();
		}
	}
}

impl Drop for GstPipe {
	fn drop(&mut self) {
		self.shutdown_inner();
	}
}

fn compute_monotonic_pts(
	origin: &mut Option<u64>,
	last_pts_ns: &mut u64,
	hint_ns: Option<u64>,
	last_push_at: Option<Instant>,
	elapsed_ns: u64,
) -> u64 {
	let raw = match hint_ns {
		Some(h) => match *origin {
			None => {
				*origin = Some(h);
				0
			}
			Some(o) if h >= o => h - o,
			Some(_) => {
				// Compositor clock reset — fall back to monotonic advance.
				*origin = Some(h);
				last_pts_ns.saturating_add(1_000_000)
			}
		},
		None => match last_push_at {
			Some(prev) if origin.is_some() => {
				last_pts_ns.saturating_add(prev.elapsed().as_nanos() as u64)
			}
			_ => elapsed_ns,
		},
	};
	let pts = if *last_pts_ns == 0 && last_push_at.is_none() {
		raw
	} else {
		raw.max(last_pts_ns.saturating_add(1))
	};
	*last_pts_ns = pts;
	pts
}

fn build_dmabuf_caps(
	width: u32,
	height: u32,
	fps: u32,
	fourcc: u32,
	modifier: u64,
	use_dma_drm: bool,
	use_va: bool,
) -> Result<gst::Caps, String> {
	let fps_frac = gst::Fraction::new(fps as i32, 1);
	if use_dma_drm {
		let drm_fmt = gst_drm_format_string(fourcc, modifier);
		let mut caps = gst::Caps::builder("video/x-raw")
			.features(["memory:DMABuf"])
			.field("format", "DMA_DRM")
			.field("drm-format", &drm_fmt)
			.field("width", width as i32)
			.field("height", height as i32)
			.field("framerate", fps_frac)
			.build();
		let _ = &mut caps;
		Ok(caps)
	} else {
		// Linear DMA-BUF not listed in `vapostproc`'s `DMA_DRM` template: omit `memory:DMABuf`
		// caps feature so GStreamer maps the linear fd cleanly via `video/x-raw` (works for both
		// `vapostproc` upload and CPU `videoconvert` / NVENC / x264).
		let vfmt = fourcc_to_gst_video_format(fourcc)
			.ok_or_else(|| format!("unsupported linear DRM fourcc 0x{:08x}", fourcc))?;
		let _ = use_va;
		let caps = gst::Caps::builder("video/x-raw")
			.field("format", vfmt.to_str())
			.field("width", width as i32)
			.field("height", height as i32)
			.field("framerate", fps_frac)
			.build();
		Ok(caps)
	}
}

fn send_force_key_unit(src: &gst_app::AppSrc) -> bool {
	let Some(pad) = src.static_pad("src") else {
		return false;
	};
	let ev = gst_video::DownstreamForceKeyUnitEvent::builder()
		.all_headers(true)
		.build();
	pad.push_event(ev)
}

fn find_encoder_element(pipeline: &gst::Pipeline) -> Option<gst::Element> {
	for el in pipeline.iterate_elements().into_iter().flatten() {
		let Some(factory) = el.factory() else { continue };
		let name = factory.name();
		if name.ends_with("h264enc")
			|| name.ends_with("h265enc")
			|| name.ends_with("h264lpenc")
			|| name.ends_with("h265lpenc")
			|| name.ends_with("av1enc")
			|| name == "x264enc"
			|| name == "x265enc"
		{
			return Some(el);
		}
	}
	None
}

fn attach_encode_meter(enc: &gst::Element, frames: Arc<AtomicU64>, cb: Option<EncodeMsFn>) {
	let last_in = Arc::new(Mutex::new(None::<Instant>));
	let last_in_sink = last_in.clone();
	if let Some(sink_pad) = enc.static_pad("sink") {
		sink_pad.add_probe(gst::PadProbeType::BUFFER, move |_, _| {
			*last_in_sink.lock().unwrap() = Some(Instant::now());
			gst::PadProbeReturn::Ok
		});
	}
	let last_report = Arc::new(Mutex::new(Instant::now()));
	if let Some(src_pad) = enc.static_pad("src") {
		src_pad.add_probe(gst::PadProbeType::BUFFER, move |_, _| {
			frames.fetch_add(1, Ordering::Relaxed);
			if let Some(ref report) = cb {
				if let Some(t_in) = *last_in.lock().unwrap() {
					let mut last_rep = last_report.lock().unwrap();
					if last_rep.elapsed() >= Duration::from_secs(1) {
						*last_rep = Instant::now();
						report(t_in.elapsed().as_secs_f32() * 1000.0);
					}
				}
			}
			gst::PadProbeReturn::Ok
		});
	}
}

#[cfg(test)]
mod tests {
	use super::*;
	use crate::drm_fourcc::DRM_FORMAT_XRGB8888;

	#[test]
	fn expands_short_gop_to_10s_safety_gop() {
		let frag = "vah265lpenc name=venc rate-control=cbr bitrate=15136 key-int-max=120 b-frames=0 ! h265parse";
		assert_eq!(
			expand_key_int_max(frag, 120),
			"vah265lpenc name=venc rate-control=cbr bitrate=15136 key-int-max=1024 b-frames=0 ! h265parse"
		);
		assert_eq!(
			expand_key_int_max("vah265lpenc key-int-max=60", 60),
			"vah265lpenc key-int-max=600"
		);
		// Values above GStreamer VA ceiling (1024) are clamped safely.
		assert_eq!(
			expand_key_int_max("vah265lpenc key-int-max=2400", 120),
			"vah265lpenc key-int-max=1024"
		);
	}

	#[test]
	fn monotonic_pts_tracks_vblank_presentation_time() {
		let mut origin = None;
		let mut last = 0u64;
		let base = 500_000_000_000u64;
		let p0 = compute_monotonic_pts(&mut origin, &mut last, Some(base), None, 0);
		let p1 = compute_monotonic_pts(&mut origin, &mut last, Some(base + 8_318_000), Some(Instant::now()), 9_000_000);
		let p2 = compute_monotonic_pts(&mut origin, &mut last, Some(base + 16_636_000), Some(Instant::now()), 18_000_000);
		assert_eq!(p0, 0);
		assert_eq!(p1, 8_318_000);
		assert_eq!(p2, 16_636_000);
	}

	#[test]
	fn live_gst_shm_va_encode_and_static_idr_heal() {
		ensure_gst_init().unwrap();
		// Prefer Intel LP VA-API if available, else fall back to x264 so CI/headless still passes.
		let (use_va, frag) = if gst::ElementFactory::find("vah265lpenc").is_some()
			&& gst::ElementFactory::find("vapostproc").is_some()
		{
			(
				true,
				"vah265lpenc rate-control=cbr bitrate=8000 target-usage=7 b-frames=0 key-int-max=600"
					.to_string(),
			)
		} else if gst::ElementFactory::find("x264enc").is_some() {
			(
				false,
				"x264enc tune=zerolatency speed-preset=ultrafast bitrate=4000 key-int-max=600"
					.to_string(),
			)
		} else {
			return;
		};

		let pipe = GstPipe::start(
			&GstPipeConfig {
				fps: 120,
				scale_size: None,
				encoder_fragment: frag,
				use_va_zero_copy: use_va,
				render_node: None,
				cursor_composite: false,
				sink: PipeSink::TestAppSink,
			},
			None,
		)
		.expect("GstPipe::start");

		let (w, h) = (640u32, 360u32);
		let stride = w * 4;
		let mut data = vec![0x80u8; (stride * h) as usize];
		for i in 0..10u8 {
			data[0..256].fill(i.wrapping_mul(25));
			pipe.push_shm(&ShmFrame {
				width: w,
				height: h,
				fourcc: DRM_FORMAT_XRGB8888,
				stride,
				data: &data,
			})
			.expect("push_shm");
			std::thread::sleep(Duration::from_millis(8));
		}

		// Drain initial frames.
		let mut got = 0;
		while let Some(_) = pipe.pull_test_sample(Duration::from_millis(200)) {
			got += 1;
			if got >= 10 {
				break;
			}
		}
		assert!(got >= 2, "expected encoded frames, got {got}");

		// Live bitrate change must succeed.
		assert!(pipe.set_bitrate(12_000));

		// Way 3 static-screen IDR test: pause >30 ms (0 Hz idle), call request_keyframe(),
		// and verify an IDR arrives immediately without pushing a new source frame.
		std::thread::sleep(Duration::from_millis(40));
		let t0 = Instant::now();
		assert!(pipe.request_keyframe());
		let mut saw_idr = false;
		while t0.elapsed() < Duration::from_secs(1) {
			if let Some(s) = pipe.pull_test_sample(Duration::from_millis(100)) {
				if s.is_keyframe {
					saw_idr = true;
					break;
				}
			}
		}
		assert!(saw_idr, "static-screen request_keyframe must emit an immediate IDR");
		assert!(pipe.is_alive());
		pipe.stop();
	}

	#[test]
	fn live_gst_cursor_composite_produces_frames() {
		ensure_gst_init().unwrap();
		let (use_va, frag) = if gst::ElementFactory::find("vah265lpenc").is_some()
			&& gst::ElementFactory::find("vacompositor").is_some()
		{
			(
				true,
				"vah265lpenc rate-control=cbr bitrate=6000 target-usage=7 b-frames=0 key-int-max=600"
					.to_string(),
			)
		} else if gst::ElementFactory::find("x264enc").is_some() {
			(
				false,
				"x264enc tune=zerolatency speed-preset=ultrafast bitrate=4000 key-int-max=600"
					.to_string(),
			)
		} else {
			return;
		};

		let pipe = GstPipe::start(
			&GstPipeConfig {
				fps: 60,
				scale_size: None,
				encoder_fragment: frag,
				use_va_zero_copy: use_va,
				render_node: None,
				cursor_composite: true,
				sink: PipeSink::TestAppSink,
			},
			None,
		)
		.expect("GstPipe cursor composite start");

		pipe.update_cursor_overlay(
			CursorOverlay {
				visible: true,
				x: 100,
				y: 80,
				bitmap: Some(CursorBitmap {
					width: 32,
					height: 32,
					bgra: vec![0xffu8; 32 * 32 * 4],
				}),
			},
			false,
		);

		let (w, h) = (640u32, 360u32);
		let stride = w * 4;
		let data = vec![0x40u8; (stride * h) as usize];
		for _ in 0..5 {
			pipe.push_shm(&ShmFrame {
				width: w,
				height: h,
				fourcc: DRM_FORMAT_XRGB8888,
				stride,
				data: &data,
			})
			.expect("push_shm composited");
			std::thread::sleep(Duration::from_millis(16));
		}

		let sample = pipe
			.pull_test_sample(Duration::from_secs(2))
			.expect("composited pipeline must emit encoded frames");
		assert!(sample.size > 0);
		pipe.stop();
	}
}
