//! Runtime-loaded `libgbm.so.1` DMA-BUF buffer allocator for zero-copy wlroots capture.
//!
//! Uses `libloading` so there is no build-time hard link dependency on `libgbm`.

#![cfg(target_os = "linux")]

use std::ffi::c_void;
use std::fs::OpenOptions;
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd, RawFd};
use std::path::{Path, PathBuf};
use std::sync::OnceLock;

use libloading::Library;

use crate::drm_fourcc::{DRM_FORMAT_MOD_INVALID, DRM_FORMAT_MOD_LINEAR};

const GBM_BO_USE_RENDERING: u32 = 1 << 2;
const GBM_BO_USE_LINEAR: u32 = 1 << 4;

type FnCreateDevice = unsafe extern "C" fn(fd: libc::c_int) -> *mut c_void;
type FnDestroyDevice = unsafe extern "C" fn(gbm: *mut c_void);
type FnBoCreate = unsafe extern "C" fn(
	gbm: *mut c_void,
	width: u32,
	height: u32,
	format: u32,
	flags: u32,
) -> *mut c_void;
type FnBoCreateWithModifiers = unsafe extern "C" fn(
	gbm: *mut c_void,
	width: u32,
	height: u32,
	format: u32,
	modifiers: *const u64,
	count: libc::c_uint,
) -> *mut c_void;
type FnBoCreateWithModifiers2 = unsafe extern "C" fn(
	gbm: *mut c_void,
	width: u32,
	height: u32,
	format: u32,
	modifiers: *const u64,
	count: libc::c_uint,
	flags: u32,
) -> *mut c_void;
type FnBoDestroy = unsafe extern "C" fn(bo: *mut c_void);
type FnBoGetPlaneCount = unsafe extern "C" fn(bo: *mut c_void) -> libc::c_int;
type FnBoGetFd = unsafe extern "C" fn(bo: *mut c_void) -> libc::c_int;
type FnBoGetFdForPlane = unsafe extern "C" fn(bo: *mut c_void, plane: libc::c_int) -> libc::c_int;
type FnBoGetStride = unsafe extern "C" fn(bo: *mut c_void) -> u32;
type FnBoGetStrideForPlane = unsafe extern "C" fn(bo: *mut c_void, plane: libc::c_int) -> u32;
type FnBoGetOffset = unsafe extern "C" fn(bo: *mut c_void, plane: libc::c_int) -> u32;
type FnBoGetModifier = unsafe extern "C" fn(bo: *mut c_void) -> u64;

struct GbmApi {
	_lib: Library,
	create_device: FnCreateDevice,
	destroy_device: FnDestroyDevice,
	bo_create: FnBoCreate,
	bo_create_with_modifiers: Option<FnBoCreateWithModifiers>,
	bo_create_with_modifiers2: Option<FnBoCreateWithModifiers2>,
	bo_destroy: FnBoDestroy,
	bo_get_plane_count: Option<FnBoGetPlaneCount>,
	bo_get_fd: FnBoGetFd,
	bo_get_fd_for_plane: Option<FnBoGetFdForPlane>,
	bo_get_stride: FnBoGetStride,
	bo_get_stride_for_plane: Option<FnBoGetStrideForPlane>,
	bo_get_offset: Option<FnBoGetOffset>,
	bo_get_modifier: Option<FnBoGetModifier>,
}

unsafe impl Send for GbmApi {}
unsafe impl Sync for GbmApi {}

static GBM_API: OnceLock<Result<GbmApi, String>> = OnceLock::new();

fn api() -> Result<&'static GbmApi, String> {
	GBM_API
		.get_or_init(|| unsafe {
			let lib = Library::new("libgbm.so.1")
				.or_else(|_| Library::new("libgbm.so"))
				.map_err(|e| format!("failed to load libgbm: {e}"))?;
			let create_device = *lib
				.get::<FnCreateDevice>(b"gbm_create_device\0")
				.map_err(|e| format!("gbm_create_device: {e}"))?;
			let destroy_device = *lib
				.get::<FnDestroyDevice>(b"gbm_device_destroy\0")
				.map_err(|e| format!("gbm_device_destroy: {e}"))?;
			let bo_create = *lib
				.get::<FnBoCreate>(b"gbm_bo_create\0")
				.map_err(|e| format!("gbm_bo_create: {e}"))?;
			let bo_destroy = *lib
				.get::<FnBoDestroy>(b"gbm_bo_destroy\0")
				.map_err(|e| format!("gbm_bo_destroy: {e}"))?;
			let bo_get_fd = *lib
				.get::<FnBoGetFd>(b"gbm_bo_get_fd\0")
				.map_err(|e| format!("gbm_bo_get_fd: {e}"))?;
			let bo_get_stride = *lib
				.get::<FnBoGetStride>(b"gbm_bo_get_stride\0")
				.map_err(|e| format!("gbm_bo_get_stride: {e}"))?;

			let bo_create_with_modifiers = lib
				.get::<FnBoCreateWithModifiers>(b"gbm_bo_create_with_modifiers\0")
				.ok()
				.map(|s| *s);
			let bo_create_with_modifiers2 = lib
				.get::<FnBoCreateWithModifiers2>(b"gbm_bo_create_with_modifiers2\0")
				.ok()
				.map(|s| *s);
			let bo_get_plane_count = lib
				.get::<FnBoGetPlaneCount>(b"gbm_bo_get_plane_count\0")
				.ok()
				.map(|s| *s);
			let bo_get_fd_for_plane = lib
				.get::<FnBoGetFdForPlane>(b"gbm_bo_get_fd_for_plane\0")
				.ok()
				.map(|s| *s);
			let bo_get_stride_for_plane = lib
				.get::<FnBoGetStrideForPlane>(b"gbm_bo_get_stride_for_plane\0")
				.ok()
				.map(|s| *s);
			let bo_get_offset = lib
				.get::<FnBoGetOffset>(b"gbm_bo_get_offset\0")
				.ok()
				.map(|s| *s);
			let bo_get_modifier = lib
				.get::<FnBoGetModifier>(b"gbm_bo_get_modifier\0")
				.ok()
				.map(|s| *s);

			Ok(GbmApi {
				_lib: lib,
				create_device,
				destroy_device,
				bo_create,
				bo_create_with_modifiers,
				bo_create_with_modifiers2,
				bo_destroy,
				bo_get_plane_count,
				bo_get_fd,
				bo_get_fd_for_plane,
				bo_get_stride,
				bo_get_stride_for_plane,
				bo_get_offset,
				bo_get_modifier,
			})
		})
		.as_ref()
		.map_err(Clone::clone)
}

pub struct GbmDevice {
	_drm_file: std::fs::File,
	raw: *mut c_void,
	node_path: PathBuf,
}

impl GbmDevice {
	pub fn open(render_node: &Path) -> Result<Self, String> {
		let api = api()?;
		let file = OpenOptions::new()
			.read(true)
			.write(true)
			.open(render_node)
			.map_err(|e| format!("open {}: {e}", render_node.display()))?;
		let raw = unsafe { (api.create_device)(file.as_raw_fd()) };
		if raw.is_null() {
			return Err(format!("gbm_create_device({}) returned null", render_node.display()));
		}
		Ok(Self {
			_drm_file: file,
			raw,
			node_path: render_node.to_path_buf(),
		})
	}

	pub fn node_path(&self) -> &Path {
		&self.node_path
	}

	/// Allocate a GBM buffer object using explicit DRM modifiers (preferred for `ext-image-copy-capture`).
	pub fn alloc_with_modifiers(
		&self,
		width: u32,
		height: u32,
		fourcc: u32,
		modifiers: &[u64],
	) -> Result<GbmBo, String> {
		let api = api()?;
		let filtered: Vec<u64> = modifiers
			.iter()
			.copied()
			.filter(|&m| m != DRM_FORMAT_MOD_INVALID)
			.collect();
		let bo = if !filtered.is_empty() {
			if let Some(f2) = api.bo_create_with_modifiers2 {
				unsafe {
					f2(
						self.raw,
						width,
						height,
						fourcc,
						filtered.as_ptr(),
						filtered.len() as libc::c_uint,
						GBM_BO_USE_RENDERING,
					)
				}
			} else if let Some(f1) = api.bo_create_with_modifiers {
				unsafe {
					f1(
						self.raw,
						width,
						height,
						fourcc,
						filtered.as_ptr(),
						filtered.len() as libc::c_uint,
					)
				}
			} else {
				std::ptr::null_mut()
			}
		} else {
			std::ptr::null_mut()
		};
		if bo.is_null() {
			return self.alloc_linear(width, height, fourcc);
		}
		unsafe { GbmBo::from_raw(api, bo, width, height, fourcc) }
	}

	/// Allocate a linear GBM buffer object (`GBM_BO_USE_RENDERING | GBM_BO_USE_LINEAR`).
	pub fn alloc_linear(&self, width: u32, height: u32, fourcc: u32) -> Result<GbmBo, String> {
		let api = api()?;
		let bo = unsafe {
			let b = (api.bo_create)(
				self.raw,
				width,
				height,
				fourcc,
				GBM_BO_USE_RENDERING | GBM_BO_USE_LINEAR,
			);
			if b.is_null() {
				(api.bo_create)(self.raw, width, height, fourcc, GBM_BO_USE_RENDERING)
			} else {
				b
			}
		};
		if bo.is_null() {
			return Err(format!("gbm_bo_create({width}x{height}, 0x{fourcc:08x}) failed"));
		}
		unsafe { GbmBo::from_raw(api, bo, width, height, fourcc) }
	}
}

impl Drop for GbmDevice {
	fn drop(&mut self) {
		if let Ok(api) = api() {
			unsafe { (api.destroy_device)(self.raw) };
		}
	}
}

pub struct GbmBo {
	raw: *mut c_void,
	pub width: u32,
	pub height: u32,
	pub fourcc: u32,
	pub modifier: u64,
	pub fds: Vec<OwnedFd>,
	pub strides: Vec<u32>,
	pub offsets: Vec<u32>,
	pub sizes: Vec<usize>,
}

impl GbmBo {
	unsafe fn from_raw(
		api: &'static GbmApi,
		raw: *mut c_void,
		width: u32,
		height: u32,
		fourcc: u32,
	) -> Result<Self, String> {
		let plane_count = api
			.bo_get_plane_count
			.map(|f| f(raw).max(1) as usize)
			.unwrap_or(1);
		let modifier = api
			.bo_get_modifier
			.map(|f| f(raw))
			.unwrap_or(DRM_FORMAT_MOD_LINEAR);

		let mut fds = Vec::with_capacity(plane_count);
		let mut strides = Vec::with_capacity(plane_count);
		let mut offsets = Vec::with_capacity(plane_count);
		let mut sizes = Vec::with_capacity(plane_count);

		for plane in 0..plane_count {
			let fd = if let Some(f) = api.bo_get_fd_for_plane {
				let res = f(raw, plane as libc::c_int);
				if res < 0 && plane == 0 {
					(api.bo_get_fd)(raw)
				} else {
					res
				}
			} else if plane == 0 {
				(api.bo_get_fd)(raw)
			} else {
				-1
			};
			if fd < 0 {
				(api.bo_destroy)(raw);
				return Err(format!("gbm_bo_get_fd_for_plane({plane}) failed"));
			}
			let owned = OwnedFd::from_raw_fd(fd);
			let stride = api
				.bo_get_stride_for_plane
				.map(|f| f(raw, plane as libc::c_int))
				.unwrap_or_else(|| (api.bo_get_stride)(raw));
			let offset = api
				.bo_get_offset
				.map(|f| f(raw, plane as libc::c_int))
				.unwrap_or(0);
			let file_size = fd_byte_size(owned.as_raw_fd())
				.unwrap_or_else(|| (stride as usize) * (height as usize) + offset as usize);
			fds.push(owned);
			strides.push(stride);
			offsets.push(offset);
			sizes.push(file_size);
		}

		Ok(Self {
			raw,
			width,
			height,
			fourcc,
			modifier,
			fds,
			strides,
			offsets,
			sizes,
		})
	}

	pub fn raw_fds(&self) -> Vec<RawFd> {
		self.fds.iter().map(|f| f.as_raw_fd()).collect()
	}
}

impl Drop for GbmBo {
	fn drop(&mut self) {
		if let Ok(api) = api() {
			unsafe { (api.bo_destroy)(self.raw) };
		}
	}
}

fn fd_byte_size(fd: RawFd) -> Option<usize> {
	let sz = unsafe { libc::lseek(fd, 0, libc::SEEK_END) };
	if sz > 0 {
		let _ = unsafe { libc::lseek(fd, 0, libc::SEEK_SET) };
		Some(sz as usize)
	} else {
		None
	}
}

/// Resolve a Linux `dev_t` (advertised by `ext_image_copy_capture_session_v1::dmabuf_device`)
/// to its `/dev/dri/renderD*` node path (mapping primary `cardN` to its sibling `renderD*` if needed).
pub fn resolve_render_node_from_dev_t(dev_bytes: &[u8]) -> Option<PathBuf> {
	let dev_id: u64 = match dev_bytes.len() {
		8 => u64::from_ne_bytes(dev_bytes.try_into().ok()?),
		4 => u32::from_ne_bytes(dev_bytes.try_into().ok()?) as u64,
		_ => return None,
	};
	let want_rdev = dev_id as libc::dev_t;

	// Check /dev/dri/renderD* first for an exact st_rdev match.
	let rd = std::fs::read_dir("/dev/dri").ok()?;
	let mut entries: Vec<PathBuf> = rd.filter_map(|e| Some(e.ok()?.path())).collect();
	entries.sort();

	for path in &entries {
		let name = path.file_name()?.to_str()?;
		if !name.starts_with("renderD") {
			continue;
		}
		if stat_rdev(path) == Some(want_rdev) {
			return Some(path.clone());
		}
	}

	// If the compositor sent the primary `cardN` dev_t, resolve its sibling render node via sysfs.
	for path in &entries {
		let name = path.file_name()?.to_str()?;
		if !name.starts_with("card") {
			continue;
		}
		if stat_rdev(path) == Some(want_rdev) {
			if let Some(rn) = render_node_for_card_name(name) {
				return Some(rn);
			}
		}
	}
	None
}

/// Given `"card0"`, resolve `/sys/class/drm/card0/device/drm/renderD*` -> `/dev/dri/renderD128`.
pub fn render_node_for_card_name(card_name: &str) -> Option<PathBuf> {
	let drm_dir = Path::new("/sys/class/drm")
		.join(card_name)
		.join("device/drm");
	let rd = std::fs::read_dir(drm_dir).ok()?;
	let mut render: Vec<String> = rd
		.filter_map(|e| e.ok()?.file_name().into_string().ok())
		.filter(|n| n.starts_with("renderD"))
		.collect();
	render.sort();
	render.into_iter().next().map(|n| PathBuf::from("/dev/dri").join(n))
}

fn stat_rdev(path: &Path) -> Option<libc::dev_t> {
	use std::os::unix::fs::MetadataExt;
	std::fs::metadata(path).ok().map(|m| m.rdev() as libc::dev_t)
}

#[cfg(test)]
mod tests {
	use super::*;
	use crate::drm_fourcc::{DRM_FORMAT_ARGB8888, DRM_FORMAT_MOD_LINEAR};
	use crate::gst_pipe::{ensure_gst_init, DmabufFrame, GstPipe, GstPipeConfig, PipeSink};
	use gstreamer as gst;
	use std::time::Duration;

	#[test]
	fn live_gbm_dmabuf_zero_copy_into_vah265lpenc() {
		let node = Path::new("/dev/dri/renderD128");
		if !node.exists() {
			return;
		}
		ensure_gst_init().unwrap();
		if gst::ElementFactory::find("vah265lpenc").is_none()
			|| gst::ElementFactory::find("vapostproc").is_none()
		{
			return;
		}
		let dev = GbmDevice::open(node).expect("GbmDevice::open");
		let bo = dev
			.alloc_with_modifiers(
				640,
				360,
				DRM_FORMAT_ARGB8888,
				&[0x0100_0000_0000_0002, DRM_FORMAT_MOD_LINEAR],
			)
			.expect("alloc_with_modifiers");
		assert!(!bo.fds.is_empty());

		let pipe = GstPipe::start(
			&GstPipeConfig {
				fps: 120,
				scale_size: None,
				encoder_fragment:
					"vah265lpenc rate-control=cbr bitrate=8000 target-usage=7 b-frames=0 key-int-max=600"
						.into(),
				use_va_zero_copy: true,
				render_node: Some(node.to_string_lossy().into_owned()),
				cursor_composite: false,
				sink: PipeSink::TestAppSink,
			},
			None,
		)
		.expect("GstPipe start");

		let frame = DmabufFrame {
			width: bo.width,
			height: bo.height,
			fourcc: bo.fourcc,
			modifier: bo.modifier,
			fds: bo.raw_fds(),
			strides: bo.strides.clone(),
			offsets: bo.offsets.clone(),
			sizes: bo.sizes.clone(),
		};
		for _ in 0..5 {
			pipe.push_dmabuf(&frame).expect("push_dmabuf");
			std::thread::sleep(Duration::from_millis(8));
		}
		let sample = pipe
			.pull_test_sample(Duration::from_secs(2))
			.expect("zero-copy DMA-BUF must produce encoded HEVC frames");
		assert!(sample.size > 0);
		assert!(pipe.is_alive());
		pipe.stop();
	}

	#[test]
	fn live_gbm_1080p_120fps_zero_copy_throughput() {
		let node = Path::new("/dev/dri/renderD128");
		if !node.exists() {
			return;
		}
		ensure_gst_init().unwrap();
		if gst::ElementFactory::find("vah265lpenc").is_none()
			|| gst::ElementFactory::find("vapostproc").is_none()
		{
			return;
		}
		let dev = GbmDevice::open(node).expect("GbmDevice::open");
		let mut bos = Vec::with_capacity(3);
		for _ in 0..3 {
			bos.push(
				dev.alloc_with_modifiers(
					1920,
					1080,
					DRM_FORMAT_ARGB8888,
					&[0x0100_0000_0000_0002, DRM_FORMAT_MOD_LINEAR],
				)
				.expect("alloc 1080p GBM bo"),
			);
		}
		let pipe = GstPipe::start(
			&GstPipeConfig {
				fps: 120,
				scale_size: None,
				encoder_fragment:
					"vah265lpenc rate-control=cbr bitrate=20000 target-usage=7 b-frames=0 key-int-max=600"
						.into(),
				use_va_zero_copy: true,
				render_node: Some(node.to_string_lossy().into_owned()),
				cursor_composite: false,
				sink: PipeSink::TestAppSink,
			},
			None,
		)
		.expect("GstPipe 1080p start");

		let frames: Vec<DmabufFrame> = bos
			.iter()
			.map(|bo| DmabufFrame {
				width: bo.width,
				height: bo.height,
				fourcc: bo.fourcc,
				modifier: bo.modifier,
				fds: bo.raw_fds(),
				strides: bo.strides.clone(),
				offsets: bo.offsets.clone(),
				sizes: bo.sizes.clone(),
			})
			.collect();

		// Pace at real 120 Hz (8.33 ms/frame) so `queue leaky=downstream` is tested under real
		// 120 Hz monitor cadence rather than an unpaced burst.
		let t0 = std::time::Instant::now();
		let total = 120usize;
		let mut pulled = 0usize;
		let mut last_sample_at = t0;
		for i in 0..total {
			let target = Duration::from_nanos((i as u64) * 1_000_000_000 / 120);
			if let Some(wait) = target.checked_sub(t0.elapsed()) {
				std::thread::sleep(wait);
			}
			pipe.push_dmabuf(&frames[i % 3]).expect("push 1080p dmabuf");
			while pipe.pull_test_sample(Duration::from_millis(0)).is_some() {
				pulled += 1;
				last_sample_at = std::time::Instant::now();
			}
		}
		while pipe.pull_test_sample(Duration::from_millis(40)).is_some() {
			pulled += 1;
			last_sample_at = std::time::Instant::now();
		}
		let elapsed = last_sample_at.duration_since(t0);
		let fps = pulled as f64 / elapsed.as_secs_f64();
		println!(
			"1080p zero-copy GBM->vapostproc->vah265lpenc @ 120Hz cadence: {pulled}/{total} frames in {:.2}s ({fps:.1} FPS)",
			elapsed.as_secs_f64()
		);
		assert!(pulled >= 115, "expected >= 115/120 encoded frames at 120Hz, got {pulled}");
		assert!(fps >= 110.0, "expected >= 110 FPS sustained zero-copy throughput, got {fps:.1}");
		pipe.stop();
	}
}
