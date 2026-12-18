//! DRM FourCC constants and GStreamer DMA_DRM / VideoFormat conversions.

#![cfg(target_os = "linux")]

use gstreamer_video as gst_video;

pub const fn fourcc(a: u8, b: u8, c: u8, d: u8) -> u32 {
	(a as u32) | ((b as u32) << 8) | ((c as u32) << 16) | ((d as u32) << 24)
}

pub const DRM_FORMAT_XRGB8888: u32 = fourcc(b'X', b'R', b'2', b'4');
pub const DRM_FORMAT_ARGB8888: u32 = fourcc(b'A', b'R', b'2', b'4');
pub const DRM_FORMAT_XBGR8888: u32 = fourcc(b'X', b'B', b'2', b'4');
pub const DRM_FORMAT_ABGR8888: u32 = fourcc(b'A', b'B', b'2', b'4');
pub const DRM_FORMAT_BGRX8888: u32 = fourcc(b'B', b'X', b'2', b'4');
pub const DRM_FORMAT_BGRA8888: u32 = fourcc(b'B', b'A', b'2', b'4');
pub const DRM_FORMAT_RGBX8888: u32 = fourcc(b'R', b'X', b'2', b'4');
pub const DRM_FORMAT_RGBA8888: u32 = fourcc(b'R', b'A', b'2', b'4');
pub const DRM_FORMAT_XRGB2101010: u32 = fourcc(b'X', b'R', b'3', b'0');
pub const DRM_FORMAT_ARGB2101010: u32 = fourcc(b'A', b'R', b'3', b'0');

pub const DRM_FORMAT_MOD_LINEAR: u64 = 0;
pub const DRM_FORMAT_MOD_INVALID: u64 = 0x00ff_ffff_ffff_ffff;

/// Format a FourCC code as a 4-char ASCII string (e.g. `"AR24"`).
pub fn fourcc_to_str(code: u32) -> String {
	let b = code.to_le_bytes();
	String::from_utf8_lossy(&b).into_owned()
}

/// Format a `(fourcc, modifier)` pair into GStreamer's `DMA_DRM` `drm-format` caps string:
/// linear (`0` / `INVALID`) -> `"AR24"`, tiled -> `"AR24:0x0100000000000002"`.
pub fn gst_drm_format_string(code: u32, modifier: u64) -> String {
	let name = fourcc_to_str(code);
	if modifier == DRM_FORMAT_MOD_LINEAR || modifier == DRM_FORMAT_MOD_INVALID {
		name
	} else {
		format!("{name}:0x{modifier:016x}")
	}
}

/// Map a DRM FourCC (little-endian) to a GStreamer `VideoFormat` for linear / SHM buffers.
/// DRM FourCCs name bytes from MSB to LSB (so `XRGB8888` in memory on little-endian is B,G,R,X = `BGRx`).
pub fn fourcc_to_gst_video_format(code: u32) -> Option<gst_video::VideoFormat> {
	match code {
		DRM_FORMAT_XRGB8888 => Some(gst_video::VideoFormat::Bgrx),
		DRM_FORMAT_ARGB8888 => Some(gst_video::VideoFormat::Bgra),
		DRM_FORMAT_XBGR8888 => Some(gst_video::VideoFormat::Rgbx),
		DRM_FORMAT_ABGR8888 => Some(gst_video::VideoFormat::Rgba),
		DRM_FORMAT_BGRX8888 => Some(gst_video::VideoFormat::Xrgb),
		DRM_FORMAT_BGRA8888 => Some(gst_video::VideoFormat::Argb),
		DRM_FORMAT_RGBX8888 => Some(gst_video::VideoFormat::Xbgr),
		DRM_FORMAT_RGBA8888 => Some(gst_video::VideoFormat::Abgr),
		DRM_FORMAT_XRGB2101010 | DRM_FORMAT_ARGB2101010 => Some(gst_video::VideoFormat::Bgr10a2Le),
		_ => None,
	}
}

/// Map Wayland `wl_shm::Format` raw u32 values (0 = ARGB8888, 1 = XRGB8888, else DRM fourcc)
/// to a DRM FourCC.
pub fn wl_shm_to_drm_fourcc(shm_fmt: u32) -> u32 {
	match shm_fmt {
		0 => DRM_FORMAT_ARGB8888,
		1 => DRM_FORMAT_XRGB8888,
		other => other,
	}
}

/// Opaque-equivalent FourCC remap for VA-API drivers whose `vapostproc` DMA_DRM caps list
/// `AR24` (`ARGB8888`) / `AB24` (`ABGR8888`) / `AR30` (`ARGB2101010`) but omit `XR24` / `XR30`.
/// Same 32-bit pixel layout in memory; safe for opaque desktop scanouts.
pub fn va_dma_drm_alias(code: u32) -> Option<u32> {
	match code {
		DRM_FORMAT_XRGB8888 => Some(DRM_FORMAT_ARGB8888),
		DRM_FORMAT_XBGR8888 => Some(DRM_FORMAT_ABGR8888),
		DRM_FORMAT_XRGB2101010 => Some(DRM_FORMAT_ARGB2101010),
		_ => None,
	}
}

/// Bytes per pixel for supported 32-bit DRM formats.
pub fn bpp(code: u32) -> Option<u32> {
	fourcc_to_gst_video_format(code).map(|_| 4)
}

#[cfg(test)]
mod tests {
	use super::*;

	#[test]
	fn drm_format_strings_match_gst_convention() {
		assert_eq!(gst_drm_format_string(DRM_FORMAT_ARGB8888, 0), "AR24");
		assert_eq!(
			gst_drm_format_string(DRM_FORMAT_ARGB8888, 0x0100_0000_0000_0002),
			"AR24:0x0100000000000002"
		);
		assert_eq!(
			gst_drm_format_string(DRM_FORMAT_XRGB8888, DRM_FORMAT_MOD_INVALID),
			"XR24"
		);
	}

	#[test]
	fn shm_and_fourcc_mappings() {
		assert_eq!(wl_shm_to_drm_fourcc(0), DRM_FORMAT_ARGB8888);
		assert_eq!(wl_shm_to_drm_fourcc(1), DRM_FORMAT_XRGB8888);
		assert_eq!(
			fourcc_to_gst_video_format(DRM_FORMAT_XRGB8888),
			Some(gst_video::VideoFormat::Bgrx)
		);
		assert_eq!(
			fourcc_to_gst_video_format(DRM_FORMAT_ARGB8888),
			Some(gst_video::VideoFormat::Bgra)
		);
		assert_eq!(va_dma_drm_alias(DRM_FORMAT_XRGB8888), Some(DRM_FORMAT_ARGB8888));
	}
}
