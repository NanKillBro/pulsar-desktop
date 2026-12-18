//! Linux Wayland wlroots (`ext-image-copy-capture-v1` / `zwlr_screencopy_manager_v1`) and
//! DRM/KMS zero-copy capture feeding a shared in-process GStreamer `appsrc` pipeline.

#[cfg(target_os = "linux")]
pub mod drm_fourcc;
#[cfg(target_os = "linux")]
pub mod gbm;
#[cfg(target_os = "linux")]
pub mod gst_pipe;
#[cfg(target_os = "linux")]
pub mod kms;
#[cfg(target_os = "linux")]
pub mod wlroots;

use serde::{Deserialize, Serialize};

/// User/env selectable Linux capture backend preference.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum CaptureBackendPref {
	#[default]
	Auto,
	Wlroots,
	Kms,
	Portal,
}

impl CaptureBackendPref {
	pub fn parse(s: &str) -> Self {
		match s.trim().to_ascii_lowercase().as_str() {
			"wlroots" | "wlr" | "screencopy" => Self::Wlroots,
			"kms" | "drm" | "kmsgrab" => Self::Kms,
			"portal" | "pipewire" | "xdg" => Self::Portal,
			_ => Self::Auto,
		}
	}

	/// Resolve preference with `PULSAR_CAPTURE` env var taking precedence over config.
	pub fn resolve(cfg_value: &str) -> Self {
		if let Ok(env) = std::env::var("PULSAR_CAPTURE") {
			if !env.trim().is_empty() {
				return Self::parse(&env);
			}
		}
		Self::parse(cfg_value)
	}
}

/// Which backend is actively capturing a running stream.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ActiveBackend {
	WlrootsExt,
	WlrootsScreencopy,
	Kms,
}

impl ActiveBackend {
	pub fn label(self) -> &'static str {
		match self {
			Self::WlrootsExt => "wlroots",
			Self::WlrootsScreencopy => "wlroots-legacy",
			Self::Kms => "KMS",
		}
	}
}

/// Out-of-band cursor event produced by KMS when `cursor_external == true`.
#[derive(Clone, Debug)]
pub enum CursorEvent {
	Pos { x: f32, y: f32 },
	Shape { w: u32, h: u32, hot_x: u32, hot_y: u32, rgba_png: Vec<u8> },
	Hidden,
}

pub type CursorEventFn = Box<dyn Fn(CursorEvent) + Send + Sync + 'static>;

/// Combined probe snapshot returned to the Settings UI.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct LinuxCaptureStatus {
	pub wayland: bool,
	pub wlroots_available: bool,
	pub wlroots_ext: bool,
	pub wlroots_legacy: bool,
	pub kms_helper_path: Option<String>,
	pub kms_cap_sys_admin: bool,
	pub kms_available: bool,
	pub kms_connectors: Vec<String>,
}

#[cfg(target_os = "linux")]
pub fn probe_status(is_wayland: bool) -> LinuxCaptureStatus {
	let wl = if is_wayland {
		wlroots::probe_wlroots()
	} else {
		wlroots::WlrootsProbe::default()
	};
	let km = kms::probe_kms();
	LinuxCaptureStatus {
		wayland: is_wayland,
		wlroots_available: wl.available,
		wlroots_ext: wl.has_ext_capture,
		wlroots_legacy: wl.has_wlr_screencopy,
		kms_helper_path: km.helper_path,
		kms_cap_sys_admin: km.has_cap_sys_admin,
		kms_available: km.available,
		kms_connectors: km.connectors,
	}
}

#[cfg(not(target_os = "linux"))]
pub fn probe_status(_is_wayland: bool) -> LinuxCaptureStatus {
	LinuxCaptureStatus::default()
}

/// Request parameters for starting a native Linux capture (`Wlroots` or `KMS`).
#[cfg(target_os = "linux")]
#[derive(Clone, Debug)]
pub struct StartParams {
	pub pref: CaptureBackendPref,
	pub display_idx: u32,
	pub connector_name: Option<String>,
	pub cursor_external: bool,
	pub fps: u32,
	pub scale_size: Option<(u32, u32)>,
	pub encoder_fragment: String,
	pub use_va_zero_copy: bool,
	pub render_node: Option<String>,
	pub dest_host: String,
	pub dest_port: u16,
}

/// Active native Linux capture session (`Wlroots` or `KMS`).
#[cfg(target_os = "linux")]
pub enum LinuxCapture {
	Wlroots(wlroots::WlrootsCapture),
	Kms(kms::KmsCapture),
}

#[cfg(target_os = "linux")]
impl LinuxCapture {
	/// Attempt to start capture according to `params.pref`:
	/// - `Portal` -> returns `Err("portal requested")` so caller falls through to `WaylandCapture`.
	/// - `Auto` -> tries `Wlroots`, then `KMS` (if helper has `CAP_SYS_ADMIN`), else returns `Err` for Portal fallback.
	/// - `Wlroots` -> tries `Wlroots` only.
	/// - `Kms` -> tries `KMS` only.
	pub fn start(
		params: StartParams,
		cursor_cb: Option<CursorEventFn>,
		encode_ms: Option<gst_pipe::EncodeMsFn>,
	) -> Result<Self, String> {
		if params.pref == CaptureBackendPref::Portal {
			return Err("portal explicitly selected".into());
		}

		let gst_cfg = gst_pipe::GstPipeConfig {
			fps: params.fps,
			scale_size: params.scale_size,
			encoder_fragment: params.encoder_fragment,
			use_va_zero_copy: params.use_va_zero_copy,
			render_node: params.render_node,
			cursor_composite: false,
			sink: gst_pipe::PipeSink::Udp {
				host: params.dest_host,
				port: params.dest_port,
			},
		};

		let mut encode_ms = encode_ms;
		let timeout = std::time::Duration::from_secs(4);
		let mut errors: Vec<String> = Vec::new();

		if matches!(params.pref, CaptureBackendPref::Auto | CaptureBackendPref::Wlroots) {
			let wl_cfg = wlroots::WlrootsConfig {
				display_idx: params.display_idx,
				gst: gst_cfg.clone(),
				force_legacy_screencopy: false,
			};
			match wlroots::start_wlroots(wl_cfg, encode_ms.take(), timeout) {
				Ok(cap) => {
					tracing::info!(backend = cap.backend.label(), "linux-capture: wlroots active");
					return Ok(Self::Wlroots(cap));
				}
				Err(e) => {
					tracing::info!(err = %e, "linux-capture: wlroots unavailable");
					errors.push(format!("wlroots: {e}"));
				}
			}
		}

		if matches!(params.pref, CaptureBackendPref::Auto | CaptureBackendPref::Kms) {
			let kms_probe = kms::probe_kms();
			if kms_probe.available || params.pref == CaptureBackendPref::Kms {
				let kms_cfg = kms::KmsConfig {
					display_idx: params.display_idx,
					connector_name: params.connector_name,
					cursor_external: params.cursor_external,
					gst: gst_cfg,
				};
				match kms::start_kms(kms_cfg, cursor_cb, encode_ms, timeout) {
					Ok(cap) => {
						tracing::info!("linux-capture: KMS DRM active");
						return Ok(Self::Kms(cap));
					}
					Err(e) => {
						tracing::info!(err = %e, "linux-capture: KMS unavailable");
						errors.push(format!("kms: {e}"));
					}
				}
			} else {
				errors.push("kms: helper missing or lacks CAP_SYS_ADMIN".into());
			}
		}

		Err(errors.join("; "))
	}

	pub fn backend(&self) -> ActiveBackend {
		match self {
			Self::Wlroots(c) => c.backend,
			Self::Kms(_) => ActiveBackend::Kms,
		}
	}

	pub fn is_alive(&self) -> bool {
		match self {
			Self::Wlroots(c) => c.is_alive(),
			Self::Kms(c) => c.is_alive(),
		}
	}

	pub fn frames_encoded(&self) -> u64 {
		self.pipe().frames_encoded()
	}

	pub fn set_bitrate(&self, kbps: u32) -> bool {
		self.pipe().set_bitrate(kbps)
	}

	pub fn request_keyframe(&self) -> bool {
		match self {
			Self::Wlroots(c) => c.pipe.request_keyframe(),
			Self::Kms(c) => c.request_keyframe(),
		}
	}

	pub fn set_short_gop(&self, active: bool) {
		self.pipe().set_short_gop(active);
	}

	pub fn stop(self) {
		match self {
			Self::Wlroots(c) => c.stop(),
			Self::Kms(c) => c.stop(),
		}
	}

	fn pipe(&self) -> &gst_pipe::GstPipe {
		match self {
			Self::Wlroots(c) => &c.pipe,
			Self::Kms(c) => &c.pipe,
		}
	}
}

#[cfg(test)]
mod tests {
	use super::*;

	#[test]
	fn backend_pref_parsing() {
		assert_eq!(CaptureBackendPref::parse("auto"), CaptureBackendPref::Auto);
		assert_eq!(CaptureBackendPref::parse("wlroots"), CaptureBackendPref::Wlroots);
		assert_eq!(CaptureBackendPref::parse("KMS"), CaptureBackendPref::Kms);
		assert_eq!(CaptureBackendPref::parse("portal"), CaptureBackendPref::Portal);
		assert_eq!(CaptureBackendPref::parse("unknown"), CaptureBackendPref::Auto);
	}
}
