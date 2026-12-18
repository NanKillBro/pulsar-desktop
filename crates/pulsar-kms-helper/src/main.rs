//! Minimal privileged DRM/KMS scanout capture helper (`pulsar-kms-helper`).
//!
//! Designed to carry ONLY `cap_sys_admin+ep` (via `setcap`) while the main `pulsar` GUI
//! binary remains completely unprivileged. Links only `libc` + runtime-loaded `libdrm.so.2`.
//!
//! Usage:
//! - `pulsar-kms-helper --check` — prints JSON capability & active DRM connector info, exits 0 if
//!   `CAP_SYS_ADMIN` is effective and at least one DRM card is accessible, else non-zero.
//! - `pulsar-kms-helper --socket-fd <fd>` — spawned by `pulsar` over a `SOCK_SEQPACKET` Unix
//!   socketpair; streams primary scanout and cursor plane DMA-BUF fds via `SCM_RIGHTS`.

#[cfg(not(target_os = "linux"))]
fn main() {
	eprintln!("pulsar-kms-helper is Linux-only");
	std::process::exit(1);
}

#[cfg(target_os = "linux")]
mod linux {
	use std::ffi::{c_char, c_int, c_uint, c_void, CStr};
	use std::fs::OpenOptions;
	use std::os::fd::{AsRawFd, FromRawFd, OwnedFd, RawFd};
	use std::path::PathBuf;
	use std::time::{Duration, Instant};

	use libloading::Library;
	use pulsar_kms_helper::ipc::{recv_with_fds, send_with_fds};
	use pulsar_kms_helper::{
		has_cap_sys_admin, CursorMeta, FrameMsg, StartRequest, CMD_FORCE_SNAPSHOT, CMD_START,
		CMD_STOP, MAX_PLANES, MSG_ERROR, MSG_FRAME, PROTO_VERSION,
	};

	const DRM_CLIENT_CAP_UNIVERSAL_PLANES: u64 = 2;
	const DRM_CLIENT_CAP_ATOMIC: u64 = 3;
	const DRM_CLIENT_CAP_CURSOR_PLANE_HOTSPOT: u64 = 6;
	const DRM_MODE_OBJECT_PLANE: u32 = 0xeeee_eeee;
	const DRM_MODE_CONNECTED: u32 = 1;
	const DRM_MODE_FB_MODIFIERS: u32 = 1 << 1;
	const DRM_PLANE_TYPE_PRIMARY: u64 = 1;
	const DRM_PLANE_TYPE_CURSOR: u64 = 2;
	const DRM_CLOEXEC: u32 = libc::O_CLOEXEC as u32;

	// `_IOW('d', 0x09, struct drm_gem_close)` -> 0x40086409 on x86_64/aarch64 Linux.
	const DRM_IOCTL_GEM_CLOSE: libc::Ioctl = 0x4008_6409u32 as libc::Ioctl;

	#[repr(C)]
	struct DrmGemClose {
		handle: u32,
		pad: u32,
	}

	#[repr(C)]
	struct DrmModeRes {
		count_fbs: c_int,
		fbs: *mut u32,
		count_crtcs: c_int,
		crtcs: *mut u32,
		count_connectors: c_int,
		connectors: *mut u32,
		count_encoders: c_int,
		encoders: *mut u32,
		min_width: u32,
		max_width: u32,
		min_height: u32,
		max_height: u32,
	}

	#[repr(C)]
	struct DrmModeConnector {
		connector_id: u32,
		encoder_id: u32,
		connector_type: u32,
		connector_type_id: u32,
		connection: u32,
		mm_width: u32,
		mm_height: u32,
		subpixel: u32,
		count_modes: c_int,
		modes: *mut c_void,
		count_props: c_int,
		props: *mut u32,
		prop_values: *mut u64,
		count_encoders: c_int,
		encoders: *mut u32,
	}

	#[repr(C)]
	struct DrmModeEncoder {
		encoder_id: u32,
		encoder_type: u32,
		crtc_id: u32,
		possible_crtcs: u32,
		possible_clones: u32,
	}

	#[repr(C)]
	struct DrmModePlaneRes {
		count_planes: u32,
		planes: *mut u32,
	}

	#[repr(C)]
	struct DrmModePlane {
		count_formats: u32,
		formats: *mut u32,
		plane_id: u32,
		crtc_id: u32,
		fb_id: u32,
		crtc_x: u32,
		crtc_y: u32,
		x: u32,
		y: u32,
		possible_crtcs: u32,
		gamma_size: u32,
	}

	#[repr(C)]
	struct DrmModeObjectProperties {
		count_props: u32,
		props: *mut u32,
		prop_values: *mut u64,
	}

	#[repr(C)]
	struct DrmModePropertyRes {
		prop_id: u32,
		flags: u32,
		name: [c_char; 32],
		count_values: c_int,
		values: *mut u64,
		count_enums: c_int,
		enums: *mut c_void,
		count_blobs: c_int,
		blob_ids: *mut u32,
	}

	#[repr(C)]
	struct DrmModeFB2 {
		fb_id: u32,
		width: u32,
		height: u32,
		pixel_format: u32,
		modifier: u64,
		flags: u32,
		handles: [u32; 4],
		pitches: [u32; 4],
		offsets: [u32; 4],
	}

	struct DrmApi {
		_lib: Library,
		set_client_cap: unsafe extern "C" fn(fd: c_int, cap: u64, value: u64) -> c_int,
		get_resources: unsafe extern "C" fn(fd: c_int) -> *mut DrmModeRes,
		free_resources: unsafe extern "C" fn(ptr: *mut DrmModeRes),
		get_connector_current: unsafe extern "C" fn(fd: c_int, conn_id: u32) -> *mut DrmModeConnector,
		free_connector: unsafe extern "C" fn(ptr: *mut DrmModeConnector),
		get_encoder: unsafe extern "C" fn(fd: c_int, enc_id: u32) -> *mut DrmModeEncoder,
		free_encoder: unsafe extern "C" fn(ptr: *mut DrmModeEncoder),
		get_plane_resources: unsafe extern "C" fn(fd: c_int) -> *mut DrmModePlaneRes,
		free_plane_resources: unsafe extern "C" fn(ptr: *mut DrmModePlaneRes),
		get_plane: unsafe extern "C" fn(fd: c_int, plane_id: u32) -> *mut DrmModePlane,
		free_plane: unsafe extern "C" fn(ptr: *mut DrmModePlane),
		object_get_props:
			unsafe extern "C" fn(fd: c_int, obj_id: u32, obj_type: u32) -> *mut DrmModeObjectProperties,
		free_object_props: unsafe extern "C" fn(ptr: *mut DrmModeObjectProperties),
		get_property: unsafe extern "C" fn(fd: c_int, prop_id: u32) -> *mut DrmModePropertyRes,
		free_property: unsafe extern "C" fn(ptr: *mut DrmModePropertyRes),
		get_fb2: unsafe extern "C" fn(fd: c_int, fb_id: u32) -> *mut DrmModeFB2,
		free_fb2: unsafe extern "C" fn(ptr: *mut DrmModeFB2),
		prime_handle_to_fd:
			unsafe extern "C" fn(fd: c_int, handle: u32, flags: u32, prime_fd: *mut c_int) -> c_int,
		get_connector_type_name: Option<unsafe extern "C" fn(conn_type: c_uint) -> *const c_char>,
	}

	impl DrmApi {
		fn load() -> Result<Self, String> {
			unsafe {
				let lib = Library::new("libdrm.so.2")
					.or_else(|_| Library::new("libdrm.so"))
					.map_err(|e| format!("failed to load libdrm: {e}"))?;
				macro_rules! sym {
					($name:literal) => {
						*lib.get($name)
							.map_err(|e| format!("missing symbol {:?}: {e}", $name))?
					};
				}
				let get_connector_type_name = lib
					.get::<unsafe extern "C" fn(c_uint) -> *const c_char>(
						b"drmModeGetConnectorTypeName\0",
					)
					.ok()
					.map(|s| *s);
				Ok(Self {
					set_client_cap: sym!(b"drmSetClientCap\0"),
					get_resources: sym!(b"drmModeGetResources\0"),
					free_resources: sym!(b"drmModeFreeResources\0"),
					get_connector_current: sym!(b"drmModeGetConnectorCurrent\0"),
					free_connector: sym!(b"drmModeFreeConnector\0"),
					get_encoder: sym!(b"drmModeGetEncoder\0"),
					free_encoder: sym!(b"drmModeFreeEncoder\0"),
					get_plane_resources: sym!(b"drmModeGetPlaneResources\0"),
					free_plane_resources: sym!(b"drmModeFreePlaneResources\0"),
					get_plane: sym!(b"drmModeGetPlane\0"),
					free_plane: sym!(b"drmModeFreePlane\0"),
					object_get_props: sym!(b"drmModeObjectGetProperties\0"),
					free_object_props: sym!(b"drmModeFreeObjectProperties\0"),
					get_property: sym!(b"drmModeGetProperty\0"),
					free_property: sym!(b"drmModeFreeProperty\0"),
					get_fb2: sym!(b"drmModeGetFB2\0"),
					free_fb2: sym!(b"drmModeFreeFB2\0"),
					prime_handle_to_fd: sym!(b"drmPrimeHandleToFD\0"),
					get_connector_type_name,
					_lib: lib,
				})
			}
		}

		fn connector_name(&self, conn_type: u32, type_id: u32) -> String {
			if let Some(f) = self.get_connector_type_name {
				let p = unsafe { f(conn_type) };
				if !p.is_null() {
					if let Ok(s) = unsafe { CStr::from_ptr(p) }.to_str() {
						return format!("{s}-{type_id}");
					}
				}
			}
			let prefix = match conn_type {
				1 => "VGA",
				2 => "DVI-I",
				3 => "DVI-D",
				4 => "DVI-A",
				7 => "LVDS",
				10 => "DP",
				11 => "HDMI-A",
				12 => "HDMI-B",
				14 => "eDP",
				15 => "Virtual",
				16 => "DSI",
				18 => "Writeback",
				_ => "Unknown",
			};
			format!("{prefix}-{type_id}")
		}
	}

	struct ActiveOutput {
		card_idx: u32,
		card_path: PathBuf,
		connector_name: String,
		crtc_id: u32,
	}

	fn list_drm_cards() -> Vec<(u32, PathBuf)> {
		let Ok(rd) = std::fs::read_dir("/dev/dri") else {
			return Vec::new();
		};
		let mut cards: Vec<(u32, PathBuf)> = rd
			.filter_map(|e| {
				let p = e.ok()?.path();
				let name = p.file_name()?.to_str()?;
				let idx: u32 = name.strip_prefix("card")?.parse().ok()?;
				Some((idx, p))
			})
			.collect();
		cards.sort_by_key(|(idx, _)| *idx);
		cards
	}

	fn enumerate_active_outputs(drm: &DrmApi) -> Vec<ActiveOutput> {
		let mut out = Vec::new();
		for (card_idx, card_path) in list_drm_cards() {
			let Ok(file) = OpenOptions::new().read(true).write(true).open(&card_path)
				.or_else(|_| OpenOptions::new().read(true).open(&card_path))
			else {
				continue;
			};
			let fd = file.as_raw_fd();
			let res = unsafe { (drm.get_resources)(fd) };
			if res.is_null() {
				continue;
			}
			unsafe {
				let conns = std::slice::from_raw_parts((*res).connectors, (*res).count_connectors.max(0) as usize);
				for &cid in conns {
					let conn = (drm.get_connector_current)(fd, cid);
					if conn.is_null() {
						continue;
					}
					if (*conn).connection == DRM_MODE_CONNECTED && (*conn).encoder_id != 0 {
						let enc = (drm.get_encoder)(fd, (*conn).encoder_id);
						if !enc.is_null() {
							let crtc_id = (*enc).crtc_id;
							(drm.free_encoder)(enc);
							if crtc_id != 0 {
								let name = drm.connector_name((*conn).connector_type, (*conn).connector_type_id);
								out.push(ActiveOutput {
									card_idx,
									card_path: card_path.clone(),
									connector_name: name,
									crtc_id,
								});
							}
						}
					}
					(drm.free_connector)(conn);
				}
				(drm.free_resources)(res);
			}
		}
		out
	}

	#[derive(Default)]
	struct PlaneProps {
		plane_type: Option<u64>,
		crtc_id: u32,
		fb_id: u32,
		crtc_x: i32,
		crtc_y: i32,
		hot_x: i32,
		hot_y: i32,
	}

	fn read_plane_props(drm: &DrmApi, fd: RawFd, plane_id: u32) -> PlaneProps {
		let mut out = PlaneProps::default();
		unsafe {
			let plane = (drm.get_plane)(fd, plane_id);
			if !plane.is_null() {
				out.crtc_id = (*plane).crtc_id;
				out.fb_id = (*plane).fb_id;
				out.crtc_x = (*plane).crtc_x as i32;
				out.crtc_y = (*plane).crtc_y as i32;
				(drm.free_plane)(plane);
			}
			let props = (drm.object_get_props)(fd, plane_id, DRM_MODE_OBJECT_PLANE);
			if props.is_null() {
				return out;
			}
			let n = (*props).count_props as usize;
			let ids = std::slice::from_raw_parts((*props).props, n);
			let vals = std::slice::from_raw_parts((*props).prop_values, n);
			for i in 0..n {
				let p = (drm.get_property)(fd, ids[i]);
				if p.is_null() {
					continue;
				}
				let name = CStr::from_ptr((*p).name.as_ptr()).to_str().unwrap_or("");
				match name {
					"type" => out.plane_type = Some(vals[i]),
					"CRTC_ID" => out.crtc_id = vals[i] as u32,
					"FB_ID" => out.fb_id = vals[i] as u32,
					"CRTC_X" => out.crtc_x = (vals[i] as i64) as i32,
					"CRTC_Y" => out.crtc_y = (vals[i] as i64) as i32,
					"HOTSPOT_X" => out.hot_x = (vals[i] as i64) as i32,
					"HOTSPOT_Y" => out.hot_y = (vals[i] as i64) as i32,
					_ => {}
				}
				(drm.free_property)(p);
			}
			(drm.free_object_props)(props);
		}
		out
	}

	struct ExportedFb {
		width: u32,
		height: u32,
		fourcc: u32,
		modifier: u64,
		num_planes: u32,
		strides: [u32; MAX_PLANES],
		offsets: [u32; MAX_PLANES],
		fds: Vec<OwnedFd>,
	}

	fn export_fb2(drm: &DrmApi, drm_fd: RawFd, fb_id: u32) -> Result<ExportedFb, String> {
		unsafe {
			let fb = (drm.get_fb2)(drm_fd, fb_id);
			if fb.is_null() {
				return Err(format!("drmModeGetFB2({fb_id}) failed: {}", std::io::Error::last_os_error()));
			}
			let width = (*fb).width;
			let height = (*fb).height;
			let fourcc = (*fb).pixel_format;
			let modifier = if ((*fb).flags & DRM_MODE_FB_MODIFIERS) != 0 {
				(*fb).modifier
			} else {
				0
			};
			let handles = (*fb).handles;
			let pitches = (*fb).pitches;
			let offsets = (*fb).offsets;
			(drm.free_fb2)(fb);

			let mut num_planes = 0usize;
			let mut fds = Vec::new();
			let mut out_strides = [0u32; MAX_PLANES];
			let mut out_offsets = [0u32; MAX_PLANES];
			let mut export_err: Option<String> = None;

			for i in 0..MAX_PLANES {
				if handles[i] == 0 {
					break;
				}
				let mut prime_fd: c_int = -1;
				let rc = (drm.prime_handle_to_fd)(drm_fd, handles[i], DRM_CLOEXEC, &mut prime_fd);
				if rc != 0 || prime_fd < 0 {
					export_err = Some(format!(
						"drmPrimeHandleToFD(handle={}) failed: {}",
						handles[i],
						std::io::Error::last_os_error()
					));
					break;
				}
				fds.push(OwnedFd::from_raw_fd(prime_fd));
				out_strides[i] = pitches[i];
				out_offsets[i] = offsets[i];
				num_planes += 1;
			}

			// Always close every unique GEM handle acquired by drmModeGetFB2 to prevent kernel leaks.
			let mut closed = [0u32; MAX_PLANES];
			let mut n_closed = 0usize;
			for &h in &handles {
				if h == 0 || closed[..n_closed].contains(&h) {
					continue;
				}
				let mut req = DrmGemClose { handle: h, pad: 0 };
				let _ = libc::ioctl(drm_fd, DRM_IOCTL_GEM_CLOSE, &mut req);
				closed[n_closed] = h;
				n_closed += 1;
			}

			if let Some(err) = export_err {
				return Err(err);
			}
			if num_planes == 0 {
				return Err(format!("fb {fb_id} has zero GEM handles (missing CAP_SYS_ADMIN?)"));
			}
			Ok(ExportedFb {
				width,
				height,
				fourcc,
				modifier,
				num_planes: num_planes as u32,
				strides: out_strides,
				offsets: out_offsets,
				fds,
			})
		}
	}

	fn send_error(sock: RawFd, msg: &str) {
		let mut buf = Vec::with_capacity(4 + msg.len());
		buf.extend_from_slice(&MSG_ERROR.to_le_bytes());
		buf.extend_from_slice(msg.as_bytes());
		let _ = send_with_fds(sock, &buf, &[]);
	}

	fn run_check() -> i32 {
		let cap = has_cap_sys_admin();
		let drm = DrmApi::load();
		let connectors: Vec<String> = match drm {
			Ok(ref api) => enumerate_active_outputs(api)
				.into_iter()
				.map(|o| format!("{}:card{}", o.connector_name, o.card_idx))
				.collect(),
			Err(_) => Vec::new(),
		};
		let list_json: Vec<String> = connectors
			.iter()
			.map(|c| format!("\"{}\"", c.replace('"', "")))
			.collect();
		println!(
			r#"{{"cap_sys_admin":{},"connectors":[{}]}}"#,
			cap,
			list_json.join(",")
		);
		if cap && !connectors.is_empty() {
			0
		} else {
			2
		}
	}

	fn run_capture(sock: RawFd) -> Result<(), String> {
		// Ensure this helper terminates immediately if the parent `pulsar` process exits.
		unsafe {
			libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM);
		}
		if !has_cap_sys_admin() {
			return Err("pulsar-kms-helper lacks CAP_SYS_ADMIN (run: sudo setcap cap_sys_admin+ep <helper>)".into());
		}
		let drm = DrmApi::load()?;

		let mut req_buf = [0u8; 128];
		let (n, _) = recv_with_fds(sock, &mut req_buf).map_err(|e| format!("recv start req: {e}"))?;
		let req = StartRequest::from_bytes(&req_buf[..n])
			.filter(|r| r.version == PROTO_VERSION && r.cmd == CMD_START)
			.ok_or_else(|| "invalid StartRequest from parent".to_string())?;

		let outputs = enumerate_active_outputs(&drm);
		if outputs.is_empty() {
			return Err("no active DRM CRTC/connector found".into());
		}
		let picked = if let Some(name) = req.connector_str() {
			outputs
				.iter()
				.find(|o| o.connector_name == name)
				.unwrap_or(&outputs[(req.display_idx as usize).min(outputs.len() - 1)])
		} else {
			&outputs[(req.display_idx as usize).min(outputs.len() - 1)]
		};

		let card_file = OpenOptions::new()
			.read(true)
			.write(true)
			.open(&picked.card_path)
			.or_else(|_| OpenOptions::new().read(true).open(&picked.card_path))
			.map_err(|e| format!("open {}: {e}", picked.card_path.display()))?;
		let drm_fd = card_file.as_raw_fd();

		unsafe {
			let _ = (drm.set_client_cap)(drm_fd, DRM_CLIENT_CAP_UNIVERSAL_PLANES, 1);
			let _ = (drm.set_client_cap)(drm_fd, DRM_CLIENT_CAP_ATOMIC, 1);
			let _ = (drm.set_client_cap)(drm_fd, DRM_CLIENT_CAP_CURSOR_PLANE_HOTSPOT, 1);
		}

		// Discover plane IDs on this card once.
		let plane_ids = unsafe {
			let pres = (drm.get_plane_resources)(drm_fd);
			if pres.is_null() {
				return Err("drmModeGetPlaneResources returned null".into());
			}
			let ids = std::slice::from_raw_parts((*pres).planes, (*pres).count_planes as usize).to_vec();
			(drm.free_plane_resources)(pres);
			ids
		};

		let mut primary_plane_id: Option<u32> = None;
		let mut cursor_plane_id: Option<u32> = None;
		for &pid in &plane_ids {
			let props = read_plane_props(&drm, drm_fd, pid);
			if props.crtc_id == picked.crtc_id {
				match props.plane_type {
					Some(DRM_PLANE_TYPE_PRIMARY) => primary_plane_id = Some(pid),
					Some(DRM_PLANE_TYPE_CURSOR) => cursor_plane_id = Some(pid),
					_ => {}
				}
			}
		}
		let primary_pid = primary_plane_id
			.ok_or_else(|| format!("no primary DRM plane bound to CRTC {}", picked.crtc_id))?;

		// Poll DRM plane fb_id at 2× target_fps (2..=8 ms) so sleep jitter never misses a
		// 120.213 Hz page flip; we still only export/send when primary_fb or cursor changes.
		let poll_interval = Duration::from_nanos(1_000_000_000u64 / (req.max_fps.max(1) as u64 * 2))
			.clamp(Duration::from_millis(2), Duration::from_millis(8));
		let always_send = std::env::var("PULSAR_KMS_ALWAYS_SEND").as_deref() == Ok("1");
		let started = Instant::now();

		let mut last_primary_fb = 0u32;
		let mut last_cursor_fb = 0u32;
		let mut last_cursor_state: (bool, i32, i32, u32) = (false, 0, 0, 0);
		let mut last_primary_meta: Option<(u32, u32, u32, u64, u32, [u32; MAX_PLANES], [u32; MAX_PLANES])> = None;
		let mut force_snapshot = true;

		loop {
			let tick_start = Instant::now();

			// Drain non-blocking control commands from parent (`CMD_STOP` / `CMD_FORCE_SNAPSHOT`).
			loop {
				let mut pfd = libc::pollfd {
					fd: sock,
					events: libc::POLLIN | libc::POLLHUP,
					revents: 0,
				};
				let rc = unsafe { libc::poll(&mut pfd, 1, 0) };
				if rc <= 0 {
					break;
				}
				if (pfd.revents & (libc::POLLHUP | libc::POLLERR)) != 0 {
					return Ok(());
				}
				let mut cbuf = [0u8; 64];
				match recv_with_fds(sock, &mut cbuf) {
					Ok((0, _)) => return Ok(()),
					Ok((n, _)) if n >= 4 => {
						let cmd = u32::from_le_bytes(cbuf[0..4].try_into().unwrap());
						if cmd == CMD_STOP {
							return Ok(());
						}
						if cmd == CMD_FORCE_SNAPSHOT {
							force_snapshot = true;
						}
					}
					Ok(_) => {}
					Err(_) => return Ok(()),
				}
			}

			let p_props = read_plane_props(&drm, drm_fd, primary_pid);
			let primary_fb = p_props.fb_id;
			if primary_fb == 0 {
				std::thread::sleep(Duration::from_millis(16));
				continue;
			}

			let mut cursor_meta = CursorMeta::default();
			let mut cursor_changed = false;
			let mut cursor_fb_changed = false;
			if req.want_cursor != 0 {
				if let Some(cpid) = cursor_plane_id {
					let c_props = read_plane_props(&drm, drm_fd, cpid);
					let vis = c_props.fb_id != 0 && c_props.crtc_id == picked.crtc_id;
					let cur_state = (vis, c_props.crtc_x, c_props.crtc_y, c_props.fb_id);
					cursor_changed = cur_state != last_cursor_state;
					cursor_fb_changed = vis && c_props.fb_id != last_cursor_fb;
					last_cursor_state = cur_state;
					if vis {
						cursor_meta.visible = 1;
						cursor_meta.fb_id = c_props.fb_id;
						cursor_meta.x = c_props.crtc_x;
						cursor_meta.y = c_props.crtc_y;
						cursor_meta.hot_x = c_props.hot_x;
						cursor_meta.hot_y = c_props.hot_y;
					} else {
						last_cursor_fb = 0;
					}
				}
			}

			let primary_changed = force_snapshot || always_send || primary_fb != last_primary_fb;
			if primary_changed || cursor_changed {
				let mut send_fds: Vec<OwnedFd> = Vec::new();
				let mut has_primary_fd = 0u8;

				if primary_changed {
					match export_fb2(&drm, drm_fd, primary_fb) {
						Ok(exp) => {
							last_primary_fb = primary_fb;
							force_snapshot = false;
							has_primary_fd = 1;
							last_primary_meta = Some((
								exp.width,
								exp.height,
								exp.fourcc,
								exp.modifier,
								exp.num_planes,
								exp.strides,
								exp.offsets,
							));
							send_fds.extend(exp.fds);
						}
						Err(e) => {
							return Err(e);
						}
					}
				}

				if cursor_fb_changed && cursor_meta.fb_id != 0 {
					if let Ok(cexp) = export_fb2(&drm, drm_fd, cursor_meta.fb_id) {
						if let Some(cfd) = cexp.fds.into_iter().next() {
							cursor_meta.has_fd = 1;
							cursor_meta.width = cexp.width;
							cursor_meta.height = cexp.height;
							cursor_meta.stride = cexp.strides[0];
							cursor_meta.fourcc = cexp.fourcc;
							cursor_meta.modifier = cexp.modifier;
							last_cursor_fb = cursor_meta.fb_id;
							send_fds.push(cfd);
						}
					}
				}

				if let Some((w, h, fourcc, modifier, num_planes, strides, offsets)) = last_primary_meta {
					let msg = FrameMsg {
						msg_type: MSG_FRAME,
						width: w,
						height: h,
						fourcc,
						modifier,
						num_planes,
						fb_id: last_primary_fb,
						strides,
						offsets,
						pts_ns: started.elapsed().as_nanos() as u64,
						card_idx: picked.card_idx,
						has_primary_fd,
						cursor: cursor_meta,
					};
					let raw_fds: Vec<RawFd> = send_fds.iter().map(|f| f.as_raw_fd()).collect();
					if send_with_fds(sock, &msg.to_bytes(), &raw_fds).is_err() {
						return Ok(());
					}
				}
			}

			if let Some(rem) = poll_interval.checked_sub(tick_start.elapsed()) {
				std::thread::sleep(rem);
			}
		}
	}

	pub fn main() {
		let args: Vec<String> = std::env::args().collect();
		if args.iter().any(|a| a == "--check") {
			std::process::exit(run_check());
		}
		if let Some(pos) = args.iter().position(|a| a == "--socket-fd") {
			if let Some(fd_str) = args.get(pos + 1) {
				if let Ok(fd) = fd_str.parse::<RawFd>() {
					if let Err(e) = run_capture(fd) {
						send_error(fd, &e);
						eprintln!("pulsar-kms-helper: {e}");
						std::process::exit(1);
					}
					std::process::exit(0);
				}
			}
		}
		eprintln!("Usage: pulsar-kms-helper --check | --socket-fd <fd>");
		std::process::exit(2);
	}
}

#[cfg(target_os = "linux")]
fn main() {
	linux::main();
}
