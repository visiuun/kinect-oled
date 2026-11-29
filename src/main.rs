#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod kinect;
mod feed;
mod headset;
mod setup;
mod vr;

use eframe::egui::{self, Align, Align2, Color32, ColorImage, FontId, Layout, Pos2, Rect, RichText, Stroke, TextureHandle, TextureOptions, Vec2};
use kinect::*;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

// ───────────────────────── palette ─────────────────────────
const BG: Color32 = Color32::BLACK;
const LINE: Color32 = Color32::from_gray(30);
const DIM: Color32 = Color32::from_gray(105);
const FG: Color32 = Color32::from_gray(232);
const ACCENT: Color32 = Color32::from_rgb(0, 224, 198);
const WARN: Color32 = Color32::from_rgb(255, 176, 32);
const BAD: Color32 = Color32::from_rgb(255, 72, 88);
const PLAYER: [[u8; 3]; 6] = [[0, 224, 198], [255, 64, 160], [255, 176, 32], [120, 140, 255], [140, 255, 90], [255, 255, 255]];

const BONES: [(usize, usize); 19] = [
    (3, 2), (2, 4), (2, 8), (2, 1), (1, 0), (0, 12), (0, 16),
    (4, 5), (5, 6), (6, 7), (8, 9), (9, 10), (10, 11),
    (12, 13), (13, 14), (14, 15), (16, 17), (17, 18), (18, 19),
];

// ───────────────────────── shared state ─────────────────────────
#[derive(Clone, Copy, PartialEq)]
enum Action {
    None,
    Repair,
    AllowDriver,
    Restart,
}

#[derive(Clone, PartialEq)]
enum Status {
    Setup(String),
    Error(String),
    Waiting { title: String, hint: String, action: Action },
    Connecting,
    Running,
}

#[derive(Clone, Copy, Default)]
struct Joint {
    depth: [f32; 2],
    color: [f32; 2],
    state: u8,
}

#[derive(Clone)]
struct Body {
    joints: [Joint; 20],
    slot: usize,
    dist: f32,
}

struct Shared {
    status: Status,
    color: Option<ColorImage>,
    depth: Option<ColorImage>,
    bodies: Vec<Body>,
    angle: Option<i32>,
    tilt_request: Option<i32>,
    color_fps: f32,
    depth_fps: f32,
    nearest_mm: Option<u16>,
    retry: bool,
    action_req: Option<Action>,
    vr: vr::VrSettings,
    vr_status: vr::VrStatus,
    vr_align: bool,
    vr_calibrate: bool,
    calib_at: Option<Instant>,
    hs: HsState,
}

#[derive(Clone, Default)]
struct HsState {
    installed: bool,
    enabled: bool,
    running: bool,
    msg: Option<String>,
    req: Option<bool>, // Some(true) = enable + start, Some(false) = disable
}

/// Background thread: keeps the fake-headset state fresh and applies requests.
fn headset_thread(sh: Sh, ctx: egui::Context) {
    let mut height_applied = false;
    let mut running_since: Option<Instant> = None;
    loop {
        let req = sh.lock().unwrap().hs.req.take();
        let mut msg = None;
        if let Some(on) = req {
            if on {
                if headset::steamvr_running() && !headset::fake_enabled() {
                    msg = Some("Close SteamVR first, then press again.".to_string());
                } else if let Err(e) = headset::set_fake(true).or_else(|e| if headset::fake_enabled() { Ok(()) } else { Err(e) }) {
                    msg = Some(e);
                } else {
                    if !headset::steamvr_running() {
                        headset::launch_steamvr();
                    }
                    msg = Some("Starting SteamVR - then launch VRChat in VR mode.".into());
                }
            } else {
                msg = Some(match headset::set_fake(false) {
                    Ok(()) => "Fake headset off. Your real headset will work again.".into(),
                    Err(e) => e,
                });
            }
        }
        let (installed, enabled, running) = (headset::steamvr_installed(), headset::fake_enabled(), headset::steamvr_running());
        // Lift the floor-level fake headset to standing height once per SteamVR session.
        if !running {
            height_applied = false;
            running_since = None;
        } else if enabled && !height_applied {
            let since = *running_since.get_or_insert_with(Instant::now);
            if since.elapsed() > Duration::from_secs(6) {
                // Head height now comes from the Kinect driver; keep SteamVR's play space un-offset.
                match headset::set_head_height(0.0) {
                    Ok(()) => {
                        height_applied = true;
                        msg = Some("Fake headset ready - your head and hands come from the Kinect.".into());
                    }
                    Err(e) => msg = Some(e),
                }
            }
        }
        {
            let mut g = sh.lock().unwrap();
            g.hs.installed = installed;
            g.hs.enabled = enabled;
            g.hs.running = running;
            if msg.is_some() {
                g.hs.msg = msg;
            }
        }
        ctx.request_repaint();
        for _ in 0..20 {
            std::thread::sleep(Duration::from_millis(100));
            if sh.lock().unwrap().hs.req.is_some() {
                break;
            }
        }
    }
}

type Sh = Arc<Mutex<Shared>>;

fn set_status(sh: &Sh, ctx: &egui::Context, s: Status) {
    let mut g = sh.lock().unwrap();
    if g.status != s {
        g.status = s;
        ctx.request_repaint();
    }
}

/// Block until the user presses Retry.
fn wait_retry(sh: &Sh) {
    loop {
        if std::mem::take(&mut sh.lock().unwrap().retry) {
            return;
        }
        std::thread::sleep(Duration::from_millis(150));
    }
}

// ───────────────────────── sensor worker ─────────────────────────
fn worker(sh: Sh, ctx: egui::Context) {
    loop {
        if !setup::sdk_installed() {
            let p = |m: String| set_status(&sh, &ctx, Status::Setup(m));
            p("Preparing Kinect driver setup".into());
            if let Err(e) = setup::install(&p) {
                set_status(&sh, &ctx, Status::Error(e));
                wait_retry(&sh);
                continue;
            }
        }
        let nui = match Nui::load() {
            Ok(n) => n,
            Err(e) => {
                set_status(&sh, &ctx, Status::Error(e));
                wait_retry(&sh);
                continue;
            }
        };
        loop {
            let req = sh.lock().unwrap().action_req.take();
            match req {
                Some(Action::Repair) => {
                    set_status(&sh, &ctx, Status::Setup("Repairing drivers - approve the Windows admin prompt".into()));
                    if let Err(e) = setup::repair(&setup::diagnose().problem_ids) {
                        set_status(&sh, &ctx, Status::Error(e));
                        wait_retry(&sh);
                    }
                }
                Some(Action::AllowDriver) => {
                    set_status(&sh, &ctx, Status::Setup("Allowing the Kinect driver - approve the Windows admin prompt".into()));
                    if let Err(e) = setup::allow_kinect_driver() {
                        set_status(&sh, &ctx, Status::Error(e));
                        wait_retry(&sh);
                    }
                }
                Some(Action::Restart) => setup::restart_pc(),
                _ => {}
            }

            let d = setup::diagnose();
            let waiting = |title: &str, hint: String, action: Action| Status::Waiting { title: title.into(), hint, action };
            let blocked = if !d.motor && !d.camera && !d.audio {
                Some(waiting("No Kinect detected", "Plug the Kinect into USB and its power adapter into a wall outlet.".into(), Action::None))
            } else if d.camera_code == Some(39) && setup::hvci_configured_on() {
                Some(waiting(
                    "Windows is blocking the camera driver",
                    "Your Kinect works, but Windows 11 'Memory Integrity' (Core Isolation) refuses to load Microsoft's original Kinect camera driver. Click below to allow it - this turns Memory Integrity off - then restart your PC.".into(),
                    Action::AllowDriver,
                ))
            } else if d.camera_code == Some(39) {
                Some(waiting("Restart to finish", "The Kinect driver is now allowed. Restart your PC once and the camera will start.".into(), Action::Restart))
            } else if let Some(p) = &d.problem {
                Some(waiting("Driver not ready", format!("{p}. Click Repair drivers, or unplug and replug the USB cable."), Action::Repair))
            } else if !d.camera {
                Some(waiting("Camera not visible", "Only part of the Kinect shows up on USB. Check the power adapter is in a wall outlet, then unplug and replug the USB cable (a rear USB 2.0 port works best).".into(), Action::Repair))
            } else if nui.count() < 1 {
                Some(waiting("Waking sensor", "Kinect found on USB - waiting for it to come online.".into(), Action::Repair))
            } else {
                None
            };
            if let Some(s) = blocked {
                set_status(&sh, &ctx, s);
                std::thread::sleep(Duration::from_millis(1500));
                continue;
            }

            set_status(&sh, &ctx, Status::Connecting);
            let hr = unsafe { (nui.initialize)(INIT_DEPTH_PLAYER | INIT_COLOR | INIT_SKELETON) };
            if hr < 0 {
                set_status(&sh, &ctx, waiting(
                    "Sensor failed to start",
                    format!("Error 0x{:08X}. Close other apps using the Kinect, or replug it. Retrying...", hr as u32),
                    Action::Repair,
                ));
                std::thread::sleep(Duration::from_secs(2));
                continue;
            }
            session(&nui, &sh, &ctx);
            unsafe { (nui.shutdown)() };
            let mut g = sh.lock().unwrap();
            g.color = None;
            g.depth = None;
            g.bodies.clear();
            g.angle = None;
        }
    }
}

fn session(nui: &Nui, sh: &Sh, ctx: &egui::Context) {
    let color = nui.open(IMG_COLOR, RES_640X480);
    let depth = nui.open(IMG_DEPTH_PLAYER, RES_320X240);
    let skeleton_ok = unsafe { (nui.skeleton_enable)(std::ptr::null_mut(), 0) } >= 0;
    {
        let mut g = sh.lock().unwrap();
        g.status = Status::Running;
        g.angle = nui.angle();
        g.tilt_request = None;
    }
    ctx.request_repaint();

    let mut last_frame = Instant::now();
    let mut last_tilt = Instant::now() - Duration::from_secs(5);
    let mut last_angle = Instant::now();
    let (mut cn, mut dn, mut fps_t) = (0u32, 0u32, Instant::now());
    let mut skel_num = u32::MAX;
    let mut sf: Box<SkeletonFrame> = Box::new(unsafe { std::mem::zeroed() });
    let mut engine = vr::VrEngine::new();
    let mut feed = feed::Feed::new();
    let mut cur_angle = nui.angle().unwrap_or(0) as f32;

    loop {
        let mut got = false;

        if let Some(s) = color {
            got |= nui.with_frame(s, |px, pitch| {
                let (w, h) = (640usize, 480usize);
                let mut rgba = vec![0u8; w * h * 4];
                for y in 0..h {
                    let row = &px[y * pitch..y * pitch + w * 4];
                    let out = &mut rgba[y * w * 4..(y + 1) * w * 4];
                    for (o, i) in out.chunks_exact_mut(4).zip(row.chunks_exact(4)) {
                        o.copy_from_slice(&[i[2], i[1], i[0], 255]);
                    }
                }
                sh.lock().unwrap().color = Some(ColorImage::from_rgba_unmultiplied([w, h], &rgba));
                cn += 1;
            });
        }

        if let Some(s) = depth {
            got |= nui.with_frame(s, |px, pitch| {
                let (w, h) = (320usize, 240usize);
                let mut rgba = vec![0u8; w * h * 4];
                let mut nearest = u16::MAX;
                for y in 0..h {
                    for x in 0..w {
                        let o = y * pitch + x * 2;
                        let v = u16::from_le_bytes([px[o], px[o + 1]]);
                        let (mm, player) = (v >> 3, (v & 7) as usize);
                        let p = &mut rgba[(y * w + x) * 4..(y * w + x) * 4 + 4];
                        p[3] = 255;
                        if mm == 0 {
                            continue;
                        }
                        nearest = nearest.min(mm);
                        let t = ((mm as f32 - 500.0) / 3500.0).clamp(0.0, 1.0);
                        let i = (1.0 - t).powf(1.6) * 0.9 + 0.06;
                        if player > 0 {
                            let c = PLAYER[(player - 1) % 6];
                            let k = 0.35 + 0.65 * i;
                            p[..3].copy_from_slice(&[(c[0] as f32 * k) as u8, (c[1] as f32 * k) as u8, (c[2] as f32 * k) as u8]);
                        } else {
                            let g = (i * 255.0) as u8;
                            p[..3].copy_from_slice(&[g, g, g]);
                        }
                    }
                }
                let mut g = sh.lock().unwrap();
                g.depth = Some(ColorImage::from_rgba_unmultiplied([w, h], &rgba));
                g.nearest_mm = (nearest != u16::MAX).then_some(nearest);
                dn += 1;
            });
        }

        if skeleton_ok && unsafe { (nui.skeleton_next)(0, &mut *sf) } >= 0 && sf.frame_number != skel_num {
            skel_num = sf.frame_number;
            if let Some(smooth) = nui.smooth {
                unsafe { smooth(&mut *sf, std::ptr::null()) };
            }
            let mut bodies = Vec::new();
            for (slot, d) in sf.data.iter().enumerate().filter(|(_, d)| d.tracking_state == 2) {
                let mut joints = [Joint::default(); 20];
                for (j, out) in joints.iter_mut().enumerate() {
                    let p = d.joints[j];
                    if d.joint_states[j] == 0 || p.z <= 0.0 {
                        continue;
                    }
                    let dx = 0.5 + p.x * (285.63 / p.z) / 320.0;
                    let dy = 0.5 - p.y * (285.63 / p.z) / 240.0;
                    let mut color = [dx, dy];
                    if let Some(f) = nui.depth_to_color {
                        let (mut cx, mut cy) = (0i32, 0i32);
                        let dv = ((p.z * 1000.0) as u16) << 3;
                        let hr = unsafe { f(RES_640X480, RES_320X240, std::ptr::null(), (dx * 320.0) as i32, (dy * 240.0) as i32, dv, &mut cx, &mut cy) };
                        if hr >= 0 {
                            color = [cx as f32 / 640.0, cy as f32 / 480.0];
                        }
                    }
                    *out = Joint { depth: [dx, dy], color, state: d.joint_states[j] as u8 };
                }
                bodies.push(Body { joints, slot, dist: d.position.z });
            }
            // VRChat: closest fully tracked person
            let closest = sf.data.iter().filter(|d| d.tracking_state == 2).min_by(|a, b| a.position.z.total_cmp(&b.position.z));
            let mut bones: Box<[BoneOrientation; 20]> = Box::new(unsafe { std::mem::zeroed() });
            let bones_ok = match (closest, nui.bone_orient) {
                (Some(d), Some(f)) => (unsafe { f(d, bones.as_mut_ptr()) }) >= 0,
                _ => false,
            };
            let (settings, align, calibrate) = {
                let mut g = sh.lock().unwrap();
                g.bodies = bodies;
                (g.vr.clone(), std::mem::take(&mut g.vr_align), std::mem::take(&mut g.vr_calibrate))
            };
            engine.update(&settings, closest.map(|d| (d, bones_ok.then_some(&*bones))), cur_angle, align);
            if align {
                feed.recenter();
            }
            if calibrate {
                let at = Instant::now() + Duration::from_secs(3);
                feed.hold_both_until = Some(at);
                sh.lock().unwrap().calib_at = Some(at);
            }
            feed.update(closest, sf.floor_clip_plane, cur_angle);
            sh.lock().unwrap().vr_status = engine.status.clone();
            got = true;
        }

        // Motor: rate-limited (the Kinect motor overheats if driven constantly).
        let req = sh.lock().unwrap().tilt_request;
        if let Some(t) = req {
            if last_tilt.elapsed() > Duration::from_millis(1300) {
                sh.lock().unwrap().tilt_request = None;
                unsafe { (nui.set_angle)(t.clamp(-27, 27)) };
                last_tilt = Instant::now();
                last_angle = Instant::now() - Duration::from_secs(5);
            }
        }
        if last_angle.elapsed() > Duration::from_millis(700) {
            if let Some(a) = nui.angle() {
                sh.lock().unwrap().angle = Some(a);
                cur_angle = a as f32;
            }
            last_angle = Instant::now();
        }

        if fps_t.elapsed() >= Duration::from_secs(1) {
            let s = fps_t.elapsed().as_secs_f32();
            let mut g = sh.lock().unwrap();
            g.color_fps = cn as f32 / s;
            g.depth_fps = dn as f32 / s;
            (cn, dn, fps_t) = (0, 0, Instant::now());
        }

        if got {
            last_frame = Instant::now();
            ctx.request_repaint();
        } else if last_frame.elapsed() > Duration::from_secs(4) {
            return; // sensor unplugged or stalled: reinitialise
        }
        std::thread::sleep(Duration::from_millis(3));
    }
}

// ───────────────────────── UI ─────────────────────────
struct App {
    sh: Sh,
    color_tex: Option<TextureHandle>,
    depth_tex: Option<TextureHandle>,
    tilt: i32,
    tilt_synced: bool,
    show_color: bool,
    show_depth: bool,
    show_skeleton: bool,
}

impl App {
    fn new(cc: &eframe::CreationContext) -> Self {
        style(&cc.egui_ctx);
        let sh = Arc::new(Mutex::new(Shared {
            status: Status::Connecting,
            color: None,
            depth: None,
            bodies: vec![],
            angle: None,
            tilt_request: None,
            color_fps: 0.0,
            depth_fps: 0.0,
            nearest_mm: None,
            retry: false,
            action_req: None,
            vr: vr::VrSettings::load(),
            vr_status: vr::VrStatus::default(),
            vr_align: false,
            vr_calibrate: false,
            calib_at: None,
            hs: HsState::default(),
        }));
        let (s, c) = (sh.clone(), cc.egui_ctx.clone());
        std::thread::spawn(move || worker(s, c));
        let (s, c) = (sh.clone(), cc.egui_ctx.clone());
        std::thread::spawn(move || headset_thread(s, c));
        Self { sh, color_tex: None, depth_tex: None, tilt: 0, tilt_synced: false, show_color: true, show_depth: true, show_skeleton: true }
    }
}

fn style(ctx: &egui::Context) {
    let mut v = egui::Visuals::dark();
    v.panel_fill = BG;
    v.window_fill = BG;
    v.extreme_bg_color = Color32::from_gray(8);
    v.faint_bg_color = Color32::from_gray(6);
    v.override_text_color = Some(FG);
    v.selection.bg_fill = Color32::from_rgb(0, 110, 98);
    v.selection.stroke = Stroke::new(1.0_f32, ACCENT);
    v.widgets.noninteractive.bg_stroke = Stroke::new(1.0_f32, LINE);
    v.widgets.noninteractive.fg_stroke = Stroke::new(1.0_f32, DIM);
    for (w, fill) in [(&mut v.widgets.inactive, 12), (&mut v.widgets.hovered, 26), (&mut v.widgets.active, 40)] {
        w.bg_fill = Color32::from_gray(fill);
        w.weak_bg_fill = Color32::from_gray(fill);
        w.bg_stroke = Stroke::new(1.0_f32, if fill > 20 { ACCENT } else { LINE });
        w.corner_radius = egui::CornerRadius::same(6);
    }
    v.widgets.inactive.fg_stroke = Stroke::new(1.0_f32, FG);
    ctx.set_visuals(v);
    ctx.style_mut(|s| {
        s.spacing.item_spacing = Vec2::new(8.0, 8.0);
        s.spacing.button_padding = Vec2::new(10.0, 6.0);
    });
}

fn section(ui: &mut egui::Ui, title: &str) {
    ui.add_space(14.0);
    ui.label(RichText::new(title).size(11.0).color(DIM).strong());
    ui.add_space(2.0);
}

fn stat(ui: &mut egui::Ui, k: &str, v: String) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(k).color(DIM));
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| ui.label(RichText::new(v).monospace()));
    });
}

fn draw_skeletons(p: &egui::Painter, r: Rect, bodies: &[Body], use_color: bool) {
    for b in bodies {
        let c = PLAYER[b.slot % 6];
        let col = Color32::from_rgb(c[0], c[1], c[2]);
        let pt = |j: &Joint| {
            let n = if use_color { j.color } else { j.depth };
            Pos2::new(r.left() + n[0] * r.width(), r.top() + n[1] * r.height())
        };
        for (a, bb) in BONES {
            let (ja, jb) = (&b.joints[a], &b.joints[bb]);
            if ja.state == 0 || jb.state == 0 {
                continue;
            }
            let tracked = ja.state == 2 && jb.state == 2;
            p.line_segment([pt(ja), pt(jb)], Stroke::new(if tracked { 3.0 } else { 1.5_f32 }, if tracked { col } else { col.gamma_multiply(0.45) }));
        }
        for j in b.joints.iter().filter(|j| j.state > 0) {
            p.circle_filled(pt(j), if j.state == 2 { 3.5 } else { 2.5 }, Color32::WHITE);
        }
        let head = &b.joints[3];
        if head.state > 0 {
            p.text(pt(head) - Vec2::new(0.0, 18.0), Align2::CENTER_BOTTOM, format!("{:.2} m", b.dist), FontId::monospace(12.0), Color32::WHITE);
        }
    }
}

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let (status, angle, bodies, cfps, dfps, nearest, pending) = {
            let mut g = self.sh.lock().unwrap();
            for (img, tex, name) in [(g.color.take(), &mut self.color_tex, "color"), (g.depth.take(), &mut self.depth_tex, "depth")] {
                if let Some(img) = img {
                    match tex {
                        Some(t) => t.set(img, TextureOptions::LINEAR),
                        None => *tex = Some(ctx.load_texture(name, img, TextureOptions::LINEAR)),
                    }
                }
            }
            (g.status.clone(), g.angle, g.bodies.clone(), g.color_fps, g.depth_fps, g.nearest_mm, g.tilt_request)
        };
        let running = status == Status::Running;
        if !running {
            self.color_tex = None;
            self.depth_tex = None;
            self.tilt_synced = false;
        } else if !self.tilt_synced {
            if let Some(a) = angle {
                self.tilt = a;
                self.tilt_synced = true;
            }
        }

        // top bar
        egui::TopBottomPanel::top("top").frame(egui::Frame::default().fill(BG).inner_margin(14.0)).show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.label(RichText::new("KINECT").size(16.0).strong().color(FG));
                ui.label(RichText::new("360").size(16.0).color(ACCENT));
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    let (txt, col) = match &status {
                        Status::Running => ("LIVE".to_string(), ACCENT),
                        Status::Connecting => ("CONNECTING".into(), WARN),
                        Status::Setup(_) => ("SETTING UP".into(), WARN),
                        Status::Waiting { title, .. } => (title.to_uppercase(), WARN),
                        Status::Error(_) => ("ERROR".into(), BAD),
                    };
                    ui.label(RichText::new(txt).size(11.0).strong().color(col));
                    let (r, _) = ui.allocate_exact_size(Vec2::splat(10.0), egui::Sense::hover());
                    ui.painter().circle_filled(r.center(), 4.0, col);
                });
            });
        });

        // side panel
        egui::SidePanel::right("side").exact_width(260.0).resizable(false).frame(egui::Frame::default().fill(BG).inner_margin(18.0)).show(ctx, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| ui.add_enabled_ui(running, |ui| {
                section(ui, "VRCHAT");
                let (mut s, st) = {
                    let g = self.sh.lock().unwrap();
                    (g.vr.clone(), g.vr_status.clone())
                };
                let before = s.clone();
                let mut align = false;
                let mut calibrate = false;
                let countdown = {
                    let mut g = self.sh.lock().unwrap();
                    match g.calib_at {
                        Some(t) if t > Instant::now() => Some((t - Instant::now()).as_secs_f32()),
                        Some(_) => {
                            g.calib_at = None;
                            None
                        }
                        None => None,
                    }
                };
                if countdown.is_some() {
                    ctx.request_repaint_after(Duration::from_millis(100));
                }
                vr::ui(ui, &mut s, &st, &mut align, &mut calibrate, countdown);
                if s != before || align || calibrate {
                    if s != before {
                        s.save();
                    }
                    let mut g = self.sh.lock().unwrap();
                    g.vr = s;
                    g.vr_align |= align;
                    g.vr_calibrate |= calibrate;
                }

                section(ui, "FAKE HEADSET");
                let hs = self.sh.lock().unwrap().hs.clone();
                let (line, col) = if !hs.installed {
                    ("SteamVR not installed (install it from Steam)".to_string(), WARN)
                } else if hs.enabled && hs.running {
                    ("On - SteamVR running. Launch VRChat in VR.".to_string(), ACCENT)
                } else if hs.enabled {
                    ("On - SteamVR not running".to_string(), WARN)
                } else {
                    ("Off - for playing without a VR headset".to_string(), DIM)
                };
                ui.label(RichText::new(line).size(11.0).color(col));
                ui.add_enabled_ui(hs.installed, |ui| {
                    let w = ui.available_width();
                    if !hs.enabled || !hs.running {
                        let label = if hs.enabled { "Start SteamVR" } else { "Turn on fake headset" };
                        if ui.add_sized([w, 30.0], egui::Button::new(label)).clicked() {
                            self.sh.lock().unwrap().hs.req = Some(true);
                        }
                    }
                    if hs.enabled && ui.add_sized([w, 26.0], egui::Button::new(RichText::new("Turn off (use real headset)").size(12.0))).clicked() {
                        self.sh.lock().unwrap().hs.req = Some(false);
                    }
                });
                if let Some(m) = &hs.msg {
                    ui.label(RichText::new(m).size(11.0).color(DIM));
                }

                section(ui, "TILT");
                let a = angle.map(|a| format!("{a:+}°")).unwrap_or("--".into());
                ui.label(RichText::new(a).size(44.0).color(FG));
                let moving = pending.is_some() || angle.is_some_and(|a| (a - self.tilt).abs() > 2);
                ui.label(RichText::new(if moving { format!("moving to {:+}°", self.tilt) } else { "range -27° to +27°".into() }).size(11.0).color(if moving { ACCENT } else { DIM }));
                ui.add_space(6.0);
                ui.spacing_mut().slider_width = ui.available_width();
                let r = ui.add(egui::Slider::new(&mut self.tilt, -27..=27).show_value(false).trailing_fill(true));
                let mut send = r.drag_stopped() || (r.changed() && !r.dragged());
                ui.horizontal(|ui| {
                    let w = (ui.available_width() - 16.0) / 3.0;
                    for (label, f) in [("-5°", -5), ("LEVEL", 0), ("+5°", 5)] {
                        if ui.add_sized([w, 30.0], egui::Button::new(label)).clicked() {
                            self.tilt = if f == 0 { 0 } else { (self.tilt + f).clamp(-27, 27) };
                            send = true;
                        }
                    }
                });
                if send {
                    self.sh.lock().unwrap().tilt_request = Some(self.tilt);
                }

                section(ui, "VIEW");
                ui.checkbox(&mut self.show_color, "Color camera");
                ui.checkbox(&mut self.show_depth, "Depth");
                ui.checkbox(&mut self.show_skeleton, "Skeleton tracking");

                section(ui, "SENSOR");
                stat(ui, "Color", format!("{cfps:.0} fps"));
                stat(ui, "Depth", format!("{dfps:.0} fps"));
                stat(ui, "Bodies", bodies.len().to_string());
                stat(ui, "Nearest", nearest.map(|n| format!("{:.2} m", n as f32 / 1000.0)).unwrap_or("--".into()));
            }));
        });

        // main view
        egui::CentralPanel::default().frame(egui::Frame::default().fill(BG).inner_margin(14.0)).show(ctx, |ui| {
            if running {
                let mut views: Vec<(&TextureHandle, &str, bool)> = vec![];
                if self.show_color {
                    if let Some(t) = &self.color_tex {
                        views.push((t, "COLOR  640×480", true));
                    }
                }
                if self.show_depth {
                    if let Some(t) = &self.depth_tex {
                        views.push((t, "DEPTH  320×240", false));
                    }
                }
                let avail = ui.available_rect_before_wrap();
                if views.is_empty() {
                    ui.centered_and_justified(|ui| ui.label(RichText::new(if self.show_color || self.show_depth { "Waiting for frames..." } else { "All views hidden" }).color(DIM)));
                    return;
                }
                let gap = 12.0;
                let n = views.len() as f32;
                let fit = |w: f32, h: f32| if w / h > 4.0 / 3.0 { Vec2::new(h * 4.0 / 3.0, h) } else { Vec2::new(w, w * 3.0 / 4.0) };
                let side = fit((avail.width() - gap * (n - 1.0)) / n, avail.height());
                let stack = fit(avail.width(), (avail.height() - gap * (n - 1.0)) / n);
                let horizontal = side.x >= stack.x;
                let size = if horizontal { side } else { stack };
                let total = if horizontal { Vec2::new(size.x * n + gap * (n - 1.0), size.y) } else { Vec2::new(size.x, size.y * n + gap * (n - 1.0)) };
                let mut origin = avail.center() - total / 2.0;
                let painter = ui.painter();
                for (tex, label, is_color) in views {
                    let r = Rect::from_min_size(origin, size);
                    painter.image(tex.id(), r, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE);
                    painter.rect_stroke(r, 4.0, Stroke::new(1.0_f32, LINE), egui::StrokeKind::Outside);
                    if self.show_skeleton {
                        draw_skeletons(&painter.with_clip_rect(r), r, &bodies, is_color);
                    }
                    let tag = r.left_top() + Vec2::new(10.0, 10.0);
                    let galley = painter.layout_no_wrap(label.into(), FontId::monospace(11.0), FG);
                    painter.rect_filled(Rect::from_min_size(tag - Vec2::new(6.0, 4.0), galley.size() + Vec2::new(12.0, 8.0)), 4.0, Color32::from_black_alpha(190));
                    painter.galley(tag, galley, FG);
                    origin += if horizontal { Vec2::new(size.x + gap, 0.0) } else { Vec2::new(0.0, size.y + gap) };
                }
                ui.allocate_rect(avail, egui::Sense::hover());
            } else {
                let (title, body, spin, retry, action) = match &status {
                    Status::Setup(m) => ("Setting up", m.clone(), true, false, Action::None),
                    Status::Connecting => ("Connecting", "Starting the Kinect sensor...".to_string(), true, false, Action::None),
                    Status::Waiting { title, hint, action } => (title.as_str(), hint.clone(), matches!(action, Action::None | Action::Repair), false, *action),
                    Status::Error(e) => ("Something went wrong", e.clone(), false, true, Action::None),
                    Status::Running => unreachable!(),
                };
                ui.add_space((ui.available_height() * 0.32).max(20.0));
                ui.vertical_centered(|ui| {
                    ui.set_max_width(460.0);
                    if spin {
                        ui.add(egui::Spinner::new().size(26.0).color(ACCENT));
                        ui.add_space(10.0);
                    }
                    ui.label(RichText::new(title).size(24.0).color(FG));
                    ui.add_space(4.0);
                    ui.label(RichText::new(body).size(14.0).color(DIM));
                    ui.add_space(14.0);
                    if retry && ui.add_sized([140.0, 34.0], egui::Button::new("Retry")).clicked() {
                        self.sh.lock().unwrap().retry = true;
                    }
                    let label = match action {
                        Action::Repair => Some("Repair drivers"),
                        Action::AllowDriver => Some("Allow Kinect driver"),
                        Action::Restart => Some("Restart PC now"),
                        Action::None => None,
                    };
                    if let Some(label) = label {
                        let primary = action != Action::Repair;
                        let btn = egui::Button::new(RichText::new(label).strong().color(if primary { Color32::BLACK } else { FG }))
                            .fill(if primary { ACCENT } else { Color32::from_gray(12) });
                        if ui.add_sized([200.0, 36.0], btn).clicked() {
                            self.sh.lock().unwrap().action_req = Some(action);
                        }
                    }
                });
                ctx.request_repaint_after(Duration::from_millis(250));
            }
        });
    }
}

fn main() -> eframe::Result<()> {
    // Headless helpers: --fake-headset on|off
    let args: Vec<String> = std::env::args().collect();
    if let Some(i) = args.iter().position(|a| a == "--head-height") {
        let h = args.get(i + 1).and_then(|s| s.parse().ok()).unwrap_or(1.7);
        match headset::set_head_height(h) {
            Ok(()) => return Ok(()),
            Err(e) => {
                eprintln!("{e}");
                std::process::exit(1);
            }
        }
    }
    if let Some(i) = args.iter().position(|a| a == "--fake-headset") {
        let on = args.get(i + 1).map(|s| s == "on").unwrap_or(true);
        if let Err(e) = headset::set_fake(on) {
            eprintln!("{e}");
            std::process::exit(1);
        }
        return Ok(());
    }
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Kinect")
            .with_inner_size([1340.0, 640.0])
            .with_min_inner_size([760.0, 440.0])
            .with_icon(eframe::icon_data::from_png_bytes(include_bytes!("../assets/icon.png")).unwrap_or_default()),
        ..Default::default()
    };
    eframe::run_native("Kinect", options, Box::new(|cc| Ok(Box::new(App::new(cc)))))
}
