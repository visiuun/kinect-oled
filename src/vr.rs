//! VRChat full-body tracking over OSC (https://docs.vrchat.com/docs/osc-trackers).
//!
//! Sends up to 8 trackers (`/tracking/trackers/1..8/{position,rotation}`) plus a head reference
//! (`/tracking/trackers/head/...`) that VRChat uses to align the Kinect space with the headset.

use crate::kinect::{BoneOrientation, SkeletonData, Vec4};
use crate::{ACCENT, BAD, DIM, WARN};
use eframe::egui::{self, RichText};
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::path::PathBuf;
use std::time::{Duration, Instant};

#[derive(Clone, PartialEq)]
pub struct VrSettings {
    pub enabled: bool,
    pub target: String,
    pub scale: f32,
    pub smoothing: f32,
    pub chest: bool,
    pub knees: bool,
    pub elbows: bool,
}

impl Default for VrSettings {
    fn default() -> Self {
        Self { enabled: false, target: "127.0.0.1:9000".into(), scale: 1.0, smoothing: 0.5, chest: true, knees: true, elbows: false }
    }
}

fn settings_path() -> PathBuf {
    let base = std::env::var("LOCALAPPDATA").map(PathBuf::from).unwrap_or_else(|_| std::env::temp_dir());
    base.join("KinectOLED").join("vrchat.txt")
}

impl VrSettings {
    pub fn load() -> Self {
        let mut s = Self::default();
        if let Ok(t) = std::fs::read_to_string(settings_path()) {
            for line in t.lines() {
                let Some((k, v)) = line.split_once('=') else { continue };
                let b = v.trim() == "1";
                match k.trim() {
                    "enabled" => s.enabled = b,
                    "target" => s.target = v.trim().to_string(),
                    "scale" => s.scale = v.trim().parse().unwrap_or(1.0),
                    "smoothing" => s.smoothing = v.trim().parse().unwrap_or(0.5),
                    "chest" => s.chest = b,
                    "knees" => s.knees = b,
                    "elbows" => s.elbows = b,
                    _ => {}
                }
            }
        }
        s
    }

    pub fn save(&self) {
        let p = settings_path();
        let _ = std::fs::create_dir_all(p.parent().unwrap());
        let b = |x: bool| if x { 1 } else { 0 };
        let _ = std::fs::write(
            p,
            format!(
                "enabled={}\ntarget={}\nscale={}\nsmoothing={}\nchest={}\nknees={}\nelbows={}\n",
                b(self.enabled), self.target, self.scale, self.smoothing, b(self.chest), b(self.knees), b(self.elbows)
            ),
        );
    }
}

#[derive(Clone, Default)]
pub struct VrStatus {
    pub trackers: usize,
    pub rate: f32,
    pub tracking: bool,
    pub error: Option<String>,
    pub aligned_at: Option<Instant>,
}

#[derive(Clone, Copy, PartialEq)]
enum Group {
    Core,
    Chest,
    Knees,
    Elbows,
}

/// (tracker id, position joint A, position joint B (averaged), rotation joint, group)
const TRACKERS: [(u8, usize, usize, usize, Group); 8] = [
    (1, 0, 0, 0, Group::Core),     // hip
    (2, 14, 14, 15, Group::Core),  // left foot (ankle pos, foot rot)
    (3, 18, 18, 19, Group::Core),  // right foot
    (4, 1, 2, 2, Group::Chest),    // chest (between spine and shoulder centre)
    (5, 13, 13, 13, Group::Knees), // left knee
    (6, 17, 17, 17, Group::Knees), // right knee
    (7, 5, 5, 5, Group::Elbows),   // left elbow
    (8, 9, 9, 9, Group::Elbows),   // right elbow
];

pub struct VrEngine {
    sock: Option<UdpSocket>,
    target: String,
    addr: Option<SocketAddr>,
    smooth: [Option<([f32; 3], [f32; 4])>; 9],
    tracked_since: Option<Instant>,
    auto_aligned: bool,
    sent_frames: u32,
    rate_t: Instant,
    listen_check: Instant,
    nobody_listening: bool,
    pub status: VrStatus,
}

impl VrEngine {
    pub fn new() -> Self {
        Self {
            sock: None,
            target: String::new(),
            addr: None,
            smooth: [None; 9],
            tracked_since: None,
            auto_aligned: false,
            sent_frames: 0,
            rate_t: Instant::now(),
            listen_check: Instant::now() - Duration::from_secs(10),
            nobody_listening: false,
            status: VrStatus::default(),
        }
    }

    /// Feed one skeleton frame. `body` is the closest tracked person (if any).
    pub fn update(&mut self, s: &VrSettings, body: Option<(&SkeletonData, Option<&[BoneOrientation; 20]>)>, tilt_deg: f32, align_req: bool) {
        if !s.enabled {
            self.status = VrStatus::default();
            self.tracked_since = None;
            self.auto_aligned = false;
            self.smooth = [None; 9];
            return;
        }
        if self.sock.is_none() {
            match UdpSocket::bind("0.0.0.0:0") {
                Ok(u) => self.sock = Some(u),
                Err(e) => {
                    self.status.error = Some(format!("Network error: {e}"));
                    return;
                }
            }
        }
        if self.target != s.target {
            self.target = s.target.clone();
            self.addr = s.target.trim().to_socket_addrs().ok().and_then(|mut a| a.next());
        }
        let Some(addr) = self.addr else {
            self.status.error = Some("Invalid target - use IP:port, e.g. 127.0.0.1:9000".into());
            return;
        };
        self.status.error = None;

        // For a local target, check VRChat is actually listening (if we can bind its port, nobody is).
        if addr.ip().is_loopback() {
            if self.listen_check.elapsed() > Duration::from_secs(2) {
                self.listen_check = Instant::now();
                self.nobody_listening = UdpSocket::bind(("127.0.0.1", addr.port())).is_ok() && UdpSocket::bind(("0.0.0.0", addr.port())).is_ok();
            }
            if self.nobody_listening {
                self.status.error = Some("VRChat isn't receiving. Start VRChat, then Action Menu > Options > OSC > Enabled.".into());
            }
        }

        self.update_rate();
        let Some((d, bones)) = body else {
            self.status.tracking = false;
            self.status.trackers = 0;
            self.tracked_since = None;
            self.smooth = [None; 9];
            return;
        };
        let since = *self.tracked_since.get_or_insert_with(Instant::now);
        self.status.tracking = true;

        let tilt = tilt_deg.to_radians();
        let alpha = 1.0 - s.smoothing.clamp(0.0, 0.95);
        let mut packets: Vec<Vec<u8>> = Vec::with_capacity(20);
        let mut count = 0;

        for (slot, &(id, pa, pb, rj, group)) in TRACKERS.iter().enumerate() {
            let on = match group {
                Group::Core => true,
                Group::Chest => s.chest,
                Group::Knees => s.knees,
                Group::Elbows => s.elbows,
            };
            if !on || d.joint_states[pa] == 0 || d.joint_states[pb] == 0 {
                continue;
            }
            let pos = to_vr_pos(avg(d.joints[pa], d.joints[pb]), tilt, s.scale);
            let rot = bones.map(|b| to_vr_quat(b[rj].absolute.quat, tilt)).unwrap_or([0.0, 0.0, 0.0, 1.0]);
            let (pos, rot) = self.filter(slot, pos, rot, alpha);
            packets.push(osc(&format!("/tracking/trackers/{id}/position"), pos));
            packets.push(osc(&format!("/tracking/trackers/{id}/rotation"), quat_to_unity_euler(rot)));
            count += 1;
        }

        // Head reference: position streamed every frame (VRChat shifts the OSC space onto the avatar head).
        if d.joint_states[3] != 0 {
            let (head, _) = self.filter(8, to_vr_pos(d.joints[3], tilt, s.scale), [0.0, 0.0, 0.0, 1.0], alpha);
            packets.push(osc("/tracking/trackers/head/position", head));
        }

        // Yaw alignment: sent once (instant align) - automatically after 2s of tracking, or on request.
        let want_align = align_req || (!self.auto_aligned && since.elapsed() > Duration::from_secs(2));
        if want_align && d.joint_states[4] != 0 && d.joint_states[8] != 0 {
            let l = to_vr_pos(d.joints[4], tilt, 1.0);
            let r = to_vr_pos(d.joints[8], tilt, 1.0);
            let right = [r[0] - l[0], r[2] - l[2]];
            let fwd = [-right[1], right[0]]; // cross(right, up) in Unity space, (x, z)
            let yaw = fwd[0].atan2(fwd[1]).to_degrees();
            packets.push(osc("/tracking/trackers/head/rotation", [0.0, yaw, 0.0]));
            self.auto_aligned = true;
            self.status.aligned_at = Some(Instant::now());
        }

        let sock = self.sock.as_ref().unwrap();
        for p in &packets {
            if let Err(e) = sock.send_to(p, addr) {
                self.status.error = Some(format!("Send failed: {e}"));
                break;
            }
        }
        self.status.trackers = count;
        self.sent_frames += 1;
    }

    fn update_rate(&mut self) {
        let dt = self.rate_t.elapsed().as_secs_f32();
        if dt >= 1.0 {
            self.status.rate = self.sent_frames as f32 / dt;
            self.sent_frames = 0;
            self.rate_t = Instant::now();
        }
    }

    fn filter(&mut self, slot: usize, p: [f32; 3], q: [f32; 4], a: f32) -> ([f32; 3], [f32; 4]) {
        let out = match self.smooth[slot] {
            None => (p, q),
            Some((sp, sq)) => {
                let lp = [sp[0] + (p[0] - sp[0]) * a, sp[1] + (p[1] - sp[1]) * a, sp[2] + (p[2] - sp[2]) * a];
                let dot: f32 = (0..4).map(|i| sq[i] * q[i]).sum();
                let sign = if dot < 0.0 { -1.0 } else { 1.0 };
                let mut lq = [0.0; 4];
                for i in 0..4 {
                    lq[i] = sq[i] + (q[i] * sign - sq[i]) * a;
                }
                let n = lq.iter().map(|v| v * v).sum::<f32>().sqrt().max(1e-6);
                (lp, lq.map(|v| v / n))
            }
        };
        self.smooth[slot] = Some(out);
        out
    }
}

fn avg(a: Vec4, b: Vec4) -> Vec4 {
    Vec4 { x: (a.x + b.x) * 0.5, y: (a.y + b.y) * 0.5, z: (a.z + b.z) * 0.5, w: 1.0 }
}

/// Kinect camera space (right-handed, +z out toward the user, tilted by the motor)
/// → Unity/VRChat space (left-handed, user faces +z when facing the Kinect, gravity-aligned).
fn to_vr_pos(p: Vec4, tilt: f32, scale: f32) -> [f32; 3] {
    let (s, c) = tilt.sin_cos();
    let y = p.y * c + p.z * s;
    let z = -p.y * s + p.z * c;
    [p.x * scale, y * scale, -z * scale]
}

fn to_vr_quat(q: Vec4, tilt: f32) -> [f32; 4] {
    // undo camera tilt: rotate about X by -tilt (right-handed), then mirror Z for handedness
    let (s, c) = (-tilt * 0.5).sin_cos();
    let t = [s, 0.0, 0.0, c];
    let r = qmul(t, [q.x, q.y, q.z, q.w]);
    [-r[0], -r[1], r[2], r[3]]
}

fn qmul(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    let [ax, ay, az, aw] = a;
    let [bx, by, bz, bw] = b;
    [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]
}

/// Quaternion → Unity euler angles in degrees (Unity applies Z, then X, then Y).
fn quat_to_unity_euler(q: [f32; 4]) -> [f32; 3] {
    let [x, y, z, w] = q;
    let ex = (2.0 * (w * x - y * z)).clamp(-1.0, 1.0).asin();
    let ey = (2.0 * (x * z + w * y)).atan2(1.0 - 2.0 * (x * x + y * y));
    let ez = (2.0 * (x * y + w * z)).atan2(1.0 - 2.0 * (x * x + z * z));
    [ex.to_degrees(), ey.to_degrees(), ez.to_degrees()]
}

/// Press VRChat OSC input buttons (1 then back to 0), e.g. `/input/UseLeft`.
pub fn press_buttons(target: &str, addrs: &'static [&'static str]) {
    let target = target.trim().to_string();
    std::thread::spawn(move || {
        let Ok(sock) = UdpSocket::bind("0.0.0.0:0") else { return };
        let Some(addr) = target.to_socket_addrs().ok().and_then(|mut a| a.next()) else { return };
        let msg = |a: &str, v: i32| {
            let mut b = Vec::new();
            b.extend_from_slice(a.as_bytes());
            b.push(0);
            while b.len() % 4 != 0 {
                b.push(0);
            }
            b.extend_from_slice(b",i\0\0");
            b.extend_from_slice(&v.to_be_bytes());
            b
        };
        for v in [0, 1] {
            for a in addrs {
                let _ = sock.send_to(&msg(a, v), addr);
            }
            std::thread::sleep(Duration::from_millis(150));
        }
        std::thread::sleep(Duration::from_millis(250));
        for a in addrs {
            let _ = sock.send_to(&msg(a, 0), addr);
        }
    });
}

/// Encode an OSC message with three float arguments.
fn osc(addr: &str, v: [f32; 3]) -> Vec<u8> {
    fn pad(buf: &mut Vec<u8>, s: &str) {
        buf.extend_from_slice(s.as_bytes());
        buf.push(0);
        while buf.len() % 4 != 0 {
            buf.push(0);
        }
    }
    let mut b = Vec::with_capacity(64);
    pad(&mut b, addr);
    pad(&mut b, ",fff");
    for f in v {
        b.extend_from_slice(&f.to_be_bytes());
    }
    b
}

// ───────────────────────── UI ─────────────────────────
pub fn ui(ui: &mut egui::Ui, s: &mut VrSettings, st: &VrStatus, align: &mut bool, calibrate: &mut bool, countdown: Option<f32>) {
    ui.checkbox(&mut s.enabled, "Send full body to VRChat");
    if !s.enabled {
        ui.label(RichText::new("Streams hip, feet, chest, knees and elbows as OSC trackers.").size(11.0).color(DIM));
        return;
    }
    let (txt, col) = if let Some(e) = &st.error {
        (e.clone(), BAD)
    } else if !st.tracking {
        ("Step into view, 1.5 - 3.5 m away".to_string(), WARN)
    } else {
        (format!("Sending {} trackers  ·  {:.0} Hz", st.trackers, st.rate), ACCENT)
    };
    ui.label(RichText::new(txt).size(12.0).color(col));

    if ui.add_sized([ui.available_width(), 30.0], egui::Button::new("Align now")).clicked() {
        *align = true;
    }
    let recently = st.aligned_at.is_some_and(|t| t.elapsed() < Duration::from_secs(3));
    ui.label(
        RichText::new(if recently { "Aligned" } else { "Face the Kinect and look straight ahead, then Align." })
            .size(11.0)
            .color(if recently { ACCENT } else { DIM }),
    );

    ui.add_space(2.0);
    ui.label(RichText::new("Hip + feet always on").size(11.0).color(DIM));
    ui.horizontal(|ui| {
        ui.checkbox(&mut s.chest, "Chest");
        ui.checkbox(&mut s.knees, "Knees");
        ui.checkbox(&mut s.elbows, "Elbows");
    });

    ui.label(RichText::new("VRChat buttons (no controllers needed)").size(11.0).color(DIM));
    ui.horizontal(|ui| {
        let w = (ui.available_width() - 8.0) / 2.0;
        if ui.add_sized([w, 28.0], egui::Button::new(RichText::new("Quick menu").size(12.0))).clicked() {
            press_buttons(&s.target, &["/input/QuickMenuToggleLeft"]);
        }
        let label = match countdown {
            Some(t) => format!("T-pose! {:.0}", t.ceil()),
            None => "Calibrate (3s)".into(),
        };
        if ui.add_sized([w, 28.0], egui::Button::new(RichText::new(label).size(12.0))).clicked() && countdown.is_none() {
            *calibrate = true;
            let target = s.target.clone();
            std::thread::spawn(move || {
                std::thread::sleep(Duration::from_secs(3));
                press_buttons(&target, &["/input/UseLeft", "/input/UseRight"]);
            });
        }
    });
    ui.label(
        RichText::new("Click Calibrate in VRChat first, then press Calibrate here and stand in a T-pose. To click menus: point with one arm, raise the other hand above your head.")
            .size(11.0)
            .color(DIM),
    );

    egui::CollapsingHeader::new(RichText::new("Advanced").size(12.0).color(DIM)).show(ui, |ui| {
        ui.label(RichText::new("VRChat address (Quest: headset IP:9000)").size(11.0).color(DIM));
        ui.add(egui::TextEdit::singleline(&mut s.target).desired_width(f32::INFINITY));
        ui.label(RichText::new("Scale").size(11.0).color(DIM));
        ui.add(egui::Slider::new(&mut s.scale, 0.5..=1.5).fixed_decimals(2));
        ui.label(RichText::new("Smoothing").size(11.0).color(DIM));
        ui.add(egui::Slider::new(&mut s.smoothing, 0.0..=0.9).fixed_decimals(2));
    });
    ui.label(
        RichText::new("In VRChat: Action Menu > Options > OSC > Enabled, then calibrate full body.")
            .size(11.0)
            .color(DIM),
    );
}
