//! Streams Kinect head + hands to the SteamVR driver (UDP 127.0.0.1:39570), in SteamVR raw space
//! (right-handed, +y up, user faces -z when facing the Kinect, floor at y = 0).

use crate::kinect::{SkeletonData, Vec4};
use std::net::UdpSocket;
use std::time::Instant;

pub struct Feed {
    sock: Option<UdpSocket>,
    origin: Option<[f32; 2]>,
    sensor_h: Option<f32>,
    smooth: [Option<([f32; 3], [f32; 4])>; 3],
    pub hold_both_until: Option<Instant>,
}

impl Feed {
    pub fn new() -> Self {
        Self { sock: UdpSocket::bind("127.0.0.1:0").ok(), origin: None, sensor_h: None, smooth: [None; 3], hold_both_until: None }
    }

    pub fn recenter(&mut self) {
        self.origin = None;
    }

    /// `floor` is the skeleton frame's floor clip plane (camera space, w = sensor height; 0 if unknown).
    pub fn update(&mut self, body: Option<&SkeletonData>, floor: Vec4, tilt_deg: f32) {
        if self.sock.is_none() {
            return;
        }
        let mut flags = 0u32;
        let mut blocks = [[0f32; 7]; 3];

        if let Some(d) = body {
            let tilt = tilt_deg.to_radians();
            let (s, c) = tilt.sin_cos();
            let has_floor = floor.w.abs() > 0.1;
            // estimated sensor height from the feet when the floor isn't visible
            if !has_floor {
                let ankle_y = |j: usize| { let p = d.joints[j]; p.y * c + p.z * s };
                let est = -(ankle_y(14).min(ankle_y(18))) + 0.08;
                self.sensor_h = Some(match self.sensor_h { Some(h) => h + (est - h) * 0.05, None => est });
            }
            let sensor_h = self.sensor_h.unwrap_or(1.0);
            let world = |p: Vec4, origin: [f32; 2]| -> [f32; 3] {
                let y_t = p.y * c + p.z * s;
                let z_t = -p.y * s + p.z * c;
                let y = if has_floor { floor.x * p.x + floor.y * p.y + floor.z * p.z + floor.w } else { y_t + sensor_h };
                [p.x - origin[0], y, z_t - origin[1]]
            };

            let hip = d.joints[0];
            let origin = *self.origin.get_or_insert([hip.x, -hip.y * s + hip.z * c]);
            let w = |j: usize| world(d.joints[j], origin);
            let ok = |j: usize| d.joint_states[j] != 0;

            // head: position from head joint, yaw from shoulders
            if ok(3) && ok(4) && ok(8) {
                let (l, r) = (w(4), w(8));
                let rx = r[0] - l[0];
                let rz = r[2] - l[2];
                let f = [rz, -rx]; // forward (x, z) = up × right
                let theta = (-f[0]).atan2(-f[1]);
                let q = [(theta / 2.0).cos(), 0.0, (theta / 2.0).sin(), 0.0];
                let (p, q) = self.filter(0, w(3), q, 0.45);
                blocks[0] = [p[0], p[1], p[2], q[0], q[1], q[2], q[3]];
                flags |= 1;
            }

            // hands: position at the hand, pointing along the forearm
            let head_y = w(3)[1];
            for (k, (elbow, wrist, hand)) in [(5usize, 6usize, 7usize), (9, 10, 11)].into_iter().enumerate() {
                if !(ok(elbow) && ok(wrist)) {
                    continue;
                }
                let (e, h) = (w(elbow), if ok(hand) { w(hand) } else { w(wrist) });
                let q = look_rotation([h[0] - e[0], h[1] - e[1], h[2] - e[2]]);
                let (p, q) = self.filter(1 + k, h, q, 0.5);
                blocks[1 + k] = [p[0], p[1], p[2], q[0], q[1], q[2], q[3]];
                flags |= 2 << k;
            }

            // click gesture: raise the OTHER hand above your head to pull a hand's trigger
            let above = |j: usize| ok(j) && w(j)[1] > head_y + 0.12;
            let (l_up, r_up) = (above(7), above(11));
            if r_up && !l_up {
                flags |= 8; // right hand up -> left trigger
            }
            if l_up && !r_up {
                flags |= 16; // left hand up -> right trigger
            }
        } else {
            self.smooth = [None; 3];
        }

        if let Some(t) = self.hold_both_until {
            let now = Instant::now();
            if now >= t && now < t + std::time::Duration::from_millis(500) {
                flags |= 8 | 16;
            } else if now >= t + std::time::Duration::from_millis(500) {
                self.hold_both_until = None;
            }
        }

        let mut buf = Vec::with_capacity(92);
        buf.extend_from_slice(b"KNCT");
        for b in &blocks {
            for v in b {
                buf.extend_from_slice(&v.to_le_bytes());
            }
        }
        buf.extend_from_slice(&flags.to_le_bytes());
        if let Some(sock) = &self.sock {
            let _ = sock.send_to(&buf, "127.0.0.1:39570");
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

fn norm(v: [f32; 3]) -> [f32; 3] {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-6);
    [v[0] / l, v[1] / l, v[2] / l]
}
fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// Rotation (w, x, y, z) whose -Z axis points along `dir`, keeping +Y roughly up.
fn look_rotation(dir: [f32; 3]) -> [f32; 4] {
    let z = norm([-dir[0], -dir[1], -dir[2]]);
    let mut x = cross([0.0, 1.0, 0.0], z);
    if x.iter().map(|v| v * v).sum::<f32>() < 1e-4 {
        x = [1.0, 0.0, 0.0];
    }
    let x = norm(x);
    let y = cross(z, x);
    // matrix columns x, y, z -> quaternion
    let (m00, m11, m22) = (x[0], y[1], z[2]);
    let tr = m00 + m11 + m22;
    let (w, qx, qy, qz);
    if tr > 0.0 {
        let s = (tr + 1.0).sqrt() * 2.0;
        w = 0.25 * s;
        qx = (y[2] - z[1]) / s;
        qy = (z[0] - x[2]) / s;
        qz = (x[1] - y[0]) / s;
    } else if m00 > m11 && m00 > m22 {
        let s = (1.0 + m00 - m11 - m22).sqrt() * 2.0;
        w = (y[2] - z[1]) / s;
        qx = 0.25 * s;
        qy = (y[0] + x[1]) / s;
        qz = (z[0] + x[2]) / s;
    } else if m11 > m22 {
        let s = (1.0 + m11 - m00 - m22).sqrt() * 2.0;
        w = (z[0] - x[2]) / s;
        qx = (y[0] + x[1]) / s;
        qy = 0.25 * s;
        qz = (z[1] + y[2]) / s;
    } else {
        let s = (1.0 + m22 - m00 - m11).sqrt() * 2.0;
        w = (x[1] - y[0]) / s;
        qx = (z[0] + x[2]) / s;
        qy = (z[1] + y[2]) / s;
        qz = 0.25 * s;
    }
    [w, qx, qy, qz]
}
