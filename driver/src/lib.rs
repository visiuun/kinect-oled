//! Minimal OpenVR (SteamVR) driver: a Kinect-driven head (used via TrackingOverrides to move the
//! null HMD) and two hand controllers (Index-controller input profile) with trigger buttons.
//! Pose data arrives over UDP 127.0.0.1:39570 from the Kinect app.

#![allow(clippy::missing_safety_doc)]

use std::ffi::{c_char, c_void, CStr};
use std::net::UdpSocket;
use std::sync::atomic::{AtomicPtr, Ordering};
use std::sync::Mutex;
use std::time::{Duration, Instant};

type Obj = *mut c_void;

#[repr(C)]
#[derive(Clone, Copy)]
struct Quat {
    w: f64,
    x: f64,
    y: f64,
    z: f64,
}
const QI: Quat = Quat { w: 1.0, x: 0.0, y: 0.0, z: 0.0 };

#[repr(C)]
#[derive(Clone, Copy)]
struct DriverPose {
    pose_time_offset: f64,
    q_world_from_driver: Quat,
    vec_world_from_driver: [f64; 3],
    q_driver_from_head: Quat,
    vec_driver_from_head: [f64; 3],
    pos: [f64; 3],
    vel: [f64; 3],
    acc: [f64; 3],
    rot: Quat,
    ang_vel: [f64; 3],
    ang_acc: [f64; 3],
    result: i32,
    pose_is_valid: bool,
    will_drift_in_yaw: bool,
    should_apply_head_model: bool,
    device_is_connected: bool,
}
const _: () = assert!(std::mem::size_of::<DriverPose>() == 280);

#[repr(C)]
struct PropertyWrite {
    prop: i32,
    write_type: i32,
    set_error: i32,
    buf: *const c_void,
    size: u32,
    tag: u32,
    error: i32,
}

// ───────────── host interfaces ─────────────
static HOST: AtomicPtr<c_void> = AtomicPtr::new(std::ptr::null_mut());
static PROPS: AtomicPtr<c_void> = AtomicPtr::new(std::ptr::null_mut());
static INPUT: AtomicPtr<c_void> = AtomicPtr::new(std::ptr::null_mut());
static LOG: AtomicPtr<c_void> = AtomicPtr::new(std::ptr::null_mut());

unsafe fn vfn<T: Copy>(obj: Obj, idx: usize) -> T {
    let vtbl = *(obj as *const *const usize);
    std::mem::transmute_copy(&*vtbl.add(idx))
}

fn log(msg: &str) {
    let l = LOG.load(Ordering::Relaxed);
    if l.is_null() {
        return;
    }
    let s = std::ffi::CString::new(format!("[kinect] {msg}\n")).unwrap();
    unsafe {
        let f: unsafe extern "C" fn(Obj, *const c_char) = vfn(l, 0);
        f(l, s.as_ptr());
    }
}

// ───────────── shared state ─────────────
#[derive(Clone, Copy, Default)]
struct Packet {
    head: [f32; 7], // px py pz qw qx qy qz
    left: [f32; 7],
    right: [f32; 7],
    flags: u32, // bit0 head ok, bit1 left ok, bit2 right ok, bit3 left trigger, bit4 right trigger
}

struct State {
    pkt: Packet,
    at: Option<Instant>,
    ids: [Option<u32>; 3],
    trig_click: [u64; 3],
    trig_value: [u64; 3],
    last_trig: [Option<bool>; 3],
}

static STATE: Mutex<State> = Mutex::new(State {
    pkt: Packet { head: [0.0; 7], left: [0.0; 7], right: [0.0; 7], flags: 0 },
    at: None,
    ids: [None; 3],
    trig_click: [0; 3],
    trig_value: [0; 3],
    last_trig: [None; 3],
});

fn udp_thread() {
    let sock = match UdpSocket::bind("127.0.0.1:39570") {
        Ok(s) => s,
        Err(e) => {
            log(&format!("UDP bind failed: {e}"));
            return;
        }
    };
    let _ = sock.set_read_timeout(Some(Duration::from_millis(500)));
    let mut buf = [0u8; 256];
    loop {
        let Ok(n) = sock.recv(&mut buf) else { continue };
        if n < 92 || &buf[..4] != b"KNCT" {
            continue;
        }
        let f = |i: usize| f32::from_le_bytes(buf[4 + i * 4..8 + i * 4].try_into().unwrap());
        let mut p = Packet::default();
        for i in 0..7 {
            p.head[i] = f(i);
            p.left[i] = f(7 + i);
            p.right[i] = f(14 + i);
        }
        p.flags = u32::from_le_bytes(buf[88..92].try_into().unwrap());
        let mut s = STATE.lock().unwrap();
        s.pkt = p;
        s.at = Some(Instant::now());
    }
}

// ───────────── devices ─────────────
#[repr(C)]
struct DeviceVtbl {
    activate: unsafe extern "C" fn(Obj, u32) -> i32,
    deactivate: unsafe extern "C" fn(Obj),
    enter_standby: unsafe extern "C" fn(Obj),
    get_component: unsafe extern "C" fn(Obj, *const c_char) -> *mut c_void,
    debug_request: unsafe extern "C" fn(Obj, *const c_char, *mut c_char, u32),
    get_pose: unsafe extern "C" fn(Obj, *mut DriverPose) -> *mut DriverPose,
}

#[repr(C)]
struct Device {
    vtbl: &'static DeviceVtbl,
    idx: usize,
}

static DEVICE_VTBL: DeviceVtbl = DeviceVtbl { activate: dev_activate, deactivate: dev_noop, enter_standby: dev_noop, get_component: dev_get_component, debug_request: dev_debug, get_pose: dev_get_pose };
static DEVICES: [Device; 3] = [Device { vtbl: &DEVICE_VTBL, idx: 0 }, Device { vtbl: &DEVICE_VTBL, idx: 1 }, Device { vtbl: &DEVICE_VTBL, idx: 2 }];
const SERIALS: [&CStr; 3] = [c"KINECT_HEAD", c"KINECT_LEFT", c"KINECT_RIGHT"];

unsafe fn write_props(container: u64, writes: &[(i32, PropVal)]) {
    let props = PROPS.load(Ordering::Relaxed);
    let mut owned: Vec<std::ffi::CString> = Vec::new();
    let mut ints: Vec<i32> = Vec::new();
    ints.reserve(writes.len());
    let mut batch: Vec<PropertyWrite> = Vec::new();
    for (prop, v) in writes {
        let (buf, size, tag) = match v {
            PropVal::Str(s) => {
                owned.push(std::ffi::CString::new(*s).unwrap());
                let c = owned.last().unwrap();
                (c.as_ptr() as *const c_void, c.as_bytes_with_nul().len() as u32, 5)
            }
            PropVal::Int(i) => {
                ints.push(*i);
                (ints.last().unwrap() as *const i32 as *const c_void, 4, 2)
            }
        };
        batch.push(PropertyWrite { prop: *prop, write_type: 0, set_error: 0, buf, size, tag, error: 0 });
    }
    let f: unsafe extern "C" fn(Obj, u64, *mut PropertyWrite, u32) -> i32 = vfn(props, 1);
    f(props, container, batch.as_mut_ptr(), batch.len() as u32);
}

enum PropVal {
    Str(&'static str),
    Int(i32),
}

unsafe extern "C" fn dev_activate(this: Obj, id: u32) -> i32 {
    let idx = (*(this as *const Device)).idx;
    let props = PROPS.load(Ordering::Relaxed);
    let to_container: unsafe extern "C" fn(Obj, u32) -> u64 = vfn(props, 3);
    let c = to_container(props, id);
    let serial = SERIALS[idx].to_str().unwrap();
    let mut w: Vec<(i32, PropVal)> = vec![
        (1000, PropVal::Str("kinect")),
        (1001, PropVal::Str(if idx == 0 { "Kinect Head" } else { "Kinect Hand" })),
        (1002, PropVal::Str(serial)),
        (1005, PropVal::Str("KinectOLED")),
    ];
    if idx == 0 {
        w.push((1003, PropVal::Str("{htc}vr_tracker_vive_1_0")));
        w.push((7000, PropVal::Str("vive_tracker")));
        w.push((1037, PropVal::Str("{htc}/input/vive_tracker_profile.json")));
    } else {
        w.push((1003, PropVal::Str(if idx == 1 { "{indexcontroller}valve_controller_knu_1_0_left" } else { "{indexcontroller}valve_controller_knu_1_0_right" })));
        w.push((7000, PropVal::Str("knuckles")));
        w.push((1037, PropVal::Str("{indexcontroller}/input/index_controller_profile.json")));
        w.push((3007, PropVal::Int(idx as i32))); // 1 = left hand, 2 = right hand
    }
    write_props(c, &w);

    let mut s = STATE.lock().unwrap();
    s.ids[idx] = Some(id);
    if idx > 0 {
        let input = INPUT.load(Ordering::Relaxed);
        let create_bool: unsafe extern "C" fn(Obj, u64, *const c_char, *mut u64) -> i32 = vfn(input, 0);
        let create_scalar: unsafe extern "C" fn(Obj, u64, *const c_char, *mut u64, i32, i32) -> i32 = vfn(input, 2);
        let mut h = 0u64;
        create_bool(input, c, c"/input/trigger/click".as_ptr(), &mut h);
        s.trig_click[idx] = h;
        let mut h2 = 0u64;
        create_scalar(input, c, c"/input/trigger/value".as_ptr(), &mut h2, 0, 1);
        s.trig_value[idx] = h2;
        let mut dummy = 0u64;
        for name in [c"/input/trigger/touch", c"/input/system/click", c"/input/a/click", c"/input/b/click"] {
            create_bool(input, c, name.as_ptr(), &mut dummy);
        }
    }
    log(&format!("activated {serial} as device {id}"));
    0
}

unsafe extern "C" fn dev_noop(_: Obj) {}
unsafe extern "C" fn dev_get_component(_: Obj, _: *const c_char) -> *mut c_void {
    std::ptr::null_mut()
}
unsafe extern "C" fn dev_debug(_: Obj, _: *const c_char, out: *mut c_char, size: u32) {
    if size > 0 {
        *out = 0;
    }
}
unsafe extern "C" fn dev_get_pose(this: Obj, out: *mut DriverPose) -> *mut DriverPose {
    let idx = (*(this as *const Device)).idx;
    let s = STATE.lock().unwrap();
    *out = pose_for(idx, &s);
    out
}

fn pose_for(idx: usize, s: &State) -> DriverPose {
    let fresh = s.at.is_some_and(|t| t.elapsed() < Duration::from_millis(600));
    let (data, ok) = match idx {
        0 => (s.pkt.head, fresh && s.pkt.flags & 1 != 0),
        1 => (s.pkt.left, fresh && s.pkt.flags & 2 != 0),
        _ => (s.pkt.right, fresh && s.pkt.flags & 4 != 0),
    };
    let mut p = DriverPose {
        pose_time_offset: 0.0,
        q_world_from_driver: QI,
        vec_world_from_driver: [0.0; 3],
        q_driver_from_head: QI,
        vec_driver_from_head: [0.0; 3],
        pos: [0.0; 3],
        vel: [0.0; 3],
        acc: [0.0; 3],
        rot: QI,
        ang_vel: [0.0; 3],
        ang_acc: [0.0; 3],
        result: 200, // TrackingResult_Running_OK
        pose_is_valid: true,
        will_drift_in_yaw: false,
        should_apply_head_model: false,
        device_is_connected: true,
    };
    if ok {
        p.pos = [data[0] as f64, data[1] as f64, data[2] as f64];
        p.rot = Quat { w: data[3] as f64, x: data[4] as f64, y: data[5] as f64, z: data[6] as f64 };
    } else if idx == 0 {
        // nobody tracked: hold a standing head at the origin
        p.pos = [0.0, 1.65, 0.0];
    } else {
        p.pose_is_valid = false;
        p.result = 101; // TrackingResult_Calibrating_OutOfRange
    }
    p
}

// ───────────── provider ─────────────
#[repr(C)]
struct ProviderVtbl {
    init: unsafe extern "C" fn(Obj, Obj) -> i32,
    cleanup: unsafe extern "C" fn(Obj),
    get_interface_versions: unsafe extern "C" fn(Obj) -> *const *const c_char,
    run_frame: unsafe extern "C" fn(Obj),
    should_block_standby: unsafe extern "C" fn(Obj) -> bool,
    enter_standby: unsafe extern "C" fn(Obj),
    leave_standby: unsafe extern "C" fn(Obj),
}

#[repr(C)]
struct Provider {
    vtbl: &'static ProviderVtbl,
}

static PROVIDER_VTBL: ProviderVtbl = ProviderVtbl {
    init: prov_init,
    cleanup: prov_noop,
    get_interface_versions: prov_versions,
    run_frame: prov_run_frame,
    should_block_standby: prov_false,
    enter_standby: prov_noop,
    leave_standby: prov_noop,
};
static PROVIDER: Provider = Provider { vtbl: &PROVIDER_VTBL };

struct Versions([*const c_char; 13]);
unsafe impl Sync for Versions {}
static VERSIONS: Versions = Versions([
    c"IVRSettings_003".as_ptr(),
    c"ITrackedDeviceServerDriver_005".as_ptr(),
    c"IVRDisplayComponent_003".as_ptr(),
    c"IVRDriverDirectModeComponent_009".as_ptr(),
    c"IVRCameraComponent_003".as_ptr(),
    c"IServerTrackedDeviceProvider_004".as_ptr(),
    c"IVRWatchdogProvider_001".as_ptr(),
    c"IVRVirtualDisplay_002".as_ptr(),
    c"IVRDriverManager_001".as_ptr(),
    c"IVRResources_001".as_ptr(),
    c"IVRCompositorPluginProvider_001".as_ptr(),
    c"IVRIPCResourceManagerClient_004".as_ptr(),
    std::ptr::null(),
]);

unsafe extern "C" fn prov_init(_this: Obj, ctx: Obj) -> i32 {
    let get: unsafe extern "C" fn(Obj, *const c_char, *mut i32) -> Obj = vfn(ctx, 0);
    let mut err = 0;
    LOG.store(get(ctx, c"IVRDriverLog_001".as_ptr(), &mut err), Ordering::Relaxed);
    let host = get(ctx, c"IVRServerDriverHost_006".as_ptr(), &mut err);
    let props = get(ctx, c"IVRProperties_001".as_ptr(), &mut err);
    let input = get(ctx, c"IVRDriverInput_003".as_ptr(), &mut err);
    if host.is_null() || props.is_null() || input.is_null() {
        log("missing host interfaces");
        return 105; // VRInitError_Init_InterfaceNotFound
    }
    HOST.store(host, Ordering::Relaxed);
    PROPS.store(props, Ordering::Relaxed);
    INPUT.store(input, Ordering::Relaxed);
    std::thread::spawn(udp_thread);

    let added: unsafe extern "C" fn(Obj, *const c_char, i32, *const Device) -> bool = vfn(host, 0);
    added(host, SERIALS[0].as_ptr(), 3, &DEVICES[0]); // GenericTracker
    added(host, SERIALS[1].as_ptr(), 2, &DEVICES[1]); // Controller
    added(host, SERIALS[2].as_ptr(), 2, &DEVICES[2]);
    log("driver initialised");
    0
}

unsafe extern "C" fn prov_noop(_: Obj) {}
unsafe extern "C" fn prov_false(_: Obj) -> bool {
    false
}
unsafe extern "C" fn prov_versions(_: Obj) -> *const *const c_char {
    VERSIONS.0.as_ptr()
}

unsafe extern "C" fn prov_run_frame(_: Obj) {
    let host = HOST.load(Ordering::Relaxed);
    let input = INPUT.load(Ordering::Relaxed);
    if host.is_null() {
        return;
    }
    let updated: unsafe extern "C" fn(Obj, u32, *const DriverPose, u32) = vfn(host, 1);
    let upd_bool: unsafe extern "C" fn(Obj, u64, bool, f64) -> i32 = vfn(input, 1);
    let upd_scalar: unsafe extern "C" fn(Obj, u64, f32, f64) -> i32 = vfn(input, 3);
    let mut s = STATE.lock().unwrap();
    let fresh = s.at.is_some_and(|t| t.elapsed() < Duration::from_millis(600));
    for idx in 0..3 {
        let Some(id) = s.ids[idx] else { continue };
        let pose = pose_for(idx, &s);
        updated(host, id, &pose, std::mem::size_of::<DriverPose>() as u32);
        if idx > 0 {
            let pressed = fresh && s.pkt.flags & (if idx == 1 { 8 } else { 16 }) != 0;
            if s.last_trig[idx] != Some(pressed) {
                s.last_trig[idx] = Some(pressed);
                upd_bool(input, s.trig_click[idx], pressed, 0.0);
                upd_scalar(input, s.trig_value[idx], if pressed { 1.0 } else { 0.0 }, 0.0);
            }
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn HmdDriverFactory(name: *const c_char, rc: *mut i32) -> *mut c_void {
    if !name.is_null() && CStr::from_ptr(name).to_bytes() == b"IServerTrackedDeviceProvider_004" {
        return &PROVIDER as *const Provider as *mut c_void;
    }
    if !rc.is_null() {
        *rc = 105;
    }
    std::ptr::null_mut()
}
