//! "Fake headset": switches SteamVR to its built-in null HMD so VRChat runs in VR mode
//! (needed for full-body tracking) without a real headset.

use serde_json::{json, Value};
use std::fs;
use std::os::windows::process::CommandExt;
use std::path::PathBuf;
use std::process::Command;

const NO_WINDOW: u32 = 0x0800_0000;

fn steam_dir() -> Option<PathBuf> {
    let out = Command::new("reg.exe")
        .args(["query", r"HKCU\Software\Valve\Steam", "/v", "SteamPath"])
        .creation_flags(NO_WINDOW)
        .output()
        .ok()?;
    let text = String::from_utf8_lossy(&out.stdout);
    let line = text.lines().find(|l| l.contains("SteamPath"))?;
    let path = line.split("REG_SZ").nth(1)?.trim();
    Some(PathBuf::from(path.replace('/', "\\")))
}

fn settings_file() -> Option<PathBuf> {
    Some(steam_dir()?.join("config").join("steamvr.vrsettings"))
}

pub fn steamvr_installed() -> bool {
    let Some(steam) = steam_dir() else { return false };
    let mut libs = vec![steam.join("steamapps")];
    if let Ok(vdf) = fs::read_to_string(steam.join("steamapps").join("libraryfolders.vdf")) {
        for line in vdf.lines() {
            let t = line.trim();
            if let Some(rest) = t.strip_prefix("\"path\"") {
                let p = rest.trim().trim_matches('"').replace("\\\\", "\\");
                libs.push(PathBuf::from(p).join("steamapps"));
            }
        }
    }
    libs.iter().any(|l| l.join("common").join("SteamVR").join("drivers").join("null").exists())
}

pub fn steamvr_running() -> bool {
    Command::new("tasklist.exe")
        .args(["/FI", "IMAGENAME eq vrserver.exe", "/NH"])
        .creation_flags(NO_WINDOW)
        .output()
        .map(|o| String::from_utf8_lossy(&o.stdout).to_lowercase().contains("vrserver.exe"))
        .unwrap_or(false)
}

fn read_settings() -> Value {
    settings_file()
        .and_then(|p| fs::read_to_string(p).ok())
        .and_then(|t| serde_json::from_str(&t).ok())
        .unwrap_or_else(|| json!({}))
}

pub fn fake_enabled() -> bool {
    read_settings()["steamvr"]["forcedDriver"].as_str() == Some("null")
}

pub fn set_fake(on: bool) -> Result<(), String> {
    if steamvr_running() {
        return Err("Close SteamVR first, then try again.".into());
    }
    let path = settings_file().ok_or("Steam not found.")?;
    let mut v = read_settings();
    if !v.is_object() {
        v = json!({});
    }
    let obj = v.as_object_mut().unwrap();
    if on {
        install_driver()?;
        let s = obj.entry("steamvr").or_insert_with(|| json!({}));
        s["requireHmd"] = json!(false);
        s["forcedDriver"] = json!("null");
        s["activateMultipleDrivers"] = json!(true);
        s["enableHomeApp"] = json!(false);
        obj.insert(
            "driver_null".into(),
            json!({
                "enable": true,
                "serialNumber": "Null Serial Number",
                "modelNumber": "Null Model Number",
                "windowX": 100,
                "windowY": 100,
                "windowWidth": 1280,
                "windowHeight": 720,
                "renderWidth": 1280,
                "renderHeight": 720,
                "secondsFromVsyncToPhotons": 0.1,
                "displayFrequency": 60
            }),
        );
        obj.insert("driver_kinect".into(), json!({ "enable": true }));
        let ov = obj.entry("TrackingOverrides").or_insert_with(|| json!({}));
        if !ov.is_object() {
            *ov = json!({});
        }
        ov["/devices/kinect/KINECT_HEAD"] = json!("/user/head");
    } else {
        obj.insert("driver_kinect".into(), json!({ "enable": false }));
        if let Some(ov) = obj.get_mut("TrackingOverrides").and_then(|o| o.as_object_mut()) {
            ov.remove("/devices/kinect/KINECT_HEAD");
        }
        if let Some(s) = obj.get_mut("steamvr").and_then(|s| s.as_object_mut()) {
            for k in ["requireHmd", "forcedDriver", "activateMultipleDrivers", "enableHomeApp"] {
                s.remove(k);
            }
        }
        obj.remove("driver_null");
    }
    let text = serde_json::to_string_pretty(&v).map_err(|e| e.to_string())?;
    fs::write(&path, text).map_err(|e| format!("Could not write SteamVR settings: {e}"))
}

const DRIVER_DLL: &[u8] = include_bytes!("../target/release/driver_kinect.dll");

fn driver_dir() -> PathBuf {
    let base = std::env::var("LOCALAPPDATA").map(PathBuf::from).unwrap_or_else(|_| std::env::temp_dir());
    base.join("KinectOLED").join("steamvr").join("kinect")
}

/// Copy the Kinect SteamVR driver into place and register it with SteamVR (vrpathreg).
pub fn install_driver() -> Result<(), String> {
    let dir = driver_dir();
    let bin = dir.join("bin").join("win64");
    fs::create_dir_all(&bin).map_err(|e| e.to_string())?;
    fs::create_dir_all(dir.join("resources").join("settings")).map_err(|e| e.to_string())?;
    fs::write(
        dir.join("driver.vrdrivermanifest"),
        r#"{ "alwaysActivate": true, "name": "kinect", "directory": "", "resourceOnly": false, "hmd_presence": [] }"#,
    )
    .map_err(|e| e.to_string())?;
    fs::write(dir.join("resources").join("settings").join("default.vrsettings"), r#"{ "driver_kinect": { "enable": true } }"#)
        .map_err(|e| e.to_string())?;
    let dll = bin.join("driver_kinect.dll");
    if fs::read(&dll).ok().as_deref() != Some(DRIVER_DLL) {
        fs::write(&dll, DRIVER_DLL).map_err(|_| "Close SteamVR to update the Kinect driver, then try again.".to_string())?;
    }
    let steam = steam_dir().ok_or("Steam not found")?;
    let vrpathreg = steam.join(r"steamapps\common\SteamVR\bin\win64\vrpathreg.exe");
    let shown = Command::new(&vrpathreg).arg("show").creation_flags(NO_WINDOW).output().map_err(|e| e.to_string())?;
    let listed = String::from_utf8_lossy(&shown.stdout).to_lowercase();
    if !listed.contains(&dir.display().to_string().to_lowercase()) {
        Command::new(&vrpathreg).arg("adddriver").arg(&dir).creation_flags(NO_WINDOW).status().map_err(|e| e.to_string())?;
    }
    Ok(())
}

pub fn launch_steamvr() {
    let _ = Command::new("cmd.exe").args(["/C", "start", "", "steam://rungameid/250820"]).creation_flags(NO_WINDOW).spawn();
}

// ───────────── head height (OpenVR chaperone setup) ─────────────

type FnPtr = *const std::ffi::c_void;

fn openvr_dll() -> Option<PathBuf> {
    let steam = steam_dir()?;
    let p = steam.join(r"steamapps\common\SteamVR\bin\win64\openvr_api.dll");
    p.exists().then_some(p)
}

/// Put the standing play-space origin `height` metres below the (fixed, floor-level) null headset,
/// so the headset reads as a standing head. Applies to the live SteamVR session.
pub fn set_head_height(height: f32) -> Result<(), String> {
    use libloading::Library;
    let dll = openvr_dll().ok_or("SteamVR not found")?;
    unsafe {
        let lib = Library::new(&dll).map_err(|e| e.to_string())?;
        let init: libloading::Symbol<unsafe extern "C" fn(*mut i32, i32, *const u8) -> u32> =
            lib.get(b"VR_InitInternal2\0").map_err(|e| e.to_string())?;
        let shutdown: libloading::Symbol<unsafe extern "C" fn()> = lib.get(b"VR_ShutdownInternal\0").map_err(|e| e.to_string())?;
        let get_iface: libloading::Symbol<unsafe extern "C" fn(*const u8, *mut i32) -> *const FnPtr> =
            lib.get(b"VR_GetGenericInterface\0").map_err(|e| e.to_string())?;

        let mut err = 0i32;
        init(&mut err, 3 /* VRApplication_Background */, b"\0".as_ptr());
        if err != 0 {
            return Err(format!("SteamVR not ready (OpenVR init error {err})"));
        }
        let table = get_iface(b"FnTable:IVRChaperoneSetup_006\0".as_ptr(), &mut err);
        if table.is_null() || err != 0 {
            shutdown();
            return Err(format!("Chaperone interface unavailable ({err})"));
        }
        // IVRChaperoneSetup_006 function table order
        let revert: unsafe extern "system" fn() = std::mem::transmute(*table.add(1));
        let set_standing: unsafe extern "system" fn(*const [[f32; 4]; 3]) = std::mem::transmute(*table.add(12));
        let commit: unsafe extern "system" fn(i32) -> bool = std::mem::transmute(*table.add(0));
        let set_seated: unsafe extern "system" fn(*const [[f32; 4]; 3]) = std::mem::transmute(*table.add(11));
        let set_size: unsafe extern "system" fn(f32, f32) = std::mem::transmute(*table.add(8));

        revert();
        let standing = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, -height], [0.0, 0.0, 1.0, 0.0]];
        let seated = standing;
        set_standing(&standing);
        set_seated(&seated);
        set_size(2.0, 2.0);
        let ok = commit(1 /* EChaperoneConfigFile_Live */);
        shutdown();
        if ok {
            Ok(())
        } else {
            Err("SteamVR refused the height change".into())
        }
    }
}
