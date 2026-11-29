<div align="center">

<img src="assets/icon.svg" width="128" alt="Kinect OLED icon" />

# Kinect OLED

**Full-body tracking for VRChat with an old Xbox 360 Kinect. No trackers, no base stations, not even a headset.**
A true-black Windows app that streams your hips, feet, chest, knees and elbows straight into VRChat.

[![Latest release](https://img.shields.io/github/v/release/visiuun/kinect-oled?style=flat-square&label=download&color=00e0c6)](https://github.com/visiuun/kinect-oled/releases/latest)
[![Windows 10/11](https://img.shields.io/badge/Windows-10%20%7C%2011-0078d4?style=flat-square&logo=windows&logoColor=white)](#compatibility)
[![VRChat OSC](https://img.shields.io/badge/VRChat-OSC%20trackers-ff40a0?style=flat-square)](https://docs.vrchat.com/docs/osc-trackers)
[![Written in Rust](https://img.shields.io/badge/written%20in-Rust-black?style=flat-square&logo=rust&logoColor=white)](#build-it-yourself)
[![License: CC BY-NC 4.0](https://img.shields.io/badge/license-CC%20BY--NC%204.0-lightgrey?style=flat-square)](LICENSE)

### [⬇ Download the latest version](https://github.com/visiuun/kinect-oled/releases/latest/download/KinectOLED.exe)

</div>

---

## Quick start

1. **Plug in the Kinect**: USB into your PC and its power adapter into a wall outlet.
2. **Open `KinectOLED.exe`**. The first time, it downloads and installs Microsoft's Kinect drivers for you. Approve the Windows admin prompt and you're done.
3. **In VRChat**: *Action Menu → Options → OSC → Enabled*.
4. **In the app**: turn on **Send full body to VRChat** and step into view, 1.5 to 3.5 m from the Kinect.
5. **Face the Kinect, look straight ahead and press Align.** Then click **Calibrate** in VRChat, press **Calibrate (3s)** in the app and stand in a T-pose.

No headset? Turn on **Fake headset** first (see below) and VRChat runs in VR mode with the Kinect driving your head and hands too.

## What it does

- **Up to 8 VRChat trackers** over OSC: **hip and both feet** always, plus **chest**, **knees** and **elbows** if you want them
- **Lines up with your headset by itself**: the app sends a head reference so VRChat can match the Kinect's space to yours. Press **Align now** whenever it drifts
- **Hands-free calibration**: start calibration in VRChat, press **Calibrate (3s)** in the app and get into a T-pose. After the countdown it presses both triggers for you to confirm
- **VRChat buttons without controllers**: open the quick menu from the app, and click menus by pointing with one arm and raising the other hand above your head
- **Fake headset**: play in VR mode with **no VR headset at all**. The app switches SteamVR to its built-in virtual headset and installs a small SteamVR driver, so the Kinect moves your head and two virtual controllers (with triggers). Turn it off again with one click when you use a real headset
- **Quest over Wi-Fi**: point the trackers at your Quest's IP (`headset IP:9000`) instead of the PC
- **Scale and smoothing** settings to fit your body and taste
- **Live view** of the colour camera (640×480) and depth (320×240) with the skeleton drawn on top, up to six people in different colours, and how far each one is
- **Tilt the Kinect** from the app, -27° to +27°, with quick ±5° and level buttons
- **Fixes the setup for you**: installs the Kinect for Windows SDK 1.8 drivers, repairs broken driver installs, and tells you exactly what's wrong if the Kinect isn't detected
- **True black** (OLED) interface that stays out of the way

## Fake headset

VRChat only does full-body tracking in VR mode, and VR mode normally needs a headset. **Fake headset** gets around that:

1. Install **SteamVR** from Steam.
2. In the app, press **Turn on fake headset**, then **Start SteamVR**.
3. Launch **VRChat in VR mode**. The Kinect moves your head, and your hands act as controllers.
4. To click: point at the menu with one hand and **raise your other hand above your head**.

Press **Turn off (use real headset)** to put SteamVR back to normal.

## Compatibility

| | |
|---|---|
| **Windows** | 10 and 11, 64-bit |
| **Kinect** | Kinect for Xbox 360 (models 1414 and 1473) with its power adapter, or Kinect for Windows v1 |
| **Drivers** | Kinect for Windows SDK 1.8, downloaded and installed by the app |
| **VRChat** | PC (SteamVR) or Quest over Wi-Fi, with OSC enabled |
| **Fake headset** | needs SteamVR |

> [!NOTE]
> On some Windows 11 PCs, **Memory Integrity** blocks Microsoft's old Kinect camera driver. The app detects this and can turn it off for you (it asks first, and needs a restart).

## Build it yourself

You need **[Rust](https://rustup.rs)** with the MSVC toolchain (the stable `x86_64-pc-windows-msvc` toolchain is picked automatically). The app carries its SteamVR driver inside it, so build the driver first:

```bash
git clone https://github.com/visiuun/kinect-oled.git
cd kinect-oled
cargo build --release -p driver_kinect
cargo build --release
```

The app ends up in `target/release/kinect-oled.exe`.

<details>
<summary><b>Command-line options</b></summary>

| Flag | What it does |
|---|---|
| `--fake-headset on` / `off` | turns the fake headset on or off without opening the window |
| `--head-height 1.7` | sets how high the fake headset sits above the floor, in metres |

</details>

<details>
<summary><b>Project structure</b></summary>

```
src/
├── main.rs      app, sensor thread, live view and UI
├── kinect.rs    minimal bindings to Kinect10.dll (loaded at runtime)
├── vr.rs        VRChat OSC trackers, alignment, calibration and input buttons
├── feed.rs      head and hands sent to the SteamVR driver (UDP, localhost only)
├── headset.rs   fake headset: SteamVR settings, driver install, head height
└── setup.rs     driver install, repair and USB diagnostics
driver/
└── src/lib.rs   the SteamVR driver: a Kinect-driven head and two hand controllers
```

Built with Rust and [egui](https://github.com/emilk/egui), plus [serde_json](https://github.com/serde-rs/json) and [libloading](https://github.com/nagisa/rust_libloading) to load the Kinect runtime.

</details>

## Privacy

- **No accounts, analytics or trackers.** Settings stay on your PC.
- Tracking data only goes to VRChat at the address you set (your own PC by default) and to the SteamVR driver on your own PC.
- The only download is Microsoft's Kinect for Windows SDK 1.8, straight from `download.microsoft.com`, and only if the drivers aren't installed yet.

## Contributing

Bug reports, ideas and pull requests are welcome. Please [open an issue](https://github.com/visiuun/kinect-oled/issues) first for larger changes.

## Credits

- Tracking goes to VRChat through its official **[OSC trackers](https://docs.vrchat.com/docs/osc-trackers)** support.
- Kinect drivers: Microsoft's **Kinect for Windows SDK 1.8**, downloaded from Microsoft at first run (not bundled). Kinect and Xbox are trademarks of Microsoft; VRChat and SteamVR belong to their owners. This project isn't affiliated with any of them.

## License

**[CC BY-NC 4.0](LICENSE)**: you're free to use, change, fork and share this project for anything **non-commercial**, as long as you **credit it** with "Kinect OLED by visiuun" and a link to this repository, and say what you changed. Commercial use of any kind (selling it, paywalls, ads) is not allowed.

© 2026 visiuun
