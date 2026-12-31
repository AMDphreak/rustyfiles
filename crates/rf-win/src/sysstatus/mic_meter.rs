//! Live microphone & virtual audio cable SPL meter stream for the dock's control centre.
//!
//! Runs on a dedicated MTA background thread only while the control centre panel is open (stopped when dropped).
//! Supports two probe modes:
//! - Active shared-mode (`active_probe = true`, default): opens a lightweight shared-mode `IAudioClient` capture stream per
//!   active capture endpoint so idle virtual audio cables light up even when no other app has opened them (without locking out
//!   other apps).
//! - Passive (`active_probe = false`): reads `IAudioMeterInformation::GetPeakValue()` without opening capture streams.
//!
//! Updates are smoothed with separate exponential attack and decay time constants so voice-activity glow feels natural and
//! avoids jitter. Snapshots are published at ~30 Hz only when values change meaningfully.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use windows::Win32::Media::Audio::Endpoints::{IAudioEndpointVolume, IAudioMeterInformation};
use windows::Win32::Media::Audio::{
    AUDCLNT_BUFFERFLAGS_SILENT, AUDCLNT_SHAREMODE_SHARED, DEVICE_STATE_ACTIVE, IAudioCaptureClient, IAudioClient,
    IMMDevice, IMMDeviceEnumerator, MMDeviceEnumerator, WAVEFORMATEX, WAVEFORMATEXTENSIBLE, eCapture, eConsole,
};
use windows::Win32::System::Com::{CLSCTX_ALL, CoCreateInstance, CoTaskMemFree};
use windows::core::GUID;

use super::audio::{device_id, friendly_name};
use super::init_mta;

pub const FLOOR_DB: f32 = -60.0;
pub const DEFAULT_ATTACK_MS: f32 = 15.0;
pub const DEFAULT_DECAY_MS: f32 = 240.0;
pub const DEFAULT_VAD_THRESHOLD_DB: f32 = -45.0;

const WAVE_FORMAT_IEEE_FLOAT: u16 = 3;
const WAVE_FORMAT_EXTENSIBLE: u16 = 0xFFFE;
const KSDATAFORMAT_SUBTYPE_IEEE_FLOAT: GUID = GUID::from_u128(0x00000003_0000_0010_8000_00aa00389b71);

const CADENCE: Duration = Duration::from_millis(33);
const REFRESH_EVERY: u32 = 90; // ~3 s hot-plug scan
const EPSILON: f32 = 0.004;

/// Live smoothed reading for one capture endpoint (microphone or virtual audio cable).
#[derive(Clone, Debug, PartialEq)]
pub struct MicMeterDevice {
    pub id: String,
    pub name: String,
    pub channels: u16,
    pub sample_rate: u32,
    pub default: bool,
    pub muted: bool,
    pub virtual_cable: bool,
    pub db_fs: f32,
    /// Smoothed glow intensity in `0.0..=1.0`.
    pub intensity: f32,
    pub active: bool,
}

#[derive(Clone, Debug, PartialEq, Default)]
pub struct MicMeterSnapshot {
    pub devices: Vec<MicMeterDevice>,
    pub active_probe: bool,
}

/// Separate attack/decay exponential envelope smoother for voice-activity glow.
#[derive(Clone, Copy, Debug, Default)]
pub struct EnvelopeSmoother {
    pub level: f32,
    pub active: bool,
}

impl EnvelopeSmoother {
    pub fn step(&mut self, target: f32, dt_sec: f32, attack_ms: f32, decay_ms: f32) -> f32 {
        let target = if target.is_finite() { target.clamp(0.0, 1.0) } else { 0.0 };
        if !dt_sec.is_finite() || dt_sec <= 0.0 {
            return self.level;
        }
        let tau_ms = if target > self.level { attack_ms.max(1.0) } else { decay_ms.max(1.0) };
        let alpha = 1.0 - (-(dt_sec * 1000.0) / tau_ms).exp();
        self.level = (self.level + (target - self.level) * alpha).clamp(0.0, 1.0);
        if self.level < 0.001 && target == 0.0 {
            self.level = 0.0;
        }
        self.level
    }

    pub fn update_vad(&mut self, db_fs: f32, threshold_db: f32, muted: bool) -> bool {
        if muted || !db_fs.is_finite() {
            self.active = false;
            return false;
        }
        let th = threshold_db.clamp(FLOOR_DB, -6.0);
        self.active = if self.active { db_fs >= th - 2.5 } else { db_fs >= th };
        self.active
    }
}

pub fn linear_to_db_fs(linear: f32) -> f32 {
    if !linear.is_finite() || linear <= 0.00001 {
        return FLOOR_DB;
    }
    let db = 20.0 * linear.log10();
    if !db.is_finite() { FLOOR_DB } else { db.clamp(FLOOR_DB, 0.0) }
}

pub fn db_to_intensity(db_fs: f32) -> f32 {
    if !db_fs.is_finite() {
        return 0.0;
    }
    ((db_fs - FLOOR_DB) / -FLOOR_DB).clamp(0.0, 1.0)
}

pub fn looks_virtual_device(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    ["vb-audio", "cable", "voicemeeter", "virtual", "duplicator", "line ", "loopback", "vac"]
        .iter()
        .any(|m| lower.contains(m))
}

/// Compact channel subtitle: e.g. `"1 ch · 48 kHz"`, `"2 ch · 48 kHz"`.
pub fn channel_count_label(channels: u16, sample_rate: u32, ch_word: &str) -> String {
    let ch = if channels == 0 {
        format!("? {ch_word}")
    } else {
        format!("{channels} {ch_word}")
    };
    if sample_rate == 0 {
        ch
    } else if sample_rate % 1000 == 0 {
        format!("{ch} · {} kHz", sample_rate / 1000)
    } else {
        format!("{ch} · {:.1} kHz", sample_rate as f32 / 1000.0)
    }
}

fn snapshots_differ(a: &MicMeterSnapshot, b: &MicMeterSnapshot) -> bool {
    if a.active_probe != b.active_probe || a.devices.len() != b.devices.len() {
        return true;
    }
    a.devices.iter().zip(&b.devices).any(|(x, y)| {
        x.id != y.id
            || x.default != y.default
            || x.muted != y.muted
            || x.active != y.active
            || (x.intensity - y.intensity).abs() > EPSILON
    })
}

/// Active live microphone monitor. Dropping it stops the worker thread and closes any open shared-mode streams.
pub struct MicMeterStream {
    stop: Arc<AtomicBool>,
    active_probe: Arc<AtomicBool>,
    join: Option<JoinHandle<()>>,
}

impl MicMeterStream {
    pub fn start(active_probe: bool, on_update: impl Fn(&MicMeterSnapshot) + Send + Sync + 'static) -> MicMeterStream {
        let stop = Arc::new(AtomicBool::new(false));
        let probe = Arc::new(AtomicBool::new(active_probe));
        let (s, p) = (stop.clone(), probe.clone());
        let join = thread::Builder::new()
            .name("rf-mic-meter".into())
            .spawn(move || run_loop(s, p, on_update))
            .ok();
        MicMeterStream { stop, active_probe: probe, join }
    }

    pub fn set_active_probe(&self, active: bool) {
        self.active_probe.store(active, Ordering::Release);
    }
}

impl Drop for MicMeterStream {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

struct OpenEndpoint {
    id: String,
    name: String,
    channels: u16,
    sample_rate: u32,
    default: bool,
    virtual_cable: bool,
    ep_vol: Option<IAudioEndpointVolume>,
    meter: Option<IAudioMeterInformation>,
    capture: Option<(IAudioClient, IAudioCaptureClient, bool, u16, u16, u16)>,
    smoother: EnvelopeSmoother,
}

impl Drop for OpenEndpoint {
    fn drop(&mut self) {
        if let Some((client, ..)) = self.capture.take() {
            unsafe {
                let _ = client.Stop();
            }
        }
    }
}

fn is_float_format(pwfx: *const WAVEFORMATEX) -> bool {
    if pwfx.is_null() {
        return false;
    }
    unsafe {
        let w = &*pwfx;
        if w.wFormatTag == WAVE_FORMAT_IEEE_FLOAT {
            return true;
        }
        if w.wFormatTag == WAVE_FORMAT_EXTENSIBLE && w.cbSize >= 22 {
            let ext = pwfx as *const WAVEFORMATEXTENSIBLE;
            let sub = std::ptr::addr_of!((*ext).SubFormat).read_unaligned();
            return sub == KSDATAFORMAT_SUBTYPE_IEEE_FLOAT;
        }
        false
    }
}

fn open_capture_stream(dev: &IMMDevice) -> Option<(IAudioClient, IAudioCaptureClient, bool, u16, u16, u16)> {
    unsafe {
        let client: IAudioClient = dev.Activate(CLSCTX_ALL, None).ok()?;
        let pwfx = client.GetMixFormat().ok()?;
        if pwfx.is_null() {
            return None;
        }
        let is_float = is_float_format(pwfx);
        let channels = (*pwfx).nChannels.max(1);
        let bits = (*pwfx).wBitsPerSample;
        let block_align = (*pwfx).nBlockAlign;
        let init_ok = client.Initialize(AUDCLNT_SHAREMODE_SHARED, 0, 200_000, 0, pwfx, None).is_ok();
        CoTaskMemFree(Some(pwfx as *const _));
        if !init_ok {
            return None;
        }
        let capture: IAudioCaptureClient = client.GetService().ok()?;
        client.Start().ok()?;
        Some((client, capture, is_float, channels, bits, block_align))
    }
}

fn open_endpoints(en: &IMMDeviceEnumerator, active_probe: bool) -> Vec<OpenEndpoint> {
    let mut out = Vec::new();
    let default_id = unsafe {
        en.GetDefaultAudioEndpoint(eCapture, eConsole)
            .ok()
            .and_then(|d| device_id(&d))
            .unwrap_or_default()
    };
    let Ok(coll) = (unsafe { en.EnumAudioEndpoints(eCapture, DEVICE_STATE_ACTIVE) }) else {
        return out;
    };
    let count = unsafe { coll.GetCount().unwrap_or(0) };
    for i in 0..count {
        let Ok(dev) = (unsafe { coll.Item(i) }) else { continue };
        let id = unsafe { device_id(&dev) }.unwrap_or_default();
        let name = unsafe { friendly_name(&dev) }.unwrap_or_else(|| id.clone());
        let default = !default_id.is_empty() && id == default_id;
        let virtual_cable = looks_virtual_device(&name);

        let (mut channels, mut sample_rate) = (1u16, 0u32);
        if let Ok(client) = unsafe { dev.Activate::<IAudioClient>(CLSCTX_ALL, None) }
            && let Ok(pwfx) = unsafe { client.GetMixFormat() }
            && !pwfx.is_null()
        {
            unsafe {
                channels = (*pwfx).nChannels.max(1);
                sample_rate = (*pwfx).nSamplesPerSec;
                CoTaskMemFree(Some(pwfx as *const _));
            }
        }
        let ep_vol = unsafe { dev.Activate::<IAudioEndpointVolume>(CLSCTX_ALL, None).ok() };
        let meter = unsafe { dev.Activate::<IAudioMeterInformation>(CLSCTX_ALL, None).ok() };
        let capture = if active_probe { open_capture_stream(&dev) } else { None };
        out.push(OpenEndpoint {
            id,
            name,
            channels,
            sample_rate,
            default,
            virtual_cable,
            ep_vol,
            meter,
            capture,
            smoother: EnvelopeSmoother::default(),
        });
    }
    out.sort_by(|a, b| {
        b.default
            .cmp(&a.default)
            .then_with(|| b.virtual_cable.cmp(&a.virtual_cable))
            .then_with(|| a.name.cmp(&b.name))
    });
    out
}

fn read_capture_level(cap: &IAudioCaptureClient, is_float: bool, channels: u16, bits: u16, block_align: u16) -> f32 {
    let mut peak = 0.0f32;
    let mut sum_sq = 0.0f64;
    let mut count = 0u64;
    let ch = channels.max(1) as usize;
    let stride = block_align as usize;
    unsafe {
        while let Ok(frames_next) = cap.GetNextPacketSize() {
            if frames_next == 0 {
                break;
            }
            let (mut data, mut frames, mut flags) = (std::ptr::null_mut::<u8>(), 0u32, 0u32);
            if cap.GetBuffer(&mut data, &mut frames, &mut flags, None, None).is_err() {
                break;
            }
            if (flags & (AUDCLNT_BUFFERFLAGS_SILENT.0 as u32)) == 0 && !data.is_null() && frames > 0 && stride > 0 {
                let bytes = frames as usize * stride;
                let slice = std::slice::from_raw_parts(data, bytes);
                for frame in slice.chunks_exact(stride) {
                    for c in 0..ch {
                        let s = if is_float && bits == 32 && (c + 1) * 4 <= frame.len() {
                            f32::from_ne_bytes([frame[c * 4], frame[c * 4 + 1], frame[c * 4 + 2], frame[c * 4 + 3]])
                        } else if !is_float && bits == 16 && (c + 1) * 2 <= frame.len() {
                            i16::from_ne_bytes([frame[c * 2], frame[c * 2 + 1]]) as f32 / 32768.0
                        } else {
                            0.0
                        };
                        let s = if s.is_finite() { s } else { 0.0 };
                        let a = s.abs();
                        if a > peak {
                            peak = a;
                        }
                        sum_sq += (s as f64) * (s as f64);
                        count += 1;
                    }
                }
            }
            let _ = cap.ReleaseBuffer(frames);
        }
    }
    let rms = if count > 0 { (sum_sq / count as f64).sqrt() as f32 } else { 0.0 };
    rms.max(peak * 0.75).clamp(0.0, 1.0)
}

fn run_loop(stop: Arc<AtomicBool>, active_probe: Arc<AtomicBool>, on_update: impl Fn(&MicMeterSnapshot) + Send + Sync + 'static) {
    init_mta();
    let Ok(en) = (unsafe { CoCreateInstance::<_, IMMDeviceEnumerator>(&MMDeviceEnumerator, None, CLSCTX_ALL) }) else {
        on_update(&MicMeterSnapshot::default());
        return;
    };
    let mut last_probe = active_probe.load(Ordering::Acquire);
    let mut endpoints = open_endpoints(&en, last_probe);
    let mut last_snap = MicMeterSnapshot { active_probe: last_probe, devices: Vec::new() };
    let mut last_tick = Instant::now();
    let mut ticks: u32 = 0;

    while !stop.load(Ordering::Acquire) {
        let want_probe = active_probe.load(Ordering::Acquire);
        if want_probe != last_probe || ticks >= REFRESH_EVERY {
            last_probe = want_probe;
            ticks = 0;
            endpoints = open_endpoints(&en, last_probe);
        }
        ticks = ticks.wrapping_add(1);

        let now = Instant::now();
        let dt = now.duration_since(last_tick).as_secs_f32().clamp(0.001, 0.1);
        last_tick = now;

        let mut devices = Vec::with_capacity(endpoints.len());
        for ep in &mut endpoints {
            let muted = ep
                .ep_vol
                .as_ref()
                .and_then(|v| unsafe { v.GetMute().ok().map(|b| b.as_bool()) })
                .unwrap_or(false);
            let linear = if muted {
                0.0
            } else if let Some((_, ref cap, is_float, ch, bits, ba)) = ep.capture {
                read_capture_level(cap, is_float, ch, bits, ba)
            } else if let Some(ref meter) = ep.meter {
                unsafe { meter.GetPeakValue().unwrap_or(0.0) }
            } else {
                0.0
            };
            let db_fs = if muted { FLOOR_DB } else { linear_to_db_fs(linear) };
            let target = if muted { 0.0 } else { db_to_intensity(db_fs) };
            let intensity = ep.smoother.step(target, dt, DEFAULT_ATTACK_MS, DEFAULT_DECAY_MS);
            let active = ep.smoother.update_vad(db_fs, DEFAULT_VAD_THRESHOLD_DB, muted);
            devices.push(MicMeterDevice {
                id: ep.id.clone(),
                name: ep.name.clone(),
                channels: ep.channels,
                sample_rate: ep.sample_rate,
                default: ep.default,
                muted,
                virtual_cable: ep.virtual_cable,
                db_fs,
                intensity,
                active,
            });
        }

        let snap = MicMeterSnapshot { devices, active_probe: last_probe };
        if ticks == 1 || snapshots_differ(&last_snap, &snap) {
            last_snap = snap.clone();
            on_update(&snap);
        }
        thread::sleep(CADENCE);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn attack_rises_faster_than_decay_falls_and_settles_to_zero() {
        let mut s = EnvelopeSmoother::default();
        let up = s.step(1.0, 0.016, DEFAULT_ATTACK_MS, DEFAULT_DECAY_MS);
        assert!(up > 0.6);
        let after = s.step(0.0, 0.016, DEFAULT_ATTACK_MS, DEFAULT_DECAY_MS);
        let fall = up - after;
        assert!(after < up && after > 0.0);
        assert!(up > fall * 5.0);
        for _ in 0..240 {
            s.step(0.0, 0.016, DEFAULT_ATTACK_MS, DEFAULT_DECAY_MS);
        }
        assert_eq!(s.level, 0.0);
    }

    #[test]
    fn db_conversion_and_vad_hysteresis_stay_bounded() {
        assert_eq!(linear_to_db_fs(0.0), FLOOR_DB);
        assert_eq!(linear_to_db_fs(f32::NAN), FLOOR_DB);
        assert!((linear_to_db_fs(1.0) - 0.0).abs() < 0.01);
        assert_eq!(db_to_intensity(FLOOR_DB), 0.0);
        assert_eq!(db_to_intensity(0.0), 1.0);
        assert_eq!(db_to_intensity(-30.0), 0.5);

        let mut s = EnvelopeSmoother::default();
        assert!(!s.update_vad(-50.0, -45.0, false));
        assert!(s.update_vad(-40.0, -45.0, false));
        assert!(s.update_vad(-46.0, -45.0, false));
        assert!(!s.update_vad(-49.0, -45.0, false));
        assert!(!s.update_vad(-10.0, -45.0, true));
    }

    #[test]
    fn channel_label_and_virtual_detection() {
        assert_eq!(channel_count_label(2, 48_000, "ch"), "2 ch · 48 kHz");
        assert_eq!(channel_count_label(1, 44_100, "ch"), "1 ch · 44.1 kHz");
        assert!(looks_virtual_device("CABLE Output (VB-Audio Virtual Cable)"));
        assert!(!looks_virtual_device("USB Studio Microphone"));
    }
}
