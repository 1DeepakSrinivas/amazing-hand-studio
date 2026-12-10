//! Recorded sessions, as `collector.py` writes them.
//!
//! A session is a folder with `wrist.csv`, `index.csv`, `thumb.csv` and
//! `session.json`. Each CSV has one row per wrist packet:
//!
//! ```text
//! t_ms,ax,ay,az,gx,gy,gz,qw,qx,qy,qz,<angles>,motion,tremor,live,fresh,age_ms,host_rx_ms
//! ```
//!
//! `t_ms` is wrist time since the first row. A `fresh=0` row repeats the last
//! fresh sample and a `live=0` row is empty, so only fresh rows become
//! samples here, each stamped at `t_ms - age_ms` (when the ring took it).
//! Older sessions have no `live`/`fresh` columns and only write fresh rows.
//! Columns are found by name, so added columns do not break reading.
//!
//! `session.json` carries the flat-hand calibration the collector used
//! (`calibration.wrist`, `.ring0`, `.ring1`).

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

use super::mapping::Calibration;
use super::quat::Quat;
use super::wire::Packet;
use super::Node;
use crate::{Error, Result};

/// One orientation sample of one node.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// When the node took the sample, seconds on the recording's clock.
    pub t: f64,
    /// Orientation, node frame to the node's world frame.
    pub q: Quat,
}

/// Angles the collector computed and stored with a fresh ring row
/// (`flex_deg`, `abd_deg`, `twist_deg`), kept to cross-check the mapping.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RecordedAngles {
    /// Row time, seconds.
    pub t: f64,
    /// Flexion, abduction, twist in degrees.
    pub deg: [f32; 3],
}

/// A recording: one sample list per node, in time order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Recording {
    /// Samples of the wrist, index ring and thumb ring.
    pub nodes: [Vec<Sample>; 3],
    /// Recording length: time of the last wrist row, seconds.
    pub duration: f64,
    /// Calibration stored with the session, if any.
    pub calibration: Option<Calibration>,
    /// Angles the collector stored for the index and thumb rings.
    pub recorded: [Vec<RecordedAngles>; 2],
    /// Wire version and rate from `session.json`, plus anything else worth
    /// showing (activity, subject).
    pub info: BTreeMap<String, String>,
}

impl Recording {
    /// Samples of one node.
    pub fn samples(&self, n: Node) -> &[Sample] {
        &self.nodes[n.idx()]
    }

    /// Load a session folder written by `collector.py`.
    pub fn load_session(dir: &Path) -> Result<Self> {
        let mut rec = Recording::default();
        for n in Node::ALL {
            let path = dir.join(format!("{}.csv", n.as_str()));
            let text = fs::read_to_string(&path)
                .map_err(|e| Error::Invalid(format!("cannot read {}: {e}", path.display())))?;
            let (samples, recorded, last_t) = parse_csv(n, &text)
                .map_err(|e| Error::Invalid(format!("{}: {e}", path.display())))?;
            if n == Node::Wrist {
                rec.duration = last_t;
            } else {
                rec.recorded[n.idx() - 1] = recorded;
            }
            rec.nodes[n.idx()] = samples;
        }
        if rec.nodes[0].is_empty() {
            return Err(Error::Invalid(format!(
                "{}: wrist.csv has no samples",
                dir.display()
            )));
        }
        if let Ok(text) = fs::read_to_string(dir.join("session.json")) {
            rec.read_meta(&text);
        }
        Ok(rec)
    }

    fn read_meta(&mut self, text: &str) {
        let Ok(v) = serde_json::from_str::<serde_json::Value>(text) else {
            return;
        };
        for key in [
            "activity",
            "subject",
            "session_name",
            "packet_version",
            "rate_hz",
            "status",
        ] {
            match v.get(key) {
                Some(serde_json::Value::String(s)) => {
                    self.info.insert(key.into(), s.clone());
                }
                Some(serde_json::Value::Number(x)) => {
                    self.info.insert(key.into(), x.to_string());
                }
                _ => {}
            }
        }
        if let Some(c) = v.get("calibration") {
            if let Ok(c) = Calibration::from_json_value(c) {
                self.calibration = Some(c);
            }
        }
    }

    /// Build a recording from decoded wire packets (a raw dump or a live
    /// stream). Time is the wrist's uptime stamp, from the first packet.
    pub fn from_packets(packets: &[Packet]) -> Self {
        let mut rec = Recording::default();
        let Some(first) = packets.first() else {
            return rec;
        };
        let t0 = first.wrist_ms as f64;
        let mut last = t0;
        // Added to every stamp after a wrist reboot, so time keeps going forward.
        let mut offset = 0.0;
        // Gap between the last two packets, used to place the first one after a reboot.
        let mut step = 10.0;
        for p in packets {
            let mut ms = p.wrist_ms as f64 + offset;
            if ms < last {
                // A wrist reboot sends the stamp backwards: continue one step on.
                offset += last + step - ms;
                ms = last + step;
            } else if ms > last {
                step = ms - last;
            }
            last = ms;
            let t = (ms - t0) / 1000.0;
            rec.duration = t;
            for n in Node::ALL {
                if !p.fresh(n) {
                    continue;
                }
                if let Some(q) = Quat::from_wxyz(p.node(n).quat) {
                    let ts = t - p.age_ms(n) as f64 / 1000.0;
                    push_sample(&mut rec.nodes[n.idx()], Sample { t: ts, q });
                }
            }
        }
        rec
    }

    /// Write the session folder layout (`wrist.csv`, `index.csv`,
    /// `thumb.csv`, `session.json`), one row per wrist sample as the
    /// collector does. Acceleration, gyro and angle columns are left empty.
    pub fn save_session(&self, dir: &Path) -> Result<()> {
        fs::create_dir_all(dir)?;
        let wrist = self.samples(Node::Wrist);
        for n in Node::ALL {
            let ang = if n == Node::Wrist {
                "pitch_deg,roll_deg,yaw_deg"
            } else {
                "flex_deg,abd_deg,twist_deg"
            };
            let mut out = format!(
                "t_ms,ax,ay,az,gx,gy,gz,qw,qx,qy,qz,{ang},motion,tremor,live,fresh,age_ms,host_rx_ms\n"
            );
            let samples = self.samples(n);
            let ring_slot = match n {
                Node::Wrist => None,
                Node::Index => Some(0),
                Node::Thumb => Some(1),
            };
            let mut k = 0usize;
            let mut last_written: Option<usize> = None;
            for w in wrist {
                while k < samples.len() && samples[k].t <= w.t + 1e-9 {
                    k += 1;
                }
                let t_ms = (w.t * 1000.0).round() as i64;
                let current = k.checked_sub(1);
                match current {
                    None => out.push_str(&format!("{t_ms},,,,,,,,,,,,,,,,0,0,,\n")),
                    Some(i) => {
                        let s = samples[i];
                        let fresh = last_written != Some(i);
                        last_written = Some(i);
                        let age = ((w.t - s.t) * 1000.0).round().max(0.0) as i64;
                        let [qw, qx, qy, qz] = s.q.to_wxyz();
                        let angles = ring_slot
                            .and_then(|r| {
                                let rows = &self.recorded[r];
                                let j = rows.partition_point(|a| a.t < s.t - 1e-9);
                                rows.get(j).filter(|a| (a.t - s.t).abs() < 1e-9)
                            })
                            .map_or(",,".to_string(), |a| {
                                format!("{:.2},{:.2},{:.2}", a.deg[0], a.deg[1], a.deg[2])
                            });
                        out.push_str(&format!(
                            "{t_ms},,,,,,,{qw:.4},{qx:.4},{qy:.4},{qz:.4},{angles},STILL,0,1,{},{age},\n",
                            u8::from(fresh)
                        ));
                    }
                }
            }
            fs::write(dir.join(format!("{}.csv", n.as_str())), out)?;
        }
        let mut meta = serde_json::json!({ "schema": 2, "status": "complete" });
        if let Some(c) = &self.calibration {
            meta["calibration"] = c.to_json_value();
        }
        for (k, v) in &self.info {
            meta[k] = serde_json::Value::String(v.clone());
        }
        fs::write(
            dir.join("session.json"),
            serde_json::to_string_pretty(&meta).unwrap_or_default() + "\n",
        )?;
        Ok(())
    }
}

/// Append a sample, keeping times strictly increasing.
/// Append `s` if it is later than the last sample; returns whether it was kept.
fn push_sample(v: &mut Vec<Sample>, s: Sample) -> bool {
    let later = v.last().map_or(true, |l| s.t > l.t);
    if later {
        v.push(s);
    }
    later
}

type Parsed = (Vec<Sample>, Vec<RecordedAngles>, f64);

fn parse_csv(node: Node, text: &str) -> std::result::Result<Parsed, String> {
    let mut lines = text.lines();
    let header: Vec<&str> = lines
        .next()
        .ok_or("empty file")?
        .split(',')
        .map(str::trim)
        .collect();
    let col = |name: &str| header.iter().position(|h| *h == name);
    let t_col = col("t_ms").ok_or("no t_ms column")?;
    let q_cols = ["qw", "qx", "qy", "qz"].map(col);
    if q_cols.iter().any(Option::is_none) {
        return Err(
            "no quaternion columns (qw, qx, qy, qz); raw_*.csv files cannot be replayed".into(),
        );
    }
    let q_cols = q_cols.map(|c| c.expect("checked"));
    let live_col = col("live");
    let fresh_col = col("fresh");
    let age_col = col("age_ms");
    let ang_cols = ["flex_deg", "abd_deg", "twist_deg"].map(col);

    let mut samples = Vec::new();
    let mut recorded = Vec::new();
    let mut last_t = 0.0;
    for (i, line) in lines.enumerate() {
        if line.trim().is_empty() {
            continue;
        }
        let f: Vec<&str> = line.split(',').map(str::trim).collect();
        let get = |c: usize| f.get(c).copied().unwrap_or("");
        let num = |c: usize| get(c).parse::<f64>().ok();
        let t_ms = num(t_col).ok_or_else(|| format!("row {}: bad t_ms", i + 2))?;
        let t = t_ms / 1000.0;
        last_t = t;
        if live_col.is_some_and(|c| get(c) == "0") {
            continue;
        }
        if fresh_col.is_some_and(|c| get(c) == "0") {
            continue;
        }
        let q = q_cols.map(|c| num(c).unwrap_or(f64::NAN) as f32);
        let Some(q) = Quat::from_wxyz(q) else {
            continue;
        };
        let age = age_col.and_then(num).unwrap_or(0.0).max(0.0);
        let ts = if node == Node::Wrist {
            t
        } else {
            t - age / 1000.0
        };
        let kept = push_sample(&mut samples, Sample { t: ts, q });
        if kept && node != Node::Wrist {
            if let [Some(a), Some(b), Some(c)] = ang_cols.map(|c| c.and_then(num)) {
                recorded.push(RecordedAngles {
                    t: ts,
                    deg: [a as f32, b as f32, c as f32],
                });
            }
        }
    }
    Ok((samples, recorded, last_t))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::imu::wire::{NodeData, FLAG_RING0_NEW};

    const HEADER: &str = "t_ms,ax,ay,az,gx,gy,gz,qw,qx,qy,qz,flex_deg,abd_deg,twist_deg,motion,tremor,live,fresh,age_ms,host_rx_ms";

    #[test]
    fn keeps_fresh_rows_and_stamps_them_with_age() {
        let text = format!(
            "{HEADER}\n\
             0,,,,,,,1,0,0,0,1,2,3,STILL,0,1,1,5,0.0\n\
             10,,,,,,,1,0,0,0,1,2,3,STILL,0,1,0,15,9.6\n\
             19,,,,,,,,,,,,,,,,0,0,,19.2\n\
             29,,,,,,,0.7071,0.7071,0,0,40,2,3,SLOW,0,1,1,3,28.8\n"
        );
        let (s, rec, last) = parse_csv(Node::Index, &text).unwrap();
        assert_eq!(s.len(), 2);
        assert!((s[0].t + 0.005).abs() < 1e-9);
        assert!((s[1].t - 0.026).abs() < 1e-9);
        assert_eq!(rec.len(), 2);
        assert_eq!(rec[1].deg, [40.0, 2.0, 3.0]);
        assert!((last - 0.029).abs() < 1e-9);
    }

    #[test]
    fn old_sessions_without_sync_columns_read_every_row() {
        let text = "t_ms,qw,qx,qy,qz\n0,1,0,0,0\n38,1,0,0,0\n77,1,0,0,0\n";
        let (s, _, _) = parse_csv(Node::Thumb, text).unwrap();
        assert_eq!(s.len(), 3);
    }

    #[test]
    fn raw_files_are_refused() {
        let text = "t_ms,ax,ay,az,gx,gy,gz,flex_deg\n0,0,0,0,0,0,0,0\n";
        assert!(parse_csv(Node::Index, text).is_err());
    }

    #[test]
    fn session_round_trip() {
        let rec = crate::imu::synth::Motion::still(1.0).build();
        let dir = std::env::temp_dir().join(format!("ahand-imu-rt-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        rec.save_session(&dir).unwrap();
        let back = Recording::load_session(&dir).unwrap();
        fs::remove_dir_all(&dir).unwrap();
        for n in Node::ALL {
            assert_eq!(back.samples(n).len(), rec.samples(n).len(), "{n}");
        }
        assert!((back.duration - rec.duration).abs() < 1e-3);
        assert!(back.calibration.is_some());
    }

    #[test]
    fn from_packets_keeps_only_fresh_samples() {
        let node = NodeData {
            quat: [1.0, 0.0, 0.0, 0.0],
            ..NodeData::default()
        };
        let mk = |ms: u32, flags: u8| Packet {
            version: 5,
            flags,
            ring_seq: [0, 0],
            wrist_seq: ms,
            wrist_ms: 1000 + ms,
            nodes: [node; 3],
            ring_age_ms: [2, 2],
            link_mask: 0b11,
            counters: Some([0; 3]),
        };
        let rec =
            Recording::from_packets(&[mk(0, FLAG_RING0_NEW), mk(10, 0), mk(19, FLAG_RING0_NEW)]);
        assert_eq!(rec.samples(Node::Wrist).len(), 3);
        assert_eq!(rec.samples(Node::Index).len(), 2);
        assert_eq!(rec.samples(Node::Thumb).len(), 0);
        assert!((rec.duration - 0.019).abs() < 1e-9);
    }

    #[test]
    fn a_wrist_reboot_keeps_time_going() {
        let node = NodeData {
            quat: [1.0, 0.0, 0.0, 0.0],
            ..NodeData::default()
        };
        let mk = |ms: u32| Packet {
            version: 5,
            flags: 0,
            ring_seq: [0, 0],
            wrist_seq: ms,
            wrist_ms: ms,
            nodes: [node; 3],
            ring_age_ms: [0, 0],
            link_mask: 0b11,
            counters: Some([0; 3]),
        };
        // 5000 ms of uptime, then a reboot back to 0.
        let rec = Recording::from_packets(&[mk(4980), mk(4990), mk(5000), mk(0), mk(10), mk(20)]);
        let wrist = rec.samples(Node::Wrist);
        assert_eq!(wrist.len(), 6, "no sample may be dropped after the reboot");
        assert!((rec.duration - 0.050).abs() < 1e-9, "{}", rec.duration);
    }
}
