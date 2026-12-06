//! `ahand`: drive and set up an Amazing Hand from Windows, Linux or macOS.
//!
//! It covers what Pollen's scripts and Rust tools do (demo, finger test,
//! middle position, change_id, goto, get_zeros, set_zeros) and the servo setup
//! that otherwise needs Feetech's Windows-only FD debug tool (scan, ID and
//! baud changes, EEPROM lock).

use std::io::{BufRead, Write};
use std::path::{Path, PathBuf};
use std::time::Duration;

use amazing_hand::bus::{self, Bus, Outcome, Probe};
use amazing_hand::config::{Config, FingerName, Side};
use amazing_hand::gesture::Library;
use amazing_hand::hand::Hands;
use amazing_hand::sim::SimBus;
use amazing_hand::transport::{self, NrfTransport, SerialTransport, Transport};
use amazing_hand::{Error, Model};
use anyhow::{bail, Context, Result};
use clap::{Parser, Subcommand, ValueEnum};

#[derive(Parser)]
#[command(
    name = "ahand",
    version,
    about = "Control and set up an Amazing Hand (Pollen Robotics / Seeed Studio)"
)]
struct Cli {
    /// Serial port: COM5 on Windows, /dev/ttyUSB0 or /dev/ttyACM0 on Linux,
    /// /dev/cu.usbserial-XXXX or /dev/cu.usbmodemXXXX on macOS.
    #[arg(short, long, env = "AHAND_PORT", global = true)]
    port: Option<String>,

    /// Servo bus baud rate (default: config file, else 1000000).
    #[arg(short, long, global = true)]
    baud: Option<u32>,

    /// Hand config file (default: ./hand.toml if present, else one right hand on IDs 1-8).
    #[arg(short, long, env = "AHAND_CONFIG", global = true)]
    config: Option<PathBuf>,

    /// How the PC reaches the servos.
    #[arg(long, value_enum, default_value_t = Via::Direct, global = true)]
    via: Via,

    /// Use simulated servos instead of hardware (no port needed).
    #[arg(long, global = true)]
    sim: bool,

    /// Only drive this hand when the config has two.
    #[arg(long, global = true)]
    side: Option<Side>,

    /// Override the servo model (SCS0009 or STS3215).
    #[arg(long, global = true)]
    model: Option<Model>,

    /// Reply timeout in milliseconds (also the listening window of `scan`,
    /// `ping` and `sniff`; through the nRF bridge it sets `ah timeout`).
    #[arg(long, default_value_t = 50, global = true)]
    timeout_ms: u64,

    /// The adapter echoes sent bytes (single-wire link without a direction buffer).
    #[arg(long, global = true)]
    echo: bool,

    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Clone, Copy, ValueEnum, PartialEq, Eq)]
enum Via {
    /// USB bus-servo adapter wired to the servos (Seeed Bus Servo Driver Board in USB mode, Waveshare, TTLinker).
    Direct,
    /// XIAO nRF54L15 Sense running this repo's firmware.
    Nrf,
}

#[derive(Subcommand)]
enum Cmd {
    /// List serial ports.
    Ports,
    /// Find servos on the bus.
    Scan {
        /// First ID to try.
        #[arg(long, default_value_t = 0)]
        from: u8,
        /// Last ID to try.
        #[arg(long, default_value_t = 20)]
        to: u8,
        /// Try every Feetech baud rate, then go back to the starting one.
        /// Through the nRF bridge, rates its UART cannot make are skipped.
        #[arg(long)]
        all_bauds: bool,
        /// Print the raw bytes received for every ID that got any.
        #[arg(long)]
        raw: bool,
    },
    /// PING one servo and show the raw bytes sent and received.
    Ping { id: u8 },
    /// Send one frame and dump every byte that comes back, undecoded.
    ///
    /// For a bus where nothing answers: shows whether the adapter echoes,
    /// whether bytes arrive at all, and what they look like. Default frame is
    /// a PING to --id.
    Sniff {
        /// Servo ID to PING.
        #[arg(long, default_value_t = 1)]
        id: u8,
        /// Send this frame instead (hex, e.g. "ff ff 01 02 01 fb").
        #[arg(long)]
        hex: Option<String>,
        /// How long to listen, in milliseconds (default: --timeout-ms, at least 200).
        #[arg(long)]
        window_ms: Option<u64>,
        /// Send nothing and only listen (direct links only).
        #[arg(long)]
        listen: bool,
        /// Repeat this many times.
        #[arg(long, default_value_t = 1)]
        count: u32,
    },
    /// Show model, firmware and live readings of servos.
    Info {
        /// Servo IDs (default: all in the config).
        ids: Vec<u8>,
    },
    /// Change a servo's ID (replaces Feetech FD's ID page). Connect one servo at a time.
    SetId { old: u8, new: u8 },
    /// Change a servo's baud rate (stored in EEPROM).
    SetBaud { id: u8, baud: u32 },
    /// Make a servo's present position its middle, stored in the servo (STS3215 only).
    ///
    /// Same as the middle-position calibration in Feetech's FD tool. Turn torque
    /// off, put the finger straight, then run this. SCS0009 servos cannot store
    /// an offset; use `ahand calibrate` to record middles in the config instead.
    SetMiddle { id: u8 },
    /// Lock a servo's EEPROM.
    Lock { id: u8 },
    /// Unlock a servo's EEPROM.
    Unlock { id: u8 },
    /// Turn torque on or off.
    Torque {
        #[arg(value_enum)]
        state: OnOff,
        /// Servo IDs (default: all in the config).
        ids: Vec<u8>,
    },
    /// Move one servo (degrees from its mechanical middle).
    Goto {
        id: u8,
        #[arg(allow_negative_numbers = true)]
        deg: f32,
        /// Speed in rad/s.
        #[arg(long, default_value_t = 3.0)]
        speed: f32,
    },
    /// Print present positions.
    Read {
        /// Servo IDs (default: all in the config).
        ids: Vec<u8>,
    },
    /// Move one finger (degrees from its calibrated middle, as in Pollen's Move_Index).
    Move {
        finger: FingerName,
        #[arg(allow_negative_numbers = true)]
        a1: f32,
        #[arg(allow_negative_numbers = true)]
        a2: f32,
        /// Speed in rad/s (Pollen MaxSpeed = 7).
        #[arg(long, default_value_t = 7.0)]
        speed: f32,
    },
    /// Play a gesture (see `ahand gestures`).
    Pose {
        name: String,
        /// Gesture file to use instead of the built-in one.
        #[arg(long)]
        gestures: Option<PathBuf>,
    },
    /// List gestures.
    Gestures,
    /// Play Pollen's demo loop.
    Demo {
        /// Number of loops (0 = until Ctrl-C).
        #[arg(long, default_value_t = 1)]
        loops: u32,
    },
    /// Close and open one finger repeatedly (Pollen AmazingHand_FingerTest.py).
    FingerTest {
        finger: FingerName,
        /// Number of cycles (0 = until Ctrl-C).
        #[arg(long, default_value_t = 3)]
        cycles: u32,
    },
    /// Put every finger at its calibrated middle (AmazingHand_Hand_FingerMiddlePos.py / set_zeros).
    Middle,
    /// Record middle positions: torque off, place fingers, press Enter (Pollen get_zeros).
    Calibrate {
        /// Write the updated config here (default: the --config file, else hand.toml).
        #[arg(short, long)]
        output: Option<PathBuf>,
        /// Do not wait for Enter (for scripts).
        #[arg(long)]
        no_wait: bool,
    },
    /// Create or convert config files.
    #[command(subcommand)]
    Config(ConfigCmd),
    /// Run a command on the nRF54L15 firmware shell (with --via nrf), e.g. `ahand --via nrf fw ah demo 1`.
    Fw {
        #[arg(trailing_var_arg = true, required = true)]
        args: Vec<String>,
    },
}

#[derive(Clone, Copy, ValueEnum)]
enum OnOff {
    On,
    Off,
}

#[derive(Subcommand)]
enum ConfigCmd {
    /// Print a starter config.
    Init {
        /// Which layout.
        #[arg(value_enum, default_value_t = Layout::Right)]
        layout: Layout,
        /// Servo model.
        #[arg(long, default_value = "SCS0009")]
        servo: Model,
        /// Write to a file instead of stdout.
        #[arg(short, long)]
        output: Option<PathBuf>,
    },
    /// Convert a Pollen AHControl config (r_hand.toml, 2hands.toml).
    ImportPollen {
        file: PathBuf,
        #[arg(short, long)]
        output: Option<PathBuf>,
    },
    /// Check a config file and print it back.
    Check { file: PathBuf },
}

#[derive(Clone, Copy, ValueEnum)]
enum Layout {
    /// One right hand, IDs 1-8.
    Right,
    /// One left hand, IDs 1-8.
    Left,
    /// Right hand on 1-8 and left hand on 11-18, one bus.
    Both,
}

fn main() {
    let cli = Cli::parse();
    if let Err(e) = run(cli) {
        eprintln!("error: {e:#}");
        std::process::exit(1);
    }
}

fn load_config(cli: &Cli) -> Result<Config> {
    let mut config = match &cli.config {
        Some(p) => Config::load(p)?,
        None if Path::new("hand.toml").exists() => Config::load(Path::new("hand.toml"))?,
        None => Config::default_right(),
    };
    if let Some(m) = cli.model {
        for h in &mut config.hands {
            h.model = m.name().to_string();
        }
    }
    Ok(config)
}

fn open_transport(cli: &Cli, config: &Config) -> Result<Box<dyn Transport>> {
    if cli.sim {
        let model = config.hands[0].model()?;
        let ids: Vec<u8> = config.hands.iter().flat_map(|h| h.fingers.ids()).collect();
        return Ok(Box::new(SimBus::new(model, ids)));
    }
    let port = cli.port.clone().or_else(|| config.port.clone()).context(
        "no serial port given: use --port (see `ahand ports`) or set `port` in the config",
    )?;
    Ok(match cli.via {
        Via::Direct => {
            let baud = cli.baud.unwrap_or(config.baudrate);
            Box::new(
                SerialTransport::open(&port, baud)
                    .with_context(|| format!("opening {port}"))?
                    .with_timeout(Duration::from_millis(cli.timeout_ms))
                    .with_echo(cli.echo),
            )
        }
        Via::Nrf => Box::new(NrfTransport::open(&port).with_context(|| format!("opening {port}"))?),
    })
}

fn open_hands(cli: &Cli) -> Result<Hands> {
    let config = load_config(cli)?;
    let transport = open_transport(cli, &config)?;
    let mut hands = Hands::new(Bus::new(transport), config);
    if let Some(side) = cli.side {
        hands.select_side(side)?;
    }
    Ok(hands)
}

fn ids_or_all(hands: &Hands, ids: &[u8]) -> Vec<u8> {
    if ids.is_empty() {
        hands.ids()
    } else {
        ids.to_vec()
    }
}

fn run(cli: Cli) -> Result<()> {
    match &cli.cmd {
        Cmd::Ports => {
            let ports = transport::list_ports()?;
            if ports.is_empty() {
                println!("no serial ports found");
            }
            for (name, info) in ports {
                println!("{name:<28} {info}");
            }
            return Ok(());
        }
        Cmd::Gestures => {
            for g in Library::builtin().gestures {
                println!("{:<18} {}", g.name, g.description);
            }
            return Ok(());
        }
        Cmd::Config(c) => return config_cmd(c),
        _ => {}
    }

    let mut hands = open_hands(&cli)?;
    println!("bus: {} ({})", hands.bus().describe(), hands.bus().model());
    match &cli.cmd {
        Cmd::Scan {
            from,
            to,
            all_bauds,
            raw,
        } => scan(&cli, &mut hands, *from, *to, *all_bauds, *raw)?,
        Cmd::Ping { id } => {
            let window = Duration::from_millis(cli.timeout_ms);
            match hands.bus().probe(*id, window) {
                Ok(p) => {
                    println!("sent:     {}", bus::hex(&p.tx));
                    println!("received: {}", show_rx(&p.rx));
                    println!("{}", describe_probe(&p));
                    if !p.answered() {
                        bail!("servo {id}: no answer");
                    }
                }
                // Transports that cannot sniff fall back to a plain PING.
                Err(Error::Invalid(_)) => {
                    if hands.bus().ping(*id)? {
                        println!("servo {id}: present");
                    } else {
                        bail!("servo {id}: no answer");
                    }
                }
                Err(e) => return Err(e.into()),
            }
        }
        Cmd::Sniff {
            id,
            hex,
            window_ms,
            listen,
            count,
        } => sniff(
            &cli,
            &mut hands,
            *id,
            hex.as_deref(),
            *window_ms,
            *listen,
            *count,
        )?,
        Cmd::Info { ids } => {
            for id in ids_or_all(&hands, ids) {
                let bus = hands.bus();
                match (bus.read_model_number(id), bus.read_firmware(id), bus.read_state(id)) {
                    (Ok(model), Ok((maj, min)), Ok(s)) => println!(
                        "servo {id:>3}: model {model:>5}  fw {maj}.{min}  pos {:>7.1} deg ({:>4})  {:>4.1} V  {:>3} C  load {:>+6.1} %  {}",
                        s.position_deg,
                        s.position_raw,
                        s.voltage,
                        s.temperature,
                        s.load as f32 / 10.0,
                        if s.moving { "moving" } else { "still" }
                    ),
                    (Err(e), _, _) | (_, Err(e), _) | (_, _, Err(e)) => println!("servo {id:>3}: {e}"),
                }
            }
        }
        Cmd::SetId { old, new } => {
            hands.bus().change_id(*old, *new)?;
            println!("servo {old} is now ID {new}");
        }
        Cmd::SetBaud { id, baud } => {
            hands.bus().change_baud(*id, *baud)?;
            println!("servo {id} now talks at {baud} baud. Reopen with --baud {baud}, then run `ahand lock {id}`.");
        }
        Cmd::SetMiddle { id } => {
            hands.bus().calibrate_middle(*id)?;
            // The servo writes its offset to EEPROM; give it time before reading.
            std::thread::sleep(Duration::from_millis(50));
            println!(
                "servo {id}: middle stored, now reads {:.1} deg",
                hands.bus().read_position_deg(*id)?
            );
        }
        Cmd::Lock { id } => {
            hands.bus().set_eeprom_lock(*id, true)?;
            println!("servo {id}: EEPROM locked");
        }
        Cmd::Unlock { id } => {
            hands.bus().set_eeprom_lock(*id, false)?;
            println!("servo {id}: EEPROM unlocked");
        }
        Cmd::Torque { state, ids } => {
            let ids = ids_or_all(&hands, ids);
            let on = matches!(state, OnOff::On);
            hands.bus().sync_torque(&ids, on)?;
            println!("torque {} on {:?}", if on { "on" } else { "off" }, ids);
        }
        Cmd::Goto { id, deg, speed } => {
            hands.bus().set_torque(*id, 1)?;
            hands.bus().goto(*id, *deg, *speed)?;
            std::thread::sleep(Duration::from_millis(300));
            println!(
                "servo {id}: now at {:.1} deg",
                hands.bus().read_position_deg(*id)?
            );
        }
        Cmd::Read { ids } => {
            let ids = ids_or_all(&hands, ids);
            // One SYNC_READ on STS3215; if any servo fails, read one by one to
            // show which.
            match hands.bus().read_positions_deg(&ids) {
                Ok(degs) => {
                    for (id, d) in ids.iter().zip(degs) {
                        println!("servo {id:>3}: {d:>7.1} deg");
                    }
                }
                Err(_) => {
                    for id in ids {
                        match hands.bus().read_position_deg(id) {
                            Ok(d) => println!("servo {id:>3}: {d:>7.1} deg"),
                            Err(e) => println!("servo {id:>3}: {e}"),
                        }
                    }
                }
            }
        }
        Cmd::Move {
            finger,
            a1,
            a2,
            speed,
        } => {
            hands.torque(true)?;
            hands.move_finger(*finger, *a1, *a2, *speed)?;
        }
        Cmd::Pose { name, gestures } => {
            if let Some(path) = gestures {
                let text = std::fs::read_to_string(path)
                    .with_context(|| format!("reading {}", path.display()))?;
                hands.set_library(Library::parse(&text)?);
            }
            hands.torque(true)?;
            hands.run_gesture(name)?;
        }
        Cmd::Demo { loops } => {
            hands.torque(true)?;
            hands.run_demo(*loops, |g| {
                println!("{g}");
                true
            })?;
        }
        Cmd::FingerTest { finger, cycles } => {
            hands.torque(true)?;
            let mut n = 0;
            while *cycles == 0 || n < *cycles {
                hands.move_finger(*finger, 90.0, -90.0, 6.0)?;
                std::thread::sleep(Duration::from_secs(3));
                hands.move_finger(*finger, -30.0, 30.0, 6.0)?;
                std::thread::sleep(Duration::from_secs(1));
                n += 1;
            }
        }
        Cmd::Middle => {
            hands.torque(true)?;
            hands.run_gesture("middle")?;
            println!("all fingers at their calibrated middle");
        }
        Cmd::Calibrate { output, no_wait } => {
            calibrate(&cli, &mut hands, output.clone(), *no_wait)?
        }
        Cmd::Fw { args } => {
            if cli.via != Via::Nrf {
                bail!("`fw` needs --via nrf");
            }
            let line = args.join(" ");
            let config = load_config(&cli)?;
            let port = cli.port.clone().or(config.port).context("no port")?;
            drop(hands); // release the port before reopening it
            let mut nrf = NrfTransport::open(&port)?;
            println!(
                "{}",
                nrf.command_with_timeout(&line, Duration::from_secs(120))?
            );
        }
        Cmd::Ports | Cmd::Gestures | Cmd::Config(_) => unreachable!(),
    }
    Ok(())
}

fn scan(cli: &Cli, hands: &mut Hands, from: u8, to: u8, all_bauds: bool, raw: bool) -> Result<()> {
    if from > to {
        bail!("--from must not be above --to");
    }
    let window = Duration::from_millis(cli.timeout_ms);
    if !all_bauds {
        let summary = scan_once(hands.bus(), from, to, window, raw, true)?;
        report_scan(&summary);
        hint(&summary, from, to);
        return Ok(());
    }
    if cli.sim {
        bail!("--all-bauds needs hardware");
    }
    let start = cli.baud.unwrap_or(hands.config().baudrate);
    println!("trying every Feetech baud rate, IDs {from} to {to}");
    let mut any = false;
    for (baud, _) in feetech::model::BAUD_TABLE {
        if let Err(e) = hands.bus().transport_mut().set_baud(baud) {
            println!("{baud:>8} baud: skipped ({e})");
            continue;
        }
        let summary = scan_once(hands.bus(), from, to, window, raw, false)?;
        print!("{baud:>8} baud: ");
        report_scan(&summary);
        any |= !summary.found.is_empty();
    }
    hands.bus().transport_mut().set_baud(start)?;
    println!("back at {start} baud");
    if !any {
        println!(
            "no servo answered at any rate. If no bytes arrived at all, the board's receive \
             path is the suspect, not the rate: see docs/BUS-DEBUG.md"
        );
    }
    Ok(())
}

#[derive(Default)]
struct ScanSummary {
    found: Vec<(u8, u8)>,
    garbled: Vec<u8>,
    echo_only: usize,
    silent: usize,
    sniffed: bool,
}

/// PING `from..=to` once, probing raw bytes when the transport can.
fn scan_once(
    bus: &mut Bus,
    from: u8,
    to: u8,
    window: Duration,
    raw: bool,
    verbose: bool,
) -> Result<ScanSummary> {
    let mut s = ScanSummary::default();
    for id in from..=to {
        let p = match bus.probe(id, window) {
            Ok(p) => p,
            Err(Error::Invalid(_)) => {
                // No raw capture on this transport: plain ping.
                if bus.ping(id).unwrap_or(false) {
                    s.found.push((id, 0));
                } else {
                    s.silent += 1;
                }
                continue;
            }
            Err(e) => return Err(e.into()),
        };
        s.sniffed = true;
        match &p.outcome {
            Outcome::Silent => s.silent += 1,
            Outcome::EchoOnly => s.echo_only += 1,
            Outcome::Answered { error, .. } => s.found.push((id, *error)),
            Outcome::Garbled => s.garbled.push(id),
        }
        let show = match p.outcome {
            Outcome::Silent | Outcome::EchoOnly => raw && !p.rx.is_empty(),
            _ => verbose || raw,
        };
        if show {
            println!("  {}", describe_probe(&p));
            if raw || p.outcome == Outcome::Garbled {
                println!("      received: {}", show_rx(&p.rx));
            }
        }
    }
    Ok(s)
}

fn report_scan(s: &ScanSummary) {
    if s.found.is_empty() {
        print!("no servos answered");
    } else {
        let ids: Vec<u8> = s.found.iter().map(|f| f.0).collect();
        print!("{} servo(s): {:?}", ids.len(), ids);
    }
    if s.sniffed {
        let mut notes = Vec::new();
        if !s.garbled.is_empty() {
            notes.push(format!("garbled at {:?}", s.garbled));
        }
        if s.echo_only > 0 {
            notes.push(format!("{} echo only", s.echo_only));
        }
        notes.push(format!("{} silent", s.silent));
        print!(" ({})", notes.join(", "));
    }
    println!();
}

/// One plain-language line on what a scan's pattern most likely means.
fn hint(s: &ScanSummary, from: u8, to: u8) {
    let tried = usize::from(to - from) + 1;
    if !s.sniffed {
        return;
    }
    if s.found.iter().any(|f| f.1 & 0x01 != 0) {
        println!("hint: bit 0 of the status byte is the input-voltage alarm; check the supply (SCS0009: 4.0 to 7.4 V).");
    }
    if s.garbled.len() == 1 && s.found.is_empty() {
        println!(
            "hint: only ID {} gave garbage. Several servos probably share that ID and answer at once. \
             Connect one servo, give it its own ID with `ahand set-id`, repeat.",
            s.garbled[0]
        );
    } else if s.garbled.len() > 1 {
        println!("hint: garbage at several IDs usually means the wrong baud rate or a noisy line. Try --all-bauds.");
    } else if s.echo_only == tried {
        println!("hint: the adapter echoes every request, so the line works, but no servo answered. Check servo power, the cable and the ID/baud the servo really has.");
    } else if s.found.is_empty() && s.silent == tried {
        println!("hint: not one byte came back, not even an echo. Check the board mode (jumper and back pads) and the RX wiring: see docs/BUS-DEBUG.md.");
    }
}

fn describe_probe(p: &Probe) -> String {
    let echo = if p.echo {
        ", after an echo of the request"
    } else {
        ""
    };
    match &p.outcome {
        Outcome::Silent => format!("id {:>3}: silent (no bytes)", p.id),
        Outcome::EchoOnly => format!("id {:>3}: echo only, no servo reply", p.id),
        Outcome::Answered { error, extra } => format!(
            "id {:>3}: answered{echo}, status 0x{error:02x}{}{}",
            p.id,
            status_flags(*error),
            if *extra {
                ", with extra bytes (collision or noise?)"
            } else {
                ""
            }
        ),
        Outcome::Garbled => {
            let others: Vec<u8> = p.frames.iter().map(|f| f.0).collect();
            if others.is_empty() {
                format!(
                    "id {:>3}: garbled, {} byte(s) that are not a valid reply{echo}",
                    p.id,
                    p.rx.len()
                )
            } else {
                format!(
                    "id {:>3}: reply frames from other IDs {others:?}{echo}",
                    p.id
                )
            }
        }
    }
}

/// Names of the set bits in a Feetech status byte.
fn status_flags(error: u8) -> String {
    const NAMES: [&str; 6] = [
        "voltage",
        "angle sensor",
        "overheat",
        "overcurrent",
        "bit 4",
        "overload",
    ];
    let set: Vec<&str> = (0..6)
        .filter(|b| error & (1 << b) != 0)
        .map(|b| NAMES[b as usize])
        .collect();
    if set.is_empty() {
        String::new()
    } else {
        format!(" ({})", set.join(", "))
    }
}

fn show_rx(rx: &[u8]) -> String {
    if rx.is_empty() {
        "(nothing)".into()
    } else {
        format!("{} ({} bytes)", bus::hex(rx), rx.len())
    }
}

#[allow(clippy::too_many_arguments)]
fn sniff(
    cli: &Cli,
    hands: &mut Hands,
    id: u8,
    hex: Option<&str>,
    window_ms: Option<u64>,
    listen: bool,
    count: u32,
) -> Result<()> {
    let window = Duration::from_millis(window_ms.unwrap_or(cli.timeout_ms.max(200)));
    let tx = match (listen, hex) {
        (true, _) => Vec::new(),
        (false, Some(h)) => transport::from_hex(h)?,
        (false, None) => {
            let mut f = [0u8; 8];
            let n = feetech::packet::encode(id, feetech::packet::Instruction::Ping, &[], &mut f)
                .map_err(|e| anyhow::anyhow!("{e}"))?;
            f[..n].to_vec()
        }
    };
    let target = tx.get(2).copied().unwrap_or(id);
    for i in 0..count.max(1) {
        let t0 = std::time::Instant::now();
        let rx = hands.bus().transport_mut().sniff(&tx, window)?;
        let ms = t0.elapsed().as_secs_f32() * 1000.0;
        if count > 1 {
            println!("#{}", i + 1);
        }
        if tx.is_empty() {
            println!("listened {ms:.0} ms");
        } else {
            println!("sent:     {}", bus::hex(&tx));
        }
        println!("received: {} in {ms:.0} ms", show_rx(&rx));
        if !tx.is_empty() {
            println!("{}", describe_probe(&Probe::classify(target, &tx, &rx)));
        }
    }
    Ok(())
}

fn calibrate(cli: &Cli, hands: &mut Hands, output: Option<PathBuf>, no_wait: bool) -> Result<()> {
    hands.torque(false)?;
    if !no_wait {
        println!(
            "Torque is off. Place every finger straight, in its middle position, then press Enter."
        );
        std::io::stdout().flush()?;
        let mut line = String::new();
        std::io::stdin().lock().read_line(&mut line)?;
    }
    hands.capture_middle()?;
    let path = output
        .or_else(|| cli.config.clone())
        .unwrap_or_else(|| PathBuf::from("hand.toml"));
    hands.config().save(&path)?;
    for h in &hands.config().hands {
        for f in FingerName::ALL {
            let fc = h.fingers.get(f);
            println!(
                "{} {f:<6} ids {:?} middle {:?}",
                h.side, fc.ids, fc.middle_deg
            );
        }
    }
    println!("saved {}", path.display());
    Ok(())
}

fn config_cmd(cmd: &ConfigCmd) -> Result<()> {
    let (config, output) = match cmd {
        ConfigCmd::Init {
            layout,
            servo,
            output,
        } => {
            let mut c = match layout {
                Layout::Right => Config::default_right(),
                Layout::Left => Config::default_left(),
                Layout::Both => Config::default_both(),
            };
            for h in &mut c.hands {
                h.model = servo.name().to_string();
                if *servo == Model::Sts3215 {
                    h.speed_scale = 10.0 / 7.0;
                }
            }
            (c, output.clone())
        }
        ConfigCmd::ImportPollen { file, output } => {
            let text = std::fs::read_to_string(file)
                .with_context(|| format!("reading {}", file.display()))?;
            (Config::from_pollen_toml(&text)?, output.clone())
        }
        ConfigCmd::Check { file } => (Config::load(file)?, None),
    };
    match output {
        Some(path) => {
            if path.exists() {
                return Err(
                    Error::Invalid(format!("{} exists; remove it first", path.display())).into(),
                );
            }
            config.save(&path)?;
            println!("wrote {}", path.display());
        }
        None => print!("{}", config.to_toml()?),
    }
    Ok(())
}
