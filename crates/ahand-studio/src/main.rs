//! Amazing Hand Studio: a desktop app to set up, calibrate and play with the
//! Amazing Hand, with a live 3D view driven by the servo readings.

#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod app;
mod hand_view;
mod pages;
mod tour;
mod widgets;
mod worker;

use std::path::PathBuf;

use eframe::egui;

const USAGE: &str = "Amazing Hand Studio

Usage: ahand-studio [--sim] [--config PATH] [--tour DIR]

  --sim          start in the simulator, no hardware needed
  --config PATH  open this hand config (default: last used, or ./hand.toml)
  --tour DIR     visit every page in the simulator, save screenshots, quit
";

fn parse_args() -> Result<app::Options, String> {
    let mut opts = app::Options::default();
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--sim" => opts.sim = true,
            "--config" => {
                opts.config = Some(PathBuf::from(args.next().ok_or("--config needs a path")?))
            }
            "--tour" => {
                opts.tour = Some(PathBuf::from(args.next().ok_or("--tour needs a folder")?))
            }
            "-h" | "--help" => {
                print!("{USAGE}");
                std::process::exit(0);
            }
            other => return Err(format!("unknown option {other}\n\n{USAGE}")),
        }
    }
    Ok(opts)
}

fn main() -> eframe::Result {
    let opts = match parse_args() {
        Ok(o) => o,
        Err(e) => {
            eprintln!("{e}");
            std::process::exit(2);
        }
    };
    let tour = opts.tour.is_some();
    let mut viewport = egui::ViewportBuilder::default()
        .with_title("Amazing Hand Studio")
        .with_inner_size([1320.0, 820.0])
        .with_min_inner_size([960.0, 600.0]);
    if tour {
        viewport = viewport.with_resizable(false);
    }
    let native = eframe::NativeOptions {
        viewport,
        renderer: eframe::Renderer::Glow,
        persist_window: !tour,
        ..Default::default()
    };
    eframe::run_native(
        "Amazing Hand Studio",
        native,
        Box::new(move |cc| Ok(Box::new(app::App::new(cc, opts)))),
    )
}
