use std::env;
use std::fs;
use std::path::Path;

use openuav::sim::{run, SimConfig};
use openuav::world::World;

fn default_out() -> String {
    env::current_dir()
        .map(|p| p.join("sim/out").to_string_lossy().into_owned())
        .unwrap_or_else(|_| "sim/out".to_string())
}

fn print_help() {
    println!("OpenUav 0.1.0");
    println!();
    println!("USAGE:");
    println!("  openuav simulate [--seconds N] [--out DIR] [--no-preview]");
    println!();
    println!("Runs the autonomy stack in simulation and writes a self-contained");
    println!("flight trace to DIR/flight.html plus a telemetry CSV.");
}

fn main() {
    let args: Vec<String> = env::args().collect();
    if args.iter().any(|a| a == "--help" || a == "-h") {
        print_help();
        return;
    }

    let mut seconds = 150.0_f32;
    let mut out = default_out();
    let mut preview = true;
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--seconds" => {
                i += 1;
                if i < args.len() {
                    seconds = args[i].parse().unwrap_or(seconds);
                }
            }
            "--out" => {
                i += 1;
                if i < args.len() {
                    out = args[i].clone();
                }
            }
            "--no-preview" => preview = false,
            _ => {}
        }
        i += 1;
    }

    let cfg = SimConfig {
        duration_s: seconds,
        preview_hold_s: if preview { 1.8 } else { 0.0 },
        ..SimConfig::default()
    };

    let mut world = World::new();
    let result = run(&mut world, &cfg);

    fs::create_dir_all(&out).ok();
    let html_path = Path::new(&out).join("flight.html");
    let csv_path = Path::new(&out).join("flight.csv");

    match openuav::report::write_html(&result.frames, &html_path) {
        Ok(()) => println!("trace: {}", html_path.display()),
        Err(e) => println!("warning: could not write HTML: {e}"),
    }
    let _ = openuav::report::write_csv(&result.frames, &csv_path);

    println!("OpenUav simulation complete");
    println!("  frames: {}", result.frames.len());
    println!("  landed: {}", result.landed);
    println!("  land distance: {:.2} m", result.land_distance);
    println!(
        "  min phone distance: {:.2} m (limit 1.50)",
        result.min_phone_distance
    );
    println!("  min obstacle clearance: {:.2} m", result.min_clearance);
    println!("  keep-out violations: {}", result.violations);
    println!("  failed: {}", result.failed);
}
