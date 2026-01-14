//! Satellite tracking example
//!
//! This example demonstrates satellite tracking by fetching TLE data from
//! Celestrak using a NORAD catalog ID.
//!
//! By default, it tries to connect to a real mount via serial port.
//! If no mount is found, it falls back to a mock mount for demonstration.
//!
//! IMPORTANT: The keplemon library requires an SGP4 license file from Space-Track.org.
//! Download "SGP4_Open_License.txt" from https://www.space-track.org and place it
//! in the current working directory before running this example.
//!
//! Usage: cargo run --example satellite_tracking -- <NORAD_ID> [serial_port]
//!
//! Examples:
//!   cargo run --example satellite_tracking -- 25544              # ISS (auto-detect mount)
//!   cargo run --example satellite_tracking -- 25544 /dev/ttyUSB0 # ISS with specific port
//!   cargo run --example satellite_tracking -- 20580              # Hubble Space Telescope

use std::env;
use std::io::{BufRead, BufReader};
use std::thread::sleep;
use std::time::Duration;

use chrono::Utc;
use zwo_mount_control::{MockMount, Mount, SatelliteTracker, SerialMount, SiteLocation};

// Observer location (Los Angeles, CA) - modify for your location
const OBSERVER_LAT: f64 = 34.0522;
const OBSERVER_LON: f64 = -118.2437;
const OBSERVER_ALT: f64 = 71.0; // meters

fn fetch_tle(norad_id: u32) -> Result<(String, String, String), Box<dyn std::error::Error>> {
    let url = format!(
        "https://celestrak.org/NORAD/elements/gp.php?CATNR={}&FORMAT=TLE",
        norad_id
    );

    println!("Fetching TLE from Celestrak...");
    println!("  URL: {}\n", url);

    let response = ureq::get(&url).call()?;

    let reader = BufReader::new(response.into_reader());
    let lines: Vec<String> = reader.lines().collect::<Result<Vec<_>, _>>()?;

    if lines.len() < 3 {
        return Err(format!(
            "Invalid TLE response: expected 3 lines, got {}",
            lines.len()
        )
        .into());
    }

    Ok((lines[0].clone(), lines[1].clone(), lines[2].clone()))
}

/// Try to connect to a real mount, either on the specified port or by auto-detection.
fn try_connect_real_mount(specified_port: Option<String>) -> Option<Box<dyn Mount>> {
    use zwo_mount_control::serial_mount::SerialConfig;

    // If a port was specified, try only that one
    if let Some(port) = specified_port {
        println!("Trying specified port: {}", port);
        let mut mount = SerialMount::new(&port);
        if mount.connect().is_ok() {
            return Some(Box::new(mount));
        } else {
            println!("  Failed to connect to {}", port);
            return None;
        }
    }

    // Otherwise, try to auto-detect
    println!("Searching for ZWO mount...");
    let ports = SerialMount::list_ports();

    if ports.is_empty() {
        println!("  No serial ports found.");
        return None;
    }

    // Filter to likely USB serial ports (skip debug/bluetooth ports)
    let likely_ports: Vec<_> = ports
        .into_iter()
        .filter(|p| {
            let p_lower = p.to_lowercase();
            (p_lower.contains("usb") || p_lower.contains("acm") || p_lower.contains("serial"))
                && !p_lower.contains("debug")
                && !p_lower.contains("bluetooth")
        })
        .collect();

    if likely_ports.is_empty() {
        println!("  No likely mount ports found.");
        return None;
    }

    println!(
        "  Checking {} port(s): {:?}",
        likely_ports.len(),
        likely_ports
    );

    // Try each port with shorter timeout for detection
    for port in &likely_ports {
        println!("  Trying {}...", port);
        let config = SerialConfig::new(port)
            .with_timeout(1000) // 1 second timeout for detection
            .with_retry_count(1); // Only 1 retry during detection
        let mut mount = SerialMount::with_config(config);
        match mount.connect() {
            Ok(_) => {
                // Verify it's a ZWO mount by checking the model
                if let Ok(model) = mount.get_model() {
                    let model_upper = model.to_uppercase();
                    if model_upper.contains("ZWO")
                        || model_upper.contains("AM5")
                        || model_upper.contains("AM3")
                        || model_upper.contains("AM")
                    {
                        println!("  Found ZWO mount: {} on {}", model, port);
                        // Disconnect and reconnect with normal timeout
                        let _ = mount.disconnect();
                        let mut real_mount = SerialMount::new(port);
                        if real_mount.connect().is_ok() {
                            return Some(Box::new(real_mount));
                        }
                    }
                }
                // Not a ZWO mount, disconnect and try next
                let _ = mount.disconnect();
            }
            Err(_) => continue,
        }
    }

    println!("  No ZWO mount found on any port.");
    None
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // Initialize logging
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();

    // Parse command line arguments
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 {
        eprintln!("Usage: {} <NORAD_ID> [serial_port]", args[0]);
        eprintln!();
        eprintln!("Examples:");
        eprintln!("  {} 25544              # ISS (auto-detect mount)", args[0]);
        eprintln!("  {} 25544 /dev/ttyUSB0 # ISS with specific port", args[0]);
        eprintln!("  {} 20580              # Hubble Space Telescope", args[0]);
        std::process::exit(1);
    }

    let norad_id: u32 = args[1].parse().map_err(|_| {
        format!(
            "Invalid NORAD ID: '{}' - must be a positive integer",
            args[1]
        )
    })?;

    let specified_port = args.get(2).cloned();

    println!("ZWO Mount Control - Satellite Tracking");
    println!("======================================\n");

    // Check for license file
    if !std::path::Path::new("SGP4_Open_License.txt").exists() {
        eprintln!("ERROR: SGP4_Open_License.txt not found!");
        eprintln!();
        eprintln!("The keplemon library requires an SGP4 license file from Space-Track.org.");
        eprintln!("Please:");
        eprintln!("  1. Create an account at https://www.space-track.org");
        eprintln!("  2. Download SGP4_Open_License.txt from the site");
        eprintln!("  3. Place it in the current directory");
        eprintln!();
        std::process::exit(1);
    }

    // Fetch TLE data from Celestrak
    let (name, line1, line2) = fetch_tle(norad_id)?;

    println!("TLE Data:");
    println!("  {}", name);
    println!("  {}", line1);
    println!("  {}\n", line2);

    // Create satellite tracker
    let mut tracker = SatelliteTracker::from_tle_with_name(&name, &line1, &line2)?;

    println!("Satellite: {}", tracker.get_name());
    println!("NORAD ID: {}", tracker.get_norad_id());
    println!("TLE Epoch: {}\n", tracker.get_tle_epoch());

    // Set observer location
    println!("Observer Location:");
    println!("  Latitude:  {:.4}°", OBSERVER_LAT);
    println!("  Longitude: {:.4}°", OBSERVER_LON);
    println!("  Altitude:  {:.1} m\n", OBSERVER_ALT);

    tracker.set_observer_location(OBSERVER_LAT, OBSERVER_LON, OBSERVER_ALT);

    // Configure tracking
    tracker.set_config(zwo_mount_control::TrackingConfig {
        min_elevation: 10.0,
        update_interval_ms: 100,
        lead_time_sec: 0.5,
        use_rate_tracking: true,
        max_slew_rate: 5.0,
    });

    // Get current satellite state
    println!("Current State:");
    println!("--------------");
    let state = tracker.get_current_state()?;
    println!("  RA/Dec: {}", state.equatorial);
    println!("  Az/Alt: {}", state.horizontal);
    println!("  Range:  {:.1} km", state.range_km);
    println!(
        "  Visible: {}\n",
        if state.is_visible { "Yes" } else { "No" }
    );

    // Find upcoming passes
    println!("Searching for passes (next 24 hours)...\n");
    let now = Utc::now();
    let passes = tracker.find_passes(now, 24.0, 15.0)?;

    if passes.is_empty() {
        println!("No passes with >15° max elevation in the next 24 hours.\n");
    } else {
        println!("Found {} pass(es):\n", passes.len());
        for (i, pass) in passes.iter().enumerate() {
            println!("Pass {}:", i + 1);
            println!(
                "  AOS: {} UTC @ Az {:.1}°",
                pass.aos_time.format("%Y-%m-%d %H:%M:%S"),
                pass.aos_azimuth
            );
            println!(
                "  TCA: {} UTC @ El {:.1}°",
                pass.tca_time.format("%H:%M:%S"),
                pass.max_elevation
            );
            println!(
                "  LOS: {} UTC @ Az {:.1}°",
                pass.los_time.format("%H:%M:%S"),
                pass.los_azimuth
            );
            println!("  Duration: {:.0}s\n", pass.duration().as_secs_f64());
        }
    }

    // Try to connect to a real mount, fall back to mock
    let mut mount: Box<dyn Mount> = match try_connect_real_mount(specified_port) {
        Some(m) => {
            println!("Connected to real mount!\n");
            m
        }
        None => {
            println!("No real mount found, using mock mount for demonstration.\n");
            let mut mock = MockMount::with_position(12.0, 45.0);
            mock.connect()?;
            Box::new(mock)
        }
    };

    // Setup mount
    if mount.is_parked()? {
        mount.unpark()?;
    }
    mount.set_site_location(SiteLocation::new(OBSERVER_LAT, OBSERVER_LON, OBSERVER_ALT))?;
    mount.set_altaz_mode()?;

    // Run a few tracking updates
    println!("Tracking updates (5 iterations):\n");
    for i in 1..=5 {
        let state = tracker.get_current_state()?;

        println!(
            "[{}] Az: {:6.2}°  Alt: {:6.2}°  Range: {:8.1} km  Rates: RA {:+7.2}\"/s Dec {:+7.2}\"/s",
            i,
            state.horizontal.azimuth,
            state.horizontal.altitude,
            state.range_km,
            state.ra_rate,
            state.dec_rate
        );

        if state.is_visible {
            let rates = zwo_mount_control::TrackingRates::new(state.ra_rate, state.dec_rate);
            if rates.is_valid_for_satellite() {
                mount.set_custom_tracking_rates(rates)?;
            }
        }

        sleep(Duration::from_millis(500));
    }

    // Clean up
    println!("\nParking mount...");
    mount.tracking_off()?;
    mount.park()?;
    mount.disconnect()?;

    println!("Done!\n");

    Ok(())
}
