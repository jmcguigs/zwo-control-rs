//! Satellite tracking example
//!
//! This example demonstrates satellite tracking by fetching TLE data from
//! Celestrak using a NORAD catalog ID.
//!
//! The tracking workflow:
//! 1. Connect to mount (real or mock)
//! 2. Home the mount
//! 3. Set up satellite tracker with observer location
//! 4. If satellite is below horizon, wait for next pass
//! 5. Pre-slew to AOS position before satellite rises
//! 6. Track satellite using PID control in Az/Alt coordinates
//! 7. Cable wrap prevention stops tracking if limits are reached
//!
//! Usage: cargo run --example satellite_tracking -- <NORAD_ID> [serial_port]
//!
//! Examples:
//!   cargo run --example satellite_tracking -- 25544              # ISS (auto-detect mount)
//!   cargo run --example satellite_tracking -- 25544 /dev/ttyUSB0 # ISS with specific port
//!   cargo run --example satellite_tracking -- 41866              # GOES-16 (geostationary)

use std::env;
use std::io::{BufRead, BufReader};
use std::thread::sleep;
use std::time::Duration;

use chrono::Utc;
use zwo_mount_control::{
    CableWrapState, MockMount, Mount, SatelliteTracker, SerialMount, SiteLocation, SlewRate,
    TrackingConfig, TrackingMode,
};

// Observer location - modify for your location
const OBSERVER_LAT: f64 = 38.9; // Colorado Springs, CO
const OBSERVER_LON: f64 = -104.3;
const OBSERVER_ALT: f64 = 1600.0; // meters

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
        eprintln!("  {} 41866              # GOES-16 (geostationary)", args[0]);
        std::process::exit(1);
    }

    let norad_id: u32 = args[1].parse().map_err(|_| {
        format!(
            "Invalid NORAD ID: '{}' - must be a positive integer",
            args[1]
        )
    })?;

    let specified_port = args.get(2).cloned();

    println!("╔════════════════════════════════════════════╗");
    println!("║   ZWO Mount Control - Satellite Tracking   ║");
    println!("╚════════════════════════════════════════════╝\n");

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

    // Configure tracking with PID settings and cable wrap limits
    let config = TrackingConfig {
        min_elevation: 10.0,
        update_interval_ms: 50,   // Faster updates for LEO tracking
        lead_time_sec: 0.3,       // Shorter lead time with guide pulses
        use_rate_tracking: false, // Use PID tracking instead
        max_slew_rate: 5.0,
        pre_slew_sec: 30.0, // Slew to position 30 seconds before AOS
        // PID gains for azimuth tracking (tuned for guide pulse mode)
        pid_kp_az: 3.0,  // Higher P gain for faster response
        pid_ki_az: 0.05, // Lower I to reduce overshoot
        pid_kd_az: 0.3,
        // PID gains for altitude tracking
        pid_kp_alt: 3.0,
        pid_ki_alt: 0.05,
        pid_kd_alt: 0.3,
        // Cable wrap prevention - conservative limits to protect cables
        // These limits are relative to home position (0°)
        // -90° to +450° allows ~1.5 rotations in either direction from home
        az_min_limit: -90.0,
        az_max_limit: 450.0,
        // Altitude limits - use 5° minimum for safety margin to prevent mount flip
        // The mount should never try to go below horizon
        alt_min_limit: 5.0,
        alt_max_limit: 85.0,
        enable_cable_wrap_prevention: true,
        // Motion tracking mode - BEST for fast LEO satellite tracking
        // Uses continuous move commands at configurable slew rate
        // Much faster than guide pulses which are limited to ~0.004 deg/sec
        tracking_mode: TrackingMode::Motion,
        use_guide_pulse_tracking: false, // Legacy, use tracking_mode instead
        guide_rate: 0.9,
        max_guide_pulse_ms: 500,
        guide_pulse_deadband: 0.02,
        // Motion tracking settings
        motion_slew_rate: 7,         // Rate 7 for fast LEO (rate 6=FIND, 9=MAX)
        motion_start_threshold: 0.1, // Start moving when error > 0.1°
        motion_stop_threshold: 0.03, // Stop when error < 0.03° (hysteresis)
    };
    println!(
        "Cable wrap limits: Az [{:.0}°, {:.0}°], Alt [{:.0}°, {:.0}°]",
        config.az_min_limit, config.az_max_limit, config.alt_min_limit, config.alt_max_limit
    );
    println!(
        "Tracking mode: {:?} (slew rate: {})",
        config.tracking_mode, config.motion_slew_rate
    );
    tracker.set_config(config.clone());

    // Get current satellite state
    println!("Current State:");
    println!("─────────────────────────────────────────────");
    let state = tracker.get_current_state()?;
    println!("  RA/Dec:  {}", state.equatorial);
    println!("  Az/Alt:  {}", state.horizontal);
    println!("  Range:   {:.1} km", state.range_km);
    println!(
        "  Visible: {}\n",
        if state.is_visible {
            "Yes ✓"
        } else {
            "No ✗"
        }
    );

    // Find upcoming passes
    println!("Searching for passes (next 24 hours)...\n");
    let now = Utc::now();
    let passes = tracker.find_passes(now, 24.0, 10.0)?;

    if passes.is_empty() {
        println!("No passes with >10° max elevation in the next 24 hours.\n");
    } else {
        println!("Found {} pass(es):\n", passes.len());
        for (i, pass) in passes.iter().take(5).enumerate() {
            println!("  Pass {}:", i + 1);
            println!(
                "    AOS: {} UTC @ Az {:.1}°",
                pass.aos_time.format("%Y-%m-%d %H:%M:%S"),
                pass.aos_azimuth
            );
            println!(
                "    TCA: {} UTC @ El {:.1}°",
                pass.tca_time.format("%H:%M:%S"),
                pass.max_elevation
            );
            println!(
                "    LOS: {} UTC @ Az {:.1}°",
                pass.los_time.format("%H:%M:%S"),
                pass.los_azimuth
            );
            println!("    Duration: {:.0}s\n", pass.duration().as_secs_f64());
        }
        if passes.len() > 5 {
            println!("  ... and {} more passes\n", passes.len() - 5);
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

    // ═══════════════════════════════════════════════════════════════════════
    // Step 1: Initialize and home the mount
    // ═══════════════════════════════════════════════════════════════════════
    println!("═══════════════════════════════════════════════");
    println!("Step 1: Initializing mount");
    println!("═══════════════════════════════════════════════\n");

    // Unpark if needed
    if mount.is_parked()? {
        println!("Mount is parked, unparking...");
        mount.unpark()?;
        println!("  Unparked ✓");
    }

    // Set site location
    println!("Setting site location...");
    mount.set_site_location(SiteLocation::new(OBSERVER_LAT, OBSERVER_LON, OBSERVER_ALT))?;
    println!("  Site location set ✓");

    // Set Alt-Az mode for satellite tracking
    println!("Setting Alt-Az mode...");
    mount.set_altaz_mode()?;
    println!("  Alt-Az mode set ✓");

    // Set maximum slew rate for fast homing
    println!("Setting maximum slew rate...");
    mount.set_slew_rate(SlewRate::MAX)?;
    println!("  Slew rate set to maximum ✓");

    // Home the mount
    println!("Homing mount...");
    mount.go_home()?;

    // Wait for home slew to complete
    print!("  Slewing to home");
    while mount.is_slewing()? {
        print!(".");
        std::io::Write::flush(&mut std::io::stdout())?;
        sleep(Duration::from_millis(500));
    }
    println!(" Done ✓\n");

    // Get current mount position
    let mount_pos = mount.get_altaz()?;
    println!(
        "Mount position: Az {:.2}°, Alt {:.2}°\n",
        mount_pos.azimuth, mount_pos.altitude
    );

    // ═══════════════════════════════════════════════════════════════════════
    // Step 2: Satellite tracking
    // ═══════════════════════════════════════════════════════════════════════
    println!("═══════════════════════════════════════════════");
    println!("Step 2: Satellite tracking");
    println!("═══════════════════════════════════════════════\n");

    // Check if satellite is currently visible
    let state = tracker.get_current_state()?;

    if state.is_visible {
        println!(
            "Satellite {} is currently VISIBLE at Az {:.1}°, Alt {:.1}°",
            tracker.get_name(),
            state.horizontal.azimuth,
            state.horizontal.altitude
        );

        // Check if tracking path is safe from cable wrap
        let cable_check = tracker.check_cable_wrap(state.horizontal.azimuth);
        match cable_check.state {
            CableWrapState::Safe => {
                println!("Cable wrap check: SAFE ✓");
            }
            CableWrapState::Warning => {
                println!(
                    "Cable wrap check: WARNING - approaching limit (unwrapped: {:.1}°)",
                    cable_check.unwrapped_az
                );
            }
            CableWrapState::AtLimit => {
                println!(
                    "Cable wrap check: AT LIMIT - cannot track safely (unwrapped: {:.1}°)",
                    cable_check.unwrapped_az
                );
                println!("Consider homing the mount to reset cable wrap position.");
            }
        }

        println!("Starting immediate tracking...\n");
    } else {
        println!(
            "Satellite {} is currently BELOW HORIZON at Alt {:.1}°",
            tracker.get_name(),
            state.horizontal.altitude
        );

        if let Some(next_pass) = passes.first() {
            let time_to_aos = next_pass.aos_time - Utc::now();
            let minutes = time_to_aos.num_minutes();
            let seconds = time_to_aos.num_seconds() % 60;

            println!(
                "Next pass in {}m {}s (AOS: {} UTC)",
                minutes,
                seconds,
                next_pass.aos_time.format("%H:%M:%S")
            );
            println!("Will pre-slew 30 seconds before AOS...\n");
        }
    }

    // Start tracking (this will handle waiting, pre-slew, and PID tracking)
    println!("Starting satellite tracking...");
    println!("(Press Ctrl+C to stop)\n");

    match tracker.track_pass(mount.as_mut()) {
        Ok(duration) => {
            println!(
                "\n✓ Tracking completed successfully! Duration: {:.1}s",
                duration.as_secs_f64()
            );
            println!(
                "  Final unwrapped azimuth: {:.1}°",
                tracker.get_unwrapped_azimuth()
            );
        }
        Err(e) => {
            println!("\n✗ Tracking ended: {}", e);
            // Check if it was due to cable wrap
            let final_az = tracker.get_unwrapped_azimuth();
            if final_az <= config.az_min_limit || final_az >= config.az_max_limit {
                println!("  Reason: Cable wrap limit reached at {:.1}°", final_az);
                println!("  Home the mount before the next tracking session.");
            }
        }
    }

    // ═══════════════════════════════════════════════════════════════════════
    // Step 3: Cleanup
    // ═══════════════════════════════════════════════════════════════════════
    println!("\n═══════════════════════════════════════════════");
    println!("Step 3: Cleanup");
    println!("═══════════════════════════════════════════════\n");

    println!("Stopping tracking...");
    mount.tracking_off()?;
    println!("  Tracking stopped ✓");

    println!("Parking mount...");
    mount.park()?;
    println!("  Mount parked ✓");

    println!("Disconnecting...");
    mount.disconnect()?;
    println!("  Disconnected ✓");

    println!("\n════════════════════════════════════════════════");
    println!("Done!");
    println!("════════════════════════════════════════════════\n");

    Ok(())
}
