// main.rs - Main entry point and thread orchestration

mod demo_modes;
mod sensor_controller;
mod user_interface;
mod utils;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::fs;

// Define a struct to hold all the control flags
// This will make it easier to pass them around
struct ControlFlags {
    running: Arc<AtomicBool>,
    update_targets: Arc<AtomicBool>,
    collecting_data: Arc<AtomicBool>,
    testing: Arc<AtomicBool>,
    demo_mode: Arc<AtomicBool>,
    reachable_workspace: Arc<AtomicBool>,
    ford_mode: Arc<AtomicBool>,
}

impl ControlFlags {
    fn new() -> Self {
        ControlFlags {
            running: Arc::new(AtomicBool::new(true)),
            update_targets: Arc::new(AtomicBool::new(true)),
            collecting_data: Arc::new(AtomicBool::new(false)),
            testing: Arc::new(AtomicBool::new(false)),
            demo_mode: Arc::new(AtomicBool::new(false)),
            reachable_workspace: Arc::new(AtomicBool::new(false)),
	    ford_mode: Arc::new(AtomicBool::new(false)),
        }
    }

    fn clone(&self) -> Self {
        ControlFlags {
            running: Arc::clone(&self.running),
            update_targets: Arc::clone(&self.update_targets),
            collecting_data: Arc::clone(&self.collecting_data),
            testing: Arc::clone(&self.testing),
            demo_mode: Arc::clone(&self.demo_mode),
            reachable_workspace: Arc::clone(&self.reachable_workspace),
	    ford_mode: Arc::clone(&self.ford_mode),
        }
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    println!("Starting soft robot control system...");
    println!("cargo:rustc-link-lib=dylib=lapack");

    // Initialize control flags
    let flags = ControlFlags::new();

    // Create a clone for each thread
    let exec_flags = flags.clone();
    let input_flags = flags.clone();

    // Launch the sensor controller thread
    let exec_thread = thread::spawn(move || {
        let result = sensor_controller::run(
            exec_flags.running,
            exec_flags.update_targets,
            exec_flags.collecting_data,
            exec_flags.testing,
            exec_flags.demo_mode,
            exec_flags.reachable_workspace,
	        exec_flags.ford_mode,
        );

        if let Err(e) = result {
            eprintln!("Error in sensor controller thread: {}", e);
        }
    });

    // Launch the user interface thread
    let input_thread = thread::spawn(move || {
        user_interface::run(
            input_flags.running,
            input_flags.update_targets,
            input_flags.collecting_data,
            input_flags.testing,
            input_flags.demo_mode,
            input_flags.reachable_workspace,
	    input_flags.ford_mode,
        );
    });

    // Wait for both threads to complete
    exec_thread.join().unwrap();
    input_thread.join().unwrap();

    println!("Program terminated successfully");
    Ok(())
}
