// user_interface.rs - User input handling for robot control system

use std::io::{self, BufRead};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

// Main function for user input handling thread
pub fn run(
    should_run: Arc<AtomicBool>,
    should_keep: Arc<AtomicBool>,
    should_data: Arc<AtomicBool>,
    should_test: Arc<AtomicBool>,
    should_demo: Arc<AtomicBool>,
    should_reach: Arc<AtomicBool>,
    should_ford: Arc<AtomicBool>,
) {
    println!("User interface ready. Commands:");
    println!("  q - Quit program");
    println!("  c - Change target coordinates");
    println!("  d - Collect data for model training");
    println!("  t - Run test (circle trajectory)");
    println!("  m - Run demo (circle trajectory with PID)");
    println!("  r - Run test for reachable workspace");
    println!("  f - Run Ford Show");
    // Main input loop
    while should_run.load(Ordering::Relaxed) {
        // Skip if we're waiting for target coordinates
        if !should_keep.load(Ordering::Relaxed) {
            // Sleep briefly to avoid hammering the CPU
            std::thread::sleep(std::time::Duration::from_millis(100));
            continue;
        }

        let stdin = io::stdin();
        let mut handle = stdin.lock();
        let mut buffer = String::new();

        // Read and process user commands
        if handle.read_line(&mut buffer).is_ok() {
            let input = buffer.trim();
            match input {
                "q" => {
                    println!("Quitting program...");
                    should_run.store(false, Ordering::Relaxed);
                }
                "c" => {
                    println!("Changing targets...");
                    should_keep.store(false, Ordering::Relaxed);
                }
                "d" => {
                    println!("Data collection mode activated");
                    println!("This will collect training data for the Koopman model");
                    println!("Press any key to stop data collection");
                    should_data.store(true, Ordering::Relaxed);
                }
                "t" => {
                    println!("Test mode activated");
                    println!("Running circle trajectory test using MPC control");
                    should_test.store(true, Ordering::Relaxed);
                }
                "m" => {
                    println!("Demo mode activated");
                    println!("Running circle trajectory demo using PID control");
                    should_demo.store(true, Ordering::Relaxed);
                }
                "r" => {
                    println!("Running test for reachable workspace");
                    should_reach.store(true, Ordering::Relaxed);
                }
                "f" =>{
                    println!("Running test for ford visit");
                    should_ford.store(true, Ordering::Relaxed);
                }
                _ => {
                    println!("Unknown command. Available commands:");
                    println!("  q - Quit program");
                    println!("  c - Change target coordinates");
                    println!("  d - Collect data for model training");
                    println!("  t - Run test (circle trajectory)");
                    println!("  m - Run demo (circle trajectory with PID)");
                    println!("  r - Run test for reachable workspace");
                }
            }
        }
    }

    println!("User interface thread terminated");
}
