// sensor_controller.rs - Sensor management and control logi
use can_comm_lib::can_comm_mod;
use kmpc_lib::koopman::{save_model, EDMDKoopmanTrainer};
use kmpc_lib::{koopman, MPC};
use libs::common::board_tar;
use libs::nn::{optimize_nn, optimize_nn2};
// use libs::nn::Jacobian2;
use ndarray::{arr1, arr2};
use pid::Pid;
use sensor_lib::{reset_all, sensor_mod};
use socketcan::{CanSocket, Socket};
use std::io::{self, BufRead, BufReader};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::sleep;
use std::time::{Duration, Instant};
use std::{thread, time};

use csv::ReaderBuilder;
use std::fs::remove_file;
use std::fs::File;
use sensor_lib::{open_central_two_way_valve};

use crate::demo_modes;
// use crate::libs;
use crate::utils::generate_circle;

// Function to read target coordinates from user input
pub fn read_sensor_targets() -> Vec<f32> {
    let stdin = io::stdin();
    let mut handle = stdin.lock();
    let mut buffer = String::new();
    let mut targets: Vec<f32> = Vec::new();

    println!("Enter target coordinates (press Enter after each):");
    for mut i in 1..=3 {
        buffer.clear();
        println!("Enter target for Coordinate {}:", i);
        handle.read_line(&mut buffer).unwrap();
        if let Ok(value) = buffer.trim().parse::<f32>() {
            targets.push(value);
        } else {
            println!("Invalid input. Please enter a valid number.");
            i -= 1; // Retry for the same index
        }
    }

    // Calculate optimized targets using neural network
    let initial_guess = libs::mpcr_kinematic(targets.clone());
    optimize_nn(&initial_guess, &targets)
}

// Function to read target coordinates from user input
pub fn read_sensor_targets2(sensor: &sensor_mod::Sensors) -> Vec<f32> {
    let stdin = io::stdin();
    let mut handle = stdin.lock();
    let mut buffer = String::new();
    let mut targets: Vec<f32> = Vec::new();

    println!("Enter 6 target coordinates separated by spaces:");
    buffer.clear();
    handle.read_line(&mut buffer).unwrap();

    let inputs: Vec<&str> = buffer.trim().split_whitespace().collect();
    let mut targets = Vec::new();

    if inputs.len() != 6 {
        println!("Invalid input: Expected 6 numbers, got {}", inputs.len());
    } else {
        for (i, val) in inputs.iter().enumerate() {
            match val.parse::<f32>() {
                Ok(num) => targets.push(num),
                Err(_) => {
                    println!("Invalid number at position {}: '{}'", i + 1, val);
                    // 可选：退出或要求重新输入
                }
            }
        }
    }
    let fdb = sensor.get_current_lengths2();
    optimize_nn2(&targets, &fdb)
}

// Initialize the PID controllers
fn init_pid_controllers() -> (Pid<f32>, Pid<f32>, Pid<f32>) {
    let kd = 0.0;
    let ki = 0.0;
    let kp = 3.0;
    println!(
        "Initializing PID controllers with kp: {}, ki: {}, kd: {}",
        kp, ki, kd
    );

    let mut mag1_pid: Pid<f32> = Pid::new(0.0, 100.0);
    mag1_pid.p(kp, 100.0).i(ki, 10.0).d(kd, 60.0);

    let mut mag2_pid: Pid<f32> = Pid::new(0.0, 100.0);
    mag2_pid.p(kp, 100.0).i(ki, 10.0).d(kd, 60.0);

    let mut mag3_pid: Pid<f32> = Pid::new(0.0, 100.0);
    mag3_pid.p(kp, 100.0).i(ki, 10.0).d(kd, 60.0);

    (mag1_pid, mag2_pid, mag3_pid)
}

// Initialize Koopman model and MPC controller
fn init_control_system() -> (EDMDKoopmanTrainer, MPC) {
    // Initialize Koopman model
    let mut koopman = EDMDKoopmanTrainer::new(6, 3);

    // State cost matrix - weights for position and velocity errors
    let scalers = 4000.0;
    let q = arr2(&[
        [scalers, 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.0, 0.01, 0.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, scalers, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.01, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, scalers, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.01],
    ]);

    // Control cost matrix - weights for control effort
    let r = arr2(&[[0.05, 0.0, 0.0], [0.0, 0.05, 0.0], [0.0, 0.0, 0.05]]);

    // Initial reference state
    let x_ref = arr1(&[110.0, 0.0, 110.0, 0.0, 110.0, 0.0]);

    // Create MPC controller
    let mpc = MPC {
        horizon: 5,
        q,
        r,
        x_ref,
    };

    (koopman, mpc)
}

// Main function for the sensor controller thread
pub fn run(
    should_run: Arc<AtomicBool>,
    should_keep: Arc<AtomicBool>,
    should_data: Arc<AtomicBool>,
    should_test: Arc<AtomicBool>,
    should_demo: Arc<AtomicBool>,
    should_reach: Arc<AtomicBool>,
    should_ford: Arc<AtomicBool>,
) -> Result<(), Box<dyn std::error::Error>> {
    // Reset all sensors and initialize system
    reset_all();

    //remove_file("log.txt").ok(); // Remove old model file if it exists

    // Initialize PID controllers
    let (mag1_pid, mag2_pid, mag3_pid) = init_pid_controllers();

    // Setup CAN communication
    let cs = CanSocket::open("can0")?;
    let mut can_comm = can_comm_mod::CanComm::new(cs);

    // Reset targets
    let tar_reset = board_tar::new(1000.0, 1000.0, 1000.0);
    can_comm.transmit_handle(tar_reset)?;

    // Ensure communication is working
    can_comm.receive_handle()?;
    can_comm.receive_handle()?;
    can_comm.receive_handle()?;

    println!("Calibrating...");

    // Initialize sensors
    let board1 = sensor_mod::BoardSensor::new(mag1_pid, mag2_pid, mag3_pid, &can_comm);
    let mut sensor = sensor_mod::Sensors::new(board1, &can_comm);

    // Initialize control system
    let (mut koopman, mut mpc) = init_control_system();

    // Try to load existing Koopman model or train a new one
    koopman::load_or_train_model(&mut koopman, "model.txt").expect("Failure Loading Model...");
    let model = koopman::KoopmanModel::from_trainer(&koopman).unwrap();
    let mut target = arr1(&[110.0, 0.0, 110.0, 0.0, 110.0, 0.0]);
    let mut flag = false;
    // Main control loop
    while should_run.load(Ordering::Relaxed) {
        // Check if we need to exit
        if !should_run.load(Ordering::Relaxed) {
            println!("Exiting sensor controller thread...");
            reset_all();
            let tar_reset = board_tar::new(1000.0, 1000.0, 1000.0);
            can_comm.transmit_handle(tar_reset)?;
            break;
        }
        // Check if we need to update targets
        else if !should_keep.load(Ordering::Relaxed) {
	        sensor.update_data(&can_comm);
            let new_targets = read_sensor_targets2(&sensor); // TODO: remove 2 for single module
            if new_targets.len() == 6 {
                // TODO: 6 -> 3 for single module
                // Update targets in sensor controller
                //sensor.update_target(1, new_targets[0]);
                //sensor.update_target(2, new_targets[1]);
                //sensor.update_target(3, new_targets[2]);

                // Send new targets to board
                let board2_tar = board_tar::new(new_targets[3], new_targets[4], new_targets[5]);
                target = arr1(&[
                    new_targets[0],
                    0.0,
                    new_targets[1],
                    0.0,
                    new_targets[2],
                    0.0,
                ]);
                can_comm.transmit_handle(board2_tar)?;

                println!(
                    "Updated targets: Sensor 11 = {}, Sensor 12 = {}, Sensor 13 = {}, Sensor 21 = {}, Sensor 22 = {}, Sensor 23 = {}",
                    new_targets[0], new_targets[1], new_targets[2],
                    new_targets[3], new_targets[4], new_targets[5],
                );
            } else {
                println!(
                    "Failed to update targets. Ensure all inputs are valid. {}",
                    new_targets.len()
                );
            }
            should_keep.store(true, Ordering::Relaxed);
        }
        // Check if we need to collect data for model training
        else if should_data.load(Ordering::Relaxed) {
            demo_modes::collect_training_data(&mut can_comm, &mut sensor, &mut koopman)?;
            should_data.store(false, Ordering::Relaxed);
        }
        // Check if we need to run a test
        else if should_test.load(Ordering::Relaxed) {
            demo_modes::run_circle_test(&mut can_comm, &mut sensor, &mut koopman, &mut mpc)?;
            should_test.store(false, Ordering::Relaxed);
        }
        // Check if we need to run a demo
        else if should_demo.load(Ordering::Relaxed) {
            demo_modes::run_demo(&mut can_comm, &mut sensor, &mut koopman, &mut mpc)?;
            should_demo.store(false, Ordering::Relaxed);
        } else if should_reach.load(Ordering::Relaxed) {
            demo_modes::run_reach_with_length(&mut can_comm, &mut sensor, &mut koopman, &mut mpc)?;
            should_reach.store(false, Ordering::Relaxed);
            break;
        } else if should_ford.load(Ordering::Relaxed) {
            println!("Running Demo for Ford Visit");
            demo_modes::run_ford(&mut can_comm, &mut sensor, &mut koopman, &mut mpc)?;
            should_ford.store(false, Ordering::Relaxed);
        }

        
	    if can_comm.check_can_ids() {
            if !flag{
                flag = true;
                println!("Second Module is detected");
		        open_central_two_way_valve();
            } 
	    }  

        // Normal operation - update MPC target and run control loop
        let start_time = Instant::now();
        // println!("Targets: {:?}", target);
        // mpc.update_target(target.clone());

        // sensor.update_data(&can_comm);
        
        sensor.update_target(1, target[0]);
        sensor.update_target(2, target[2]);
        sensor.update_target(3, target[4]);

        // Get sensor data
        can_comm.receive_handle()?;
        sensor.update_data(&can_comm);

        // Calculate control inputs using MPC
        // let current_state = sensor.get_kalman_state();
        // let u = mpc.solve(&model, &current_state.column(0).to_owned());

        // println!("Current state: {:?}", current_state);
        // println!("Control inputs: {:?}", u);
        // sensor.update_control(u);

        sensor.update_pid_control(); //111

        sensor.exec_control();

        // Sleep to maintain control loop frequency
        let elapsed = start_time.elapsed();
        //println!("Elapsed time: {:?}", elapsed);
        let sleep_duration = if elapsed < Duration::from_millis(1) {
            Duration::from_millis(1) - elapsed
        } else {
            Duration::from_millis(0)
        };
        thread::sleep(sleep_duration);
    }

    println!("Exiting sensor controller thread...");
    reset_all();
    let tar_reset = board_tar::new(1000.0, 1000.0, 1000.0);
    can_comm.transmit_handle(tar_reset)?;

    println!("Sensor controller thread terminated");
    Ok(())
}
