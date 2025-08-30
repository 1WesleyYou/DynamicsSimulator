// demo_modes.rs - Test and demo functionality for soft robot

use can_comm_lib::can_comm_mod;
use kmpc_lib::koopman::{save_model, EDMDKoopmanTrainer};
use kmpc_lib::{koopman, MPC};
use libs::common::board_tar;
use std::f32::consts::PI;
use libs::log_motion;
use libs::nn::{optimize_nn, optimize_nn2};
use ndarray::{arr1, arr2};
use rand::Rng;
use sensor_lib::{open_central_two_way_valve, sensor_mod, reset_all};
use std::thread;
use std::time::{Duration, Instant};
use csv::ReaderBuilder;
use std::fs::{File, OpenOptions};
use std::io::{Write,BufReader};
use crate::utils::generate_circle;
use std::fs::remove_file;
// Function to collect training data for Koopman model
pub fn collect_training_data(
    can_comm: &mut can_comm_mod::CanComm,
    sensor: &mut sensor_mod::Sensors,
    koopman: &mut EDMDKoopmanTrainer,
) -> Result<(), Box<dyn std::error::Error>> {
    println!("Starting data collection for Koopman model training...");

    let start_time = Instant::now();
    let t_u = Duration::new(5, 0);
    let t_u_secs = t_u.as_secs_f32(); // 5.0
    let mut next_state = sensor.get_kalman_state();
    let mut current_state = sensor.get_kalman_state();
    let file_path = "data.txt";
    let create_new = false;

    // Create random lookup table for control inputs
    let rows = 3;
    let cols = 4000;
    let mut lookup_table = vec![vec![0.0_f32; cols]; rows];

    let mut rng = rand::rng();
    for i in 0..rows {
        for j in 0..cols {
            lookup_table[i][j] = rng.random_range(-100.0..=100.0);
        }
    }

    // Main data collection loop
    loop {
        let now_time = Instant::now();
        let t = now_time - start_time;
        let t_secs = t.as_secs_f32();

        // Compute which segment we are in (k), based on t / T_u
        let k_float = (t_secs / t_u_secs).floor();
        let k = k_float as usize;

        // Ensure k+1 does not go out of bounds
        if k + 1 >= cols {
            break;
        }

        // Interpolate control values from lookup table
        let u_1 = ((lookup_table[0][k + 1] - lookup_table[0][k]) / t_u_secs)
            * (t_secs - k as f32 * t_u_secs)
            + lookup_table[0][k];
        let u_2 = ((lookup_table[1][k + 1] - lookup_table[1][k]) / t_u_secs)
            * (t_secs - k as f32 * t_u_secs)
            + lookup_table[1][k];
        let u_3 = ((lookup_table[2][k + 1] - lookup_table[2][k]) / t_u_secs)
            * (t_secs - k as f32 * t_u_secs)
            + lookup_table[2][k];

        println!("u_1: {}, u_2: {}, u_3: {}", u_1, u_2, u_3);
        println!("k: {}, k_float: {}", k, k_float);

        // Apply control and collect data
        sensor.update_control(arr1(&[u_1, u_2, u_3]));
        sensor.exec_control();

        // Update sensor data
        can_comm.receive_handle()?;
        sensor.update_data(&can_comm);
        current_state = sensor.get_kalman_state();

        // Sleep to maintain timing
        let elapsed = start_time.elapsed();
        let sleep_duration = if elapsed < Duration::from_millis(10) {
            Duration::from_millis(10) - elapsed
        } else {
            Duration::from_millis(0)
        };
        thread::sleep(sleep_duration);

        // Get updated state and add to Koopman model
        can_comm.receive_handle()?;
        sensor.update_data(&can_comm);
        next_state = sensor.get_kalman_state();

        // Add training snapshot to Koopman model
        koopman.add_snapshot(
            &current_state,
            &arr2(&[[u_1], [u_2], [u_3]]),
            &next_state
        );

        // Stop if we have enough data
        if koopman.report_snapshot_count() >= 100000 {
            break;
        }

        // Log motion data for later analysis
        let actuator1 = current_state[(0, 0)];
        let actuator2 = current_state[(2, 0)];
        let actuator3 = current_state[(4, 0)];
        let rpy = sensor.get_rpy();
        let _ = log_motion(
            file_path,
            rpy[0], rpy[1], rpy[2],
            actuator1, actuator2, actuator3,
            create_new,
        );
    }

    // Train model and save
    println!("Training Koopman model with collected data...");
    let _ = koopman.train();
    let _ = save_model(&koopman, "model.txt");
    println!("Koopman model saved to model.txt");
    reset_all();
    let tar_reset = board_tar::new(1000.0, 1000.0, 1000.0);
    can_comm.transmit_handle(tar_reset)?;

    println!("Sensor controller thread terminated");

    Ok(())
}


// Function to run a circle test trajectory using MPC
pub fn run_circle_test(
    can_comm: &mut can_comm_mod::CanComm,
    sensor: &mut sensor_mod::Sensors,
    koopman: &mut EDMDKoopmanTrainer,
    mpc: &mut MPC,
) -> Result<(), Box<dyn std::error::Error>> {
    println!("Running circle test with MPC control...");
    remove_file("length_log.txt").ok(); // Remove log file if it exists
    let mut llf = OpenOptions::new()
        .create(true)
        .append(true)
        .open("length_log.txt")?;
    remove_file("error_log.txt").ok(); // Remove log file if it exists
    let mut elf = OpenOptions::new()
        .create(true)
        .append(true)
        .open("error_log.txt")?;

    let move_duration = Duration::from_millis(100);

    // Generate vertices for circle test
    let vertices_pos = generate_circle([0.0, 0.0, 300.0], 20.0, 60);
    let vertices = vertices_pos.iter().map(
        |&p| [p[0], p[1], p[2], 0.0, 0.0, 1.0]
    ).collect::<Vec<_>>();

    // Load Koopman model
    koopman::load_or_train_model(koopman, "model.txt").expect("Failure Loading Model...");

    can_comm.transmit_handle(board_tar::new(89.926, 54.243, 83.295))?;
    for n in 1..=2500{
        can_comm.receive_handle()?;
        sensor.update_data(&can_comm);
        sensor.update_target(1, 77.382);
        sensor.update_target(2, 100.988);
        sensor.update_target(3, 96.424);
        sensor.update_pid_control();
        sensor.exec_control();
        thread::sleep(Duration::from_millis(1));
    }

    let model = koopman::KoopmanModel::from_trainer(&koopman).unwrap();
    let mut tick = std::time::SystemTime::now();

    // Run test for 3 cycles
    for cycle in 0..3 {
        println!("Cycle {}/3", cycle + 1);

        // Run through each vertex in the circle
        for (i, vertex) in vertices.iter().enumerate() {
            print!("Vertex {}/{}: ", i + 1, vertices.len());
            println!("Target vertex: {:?}", vertex);

            // Calculate target lengths using inverse kinematics
            // let length_ref = libs::mpcr_kinematic(vertex.to_vec());
            let initial_guess = libs::mpcr_kinematic(vertex.to_vec());
            let length_ref = optimize_nn2(&(vertex.to_vec()), &sensor.get_current_lengths2());  // TODO:
            let x_ref = arr1(&[length_ref[0], 0.0, length_ref[1], 0.0, length_ref[2], 0.0]);
            let board2_tar = board_tar::new(length_ref[3], length_ref[4], length_ref[5]);
            can_comm.transmit_handle(board2_tar)?;
            // mpc.update_target(x_ref);
            sensor.update_target(1, length_ref[0]);
            sensor.update_target(2, length_ref[1]);
            sensor.update_target(3, length_ref[2]);

            // Display target lengths
            for length in &length_ref {
                print!("length_ref: {}, ", length);
            }
            println!();

            // Control loop to reach target position
            loop {
                let start_time = Instant::now();

                // Update sensor data
                can_comm.receive_handle()?;
                sensor.update_data(&can_comm);

                // Calculate control inputs using MPC
                let current_state = sensor.get_kalman_state();
                // let u = mpc.solve(&model, &current_state.column(0).to_owned());
                // sensor.update_control(u);
		        sensor.update_pid_control();
                sensor.exec_control();

		// println!("{:?}", current_state);
                // println!("Current state: {}, {}, {}", 
                //     current_state[(0,0)], current_state[(1,0)], current_state[(2,0)]);
                // println!("Target lengths: {}, {}, {}", 
                //     length_ref[0], length_ref[1], length_ref[2]);

                // Calculate position error
                let mut errors = vec![0.0, 0.0, 0.0];
                for (i, state) in current_state.iter().enumerate() {
                    if i % 2 != 0 {
                        continue;
                    }
                    errors[i / 2] = (state - length_ref[i / 2]).abs();
		            // print!("{}, ", errors[i / 2]);
                }
		        // println!();

                // Move to next vertex if position error is small enough
                if (errors.iter().all(|&e| e < 0.95) && tick.elapsed().unwrap() > move_duration) || (errors.iter().all(|&e| e < 1.35) && tick.elapsed().unwrap() > Duration::from_secs(2)) || tick.elapsed().unwrap() > Duration::from_secs(3) {
                    tick = std::time::SystemTime::now();
                    break;
                }

                // Sleep to maintain control frequency
                let elapsed = start_time.elapsed();
                let sleep_duration = if elapsed < Duration::from_millis(1) {
                    Duration::from_millis(1) - elapsed
                } else {
                    Duration::from_millis(0)
                };
                thread::sleep(sleep_duration);
            }
        }
    }
    println!("Circle test completed successfully");
    Ok(())
}


// Function to run a circle test trajectory using MPC
fn run_reach(
    can_comm: &mut can_comm_mod::CanComm,
    sensor: &mut sensor_mod::Sensors,
    koopman: &mut EDMDKoopmanTrainer,
    mpc: &mut MPC,
) -> Result<(), Box<dyn std::error::Error>> {
    remove_file("log.txt").ok(); // Remove log file if it exists
    let mut log_file = OpenOptions::new()
        .create(true)
        .append(true)
        .open("log.txt")?;
    
    let file_pos = File::open("trajectory_position.csv")?;
    let mut rdr = ReaderBuilder::new()
              .has_headers(false)
               .from_reader(BufReader::new(file_pos));

    let mut trajectory_rows: Vec<Vec<f32>> = Vec::new();
        for result in rdr.records() {
                let record = result?;
                if record.len() >= 3 {
                    let x: f32 = record[0].parse()?;
                    let y: f32 = record[1].parse()?;
                    let z: f32 = record[2].parse()?;
                    trajectory_rows.push(vec![x, y, z]);
                }
            }

    println!("Running reachable workspace test...");
    //writeln!(&mut log_file, "Running reachable workspace test...")?;


    // Load Koopman model
    koopman::load_or_train_model(koopman, "model.txt").expect("Failure Loading Model...");
    let model = koopman::KoopmanModel::from_trainer(&koopman).unwrap();


    for targets_to_be_processed in trajectory_rows.iter() {
        println!("Reading from csv file: {}, {}, {}", targets_to_be_processed[0], targets_to_be_processed[1], targets_to_be_processed[2]);
        //writeln!(&mut log_file, "Reading from csv file: {}, {}, {}", targets_to_be_processed[0], targets_to_be_processed[1], targets_to_be_processed[2])?;

        // Calculate target lengths using inverse kinematics
        let length_ref = libs::mpcr_kinematic(targets_to_be_processed.clone());
        let initial_guess = libs::mpcr_kinematic(targets_to_be_processed.clone());
        let length_ref = optimize_nn(&initial_guess, &targets_to_be_processed);
        println!("Target Lengths: {:?}", length_ref);
        let x_ref = arr1(&[length_ref[0], 0.0, length_ref[1], 0.0, length_ref[2], 0.0]);
        mpc.update_target(x_ref);

        // Control loop to reach target position
        loop {
            let start_time = Instant::now();

            // Update sensor data
            can_comm.receive_handle()?;
            sensor.update_data(&can_comm);

            // Calculate control inputs using MPC
            let current_state = sensor.get_kalman_state();
            let u = mpc.solve(&model, &current_state.column(0).to_owned());
            sensor.update_control(u);
            sensor.exec_control();

            // Calculate position error
            let mut length_errors = vec![0.0, 0.0, 0.0];
            let mut omega = vec![0.0, 0.0, 0.0];
            let mut current_length = vec![0.0, 0.0, 0.0];
            println!("\nTarget Length: {:?}", length_ref);

            for (i, state) in current_state.iter().enumerate() {
                if i % 2 != 0 {
                    // println!("Current omega: {}, ", state);
                    //writeln!(&mut log_file, "Current omega: {}, ", state)?;
                    omega[(i-1)/2] = state.abs();
                }
                else{
                    // println!("Length error: {}, ", state - length_ref[i / 2]);
                    // //writeln!(&mut log_file, "Length error: {}, ", state - length_ref[i / 2])?;
                    current_length[i / 2] = *state;
                    length_errors[i / 2] = (state - length_ref[i / 2]).abs();
                }
            }
            println!("length error {}, {}, {}", length_errors[0], length_errors[1], length_errors[2]);

            // Move to next vertex if position error is small enough
            if length_errors.iter().all(|&e| e < 0.5) {
                println!("Reached target position with acceptable length errors.");
                println!("Current Lengths: {:?}", current_length);
                writeln!(&mut log_file, "{:?}\n", current_length)?;
                //writeln!(&mut log_file, "Reached target position with acceptable length errors.")?;
                break;
            }
            else if omega.iter().all(|&e| e < 0.0001) {
                println!("Reached target position with acceptable omega values.");
                println!("Current Lengths: {:?}", current_length);
                writeln!(&mut log_file, "{:?}\n", current_length)?;
                //writeln!(&mut log_file, "Reached target position with acceptable omega values.")?;
                break;
            }

                // Sleep to maintain control frequency
            let elapsed = start_time.elapsed();
            let sleep_duration = if elapsed < Duration::from_micros(800) {
                Duration::from_micros(800) - elapsed
            } else {
                Duration::from_millis(0)
            };
            thread::sleep(sleep_duration);
        }
    }

    println!("Reachable workspace test completed successfully");
    Ok(())
}

// Function to run a circle test trajectory using MPC
// TODO: 這裏的控制器改成用 MPC 控制，對比 MPC 和 PID 的控制效果
// TODO: 流程: 1. 用 matlab 導出平面圖 的 邊緣點; 2. 將旁邊點對應長度 導出; 3. 用 MPC 控制器控制到每個點
pub fn run_reach_with_length(
    can_comm: &mut can_comm_mod::CanComm,
    sensor: &mut sensor_mod::Sensors,
    koopman: &mut EDMDKoopmanTrainer,
    mpc: &mut MPC,
) -> Result<(), Box<dyn std::error::Error>> {
    remove_file("logs/log.txt").ok(); // Remove log file if it exists
    remove_file("logs/length_log.txt").ok(); // Remove output file if it exists
    remove_file("logs/err_log.txt").ok(); // Remove output file if it exists
    let mut log_file = OpenOptions::new()
        .create(true)
        .append(true)
        .open("logs/log.txt")?;
    let mut log_file_length = OpenOptions::new()
        .create(true)
        .append(true)
        .open("logs/length_log.txt")?;
    let mut log_file_err = OpenOptions::new()
        .create(true)
        .append(true)
        .open("logs/err_log.txt")?;

    
    // read in the trajectory length file
    // let file_pos = File::open("trajectory_length.csv")?;
    let file_pos = File::open("out_length.csv~")?;
    //let file_pos = File::open("out_length_bottom.csv")?;
    let mut rdr = ReaderBuilder::new()
              .has_headers(false)
               .from_reader(BufReader::new(file_pos));

    let mut trajectory_rows: Vec<Vec<f32>> = Vec::new();
        for result in rdr.records() {
                let record = result?;
                if record.len() >= 6 {
                    let l11: f32 = record[0].parse()?;
                    let l12: f32 = record[1].parse()?;
                    let l13: f32 = record[2].parse()?;
                    let l21: f32 = record[3].parse()?;
                    let l22: f32 = record[4].parse()?;
                    let l23: f32 = record[5].parse()?;
                    trajectory_rows.push(vec![l11, l12, l13, l21, l22, l23]);
                }
            }

    println!("Running reachable workspace test...");
    //writeln!(&mut log_file, "Running reachable workspace test...")?;
    
    //for n in 1..=1500{
    //    can_comm.receive_handle()?;
    //    sensor.update_data(&can_comm);
    //    sensor.update_target(1, 102.0);
    //    sensor.update_target(2, 58.0);
    //    sensor.update_target(3, 58.0);
    //    sensor.update_pid_control();
    //    sensor.exec_control();
    //   thread::sleep(Duration::from_millis(1));
    //}
    

    // Load Koopman model
    koopman::load_or_train_model(koopman, "model.txt").expect("Failure Loading Model...");
    let model = koopman::KoopmanModel::from_trainer(&koopman).unwrap();


    for targets_to_be_processed in trajectory_rows.iter() {
        let mut cnt = 0;
        //println!("Reading from csv file: {}, {}, {}", targets_to_be_processed[0], targets_to_be_processed[1], targets_to_be_processed[2]);
        println!("Reading from csv file: {}, {}, {}, {}, {}, {}", targets_to_be_processed[0], targets_to_be_processed[1], targets_to_be_processed[2],targets_to_be_processed[3],targets_to_be_processed[4],targets_to_be_processed[5]);
        //writeln!(&mut log_file, "Reading from csv file: {}, {}, {}", targets_to_be_processed[0], targets_to_be_processed[1], targets_to_be_processed[2])?;

        // Calculate target lengths using inverse kinematics
        // let length_ref = libs::mpcr_kinematic(targets_to_be_processed.clone());
        let length_ref = targets_to_be_processed.clone();

        //let initial_guess = libs::mpcr_kinematic(targets_to_be_processed.clone());
        //let length_ref = optimize_nn(&initial_guess, &targets_to_be_processed);
        let x_ref = arr1(&[length_ref[0], 0.0, length_ref[1], 0.0, length_ref[2], 0.0]);
        mpc.update_target(x_ref);

        //sensor.update_target(1, length_ref[0]);
        //sensor.update_target(2, length_ref[1]);
        //sensor.update_target(3, length_ref[2]);

        // Control loop to reach target position
        loop {
            let start_time = Instant::now();
            cnt += 1;

	    if can_comm.check_can_ids() {
		println!("Second Module is detected");
		open_central_two_way_valve();
	    }            
	    
	    // Update sensor data
            can_comm.receive_handle()?;
            sensor.update_data(&can_comm);

            // Calculate control inputs using MPC
	    let current_state_bottom = sensor.get_kalman_state();
            //let current_state = sensor.get_err();
            println!("Current state of the bottom module: {:?}", current_state_bottom);
            let u = mpc.solve(&model, &current_state_bottom.column(0).to_owned());
            sensor.update_control(u);
            //sensor.update_pid_control();
            sensor.exec_control();

	    can_comm.transmit_handle(board_tar::new(length_ref[3], length_ref[4],length_ref[5]))?;
            let current_state = sensor.get_current_lengths2();
            
	    // Calculate position error
            let mut length_errors = vec![0.0, 0.0, 0.0,0.0,0.0,0.0];
            // let mut omega = vec![0.0, 0.0, 0.0];
            let mut current_length = vec![0.0, 0.0, 0.0,0.0,0.0,0.0];
            // println!("\nTarget Length: {:?}", length_ref);

            //for (i, state) in current_state.iter().enumerate() {
	//	if i % 2 == 0{
        //        println!("Length error: {}, ", state - length_ref[i/2]);
        //        // writeln!(&mut log_file, "Length error: {}, ", state - length_ref[i/2])?;
        //        current_length[i/2] = *state;
        //        length_errors[i/2] = (state - length_ref[i/2]).abs();
        //    	}
	//    }
	    for (i, state) in current_state.iter().enumerate() {
                println!("Length error: {}, ", state - length_ref[i]);
                // writeln!(&mut log_file, "Length error: {}, ", state - length_ref[i])?;
                current_length[i] = *state;
                length_errors[i] = (state - length_ref[i]).abs();
		}

            // Move to next vertex if position error is small enough
            if cnt > 500 {
                
                println!("Reached target position with acceptable length errors.");
                println!("Current Lengths: {:?}", current_length);
                writeln!(&mut log_file, "{:?}", current_length)?;
                writeln!(&mut log_file_length, "{:?}", current_length)?;
                writeln!(&mut log_file_err, "{:?}", length_errors)?;
                cnt = 0;
                //writeln!(&mut log_file, "Reached target position with acceptable length errors.")?;
                break;
            }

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
    }

    println!("Reachable workspace test completed successfully");
    Ok(())
}

// Function to run a demonstration with PID control
pub fn run_demo(
    can_comm: &mut can_comm_mod::CanComm,
    sensor: &mut sensor_mod::Sensors,
    koopman: &mut EDMDKoopmanTrainer,
    mpc: &mut MPC,
) -> Result<(), Box<dyn std::error::Error>> {
    println!("Running circle demo with PID control...");

    // Generate circle vertices with larger radius
    let vertices = generate_circle([0.0, 0.0, 110.0], 30.0, 60);

    // Load Koopman model
    koopman::load_or_train_model(koopman, "model.txt").unwrap();
    let model = koopman::KoopmanModel::from_trainer(&koopman).unwrap();

    // Run for 3 cycles
    for cycle in 0..3 {
        println!("Cycle {}/3", cycle + 1);

        // Visit each vertex in the circle
        for (i, vertex) in vertices.iter().enumerate() {
            // Calculate optimized actuator lengths
            let initial_guess = libs::mpcr_kinematic(vertex.to_vec());
            let length_ref = optimize_nn(&initial_guess, &(vertex.to_vec()));

            // Update MPC reference state
            let x_ref = arr1(&[length_ref[0], 0.0, length_ref[1], 0.0, length_ref[2], 0.0]);
            mpc.update_target(x_ref);

            // Print vertex info
            print!("Vertex {}/{}: ", i + 1, vertices.len());
            for length in &length_ref {
                // print!("length_ref: {}, ", length);
            }
            println!();

            // Send target to hardware
            let tar = board_tar::new(length_ref[0], length_ref[1], length_ref[2]);
            can_comm.transmit_handle(tar)?;

            // Wait for position to be reached
            thread::sleep(Duration::from_millis(1000));
            can_comm.receive_handle()?;
        }
    }

    println!("Demo completed successfully");
    Ok(())
}

use std::process::Command;

pub fn run_ford(
    can_comm: &mut can_comm_mod::CanComm,
    sensor: &mut sensor_mod::Sensors,
    koopman: &mut EDMDKoopmanTrainer,
    mpc: &mut MPC,
) -> Result<(), Box<dyn std::error::Error>> {
    let steps = 250000 as f32;
    let mut cnt = 0 as f32;
    //let mut count = 0;
    while (true) {
        let theta = 2.0 * PI * cnt / steps;
        cnt += 1.0;
        let theta2 = theta + 2.0 * PI / 3.0f32;
        let theta3 = theta + 4.0 * PI / 3.0f32;
        let pwm1 = theta.sin() * 100.0;
        let pwm2 = theta2.sin() * 100.0;
        let pwm3 = theta3.sin() * 100.0;
        sensor.update_control(arr1(&[pwm1 - 10.0f32, pwm2 - 10.0f32, pwm3 - 10.0f32]));
        sensor.exec_control();
        // TODO: use the fit function pwm->lengt9h
        can_comm.transmit_handle(board_tar::new(pwm1 - 10.0f32, pwm2 - 10.0f32, pwm3 - 10.0f32))?;
        ///////////
        // count += 1;
        // if count % 100 == 0 {
        //     if let Ok(id) = can_comm.read_frame_id() {
        //         if id == 0x200 {
        //             println!("Received ID 0x200, setting GPIO 39...");
        //             Command::new("sh")
        //                 .arg("-c")
        //                 .arg("echo 39 > /sys/class/gpio/export && echo out > /sys/class/gpio/gpio39/direction && echo 1 > /sys/class/gpio/gpio39/value")
        //             .status()?;
        //         }
        //     }
        // }   
    }
    Ok(())
}
