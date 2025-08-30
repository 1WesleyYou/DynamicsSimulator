use nalgebra::{DMatrix, DVector};
use std::{fs, io, path::Path};

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn it_works() {
        let result = add(2, 2);
        assert_eq!(result, 4);
    }
}

/// Basic API functions for actuator control.
const PWM_1: u32 = 0;
const PWM_2: u32 = 1;
const PWM_3: u32 = 4;

const GPIO_1: u16 = 40;
const GPIO_2: u16 = 45;
const GPIO_3: u16 = 133;
const GPIO_B12: u16 = 39;

fn set_boardwise_gpio(gpio: u16) -> io::Result<()> {
    let gpio_path = format!("/sys/class/gpio/gpio{}/value", gpio);
    fs::write(gpio_path, 1.to_string().as_bytes())?;
    Ok(())
}

/// Set PWM duty cycle by writing to sysfs (typical on Linux-based embedded systems).
fn set_pwm_duty_cycle(pwmchip: u32, gpio: u16, duty_cycle_pct: f64) -> io::Result<()> {
    let period_ns = 25_000_000;
    let gpio_path = format!("/sys/class/gpio/gpio{}/value", gpio);
    let air = 0;
    let vac = 1;
    if duty_cycle_pct >= 0.0 {
        fs::write(gpio_path, air.to_string().as_bytes())?;
    } else {
        fs::write(gpio_path, vac.to_string().as_bytes())?;
    }
    let duty_cycle_ns =
        ((duty_cycle_pct.abs().clamp(0.0, 100.0) / 100.0) * (period_ns as f64)) as u32;
    let base_path = format!("/sys/class/pwm/pwmchip{}/", pwmchip);
    let pwm_path = format!("{}pwm0/", base_path);
    if !Path::new(&pwm_path).exists() {
        eprintln!("PWM path not found: {}", pwm_path);
        return Err(io::Error::new(
            io::ErrorKind::NotFound,
            "PWM path not found",
        ));
    }
    // println!("Setting PWM duty cycle for chip {}, pump out (GPIO) {}: {:.2}%", pwmchip, duty_cycle_pct >= 0.0, duty_cycle_ns);
    fs::write(
        format!("{}duty_cycle", pwm_path),
        duty_cycle_ns.to_string().as_bytes(),
    )?;
    if cfg!(debug_assertions) {
        // println!("PWM chip {}, channel pwm0 duty cycle set.", pwmchip);
        // println!(
        //     "Duty Cycle: {:.2}%, Duty Cycle in ns: {} ns",
        //     duty_cycle_pct, duty_cycle_ns
        // );
    }
    Ok(())
}


/// Convenience functions to turn off or reset all actuators.
pub fn close_all_two_way() {
    set_pwm_duty_cycle(PWM_1, GPIO_1, 0.0).unwrap();
    set_pwm_duty_cycle(PWM_2, GPIO_2, 0.0).unwrap();
    set_pwm_duty_cycle(PWM_3, GPIO_3, 0.0).unwrap();
}

pub fn reset_all() {
    println!("Resetting all actuators to 100% duty cycle.");
    set_pwm_duty_cycle(PWM_1, GPIO_1, 100.0).unwrap();
    set_pwm_duty_cycle(PWM_2, GPIO_2, 100.0).unwrap();
    set_pwm_duty_cycle(PWM_3, GPIO_3, 100.0).unwrap();
}

pub fn open_central_two_way_valve(){
	let gpio_path = format!("/sys/class/gpio/gpio39/value");
	let connect = 1;
        fs::write(gpio_path, connect.to_string().as_bytes());
}

/// -------------------------------------------------------
/// Sensor Module (without Koopman operator components)
/// -------------------------------------------------------
/// This module manages sensor data, Kalman filtering, and PID control.
pub mod sensor_mod {
    extern crate libs;
    use crate::{set_pwm_duty_cycle, KalmanFilter, GPIO_1, GPIO_2, GPIO_3, PWM_1, PWM_2, PWM_3};
    use can_comm_lib::can_comm_mod::CanComm;
    use libs::common::board_tar;
    use libs::mag_length;
    use nalgebra::DVector;
    use pid::Pid;

    /// Simple structure to hold actuator output values.
    pub struct Output {
        pub m1: f32,
        pub m2: f32,
        pub m3: f32,
    }

    impl Output {
        pub fn new() -> Output {
            Output {
                m1: 0.0,
                m2: 0.0,
                m3: 0.0,
            }
        }
    }

    struct Calibration {
        pub mag1: f32,
        pub mag2: f32,
        pub mag3: f32,
        pub yaw: f32,
        pub pitch: f32,
        pub roll: f32,
    }

    //use first set of data points to calibrate
    impl Calibration {
        pub fn new(can_pack: &CanComm) -> Self {
            println!("Calibration data: ");
            println!(
                "mag1: {}, mag2: {}, mag3: {}",
                can_pack.mag1(),
                can_pack.mag2(),
                can_pack.mag3()
            );
            println!(
                "yaw: {}, pitch: {}, roll: {}",
                can_pack.yaw(),
                can_pack.pitch(),
                can_pack.roll()
            );
            // pause
            std::thread::sleep(std::time::Duration::from_secs(1));
            Calibration {
                mag1: can_pack.mag1(),
                mag2: can_pack.mag2(),
                mag3: can_pack.mag3(),
                yaw: can_pack.yaw(),
                pitch: can_pack.pitch(),
                roll: can_pack.roll(),
            }
        }
    }

    /// BoardSensor encapsulates sensor readings, Kalman filtering, and PID controllers.
    pub struct BoardSensor {
        pub mag1: Pid<f32>,
        pub mag2: Pid<f32>,
        pub mag3: Pid<f32>,
        pub mag1_ref: f32,
        pub mag2_ref: f32,
        pub mag3_ref: f32,
        pub yaw: f32,
        pub pitch: f32,
        pub roll: f32,
        pub out: Output,
        pub tar: board_tar,
        pub kalman_filter: KalmanFilter,
        calibration: Calibration,
    }

    impl BoardSensor {
        pub fn new(
            mag1_: Pid<f32>,
            mag2_: Pid<f32>,
            mag3_: Pid<f32>,
            can_pack: &CanComm,
        ) -> BoardSensor {
            BoardSensor {
                mag1: mag1_,
                mag2: mag2_,
                mag3: mag3_,
                mag1_ref: 0.0,
                mag2_ref: 0.0,
                mag3_ref: 0.0,
                yaw: 0.0,
                pitch: 0.0,
                roll: 0.0,
                out: Output::new(),
                tar: board_tar::new(104.86_f32, 104.86_f32, 104.86_f32),
                kalman_filter: KalmanFilter::new(3, 0.01),
                calibration: Calibration::new(can_pack),
            }
        }
    }

    /// Sensors module manages overall sensor updates, Kalman filtering, and PID control.
    pub struct Sensors {
        pub board1_sensor: BoardSensor,
        pub board2_sensor: BoardSensor,
    }

    impl Sensors {
        pub fn new(board: BoardSensor, can_comm: &CanComm) -> Sensors {
            Sensors {
                board1_sensor: board,
                board2_sensor: BoardSensor::new(   /// upper board use its own pid
                    Pid::new(0.1, 0.01),
                    Pid::new(0.1, 0.01),
                    Pid::new(0.1, 0.01),
                    can_comm, // Default calibration for the second board
                ),
            }
        }

        /// Update sensor data using the provided CAN packet.
        pub fn update_data(&mut self, can_pack: &CanComm) {
            let mag1_angle = mag_length::length_from_angle(
                can_pack.mag1() - self.board1_sensor.calibration.mag1,
            );
            let mag2_angle = mag_length::length_from_angle(
                can_pack.mag2() - self.board1_sensor.calibration.mag2,
            );
            let mag3_angle = mag_length::length_from_angle(
                can_pack.mag3() - self.board1_sensor.calibration.mag3,
            );
            let mag21_angle = mag_length::length_from_angle(
                can_pack.mag21() 
            );
            let mag22_angle = mag_length::length_from_angle(
                can_pack.mag22()
            );
            let mag23_angle = mag_length::length_from_angle(
                can_pack.mag23() 
            );

            let measurement1 = DVector::from_vec(vec![mag1_angle, mag2_angle, mag3_angle]);
            let measurement2 = DVector::from_vec(vec![mag21_angle, mag22_angle, mag23_angle]);

            self.board1_sensor.yaw = can_pack.yaw() - self.board1_sensor.calibration.yaw;
            self.board1_sensor.pitch = can_pack.pitch() - self.board1_sensor.calibration.pitch;
            self.board1_sensor.roll = can_pack.roll() - self.board1_sensor.calibration.roll;

            self.board1_sensor.kalman_filter.predict();
            self.board1_sensor.kalman_filter.update(&measurement1);
            self.board2_sensor.kalman_filter.predict();
            self.board2_sensor.kalman_filter.update(&measurement2);

            let filtered_angles = self.board1_sensor.kalman_filter.get_angles();
            self.board1_sensor.mag1_ref = filtered_angles[0];
            self.board1_sensor.mag2_ref = filtered_angles[1];
            self.board1_sensor.mag3_ref = filtered_angles[2];

            let filtered_angles2 = self.board2_sensor.kalman_filter.get_angles();
            self.board2_sensor.mag1_ref = filtered_angles2[0];
            self.board2_sensor.mag2_ref = filtered_angles2[1];
            self.board2_sensor.mag3_ref = filtered_angles2[2];

            if cfg!(debug_assertions) {
                println!(
                    "Raw Lengths: mag1: {}, mag2: {}, mag3: {}",
                    mag1_angle, mag2_angle, mag3_angle
                );
                println!(
                    "Filtered Lengths: mag1: {}, mag2: {}, mag3: {}",
                    self.board1_sensor.mag1_ref,
                    self.board1_sensor.mag2_ref,
                    self.board1_sensor.mag3_ref
                );
                println!(
                    "Yaw: {}, Pitch: {}, Roll: {}",
                    self.board1_sensor.yaw, self.board1_sensor.pitch, self.board1_sensor.roll
                );
                // using mpcr_orientation to calculate the orientation
                // mag_ref in to vec![mag1_ref, mag2_ref, mag3_ref]
                let end_point_orientation = libs::mpcr_orientation(
                    vec![
                        self.board1_sensor.roll,
                        self.board1_sensor.pitch,
                        self.board1_sensor.yaw,
                    ],
                    (self.board1_sensor.mag1_ref
                        + self.board1_sensor.mag2_ref
                        + self.board1_sensor.mag3_ref)
                        / 3.0,
                );
                println!(
                    "Orientation: x: {}, y: {}, z: {}",
                    end_point_orientation[0], end_point_orientation[1], end_point_orientation[2]
                );

                // using mpcr_forward to calculate the actuator end point
                let end_point = libs::nn::mpcr_forward(vec![
                    self.board1_sensor.mag1_ref,
                    self.board1_sensor.mag2_ref,
                    self.board1_sensor.mag3_ref,
                ]);
                println!(
                    "End Point: x: {}, y: {}, z: {}",
                    end_point[0], end_point[1], end_point[2]
                );
            }
        }

        /// Retrieve the current Kalman-filtered state as a 6x1 array.
        pub fn get_kalman_state(&self) -> ndarray::Array2<f32> {
            ndarray::Array2::from_shape_fn((6, 1), |(i, _)| {
                let state = &self.board1_sensor.kalman_filter.state;
                match i {
                    0 => state[0] as f32,
                    1 => state[1] as f32,
                    2 => state[2] as f32,
                    3 => state[3] as f32,
                    4 => state[4] as f32,
                    5 => state[5] as f32,
                    _ => 0.0,
                }
            })
        }

        pub fn get_err(&self) -> ndarray::Array2<f32> {
            let current = [
                self.board1_sensor.mag1_ref,
                self.board1_sensor.mag2_ref,
                self.board1_sensor.mag3_ref,
            ];
            let target = [
                self.board1_sensor.tar.m1,
                self.board1_sensor.tar.m2,
                self.board1_sensor.tar.m3,
            ];
            println!(
                "Current: m1 = {}, m2 = {}, m3 = {}",
                current[0], current[1], current[2]
            );
            return ndarray::Array2::from_shape_fn((3, 1), |(i, _)| match i {
                0 => current[0],
                1 => current[1],
                2 => current[2],
                _ => 0.0,
            });
        }

        /// Report Roll, Pitch, and Yaw angles.
        pub fn get_rpy(&self) -> Vec<f32> {
            vec![
                self.board1_sensor.roll.to_radians(),
                self.board1_sensor.pitch.to_radians(),
                self.board1_sensor.yaw.to_radians(),
            ]
        }

        /// Get the current input as a 3x1 array.
        fn get_current_input(&self) -> ndarray::Array2<f32> {
            ndarray::Array2::from_shape_fn((3, 1), |(i, _)| match i {
                0 => self.board1_sensor.out.m1 as f32,
                1 => self.board1_sensor.out.m2 as f32,
                2 => self.board1_sensor.out.m3 as f32,
                _ => 0.0,
            })
        }

        pub fn get_current_lengths(&self) -> Vec<f32> {
            vec![
                self.board1_sensor.mag1_ref,
                self.board1_sensor.mag2_ref,
                self.board1_sensor.mag3_ref,
            ]
        }

        pub fn get_current_lengths2(&self) -> Vec<f32> {
            vec![
                self.board1_sensor.mag1_ref,
                self.board1_sensor.mag2_ref,
                self.board1_sensor.mag3_ref,
                self.board2_sensor.mag1_ref,
                self.board2_sensor.mag2_ref,
                self.board2_sensor.mag3_ref,
            ]
        }

        /// Update the PID control outputs using the current sensor readings.
        pub fn update_pid_control(&mut self) {
            self.board1_sensor.mag1.setpoint(self.board1_sensor.tar.m1);
            self.board1_sensor.mag2.setpoint(self.board1_sensor.tar.m2);
            self.board1_sensor.mag3.setpoint(self.board1_sensor.tar.m3);
            
            // output the error here
            // println!(
            //     "PID Control errors: m1 = {}, m2 = {}, m3 = {}",
            //    self.board1_sensor.tar.m1 - self.board1_sensor.mag1_ref,
            //   self.board1_sensor.tar.m2 - self.board1_sensor.mag2_ref,
            //  self.board1_sensor.tar.m3 - self.board1_sensor.mag3_ref
            // );
            let fdb1 = self
                .board1_sensor
                .mag1
                .next_control_output(self.board1_sensor.mag1_ref);
            let fdb2 = self
                .board1_sensor
                .mag2
                .next_control_output(self.board1_sensor.mag2_ref);
            let fdb3 = self
                .board1_sensor
                .mag3
                .next_control_output(self.board1_sensor.mag3_ref);
            self.board1_sensor.out.m1 = fdb1.output;
            self.board1_sensor.out.m2 = fdb2.output;
            self.board1_sensor.out.m3 = fdb3.output;
            // Print the PID control outputs for debugging
            // println!(
            //     "PID Control Outputs: m1 = {}, m2 = {}, m3 = {}",
            //     self.board1_sensor.out.m1, self.board1_sensor.out.m2, self.board1_sensor.out.m3
            // );
            // println!(
            //                 "PID Status:\n\
            //                 Target -> m1: {:.2}, m2: {:.2}, m3: {:.2}\n\
            //                 Current -> m1: {:.2}, m2: {:.2}, m3: {:.2}\n\
            //                 Error -> m1: {:.2}, m2: {:.2}, m3: {:.2}\n\
            //                 Control Outputs -> m1: {:.6}, m2: {:.6}, m3: {:.6}",
            //                 self.board1_sensor.tar.m1,
            //                 self.board1_sensor.tar.m2,
            //                 self.board1_sensor.tar.m3,
            //                 self.board1_sensor.mag1_ref,
            //                 self.board1_sensor.mag2_ref,
            //                 self.board1_sensor.mag3_ref,
            //                 self.board1_sensor.tar.m1 - self.board1_sensor.mag1_ref,
            //                 self.board1_sensor.tar.m2 - self.board1_sensor.mag2_ref,
            //                 self.board1_sensor.tar.m3 - self.board1_sensor.mag3_ref,
            //                 self.board1_sensor.out.m1,
            //                 self.board1_sensor.out.m2,
            //                 self.board1_sensor.out.m3
            //             );
            if cfg!(debug_assertions) {
                // println!(
                //     "PID Control Outputs: m1 = {}, m2 = {}, m3 = {}",
                //     self.board1_sensor.out.m1, self.board1_sensor.out.m2, self.board1_sensor.out.m3
                // );
            }
        }
	
        /// Update the control outputs directly.
        pub fn update_control(&mut self, new_control: ndarray::Array1<f32>) {
            self.board1_sensor.out.m1 = new_control[0];
            self.board1_sensor.out.m2 = new_control[1];
            self.board1_sensor.out.m3 = new_control[2];
            // println!(
            //     "Control Updated: m1 = {}, m2 = {}, m3 = {}",
            //     self.board1_sensor.out.m1, self.board1_sensor.out.m2, self.board1_sensor.out.m3
            // );
        }

        /// Execute the control by writing PWM duty cycles.
        pub fn exec_control(&self) {
            // print the output pwm duty cycles
            // println!(
            //    "Executing Control: m1 = {}, m2 = {}, m3 = {}",
            //    self.board1_sensor.out.m1, self.board1_sensor.out.m2, self.board1_sensor.out.m3
            // );
            set_pwm_duty_cycle(PWM_1, GPIO_1, self.board1_sensor.out.m1 as f64).unwrap();
            set_pwm_duty_cycle(PWM_2, GPIO_2, self.board1_sensor.out.m2 as f64).unwrap();
            set_pwm_duty_cycle(PWM_3, GPIO_3, self.board1_sensor.out.m3 as f64).unwrap();
        }

        /// Update the target for a specific actuator.
        pub fn update_target(&mut self, choice: i32, value: f32) {
            match choice {
                1 => self.board1_sensor.tar.m1 = value,
                2 => self.board1_sensor.tar.m2 = value,
                3 => self.board1_sensor.tar.m3 = value,
                _ => {}
            }
        }

        /// Report the absolute error for a specific actuator.
        pub fn report_error(&self, choice: i32) -> f32 {
            match choice {
                1 => (self.board1_sensor.tar.m1 - self.board1_sensor.mag1_ref).abs(),
                2 => (self.board1_sensor.tar.m2 - self.board1_sensor.mag2_ref).abs(),
                3 => (self.board1_sensor.tar.m3 - self.board1_sensor.mag3_ref).abs(),
                _ => 0.0,
            }
        }

        /// Print error values.
        pub fn print_error(&self) {
            println!(
                "Error: m1 = {}, m2 = {}, m3 = {}",
                self.report_error(1),
                self.report_error(2),
                self.report_error(3)
            );
        }

        /// Print target values.
        pub fn print_target(&self) {
            println!(
                "Target: m1 = {}, m2 = {}, m3 = {}",
                self.board1_sensor.tar.m1, self.board1_sensor.tar.m2, self.board1_sensor.tar.m3
            );
        }
    }
}

/// Kalman Filter for state estimation.
pub struct KalmanFilter {
    pub state: DVector<f32>,         // The state vector [angle, velocity, ...]
    pub covariance: DMatrix<f32>,    // Covariance matrix
    pub transition: DMatrix<f32>,    // State transition matrix
    pub observation: DMatrix<f32>,   // Observation matrix
    pub process_noise: DMatrix<f32>, // Process noise covariance
    pub measurement_noise: DMatrix<f32>, // Measurement noise covariance
}

impl KalmanFilter {
    pub fn new(num_encoders: usize, delta_t: f32) -> Self {
        let state_dim = 2 * num_encoders; // [angle, velocity] for each encoder
        let measurement_dim = num_encoders; // Only angles are measured

        let mut transition = DMatrix::identity(state_dim, state_dim);
        for i in 0..num_encoders {
            transition[(2 * i, 2 * i + 1)] = delta_t;
        }

        let mut observation = DMatrix::zeros(measurement_dim, state_dim);
        for i in 0..num_encoders {
            observation[(i, 2 * i)] = 1.0;
        }

        KalmanFilter {
            state: DVector::zeros(state_dim),
            covariance: DMatrix::identity(state_dim, state_dim),
            transition,
            observation,
            process_noise: DMatrix::identity(state_dim, state_dim) * 0.01,
            measurement_noise: DMatrix::identity(measurement_dim, measurement_dim) * 0.1,
        }
    }

    pub fn predict(&mut self) {
        self.state = &self.transition * &self.state;
        self.covariance =
            &self.transition * &self.covariance * self.transition.transpose() + &self.process_noise;
    }

    pub fn update(&mut self, measurement: &DVector<f32>) {
        let y = measurement - &self.observation * &self.state;
        let s = &self.observation * &self.covariance * self.observation.transpose()
            + &self.measurement_noise;
        let k = &self.covariance * self.observation.transpose() * s.try_inverse().unwrap();
        self.state = &self.state + &k * y;
        self.covariance = (&DMatrix::identity(self.state.len(), self.state.len())
            - k * &self.observation)
            * &self.covariance;
    }

    pub fn get_angles(&self) -> Vec<f32> {
        self.state.iter().step_by(2).copied().collect()
    }

    pub fn get_omega(&self) -> Vec<f32> {
        self.state.iter().skip(1).step_by(2).copied().collect()
    }
}
