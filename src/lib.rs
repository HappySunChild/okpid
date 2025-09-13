pub struct PIDController {
	pub kp: f64,
	pub ki: f64,
	pub kd: f64,

	integral: f64,
	last_err: f64,
}
impl PIDController {
	pub fn new(kp: f64, ki: f64, kd: f64) -> Self {
		Self {
			kp,
			ki,
			kd,
			integral: 0.0,
			last_err: 0.0,
		}
	}

	pub fn set_pid(&mut self, kp: f64, ki: f64, kd: f64) {
		self.kp = kp;
		self.ki = ki;
		self.kd = kd;
	}
	pub fn get_pid(&self) -> (f64, f64, f64) {
		(self.kp, self.ki, self.kd)
	}

	pub fn reset(&mut self) {
		self.integral = 0.0;
		self.last_err = 0.0;
	}
	pub fn calculate(&mut self, current: f64, target: f64, dt: f64) -> (f64, f64, f64, f64) {
		let err = target - current;

		self.integral += err * dt;

		let proportional = self.kp * err;
		let integral = self.ki * self.integral;
		let derivative = self.kd * (err - self.last_err) / dt;

		self.last_err = err;

		(
			proportional + integral + derivative,
			proportional,
			integral,
			derivative,
		)
	}
}

#[cfg(test)]
pub mod tests {
	use crate::PIDController;

	#[test]
	pub fn create_controller() {
		let new_controller = PIDController::new(0.0, 0.0, 0.0);

		assert_eq!(new_controller.get_pid(), (0.0, 0.0, 0.0));
	}
	#[test]
	pub fn change_gains() {
		let mut new_controller = PIDController::new(0.0, 0.0, 0.0);

		assert_eq!(new_controller.get_pid(), (0.0, 0.0, 0.0));

		new_controller.set_pid(1.0, 2.0, 3.0);

		assert_eq!(new_controller.get_pid(), (1.0, 2.0, 3.0));

		new_controller.kp = 10.0;
		new_controller.ki = 20.0;
		new_controller.kd = 30.0;

		assert_eq!(new_controller.get_pid(), (10.0, 20.0, 30.0));
	}
	#[test]
	pub fn integral_error_buildup() {
		let mut new_controller = PIDController::new(0.0, 10.0, 0.0);

		assert_eq!(new_controller.integral, 0.0);

		new_controller.calculate(0.0, 3.0, 1.0);
		assert!(new_controller.integral > 0.0);

		let old_integral = new_controller.integral;
		new_controller.calculate(0.0, 3.0, 1.0);
		let new_integral = new_controller.integral;
		assert!(old_integral < new_integral);
	}
	#[test]
	pub fn changing_error_derivative() {
		let mut new_controller = PIDController::new(0.0, 0.0, 10.0);

		assert_eq!(new_controller.last_err, 0.0);

		let old_d = new_controller.calculate(0.0, 10.0, 1.0).3;
		assert_eq!(old_d, 100.0);
		assert_eq!(new_controller.last_err, 10.0);

		let new_d = new_controller.calculate(0.0, 0.0, 1.0).3;
		assert_eq!(new_d, -100.0);
		assert_eq!(new_controller.last_err, 0.0);
	}
}
