#include <MPU6050_Driver.h>

#define SDA 6
#define SCL 7

#define IN1_PIN 20
#define IN2_PIN 8
#define IN3_PIN 9
#define IN4_PIN 10
//IN2 & IN3 = Forwards (if pitch is negative)
//IN1 & IN4 = Backwards (if pitch is positive)

#define MIN_DUTY 92

#define ENA_PIN 3
#define ENB_PIN 2

#define TARGET_ANGLE 0
#define MAX_ANGLE 55 //Shutdown angle to prevent

//Structs to utilize custom MPU_6050 library
struct IMU imu;
struct Offset offset;
struct Attitude attitude;

//All relevant variables for PID control can be called by function in a single struct
struct PID {
  float KP = 0, KI = 0, KD = 0;
  
  float error;
  float last_error;
  float error_sum = 0;

  float output = 0;
};

struct PID pid; //Initialize PID struct to access control data globally

unsigned long current_time;
unsigned long last_time;
float dt;

// put function declarations here:
void drive_forward (float duty); //Use to adjust when pitch is positive
void drive_backwards (float duty); //Use to adjust when pitch is negatibe
void motor_shutdown (void);
void PID_control (PID &controller, Attitude &orientation, float dt);

void setup() {
  // put your setup code here, to run once:
  analogWriteResolution(8);
  analogWriteFrequency(1000);

  //Set GPIO pins to output to drive motors
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);
  pinMode(ENA_PIN, OUTPUT);
  pinMode(ENB_PIN, OUTPUT);

  Wire.begin(SDA, SCL); //Initialize I2C as controller
  Serial.begin(115200);

  uint8_t wake_cmd = WAKE_CMD; 
  write_byte(MAIN_REGISTER, WAKE_REGISTER, &wake_cmd); //Deactivate sleep mode by writing to PWR_MGMT_1 register

  offset_test(imu, offset); //Run initial baseline offset test and store

  //Seeding for accurate readings in main loop()
  if(read_IMU(imu) == 0) {
    correct_IMU(imu, offset);

    //Initial orientation calculation so starting position reflects actual orientation
    attitude.pitch = atan2(-imu.accel_x, sqrt( imu.accel_y * imu.accel_y+ imu.accel_z * imu.accel_z)) * RAD_TO_DEGREES;
    attitude.roll = atan2(imu.accel_y, imu.accel_z) * RAD_TO_DEGREES;
    attitude.yaw = 0.0; //Yaw set to zero with respect to initial position

    last_time = micros();
  }

  //Driving motors for testing
  analogWrite(ENA_PIN, MIN_DUTY);
  analogWrite(ENB_PIN, MIN_DUTY);
  
  digitalWrite(IN1_PIN, HIGH);
  digitalWrite(IN2_PIN, LOW);

  digitalWrite(IN4_PIN, HIGH);
  digitalWrite(IN3_PIN, LOW);
}

void loop() {
  
  /*
  //Only perform calculations upon successful read
  if(read_IMU(imu) == 0) {
    current_time = micros();
    dt = (current_time - last_time) / 1000000.0; //Measure dt for PID calculus and IMU data filtering
    last_time = current_time;
    correct_IMU(imu, offset);
    filter_IMU(imu, attitude, dt);

    PID_control(pid, attitude, dt);
  }
  */
}

// put function definitions here:
void drive_forward (float duty) {
  analogWrite(ENA_PIN, duty);
  analogWrite(ENB_PIN, duty);
  
  digitalWrite(IN2_PIN, HIGH);
  digitalWrite(IN1_PIN, LOW);

  digitalWrite(IN3_PIN, HIGH);
  digitalWrite(IN4_PIN, LOW);
}

void drive_backwards (float duty) {
  analogWrite(ENA_PIN, duty);
  analogWrite(ENB_PIN, duty);
  
  digitalWrite(IN1_PIN, HIGH);
  digitalWrite(IN2_PIN, LOW);

  digitalWrite(IN4_PIN, HIGH);
  digitalWrite(IN3_PIN, LOW);
}

void motor_shutdown (void) {
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  digitalWrite(IN4_PIN, LOW);
  digitalWrite(IN3_PIN, LOW);
}

void PID_control (PID &controller, Attitude &orientation, float dt) {
  controller.error = attitude.pitch;
  float absolute_error = fabs(controller.error);
  controller.error_sum += (controller.error * dt);
  
  //Check that the robot angle does't exceed maximum tilt
  if(absolute_error <= MAX_ANGLE ) {
    float proportional = controller.KP * controller.error;
    float integral = controller.KI * controller.error_sum;
    float derivative = controller.KD * (controller.error - controller.last_error) / dt;

    controller.output = (proportional + integral + derivative);
    if(controller.output > 255) {
      controller.output = 255;
    }
    else if(controller.output < -255) {
      controller.output = -255;
    }
    float duty = fabs(controller.output);

    //Deadband filter to reduce jittering around 0°
    if (duty < 10){
      duty = 0;
    }
    else{
      duty = MIN_DUTY + ((duty -10) * (255.0 - MIN_DUTY) / (255.0 - 10));
      //Next step: make motor spin in correct direction with duty cycle based on controller output.
    }
    //Front of robot pointing up. Move back to compensate.
    if(controller.output > 0) {
      drive_backwards(duty);
    }
    //Front of robot pointing down. Move forward to compensate.
    else if (controller.output < 0) {
      drive_forward(duty);
    }
  }

  else {
    motor_shutdown();
    controller.error_sum = 0;
  }

  controller.last_error = controller.error;
}