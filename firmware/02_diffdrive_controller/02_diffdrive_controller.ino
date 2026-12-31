
/*
  ESP32 Differential Drive Robot
  micro-ROS over WiFi UDP

  ROS 2 Humble
  ESP32 Arduino Core 2.0.17

  Subscriber: /cmd_vel
  Publisher:  /odom/unfiltered
*/

#include <WiFi.h>
#include <micro_ros_arduino.h>
#include <stdio.h>
#include <math.h>
#include <time.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>

#include <odometry.h>

// =================================================
// WIFI CONFIGURATION
// =================================================

char ssid[] = "Nothing ";
char password[] = "36870000";

// IMPORTANT: Enter your Ubuntu computer IP
char agent_ip[] = "10.94.235.56";

uint32_t agent_port = 8888;

// =================================================
// MOTOR PINS
// =================================================

// Left motor

const int L_FORW = 26;
const int L_BACK = 27;
const int L_enablePin = 25;

const int L_encoderPin1 = 18;
const int L_encoderPin2 = 21;

// Right motor

const int R_FORW = 33;
const int R_BACK = 32;
const int R_enablePin = 5;

const int R_encoderPin1 = 23;
const int R_encoderPin2 = 15;

#define LED_PIN 2

// =================================================
// ROBOT PARAMETERS
// =================================================

float wheel_radius = 0.02;
float wheels_y_distance_ = 0.1;

float wheel_circumference_ =
    2.0 * PI * wheel_radius;

const int tickPerRevolution_LW = 1055;
const int tickPerRevolution_RW = 1055;

const int threshold = 0;

// =================================================
// PID PARAMETERS
// =================================================

float kp_l = 1.8;
float ki_l = 5.0;
float kd_l = 0.1;

float kp_r = 2.25;
float ki_r = 5.0;
float kd_r = 0.1;

// =================================================
// PWM PARAMETERS
// =================================================

const int freq = 30000;

const int pwmChannelL = 0;
const int pwmChannelR = 1;

const int resolution = 8;

// =================================================
// MICRO-ROS VARIABLES
// =================================================

rcl_subscription_t subscriber;
rcl_publisher_t odom_publisher;

geometry_msgs__msg__Twist msg;
nav_msgs__msg__Odometry odom_msg;

rclc_executor_t executor;
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;

rcl_timer_t ControlTimer;

// =================================================
// TIME VARIABLES
// =================================================

unsigned long prev_cmd_time = 0;
unsigned long prev_odom_update = 0;

unsigned long long time_offset = 0;

bool time_synced = false;

// =================================================
// ENCODER VARIABLES
// =================================================

volatile long left_encoder_count = 0;
volatile long right_encoder_count = 0;

portMUX_TYPE encoderMux =
    portMUX_INITIALIZER_UNLOCKED;

// =================================================
// ODOMETRY
// =================================================

Odometry odometry;

// =================================================
// ERROR HANDLING
// =================================================

void error_loop()
{
    while (1)
    {
        digitalWrite(LED_PIN, !digitalRead(LED_PIN));
        delay(100);
    }
}

#define RCCHECK(fn)                         \
{                                           \
    rcl_ret_t temp_rc = fn;                 \
    if (temp_rc != RCL_RET_OK) error_loop();\
}

#define RCSOFTCHECK(fn)                     \
{                                           \
    rcl_ret_t temp_rc = fn;                 \
    (void)temp_rc;                          \
}

// =================================================
// MOTOR CONTROLLER CLASS
// =================================================

class MotorController
{
public:

    int Forward;
    int Backward;
    int Enable;

    int EncoderPinA;
    int EncoderPinB;

    int tick;
    int pwmChannel;

    float kp = 0;
    float ki = 0;
    float kd = 0;

    float rpmFilt = 0;
    float rpmPrev = 0;

    float eintegral = 0;
    float previousError = 0;

    long PreviousPosition = 0;

    unsigned long PreviousTime = 0;
    unsigned long PreviousTimeForError = 0;

    MotorController(
        int ForwardPin,
        int BackwardPin,
        int EnablePin,
        int EncoderA,
        int EncoderB,
        int ticks,
        int channel
    )
    {
        Forward = ForwardPin;
        Backward = BackwardPin;
        Enable = EnablePin;

        EncoderPinA = EncoderA;
        EncoderPinB = EncoderB;

        tick = ticks;
        pwmChannel = channel;
    }

    void begin()
    {
        pinMode(Forward, OUTPUT);
        pinMode(Backward, OUTPUT);
        pinMode(Enable, OUTPUT);

        pinMode(EncoderPinA, INPUT);
        pinMode(EncoderPinB, INPUT);

        stop();

        PreviousTime = millis();
        PreviousTimeForError = millis();
    }

    void initPID(float p, float i, float d)
    {
        kp = p;
        ki = i;
        kd = d;
    }

    float getRpm(long currentPosition)
    {
        unsigned long currentTime = millis();

        float dt =
            (currentTime - PreviousTime) / 1000.0;

        if (dt <= 0.001)
            return rpmFilt;

        float velocity =
            (currentPosition - PreviousPosition) / dt;

        float rpm =
            (velocity / tick) * 60.0;

        rpmFilt =
            0.854 * rpmFilt +
            0.0728 * rpm +
            0.0728 * rpmPrev;

        rpmPrev = rpm;

        PreviousPosition = currentPosition;
        PreviousTime = currentTime;

        return rpmFilt;
    }

    float pid(float setpoint, float feedback)
    {
        unsigned long currentTime = millis();

        float dt =
            (currentTime - PreviousTimeForError) / 1000.0;

        if (dt <= 0.001)
            return 0;

        float error = setpoint - feedback;

        eintegral += error * dt;

        eintegral =
            constrain(eintegral, -100.0, 100.0);

        float derivative =
            (error - previousError) / dt;

        float signal =
            kp * error +
            ki * eintegral +
            kd * derivative;

        previousError = error;
        PreviousTimeForError = currentTime;

        return constrain(signal, -255.0, 255.0);
    }

    void moveBase(float signal)
    {
        if (signal > 0)
        {
            digitalWrite(Forward, HIGH);
            digitalWrite(Backward, LOW);
        }
        else if (signal < 0)
        {
            digitalWrite(Forward, LOW);
            digitalWrite(Backward, HIGH);
        }
        else
        {
            stop();
            return;
        }

        int pwm = abs((int)signal);

        pwm = constrain(pwm, 0, 255);

        ledcWrite(pwmChannel, pwm);
    }

    void stop()
    {
        ledcWrite(pwmChannel, 0);

        digitalWrite(Forward, LOW);
        digitalWrite(Backward, LOW);
    }

    void resetPID()
    {
        eintegral = 0;
        previousError = 0;
    }
};

// =================================================
// MOTOR OBJECTS
// =================================================

MotorController leftWheel(
    L_FORW,
    L_BACK,
    L_enablePin,
    L_encoderPin1,
    L_encoderPin2,
    tickPerRevolution_LW,
    pwmChannelL
);

MotorController rightWheel(
    R_FORW,
    R_BACK,
    R_enablePin,
    R_encoderPin1,
    R_encoderPin2,
    tickPerRevolution_RW,
    pwmChannelR
);

// =================================================
// FUNCTION DECLARATIONS
// =================================================

void updateEncoderL();
void updateEncoderR();

void subscription_callback(const void *msgin);

void MotorControll_callback(
    rcl_timer_t *timer,
    int64_t last_call_time
);

void publishData();
void syncTime();

struct timespec getTime();

// =================================================
// ENCODER INTERRUPTS
// =================================================

void updateEncoderL()
{
    portENTER_CRITICAL_ISR(&encoderMux);

    if (
        digitalRead(L_encoderPin2) >
        digitalRead(L_encoderPin1)
    )
    {
        left_encoder_count++;
    }
    else
    {
        left_encoder_count--;
    }

    portEXIT_CRITICAL_ISR(&encoderMux);
}

void updateEncoderR()
{
    portENTER_CRITICAL_ISR(&encoderMux);

    if (
        digitalRead(R_encoderPin1) >
        digitalRead(R_encoderPin2)
    )
    {
        right_encoder_count++;
    }
    else
    {
        right_encoder_count--;
    }

    portEXIT_CRITICAL_ISR(&encoderMux);
}

// =================================================
// CMD_VEL CALLBACK
// =================================================

void subscription_callback(const void *msgin)
{
    const geometry_msgs__msg__Twist *received_msg =
        (const geometry_msgs__msg__Twist *)msgin;

    msg = *received_msg;

    prev_cmd_time = millis();
}

// =================================================
// SETUP
// =================================================

void setup()
{
    pinMode(LED_PIN, OUTPUT);

    digitalWrite(LED_PIN, LOW);

    // PWM initialization

    ledcSetup(pwmChannelL, freq, resolution);
    ledcSetup(pwmChannelR, freq, resolution);

    // Motor initialization

    leftWheel.begin();
    rightWheel.begin();

    ledcAttachPin(L_enablePin, pwmChannelL);
    ledcAttachPin(R_enablePin, pwmChannelR);

    // PID initialization

    leftWheel.initPID(kp_l, ki_l, kd_l);
    rightWheel.initPID(kp_r, ki_r, kd_r);

    // Stop motors

    leftWheel.stop();
    rightWheel.stop();

    // Encoder interrupts

    attachInterrupt(
        digitalPinToInterrupt(L_encoderPin2),
        updateEncoderL,
        RISING
    );

    attachInterrupt(
        digitalPinToInterrupt(R_encoderPin1),
        updateEncoderR,
        RISING
    );

    // =============================================
    // MICRO-ROS WIFI TRANSPORT
    // =============================================

    set_microros_wifi_transports(
        ssid,
        password,
        agent_ip,
        agent_port
    );

    delay(2000);

    prev_cmd_time = millis();
    prev_odom_update = millis();

    // =============================================
    // MICRO-ROS INITIALIZATION
    // =============================================

    allocator = rcl_get_default_allocator();

    RCCHECK(
        rclc_support_init(
            &support,
            0,
            NULL,
            &allocator
        )
    );

    // Create node

    RCCHECK(
        rclc_node_init_default(
            &node,
            "micro_ros_esp32_node",
            "",
            &support
        )
    );

    // CMD_VEL subscriber

    RCCHECK(
        rclc_subscription_init_default(
            &subscriber,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                geometry_msgs,
                msg,
                Twist
            ),
            "cmd_vel"
        )
    );

    // Odometry publisher

    RCCHECK(
        rclc_publisher_init_default(
            &odom_publisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                nav_msgs,
                msg,
                Odometry
            ),
            "odom/unfiltered"
        )
    );

    // Synchronize ROS time

    syncTime();

    // Motor control timer

    // 10 ms control period = 100 Hz motor control
    const unsigned int samplingT = 10;

    RCCHECK(
        rclc_timer_init_default(
            &ControlTimer,
            &support,
            RCL_MS_TO_NS(samplingT),
            MotorControll_callback
        )
    );

    // Executor

    RCCHECK(
        rclc_executor_init(
            &executor,
            &support.context,
            2,
            &allocator
        )
    );

    RCCHECK(
        rclc_executor_add_subscription(
            &executor,
            &subscriber,
            &msg,
            &subscription_callback,
            ON_NEW_DATA
        )
    );

    RCCHECK(
        rclc_executor_add_timer(
            &executor,
            &ControlTimer
        )
    );

    digitalWrite(LED_PIN, HIGH);
}

// =================================================
// MAIN LOOP
// =================================================

void loop()
{
    RCCHECK(
        rclc_executor_spin_some(
            &executor,
            RCL_MS_TO_NS(1)
        )
    );

    // Short yield keeps the ESP32 responsive to incoming cmd_vel messages.
    delay(1);
}

// =================================================
// MOTOR CONTROL
// =================================================

void MotorControll_callback(
    rcl_timer_t *timer,
    int64_t last_call_time
)
{
    if (timer == NULL)
        return;

    // Stop when cmd_vel is lost

    bool command_timeout =
        (millis() - prev_cmd_time > 500);

    float linearVelocity = 0;
    float angularVelocity = 0;

    if (!command_timeout)
    {
        linearVelocity = msg.linear.x;
        angularVelocity = msg.angular.z;
    }

    // Differential drive inverse kinematics

    float vL =
        (linearVelocity -
        angularVelocity * wheels_y_distance_ / 2.0)
        * 60.0 / wheel_circumference_;

    float vR =
        (linearVelocity +
        angularVelocity * wheels_y_distance_ / 2.0)
        * 60.0 / wheel_circumference_;

    // Read encoder counts safely

    long leftPosition;
    long rightPosition;

    portENTER_CRITICAL(&encoderMux);

    leftPosition = left_encoder_count;
    rightPosition = right_encoder_count;

    portEXIT_CRITICAL(&encoderMux);

    // Calculate RPM

    float currentRpmL =
        leftWheel.getRpm(leftPosition);

    float currentRpmR =
        rightWheel.getRpm(rightPosition);

    // Left motor

    if (fabs(vL) < 0.5)
    {
        leftWheel.stop();
        leftWheel.resetPID();
    }
    else
    {
        float signalL =
            leftWheel.pid(vL, currentRpmL);

        leftWheel.moveBase(signalL);
    }

    // Right motor

    if (fabs(vR) < 0.5)
    {
        rightWheel.stop();
        rightWheel.resetPID();
    }
    else
    {
        float signalR =
            rightWheel.pid(vR, currentRpmR);

        rightWheel.moveBase(signalR);
    }

    // =============================================
    // ODOMETRY
    // =============================================

    float average_rps_x =
        ((currentRpmL + currentRpmR) / 2.0) / 60.0;

    float linear_x =
        average_rps_x * wheel_circumference_;

    float average_rps_a =
        ((-currentRpmL + currentRpmR) / 2.0) / 60.0;

    float angular_z =
        (average_rps_a * wheel_circumference_) /
        (wheels_y_distance_ / 2.0);

    float linear_y = 0;

    unsigned long now = millis();

    float vel_dt =
        (now - prev_odom_update) / 1000.0;

    prev_odom_update = now;

    if (vel_dt > 0 && vel_dt < 1.0)
    {
        odometry.update(
            vel_dt,
            linear_x,
            linear_y,
            angular_z
        );

        publishData();
    }
}

// =================================================
// PUBLISH ODOMETRY
// =================================================

void publishData()
{
    odom_msg = odometry.getData();

    struct timespec time_stamp = getTime();

    odom_msg.header.stamp.sec =
        time_stamp.tv_sec;

    odom_msg.header.stamp.nanosec =
        time_stamp.tv_nsec;

    RCSOFTCHECK(
        rcl_publish(
            &odom_publisher,
            &odom_msg,
            NULL
        )
    );
}

// =================================================
// ROS TIME SYNCHRONIZATION
// =================================================

void syncTime()
{
    if (rmw_uros_sync_session(1000) == RMW_RET_OK)
    {
        unsigned long now = millis();

        unsigned long long ros_time_ms =
            rmw_uros_epoch_millis();

        time_offset = ros_time_ms - now;

        time_synced = true;
    }
}

struct timespec getTime()
{
    struct timespec tp = {0};

    unsigned long long now;

    if (time_synced)
    {
        now = millis() + time_offset;
    }
    else
    {
        now = millis();
    }

    tp.tv_sec = now / 1000;

    tp.tv_nsec =
        (now % 1000) * 1000000;

    return tp;
}
