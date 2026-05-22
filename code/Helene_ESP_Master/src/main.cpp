// ============================================================
//  Helene Robotic Arm – Joint Node  (micro-ROS Edition v3)
//  Original code: FG MuST, TU Darmstadt
//
//  Each ESP32 runs as an independent ROS 2 node.
//  g_this_joint (read from GPIO DIP switches) identifies the joint.
//
//  Changes vs. CAN version:
//    [A] Per-joint topics: joint<N>/actual_angle,
//        joint<N>/actual_velocity, joint<N>/target_velocity
//        → no more JointPosition messages with zero-filled fields
//    [B] target_velocity subscriber uses Float32 (not JointPosition)
//    [C] Ping throttled: Agent checked only every 500 ms
//        → loop does not stall when Agent is temporarily unreachable
//    [D] Explicit Serial2 transport with declared pins;
//        Serial (USB/UART0) reserved for debug output only
//
//  Bug fixed v3:
//    [E] CRITICAL: all char arrays inside microros_init() are now
//        declared 'static'. micro-ROS RMW stores only the pointer to
//        the topic/node name string — it does NOT copy it. Stack-
//        allocated strings are freed when the function returns, leading
//        to garbage topic names or hard faults on the next spin.
//        'static' keeps the memory alive for the lifetime of the program.
// ============================================================

#include <Arduino.h>
#include "Motor.h"
#include <AS5048A.h>
#include <EEPROM.h>
#include <PID_v1.h>
#include "ws2812.h"

// micro-ROS headers
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/u_int8.h>
#include <std_msgs/msg/float32.h>   // [A] used for angle, velocity and target

// ─── Pins ─────────────────────────────────────────────────────────────────────
#define PI 3.14159265358979f

#define PIN_CS_TMC            15
#define PIN_EN_TMC            16
#define PIN_CS_INT_AMS        17

// [D] Serial2 pins for micro-ROS transport — no conflict with Serial debug.
//     Do NOT use GPIO 9/10: those pins are connected to the SPI flash chip.
//     If you see packet drops at 576000 baud (long cables or cheap USB-TTL
//     adapters), reduce UROS_BAUDRATE to 460800 or 115200.
#define UROS_SERIAL_TX        21
#define UROS_SERIAL_RX        22
#define UROS_BAUDRATE     576000

#define PIN_CS_EXT_AMS        18
#define PIN_NEOPIXEL          32
#define PIN_JOINT_ID_BIT3     33
#define PIN_JOINT_ID_BIT2     25
#define PIN_JOINT_ID_BIT1     26
#define PIN_JOINT_ID_BIT0     27

// ─── Constants ────────────────────────────────────────────────────────────────
#define EEPROM_SIZE                    64
#define EEPROM_ADDRESS_ENABLE_STARTUP   1
#define EEPROM_ADDRESS_AS5048_OFFSET   10

#define TIME_MS_TIMEOUT_NULLPUNKTFART  7500
#define TIME_MS_PUBLISH_FREQUENCY        19   // ~50 Hz
#define TIME_MS_TIMEOUT_STOP            300   // motor watchdog [ms]

// [C] Ping throttling: Agent is checked only every AGENT_PING_INTERVAL_MS.
//     Without throttling, a 100 ms blocking ping on every loop iteration
//     would stall the control loop whenever the Agent is unreachable.
#define AGENT_PING_INTERVAL_MS          500
#define AGENT_PING_TIMEOUT_MS           100   // max wait per ping attempt
#define AGENT_PING_ATTEMPTS               1

#define RCCHECK(fn)     { rcl_ret_t _rc = (fn); if (_rc != RCL_RET_OK) { error_loop(); } }
#define RCSOFTCHECK(fn) { rcl_ret_t _rc = (fn); (void)_rc; }

// ─── Per-joint configuration (indexed 0..5) ───────────────────────────────────
float   g_motor_transmission[6] = { 3.5f, -84.48f, -37.77f, -4.75f, -3.0f, 1.0f };
int     g_as_sign[6]            = { 1, 1, -1, 1, 1, 1 };
boolean g_high_motor_current[6] = { 1, 1, 1, 0, 1, 0 };

// ─── Global state ─────────────────────────────────────────────────────────────
int     g_this_joint            = 1;
int     g_enable_Nullpunktfahrt = 0;
float   g_meas_adc_value        = 0.0f;   // filled externally (force sensor node)

uint8_t g_led_rgb[3]    = { 1, 1, 1 };
uint8_t g_ma2sl_led_red = 0;
uint8_t g_cmd_led_green = 0;
uint8_t g_cmd_led_blue  = 0;

bool    g_agent_connected    = false;
bool    g_agent_alive_cached = false;   // [C] result of the last throttled ping
long    g_ms_last_ping       = 0;       // [C] timestamp of the last ping

long    g_ms_time_differenze_publish = 0;

// ─── Hardware objects ─────────────────────────────────────────────────────────
Motor    tmc(PIN_CS_TMC, PIN_EN_TMC, 10000, 10000, false);
AS5048A  obj_angleSensor(PIN_CS_EXT_AMS);
rgbVal  *obj_pixels;

// ─── PID for homing (Nullpunktfahrt) ─────────────────────────────────────────
double g_Input_obj_init_PID, g_Output_obj_init_PID, g_Setpoint_obj_init_PID;
PID obj_init_PID(&g_Input_obj_init_PID, &g_Output_obj_init_PID,
                 &g_Setpoint_obj_init_PID, 30, 0.05, 0, P_ON_E, DIRECT);

// ─── micro-ROS entities ───────────────────────────────────────────────────────
rcl_node_t       node;
rclc_support_t   support;
rcl_allocator_t  allocator;
rclc_executor_t  executor;

// [A] One dedicated publisher per measurement, all Float32
rcl_publisher_t  pub_angle;       // joint<N>/actual_angle
rcl_publisher_t  pub_velocity;    // joint<N>/actual_velocity
rcl_publisher_t  pub_meas;        // joint<N>/raw_meas

// [A][B] One subscriber per command, Float32 for velocity
rcl_subscription_t sub_vel;       // joint<N>/target_velocity
rcl_subscription_t sub_ledblue;   // joint<N>/led_blue
rcl_subscription_t sub_ledgreen;  // joint<N>/led_green

std_msgs__msg__Float32 msg_sub_vel;
std_msgs__msg__UInt8   msg_ledblue;
std_msgs__msg__UInt8   msg_ledgreen;

std_msgs__msg__Float32 msg_pub_angle;
std_msgs__msg__Float32 msg_pub_velocity;
std_msgs__msg__Float32 msg_pub_meas;

// ─── Forward declarations ─────────────────────────────────────────────────────
void this_axis_do_Nullpunktfahrt(boolean l_thisjointisatgoal, long l_starttime);
void error_loop();
bool microros_init();
void microros_destroy();

// ─── Subscriber callbacks ─────────────────────────────────────────────────────

// [B] Receives the target velocity scalar directly for this joint
void sub_velocity_callback(const void *msgin)
{
    const std_msgs__msg__Float32 *msg = (const std_msgs__msg__Float32 *)msgin;
    tmc.set_velocity((long)(msg->data * g_motor_transmission[g_this_joint - 1]));
    g_ma2sl_led_red = 0;   // clear error LED on valid command
}

void sub_blue_callback(const void *msgin)
{
    g_cmd_led_blue = ((const std_msgs__msg__UInt8 *)msgin)->data;
}

void sub_green_callback(const void *msgin)
{
    g_cmd_led_green = ((const std_msgs__msg__UInt8 *)msgin)->data;
}

// ─── Error handler ────────────────────────────────────────────────────────────
// Called on unrecoverable micro-ROS init failure. Blinks red forever.
void error_loop()
{
    while (true) {
        obj_pixels[0] = makeRGBVal(255, 0, 0); ws2812_setColors(1, obj_pixels); delay(200);
        obj_pixels[0] = makeRGBVal(0,   0, 0); ws2812_setColors(1, obj_pixels); delay(200);
    }
}

// ─── micro-ROS init / destroy ─────────────────────────────────────────────────

bool microros_init()
{
    allocator = rcl_get_default_allocator();
    if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) return false;

    // [E] CRITICAL FIX: all name buffers are 'static'.
    //     rclc / RMW microxrcedds stores only the pointer to the string —
    //     it does NOT copy it. If these were plain local (stack) variables,
    //     the memory would be reclaimed the moment microros_init() returns,
    //     causing garbage topic names or a hard fault on the next spin.
    //     'static' gives them static storage duration (lives until reset).
    static char node_name[24];
    snprintf(node_name, sizeof(node_name), "joint%d_node", g_this_joint);
    if (rclc_node_init_default(&node, node_name, "", &support) != RCL_RET_OK) return false;

    // [A][E] Per-joint topic names, e.g. "joint3/actual_angle"
    static char topic_angle[32], topic_vel[32], topic_meas[32];
    static char topic_target[32], topic_led_blue[32], topic_led_green[32];
    snprintf(topic_angle,     sizeof(topic_angle),     "joint%d/actual_angle",    g_this_joint);
    snprintf(topic_vel,       sizeof(topic_vel),        "joint%d/actual_velocity", g_this_joint);
    snprintf(topic_meas,      sizeof(topic_meas),       "joint%d/raw_meas",        g_this_joint);
    snprintf(topic_target,    sizeof(topic_target),     "joint%d/target_velocity", g_this_joint);
    snprintf(topic_led_blue,  sizeof(topic_led_blue),   "joint%d/led_blue",        g_this_joint);
    snprintf(topic_led_green, sizeof(topic_led_green),  "joint%d/led_green",       g_this_joint);

    // Publishers
    if (rclc_publisher_init_default(&pub_angle, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
            topic_angle) != RCL_RET_OK) return false;

    if (rclc_publisher_init_default(&pub_velocity, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
            topic_vel) != RCL_RET_OK) return false;

    if (rclc_publisher_init_default(&pub_meas, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
            topic_meas) != RCL_RET_OK) return false;

    // Subscribers
    if (rclc_subscription_init_default(&sub_vel, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
            topic_target) != RCL_RET_OK) return false;

    if (rclc_subscription_init_default(&sub_ledblue, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8),
            topic_led_blue) != RCL_RET_OK) return false;

    if (rclc_subscription_init_default(&sub_ledgreen, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8),
            topic_led_green) != RCL_RET_OK) return false;

    // Executor — 3 subscriptions
    if (rclc_executor_init(&executor, &support.context, 3, &allocator) != RCL_RET_OK) return false;
    if (rclc_executor_add_subscription(&executor, &sub_vel,      &msg_sub_vel,  sub_velocity_callback, ON_NEW_DATA) != RCL_RET_OK) return false;
    if (rclc_executor_add_subscription(&executor, &sub_ledblue,  &msg_ledblue,  sub_blue_callback,     ON_NEW_DATA) != RCL_RET_OK) return false;
    if (rclc_executor_add_subscription(&executor, &sub_ledgreen, &msg_ledgreen, sub_green_callback,    ON_NEW_DATA) != RCL_RET_OK) return false;

    return true;
}

void microros_destroy()
{
    // Set session destroy timeout to 0 so we don't block waiting for an
    // Agent that may already be gone.
    rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

    rclc_executor_fini(&executor);
    RCSOFTCHECK(rcl_publisher_fini(&pub_angle,    &node));
    RCSOFTCHECK(rcl_publisher_fini(&pub_velocity, &node));
    RCSOFTCHECK(rcl_publisher_fini(&pub_meas,     &node));
    RCSOFTCHECK(rcl_subscription_fini(&sub_vel,      &node));
    RCSOFTCHECK(rcl_subscription_fini(&sub_ledblue,  &node));
    RCSOFTCHECK(rcl_subscription_fini(&sub_ledgreen, &node));
    RCSOFTCHECK(rcl_node_fini(&node));
    rclc_support_fini(&support);
}

// ─── micro-ROS Custom Transport for Serial2 ───────────────────────────────────
bool mros_transport_open(struct uxrCustomTransport * transport) {
    // La porta seriale viene inizializzata nel setup(), quindi qui diamo solo l'OK.
    return true;
}

bool mros_transport_close(struct uxrCustomTransport * transport) {
    HardwareSerial * serial = (HardwareSerial *) transport->args;
    serial->end();
    return true;
}

size_t mros_transport_write(struct uxrCustomTransport* transport, const uint8_t * buf, size_t len, uint8_t * err) {
    HardwareSerial * serial = (HardwareSerial *) transport->args;
    return serial->write(buf, len);
}

size_t mros_transport_read(struct uxrCustomTransport* transport, uint8_t * buf, size_t len, int timeout, uint8_t * err) {
    HardwareSerial * serial = (HardwareSerial *) transport->args;
    serial->setTimeout(timeout);
    return serial->readBytes(buf, len);
}

// ─── Setup ────────────────────────────────────────────────────────────────────
void setup()
{
    Serial.begin(115200);   // debug only — Serial2 is used for micro-ROS

    tmc.disable_motor();
    pinMode(PIN_CS_INT_AMS,    OUTPUT);
    pinMode(PIN_CS_EXT_AMS,    OUTPUT);
    pinMode(PIN_JOINT_ID_BIT3, INPUT_PULLUP);
    pinMode(PIN_JOINT_ID_BIT2, INPUT_PULLUP);
    pinMode(PIN_JOINT_ID_BIT1, INPUT_PULLUP);
    pinMode(PIN_JOINT_ID_BIT0, INPUT_PULLUP);
    digitalWrite(PIN_CS_INT_AMS, HIGH);
    digitalWrite(PIN_CS_EXT_AMS, HIGH);
    delay(1);

    // Read joint ID from hardware DIP switches (active-low)
    g_this_joint = !digitalRead(PIN_JOINT_ID_BIT0) * 1
                 + !digitalRead(PIN_JOINT_ID_BIT1) * 2
                 + !digitalRead(PIN_JOINT_ID_BIT2) * 4
                 + !digitalRead(PIN_JOINT_ID_BIT3) * 8;

    ws2812_init(PIN_NEOPIXEL, LED_WS2812B);
    obj_pixels = (rgbVal *)malloc(sizeof(rgbVal) * 1);
    obj_pixels[0] = makeRGBVal(0, 0, 0);
    ws2812_setColors(1, obj_pixels);

    if (g_this_joint < 1 || g_this_joint > 6) { error_loop(); }
    Serial.printf("[INIT] Joint ID: %d\n", g_this_joint);

    // Read persistent settings from EEPROM
    EEPROM.begin(EEPROM_SIZE);
    g_enable_Nullpunktfahrt = EEPROM.read(EEPROM_ADDRESS_ENABLE_STARTUP);
    uint16_t l_ASoffset = EEPROM.readShort(EEPROM_ADDRESS_AS5048_OFFSET);

    // Sanitize EEPROM values (first boot or corruption)
    if (g_enable_Nullpunktfahrt != 0 && g_enable_Nullpunktfahrt != 1) {
        g_enable_Nullpunktfahrt = 0;
        EEPROM.write(EEPROM_ADDRESS_ENABLE_STARTUP, 0);
        EEPROM.commit();
    }
    if (l_ASoffset > 16384) {
        l_ASoffset = 0;
        EEPROM.writeShort(EEPROM_ADDRESS_AS5048_OFFSET, 0);
        EEPROM.commit();
    }

    // Visual ID: blink <joint_id> times in blue
    for (int i = 0; i < g_this_joint; i++) {
        obj_pixels[0] = makeRGBVal(0, 0, 255); ws2812_setColors(1, obj_pixels); delay(200);
        obj_pixels[0] = makeRGBVal(0, 0, 0);   ws2812_setColors(1, obj_pixels); delay(200);
    }

    tmc.enable_motor();
    tmc.set_current(g_high_motor_current[g_this_joint - 1]);
    // Stagger motor enable to avoid simultaneous current surges
    for (int i = g_this_joint; i < 6; i++) { delay(400); }
    obj_pixels[0] = makeRGBVal(255, 0, 0);
    ws2812_setColors(1, obj_pixels);

    // Initialize angle sensor
    obj_angleSensor.init();
    obj_angleSensor.setZeroPosition(l_ASoffset);

    // Verify the sensor is responding (non-zero reading)
    boolean l_boolean_isnotzero = false;
    for (int i = 0; i < 20; i++) {
        if (obj_angleSensor.getRawRotation() != 0) { l_boolean_isnotzero = true; break; }
    }
    if (!l_boolean_isnotzero) {
        Serial.println("[ERROR] Angle sensor not responding!");
        while (true) {   // fast-slow blink pattern to distinguish from generic error
            obj_pixels[0] = makeRGBVal(255, 0, 0); ws2812_setColors(1, obj_pixels); delay(200);
            obj_pixels[0] = makeRGBVal(0,   0, 0); ws2812_setColors(1, obj_pixels); delay(200);
            obj_pixels[0] = makeRGBVal(255, 0, 0); ws2812_setColors(1, obj_pixels); delay(200);
            obj_pixels[0] = makeRGBVal(0,   0, 0); ws2812_setColors(1, obj_pixels); delay(2000);
        }
    }
    delay(1500);

    // Show homing mode: green = homing enabled, blue = disabled
    obj_pixels[0] = (g_enable_Nullpunktfahrt == 1) ? makeRGBVal(0, 255, 0) : makeRGBVal(0, 0, 255);
    ws2812_setColors(1, obj_pixels);
    delay(250);
    obj_pixels[0] = makeRGBVal(0, 0, 0);
    ws2812_setColors(1, obj_pixels);
    g_Setpoint_obj_init_PID = 0;

    if (g_enable_Nullpunktfahrt == 1) {
        this_axis_do_Nullpunktfahrt(false, millis());
    }

    // [D] Start Serial2 as micro-ROS transport with explicit pin mapping.
    //     Agent command on host PC:
    //       ros2 run micro_ros_agent micro_ros_agent serial \
    //            --dev /dev/ttyUSB0 -b 576000
    Serial2.begin(UROS_BAUDRATE, SERIAL_8N1, UROS_SERIAL_RX, UROS_SERIAL_TX);
    
    // API call to set the custom transport, passing the Serial2 object and callbacks
    rmw_uros_set_custom_transport(
        true,                   // Framing enabled (micro-ROS messages are framed with a header for delimiting)
        (void *) &Serial2,      // Pass the Serial2 object as argument to the callbacks
        mros_transport_open,    // 1. transport open callback
        mros_transport_close,   // 2. transport close callback
        mros_transport_write,   // 3. transport write callback
        mros_transport_read     // 4. transport read callback
    );

    Serial.println("[uROS] Waiting for Agent...");

    // Block here until the Agent is reachable; LED blinks yellow during wait
    while (rmw_uros_ping_agent(AGENT_PING_TIMEOUT_MS, AGENT_PING_ATTEMPTS) != RMW_RET_OK) {
        obj_pixels[0] = makeRGBVal(255, 255, 0); ws2812_setColors(1, obj_pixels); delay(150);
        obj_pixels[0] = makeRGBVal(0,   0,   0); ws2812_setColors(1, obj_pixels); delay(150);
    }

    g_agent_connected    = microros_init();
    g_agent_alive_cached = g_agent_connected;
    g_ms_last_ping       = millis();

    if (g_agent_connected) {
        Serial.printf("[uROS] joint%d_node connected.\n", g_this_joint);
        obj_pixels[0] = makeRGBVal(255, 0, 0);   // red = running, no command yet
        ws2812_setColors(1, obj_pixels);
    } else {
        Serial.println("[uROS] Init failed — entering error loop.");
        error_loop();
    }
}

// ─── Loop ─────────────────────────────────────────────────────────────────────
void loop()
{
    // [C] Throttled ping: only check the Agent every AGENT_PING_INTERVAL_MS.
    //     g_agent_alive_cached holds the result until the next check.
    if (millis() - g_ms_last_ping >= AGENT_PING_INTERVAL_MS) {
        g_ms_last_ping       = millis();
        g_agent_alive_cached = (rmw_uros_ping_agent(AGENT_PING_TIMEOUT_MS,
                                                     AGENT_PING_ATTEMPTS) == RMW_RET_OK);
    }

    // Handle connect / disconnect transitions
    if (!g_agent_connected && g_agent_alive_cached) {
        // Agent came back online — reinitialise
        g_agent_connected = microros_init();
        if (g_agent_connected) {
            Serial.printf("[uROS] Reconnected joint%d.\n", g_this_joint);
            obj_pixels[0] = makeRGBVal(0, 255, 0); ws2812_setColors(1, obj_pixels); delay(150);
            obj_pixels[0] = makeRGBVal(255, 0, 0); ws2812_setColors(1, obj_pixels);
        }
    } else if (g_agent_connected && !g_agent_alive_cached) {
        // Agent lost — clean up and stop motor for safety
        Serial.println("[uROS] Agent lost — cleaning up.");
        microros_destroy();
        g_agent_connected = false;
        tmc.set_velocity(0);
        g_cmd_led_green = 0;
        g_cmd_led_blue  = 0;
        g_ma2sl_led_red = 255;
    }

    // ── Publish at ~50 Hz ────────────────────────────────────────────────────
    if (millis() - g_ms_time_differenze_publish >= TIME_MS_PUBLISH_FREQUENCY) {
        g_ms_time_differenze_publish = millis();

        if (g_agent_connected) {
            // [A] Publish only this joint's own values as scalar Float32
            msg_pub_angle.data    = (float)(obj_angleSensor.getRotation()
                                            * g_as_sign[g_this_joint - 1]);
            msg_pub_velocity.data = (float)(tmc.get_vactual()
                                            / g_motor_transmission[g_this_joint - 1]);
            msg_pub_meas.data     = g_meas_adc_value;

            RCSOFTCHECK(rcl_publish(&pub_angle,    &msg_pub_angle,    NULL));
            RCSOFTCHECK(rcl_publish(&pub_velocity, &msg_pub_velocity, NULL));
            RCSOFTCHECK(rcl_publish(&pub_meas,     &msg_pub_meas,     NULL));
        }

        // Motor watchdog: stop if no velocity command received within timeout
        if (millis() - tmc.get_last_time_of_set_velocity() > TIME_MS_TIMEOUT_STOP) {
            tmc.set_velocity(0);
            g_cmd_led_green = 0;
            g_cmd_led_blue  = 0;
            g_ma2sl_led_red = 255;
        }

        // Update NeoPixel only when the colour actually changes
        if (g_led_rgb[0] != g_ma2sl_led_red  ||
            g_led_rgb[1] != g_cmd_led_green   ||
            g_led_rgb[2] != g_cmd_led_blue) {
            g_led_rgb[0] = g_ma2sl_led_red;
            g_led_rgb[1] = g_cmd_led_green;
            g_led_rgb[2] = g_cmd_led_blue;
            obj_pixels[0] = makeRGBVal(g_led_rgb[0], g_led_rgb[1], g_led_rgb[2]);
            ws2812_setColors(1, obj_pixels);
        }
    }

    // ── Executor: process subscriber callbacks ───────────────────────────────
    if (g_agent_connected) {
        RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1)));
    }
}

// ─── Homing routine (Nullpunktfahrt) ─────────────────────────────────────────
// Drives this axis to its zero position using a PID controller.
// Exits when the position error is small enough, or on timeout.
void this_axis_do_Nullpunktfahrt(boolean l_thisjointisatgoal, long l_starttime)
{
    obj_init_PID.SetMode(AUTOMATIC);
    obj_init_PID.SetOutputLimits(-5000, 5000);
    g_Setpoint_obj_init_PID = 8192;

    while (!l_thisjointisatgoal &&
           millis() - l_starttime < TIME_MS_TIMEOUT_NULLPUNKTFART)
    {
        // Breathing green LED during homing
        obj_pixels[0] = makeRGBVal(0, (uint8_t)(125 + 125 * sin(millis() / 50.0f)), 0);
        ws2812_setColors(1, obj_pixels);

        g_Input_obj_init_PID = (double)(
            obj_angleSensor.getRotation() * g_as_sign[g_this_joint - 1] + 8192);
        obj_init_PID.Compute();
        tmc.set_velocity((long)(g_Output_obj_init_PID * g_motor_transmission[g_this_joint - 1]));

        // Reached zero: position error < 5 counts and velocity nearly zero
        if (abs(obj_angleSensor.getRotation()) < 5 &&
            abs(tmc.get_vtarget()) < abs((long)(25.0f * g_motor_transmission[g_this_joint - 1]))) {
            tmc.set_velocity(0);
            l_thisjointisatgoal = true;
        }
        delay(10);
    }

    obj_pixels[0] = makeRGBVal(0, 0, 0);
    ws2812_setColors(1, obj_pixels);
    Serial.printf("[HOMING] Joint %d: %s\n", g_this_joint,
                  l_thisjointisatgoal ? "OK" : "TIMEOUT");
}