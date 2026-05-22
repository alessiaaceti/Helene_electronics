#include <Arduino.h>
#include "Motor.h"       // TMC5160
#include <AS5048A.h>
#include <ESP32CAN.h>
#include <EEPROM.h>
#include <PID_v1.h>
#include "ws2812.h"

// micro-ROS headers
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>   // needed for rmw_uros_ping_agent()
#include <std_msgs/msg/u_int8.h>
#include <std_msgs/msg/float32.h>
#include <helene_msgs/msg/joint_position.h>

// ─── Constants ────────────────────────────────────────────────────────────────
#define PI 3.14159265358979f
#define PIN_CS_TMC            15
#define PIN_EN_TMC            16
#define PIN_CS_INT_AMS        17
#define PIN_CS_EXT_AMS        18
#define PIN_NEOPIXEL          32
#define PIN_JOINT_ID_BIT3     33
#define PIN_JOINT_ID_BIT2     25
#define PIN_JOINT_ID_BIT1     26
#define PIN_JOINT_ID_BIT0     27
#define EEPROM_SIZE                    64
#define EEPROM_ADDRESS_ENABLE_STARTUP   1
#define EEPROM_ADDRESS_AS5048_OFFSET   10
#define TIME_MS_TIMEOUT_NULLPUNKTFART  7500
#define TIME_MS_PUBLISH_FREQUENCY      19    // ~50 Hz
#define TIME_MS_TIMEOUT_STOP          300
#define AGENT_PING_TIMEOUT_MS         100    // ms per ping attempt
#define AGENT_PING_ATTEMPTS             3    // attempts before giving up

// ─── Error-check macros ───────────────────────────────────────────────────────
// Fatal: blink red forever, only a hardware reset recovers.
#define RCCHECK(fn) \
  { rcl_ret_t temp_rc = (fn); \
    if (temp_rc != RCL_RET_OK) { error_loop(); } }
// Non-fatal: ignore silently (e.g. a missed publish is acceptable).
#define RCSOFTCHECK(fn) \
  { rcl_ret_t temp_rc = (fn); \
    (void)temp_rc; }

// ─── Global variables ─────────────────────────────────────────────────────────
int     g_this_joint = 1;
float   g_motor_transmission[6] = {3.5f, -84.48f, -37.77f, -4.75f, -3.0f, 1.0f};
int     g_as_sign[6]            = {1, 1, -1, 1, 1, 1};
boolean g_high_motor_current[6] = {1, 1, 1, 0, 1, 0};
int     g_enable_Nullpunktfahrt = 0;

// FIX: all velocity/angle arrays are long, consistent with CAN union fields
//      and tmc.set_velocity(). v1 incorrectly used double here.
long    g_target_velocities[6];
long    g_actual_velocities[6];
long    g_actual_angles[6];

long    g_ms_time_differenze_publish = 0;
uint8_t g_led_rgb[3] = {1, 1, 1};
int     g_init_order[6] = {2, 3, 4, 5, 1, 6};
uint8_t g_ma2sl_led_red = 0;

// LED values received via ROS2 topics
uint8_t g_cmd_led_green = 0;
uint8_t g_cmd_led_blue  = 0;
uint8_t g_cmd_reserved  = 0;

// micro-ROS agent connection state
bool g_agent_connected = false;

// ─── CAN conversion unions ────────────────────────────────────────────────────
typedef union {
  struct { long angle; long velocity; };
  uint8_t data[8];
} convert_ll2c;
convert_ll2c g_slave2master;

typedef union {
  struct {
    uint8_t operation_ident;
    uint8_t reserved;
    uint8_t led_green;
    uint8_t led_blue;
    long    target_velocity;
  };
  uint8_t data[8];
} convert_iiiil2c;
convert_iiiil2c g_master2slave;

typedef union {
  struct {
    uint8_t  operation;
    uint8_t  answer_to_this;
    uint16_t current_offset_value;
    uint16_t tobesaved_offset_value;
    uint16_t raw_magnet_angle;
  };
  uint8_t data[8];
} convert_config;
convert_config g_platine2config;

typedef union {
  struct { float adc_value; };
  uint8_t data[4];
} convert_f2c;
convert_f2c g_meas2master;

// ─── CAN ──────────────────────────────────────────────────────────────────────
CAN_device_t CAN_cfg;

// ─── Hardware objects ─────────────────────────────────────────────────────────
Motor   tmc(PIN_CS_TMC, PIN_EN_TMC, 10000, 10000, false);
AS5048A obj_angleSensor(PIN_CS_EXT_AMS);
rgbVal *obj_pixels;

// ─── PID for Nullpunktfahrt ───────────────────────────────────────────────────
double g_Input_obj_init_PID, g_Output_obj_init_PID, g_Setpoint_obj_init_PID;
PID obj_init_PID(&g_Input_obj_init_PID, &g_Output_obj_init_PID,
                 &g_Setpoint_obj_init_PID, 30, 0.05, 0, P_ON_E, DIRECT);

// ─── micro-ROS objects ────────────────────────────────────────────────────────
rcl_node_t       node;
rclc_support_t   support;
rcl_allocator_t  allocator;
rclc_executor_t  executor;

rcl_publisher_t    pub_angles;
rcl_publisher_t    pub_velocities;
rcl_publisher_t    pub_meas;
rcl_subscription_t sub_vel;
rcl_subscription_t sub_ledblue;
rcl_subscription_t sub_ledgreen;
rcl_subscription_t sub_reserved;

// Statically allocated message buffers (required by micro-ROS — no heap alloc)
helene_msgs__msg__JointPosition msg_vel;
std_msgs__msg__UInt8            msg_ledblue;
std_msgs__msg__UInt8            msg_ledgreen;
std_msgs__msg__UInt8            msg_reserved;
helene_msgs__msg__JointPosition msg_pub_angles;
helene_msgs__msg__JointPosition msg_pub_velocities;
std_msgs__msg__Float32          msg_pub_meas;

// ─── Forward declarations ─────────────────────────────────────────────────────
void this_axis_do_Nullpunktfahrt(boolean l_thisjointisatgoal, long l_starttime);
void error_loop();
bool microros_init();
void microros_destroy();

// ─── Subscriber callbacks ─────────────────────────────────────────────────────

void sub_velocity_callback(const void * msgin)
{
  const helene_msgs__msg__JointPosition * msg =
      (const helene_msgs__msg__JointPosition *)msgin;

  // FIX: explicit cast to long — v1 stored these in a double array causing
  //      silent precision loss when passed to set_velocity() and CAN structs.
  g_target_velocities[0] = (long)msg->joint1;
  g_target_velocities[1] = (long)msg->joint2;
  g_target_velocities[2] = (long)msg->joint3;
  g_target_velocities[3] = (long)msg->joint4;
  g_target_velocities[4] = (long)msg->joint5;
  g_target_velocities[5] = (long)msg->joint6;

  g_master2slave.operation_ident = 1; // normal operation
  g_master2slave.led_green       = g_cmd_led_green;
  g_master2slave.led_blue        = g_cmd_led_blue;

  // Forward velocity commands to slave joints via CAN
  CAN_frame_t tx_frame;
  for (int joint = 1; joint < 6; joint++)
  {
    tx_frame.FIR.B.FF  = CAN_frame_std;
    tx_frame.MsgID     = joint + 1;
    tx_frame.FIR.B.DLC = 8;
    g_master2slave.target_velocity = g_target_velocities[joint];
    for (int i = 0; i < 8; i++) tx_frame.data.u8[i] = g_master2slave.data[i];
    ESP32Can.CANWriteFrame(&tx_frame);
  }

  // Apply this joint's transmission ratio and drive the motor
  tmc.set_velocity((long)(g_target_velocities[0] * g_motor_transmission[g_this_joint - 1]));
  g_ma2sl_led_red = 0;
}

void sub_blue_callback(const void * msgin)
{
  const std_msgs__msg__UInt8 * msg = (const std_msgs__msg__UInt8 *)msgin;
  g_cmd_led_blue          = msg->data;
  g_master2slave.led_blue = msg->data;
}

void sub_green_callback(const void * msgin)
{
  const std_msgs__msg__UInt8 * msg = (const std_msgs__msg__UInt8 *)msgin;
  g_cmd_led_green          = msg->data;
  g_master2slave.led_green = msg->data;
}

void sub_reserved_callback(const void * msgin)
{
  const std_msgs__msg__UInt8 * msg = (const std_msgs__msg__UInt8 *)msgin;
  g_cmd_reserved          = msg->data;
  g_master2slave.reserved = msg->data;
}

// ─── Fatal error loop ─────────────────────────────────────────────────────────
// IMPORTANT: only call after obj_pixels has been allocated in setup().
void error_loop()
{
  while (true)
  {
    obj_pixels[0] = makeRGBVal(255, 0, 0);
    ws2812_setColors(1, obj_pixels);
    delay(200);
    obj_pixels[0] = makeRGBVal(0, 0, 0);
    ws2812_setColors(1, obj_pixels);
    delay(200);
  }
}

// ─── micro-ROS init ───────────────────────────────────────────────────────────
// Returns true on success. Called at startup and on agent reconnect.
bool microros_init()
{
  allocator = rcl_get_default_allocator();

  if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK)
    return false;

  // FIX: node name built dynamically from g_this_joint.
  //      v1 had "joint1_node" hardcoded even for other joint IDs.
  char node_name[20];
  snprintf(node_name, sizeof(node_name), "joint%d_node", g_this_joint);
  if (rclc_node_init_default(&node, node_name, "", &support) != RCL_RET_OK)
    return false;

  // Publishers
  if (rclc_publisher_init_default(
        &pub_angles, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(helene_msgs, msg, JointPosition),
        "actual_angles") != RCL_RET_OK) return false;

  if (rclc_publisher_init_default(
        &pub_velocities, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(helene_msgs, msg, JointPosition),
        "actual_velocities") != RCL_RET_OK) return false;

  if (rclc_publisher_init_default(
        &pub_meas, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
        "raw_meas") != RCL_RET_OK) return false;

  // Subscribers
  if (rclc_subscription_init_default(
        &sub_vel, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(helene_msgs, msg, JointPosition),
        "target_velocity") != RCL_RET_OK) return false;

  if (rclc_subscription_init_default(
        &sub_ledblue, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8),
        "helene_led_blue") != RCL_RET_OK) return false;

  if (rclc_subscription_init_default(
        &sub_ledgreen, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8),
        "helene_led_green") != RCL_RET_OK) return false;

  if (rclc_subscription_init_default(
        &sub_reserved, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8),
        "helene_reserved") != RCL_RET_OK) return false;

  // Executor — 4 handles, one per subscriber
  if (rclc_executor_init(&executor, &support.context, 4, &allocator) != RCL_RET_OK)
    return false;

  if (rclc_executor_add_subscription(&executor, &sub_vel,
        &msg_vel,      sub_velocity_callback, ON_NEW_DATA) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &sub_ledblue,
        &msg_ledblue,  sub_blue_callback,     ON_NEW_DATA) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &sub_ledgreen,
        &msg_ledgreen, sub_green_callback,    ON_NEW_DATA) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &sub_reserved,
        &msg_reserved, sub_reserved_callback, ON_NEW_DATA) != RCL_RET_OK) return false;

  return true;
}

// ─── micro-ROS destroy ────────────────────────────────────────────────────────
// Clean up all entities before a reconnect attempt to avoid memory leaks.
void microros_destroy()
{
  rmw_context_t * rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

  rclc_executor_fini(&executor);
  RCSOFTCHECK(rcl_publisher_fini(&pub_angles,     &node));
  RCSOFTCHECK(rcl_publisher_fini(&pub_velocities, &node));
  RCSOFTCHECK(rcl_publisher_fini(&pub_meas,       &node));
  RCSOFTCHECK(rcl_subscription_fini(&sub_vel,      &node));
  RCSOFTCHECK(rcl_subscription_fini(&sub_ledblue,  &node));
  RCSOFTCHECK(rcl_subscription_fini(&sub_ledgreen, &node));
  RCSOFTCHECK(rcl_subscription_fini(&sub_reserved, &node));
  RCSOFTCHECK(rcl_node_fini(&node));
  rclc_support_fini(&support);
}

// ─── SETUP ────────────────────────────────────────────────────────────────────
void setup()
{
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

  // Decode joint ID from binary-encoded pins (active low)
  g_this_joint = !digitalRead(PIN_JOINT_ID_BIT0) * 1
               + !digitalRead(PIN_JOINT_ID_BIT1) * 2
               + !digitalRead(PIN_JOINT_ID_BIT2) * 4
               + !digitalRead(PIN_JOINT_ID_BIT3) * 8;

  // FIX: allocate obj_pixels BEFORE the joint-ID check so that error_loop()
  //      (which writes to obj_pixels) is always safe to call.
  //      v1 initialised the LED after the check, risking a null pointer crash.
  ws2812_init(PIN_NEOPIXEL, LED_WS2812B);
  obj_pixels = (rgbVal *)malloc(sizeof(rgbVal) * 1);
  obj_pixels[0] = makeRGBVal(0, 0, 0);
  ws2812_setColors(1, obj_pixels);

  // Validate joint ID
  if (g_this_joint != 1)
  {
    error_loop();
  }

  // EEPROM
  EEPROM.begin(EEPROM_SIZE);
  g_enable_Nullpunktfahrt = EEPROM.read(EEPROM_ADDRESS_ENABLE_STARTUP);
  uint16_t l_ASoffset     = EEPROM.readShort(EEPROM_ADDRESS_AS5048_OFFSET);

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

  // CAN bus
  CAN_cfg.speed     = CAN_SPEED_200KBPS;
  CAN_cfg.tx_pin_id = GPIO_NUM_5;
  CAN_cfg.rx_pin_id = GPIO_NUM_4;
  CAN_cfg.rx_queue  = xQueueCreate(100, sizeof(CAN_frame_t));
  ESP32Can.CANInit();

  // Staggered motor enable: joint N waits N blink-cycles so that all joints
  // don't draw inrush current at the same time
  for (int i = 0; i < g_this_joint; i++) {
    obj_pixels[0] = makeRGBVal(0, 0, 255); ws2812_setColors(1, obj_pixels); delay(200);
    obj_pixels[0] = makeRGBVal(0, 0, 0);   ws2812_setColors(1, obj_pixels); delay(200);
  }
  tmc.enable_motor();
  tmc.set_current(g_high_motor_current[g_this_joint - 1]);
  for (int i = g_this_joint; i < 6; i++) { delay(400); }
  obj_pixels[0] = makeRGBVal(255, 0, 0);
  ws2812_setColors(1, obj_pixels);

  // Angle sensor
  obj_angleSensor.init();
  obj_angleSensor.setZeroPosition(l_ASoffset);

  // Verify sensor responds (at least one non-zero sample out of 20)
  boolean l_boolean_isnotzero = false;
  for (int i = 0; i < 20; i++) {
    if (obj_angleSensor.getRawRotation() != 0) { l_boolean_isnotzero = true; break; }
  }
  if (!l_boolean_isnotzero) {
    // Double-blink distinguishes this error from the joint-ID single-blink
    while (true) {
      obj_pixels[0] = makeRGBVal(255, 0, 0); ws2812_setColors(1, obj_pixels); delay(200);
      obj_pixels[0] = makeRGBVal(0, 0, 0);   ws2812_setColors(1, obj_pixels); delay(200);
      obj_pixels[0] = makeRGBVal(255, 0, 0); ws2812_setColors(1, obj_pixels); delay(200);
      obj_pixels[0] = makeRGBVal(0, 0, 0);   ws2812_setColors(1, obj_pixels); delay(2000);
    }
  }

  delay(1500);

  // Signal Nullpunktfahrt state: green = enabled, blue = disabled
  obj_pixels[0] = (g_enable_Nullpunktfahrt == 1)
                  ? makeRGBVal(0, 255, 0)
                  : makeRGBVal(0, 0, 255);
  ws2812_setColors(1, obj_pixels);
  delay(250);
  obj_pixels[0] = makeRGBVal(0, 0, 0);
  ws2812_setColors(1, obj_pixels);
  g_Setpoint_obj_init_PID = 0;

  // Homing sequence
  if (g_enable_Nullpunktfahrt == 1)
  {
    boolean l_finished = false;
    int l_nullpunktfahrt_jointid = 1;
    while (!l_finished)
    {
      int l_actualjoint = g_init_order[l_nullpunktfahrt_jointid - 1];
      if (l_actualjoint == g_this_joint)
      {
        boolean l_thisjointisatgoal = false;
        long    l_starttime = millis();
        this_axis_do_Nullpunktfahrt(l_thisjointisatgoal, l_starttime);
      }
      // FIX: original had `|| l_actualjoint < 7` which is always true and
      //      would enter the CAN branch even for invalid joint IDs.
      //      Corrected to `&& l_actualjoint < 7`.
      else if (l_actualjoint > 1 && l_actualjoint < 7)
      {
        g_master2slave.operation_ident = 2; // command: start homing
        g_master2slave.target_velocity = 0;
        CAN_frame_t tx_frame;
        tx_frame.FIR.B.FF  = CAN_frame_std;
        tx_frame.MsgID     = l_actualjoint;
        tx_frame.FIR.B.DLC = 8;
        for (int i = 0; i < 8; i++) tx_frame.data.u8[i] = g_master2slave.data[i];
        ESP32Can.CANWriteFrame(&tx_frame);

        // Wait for acknowledgement from slave, with timeout
        xQueueReset(CAN_cfg.rx_queue);
        boolean l_thisjointisatgoal = false;
        long    l_starttime = millis();
        while (!l_thisjointisatgoal && millis() - l_starttime < TIME_MS_TIMEOUT_NULLPUNKTFART)
        {
          CAN_frame_t rx_frame;
          while (xQueueReceive(CAN_cfg.rx_queue, &rx_frame, 3 * portTICK_PERIOD_MS) == pdTRUE)
          {
            if (rx_frame.FIR.B.RTR != CAN_RTR && rx_frame.MsgID == (10 + l_actualjoint))
              l_thisjointisatgoal = true;
          }
        }
      }
      l_nullpunktfahrt_jointid++;
      if (l_nullpunktfahrt_jointid > 6) l_finished = true;
    }
  }

  // micro-ROS transport setup happens AFTER homing.
  // The agent connection is managed in loop() via ping + reconnect,
  // so a missing agent at startup does not block the firmware.
  set_microros_transports();

  if (rmw_uros_ping_agent(AGENT_PING_TIMEOUT_MS, AGENT_PING_ATTEMPTS) == RMW_RET_OK)
  {
    g_agent_connected = microros_init();
  }
}

// ─── LOOP ─────────────────────────────────────────────────────────────────────
void loop()
{
  // ── Agent connection management ───────────────────────────────────────────
  // FIX: instead of crashing on disconnect (v1 had no handling at all),
  //      we ping the agent every loop iteration and reinitialise on reconnect.
  bool agent_alive = (rmw_uros_ping_agent(AGENT_PING_TIMEOUT_MS, 1) == RMW_RET_OK);

  if (!g_agent_connected && agent_alive)
  {
    // Agent appeared or reappeared: (re)initialise all micro-ROS entities
    g_agent_connected = microros_init();
    if (g_agent_connected)
    {
      // Brief green flash to signal successful connection
      obj_pixels[0] = makeRGBVal(0, 255, 0);
      ws2812_setColors(1, obj_pixels);
      delay(200);
      obj_pixels[0] = makeRGBVal(255, 0, 0);
      ws2812_setColors(1, obj_pixels);
    }
  }
  else if (g_agent_connected && !agent_alive)
  {
    // Agent disappeared: destroy entities and stop motor immediately
    microros_destroy();
    g_agent_connected = false;
    tmc.set_velocity(0);
    g_master2slave.led_green = 0;
    g_master2slave.led_blue  = 0;
    g_ma2sl_led_red = 255;
  }

  // ── CAN receive ───────────────────────────────────────────────────────────
  CAN_frame_t rx_frame;
  while (xQueueReceive(CAN_cfg.rx_queue, &rx_frame, 3 * portTICK_PERIOD_MS) == pdTRUE)
  {
    if (rx_frame.FIR.B.RTR != CAN_RTR && rx_frame.MsgID >= 10 && rx_frame.MsgID <= 19)
    {
      // Slave feedback: angle and velocity for joints 2-6
      for (int i = 0; i < 8; i++) g_slave2master.data[i] = rx_frame.data.u8[i];
      g_actual_angles    [rx_frame.MsgID - 11] = g_slave2master.angle;
      g_actual_velocities[rx_frame.MsgID - 11] = g_slave2master.velocity;
    }
    else if (rx_frame.FIR.B.RTR != CAN_RTR && rx_frame.MsgID == 20 + g_this_joint)
    {
      // Configuration packet addressed to this joint
      for (int i = 0; i < 8; i++) g_platine2config.data[i] = rx_frame.data.u8[i];
      boolean l_thisjointisatgoal = false;
      long    l_starttime = millis();

      switch (g_platine2config.operation)
      {
        case 1: // Save new AS5048 zero offset to EEPROM and apply it live
          EEPROM.writeShort(EEPROM_ADDRESS_AS5048_OFFSET, g_platine2config.tobesaved_offset_value);
          EEPROM.commit();
          obj_angleSensor.setZeroPosition(g_platine2config.tobesaved_offset_value);
          break;
        case 2: tmc.disable_motor(); break;
        case 3: tmc.enable_motor();  break;
        case 4: // Persist: enable homing at next startup
          g_enable_Nullpunktfahrt = 1;
          EEPROM.write(EEPROM_ADDRESS_ENABLE_STARTUP, 1);
          EEPROM.commit();
          break;
        case 5: // Persist: disable homing at next startup
          g_enable_Nullpunktfahrt = 0;
          EEPROM.write(EEPROM_ADDRESS_ENABLE_STARTUP, 0);
          EEPROM.commit();
          break;
        case 7: // Trigger homing now
          this_axis_do_Nullpunktfahrt(l_thisjointisatgoal, l_starttime);
          break;
        default: break;
      }

      // Reply with current config state if requested
      if (g_platine2config.answer_to_this == 1)
      {
        g_platine2config.current_offset_value = EEPROM.readShort(EEPROM_ADDRESS_AS5048_OFFSET);
        g_platine2config.raw_magnet_angle = (g_platine2config.operation == 6)
            ? obj_angleSensor.getRotation()
            : obj_angleSensor.getRawRotation();
        CAN_frame_t l_tx_frame;
        for (int i = 0; i < 8; i++) l_tx_frame.data.u8[i] = g_platine2config.data[i];
        l_tx_frame.FIR.B.FF  = CAN_frame_std;
        l_tx_frame.MsgID     = 27;
        l_tx_frame.FIR.B.DLC = 8;
        ESP32Can.CANWriteFrame(&l_tx_frame);
      }
    }
    if (rx_frame.FIR.B.RTR != CAN_RTR && rx_frame.MsgID == 42)
    {
      // External measurement data forwarded to ROS2
      for (int i = 0; i < 4; i++) g_meas2master.data[i] = rx_frame.data.u8[i];
    }
  }

  // ── Periodic publish + failsafe (~50 Hz) ──────────────────────────────────
  if (millis() - g_ms_time_differenze_publish >= TIME_MS_PUBLISH_FREQUENCY)
  {
    g_ms_time_differenze_publish = millis();

    // Only publish if the agent is connected; skip otherwise
    if (g_agent_connected)
    {
      msg_pub_meas.data = g_meas2master.adc_value;
      RCSOFTCHECK(rcl_publish(&pub_meas, &msg_pub_meas, NULL));

      g_actual_angles[0] = obj_angleSensor.getRotation() * g_as_sign[g_this_joint - 1];
      msg_pub_angles.joint1 = g_actual_angles[0];
      msg_pub_angles.joint2 = g_actual_angles[1];
      msg_pub_angles.joint3 = g_actual_angles[2];
      msg_pub_angles.joint4 = g_actual_angles[3];
      msg_pub_angles.joint5 = g_actual_angles[4];
      msg_pub_angles.joint6 = g_actual_angles[5];
      RCSOFTCHECK(rcl_publish(&pub_angles, &msg_pub_angles, NULL));

      // FIX: explicit cast to long for consistency with g_actual_velocities type
      g_actual_velocities[0] = (long)(tmc.get_vactual() / g_motor_transmission[g_this_joint - 1]);
      msg_pub_velocities.joint1 = g_actual_velocities[0];
      msg_pub_velocities.joint2 = g_actual_velocities[1];
      msg_pub_velocities.joint3 = g_actual_velocities[2];
      msg_pub_velocities.joint4 = g_actual_velocities[3];
      msg_pub_velocities.joint5 = g_actual_velocities[4];
      msg_pub_velocities.joint6 = g_actual_velocities[5];
      RCSOFTCHECK(rcl_publish(&pub_velocities, &msg_pub_velocities, NULL));
    }

    // Failsafe: runs regardless of agent state — hardware safety is always on
    if (millis() - tmc.get_last_time_of_set_velocity() > TIME_MS_TIMEOUT_STOP)
    {
      tmc.set_velocity(0);
      g_master2slave.led_green = 0;
      g_master2slave.led_blue  = 0;
      g_ma2sl_led_red = 255;
    }

    // Update NeoPixel only when a value has changed
    if (g_led_rgb[0] != g_ma2sl_led_red         ||
        g_led_rgb[1] != g_master2slave.led_green ||
        g_led_rgb[2] != g_master2slave.led_blue)
    {
      g_led_rgb[0] = g_ma2sl_led_red;
      g_led_rgb[1] = g_master2slave.led_green;
      g_led_rgb[2] = g_master2slave.led_blue;
      obj_pixels[0] = makeRGBVal(g_led_rgb[0], g_led_rgb[1], g_led_rgb[2]);
      ws2812_setColors(1, obj_pixels);
    }
  }

  // ── micro-ROS spin ────────────────────────────────────────────────────────
  if (g_agent_connected)
  {
    RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1)));
  }
}

// ─── Nullpunktfahrt (homing) for this axis ────────────────────────────────────
// PID drives the joint to position 0. The AS5048 reads 8192 at the zero point
// due to its offset encoding, so the setpoint is 8192. Timeout prevents stall.
void this_axis_do_Nullpunktfahrt(boolean l_thisjointisatgoal, long l_starttime)
{
  obj_init_PID.SetMode(AUTOMATIC);
  obj_init_PID.SetOutputLimits(-5000, 5000);
  g_Setpoint_obj_init_PID = 8192;

  while (!l_thisjointisatgoal && millis() - l_starttime < TIME_MS_TIMEOUT_NULLPUNKTFART)
  {
    // Breathing green LED during homing
    obj_pixels[0] = makeRGBVal(0, (uint8_t)(125 + 125 * sin(millis() / 50.0f)), 0);
    ws2812_setColors(1, obj_pixels);

    g_Input_obj_init_PID = (double)(obj_angleSensor.getRotation() * g_as_sign[g_this_joint - 1] + 8192);
    obj_init_PID.Compute();
    tmc.set_velocity((long)(g_Output_obj_init_PID * g_motor_transmission[g_this_joint - 1]));

    // Goal: angle within 5 counts AND motor speed below threshold
    if (abs(obj_angleSensor.getRotation()) < 5 &&
        abs(tmc.get_vtarget()) < abs((long)(25.0f * g_motor_transmission[g_this_joint - 1])))
    {
      tmc.set_velocity(0);
      l_thisjointisatgoal = true;
    }
    delay(10);
  }

  obj_pixels[0] = makeRGBVal(0, 0, 0);
  ws2812_setColors(1, obj_pixels);
}