// =============================================================================
//  Helene Robotic Arm – Master Joint Node (Bidirectional Serial Version)
//  Platform : ESP32 (PlatformIO)
// =============================================================================

#include <Arduino.h>
#include "Motor.h"
#include <AS5048A.h>
#include <EEPROM.h>
#include <PID_v1.h>
#include <ESP32CAN.h>
#include "ws2812.h"

// ── Pin map ──────────────────────────────────────────────────────────────────
#define PIN_CS_TMC         15
#define PIN_EN_TMC         16
#define PIN_CS_INT_AMS     17   
#define PIN_CS_EXT_AMS     18   
#define PIN_NEOPIXEL       32
#define PIN_JOINT_ID_BIT3  33
#define PIN_JOINT_ID_BIT2  25
#define PIN_JOINT_ID_BIT1  26
#define PIN_JOINT_ID_BIT0  27

// ── EEPROM layout ────────────────────────────────────────────────────────────
#define EEPROM_SIZE                   64
#define EEPROM_ADDR_HOMING_ENABLED     1   
#define EEPROM_ADDR_AS5048_OFFSET     10   

// ── Timing constants ─────────────────────────────────────────────────────────
#define MS_HOMING_TIMEOUT            7500  
#define MS_PUBLISH_PERIOD              19  // ~50 Hz
#define MS_WATCHDOG_TIMEOUT           300  

#define SERIAL_BAUDRATE             576000 

// ── CAN frame union types ────────────────────────────────────────────────────
typedef union {
    struct { long angle; long velocity; };
    uint8_t data[8];
} CanSlave2Master;
CanSlave2Master g_slave2master;

typedef union {
    struct {
        uint8_t operation_ident; 
        uint8_t reserved;
        uint8_t led_green;
        uint8_t led_blue;
        long    target_velocity;
    };
    uint8_t data[8];
} CanMaster2Slave;
CanMaster2Slave g_master2slave;

CAN_device_t CAN_cfg;

// ── Per-joint configuration ──────────────────────────────────────────────────
static const float k_motor_transmission[6] = { 3.5f, -84.48f, -37.77f, -4.75f, -3.0f, 1.0f };
static const int   k_as_sign[6]            = { 1, 1, -1, 1, 1, 1 };
static const bool  k_high_motor_current[6] = { true, true, true, false, true, false };
static const int   k_homing_order[6]       = { 2, 3, 4, 5, 1, 6 };

// ── Runtime state ────────────────────────────────────────────────────────────
int  g_this_joint          = 1;   
int  g_homing_enabled      = 0;   

long g_target_velocities[6] = {0,0,0,0,0,0}; 
long g_actual_velocities[6] = {0,0,0,0,0,0}; 
long g_actual_angles[6]     = {0,0,0,0,0,0}; 

uint8_t g_led_rgb[3]   = {1, 1, 1};  
uint8_t g_led_red_flag = 0;           

long g_last_publish_ms           = 0;
long g_last_velocity_received_ms = 0;

// ── Hardware objects ─────────────────────────────────────────────────────────
Motor   tmc(PIN_CS_TMC, PIN_EN_TMC, 10000, 10000, false);
AS5048A angleSensor(PIN_CS_EXT_AMS);
rgbVal *pixels;

// ── Homing PID controller ────────────────────────────────────────────────────
double g_pid_input, g_pid_output, g_pid_setpoint;
PID homingPID(&g_pid_input, &g_pid_output, &g_pid_setpoint, 30.0, 0.05, 0.0, P_ON_E, DIRECT);

void error_loop() {
    while (true) {
        pixels[0] = makeRGBVal(255, 0, 0); ws2812_setColors(1, pixels); delay(200);
        pixels[0] = makeRGBVal(0,   0, 0); ws2812_setColors(1, pixels); delay(200);
    }
}

void do_homing_this_axis() {
    homingPID.SetMode(AUTOMATIC);
    homingPID.SetOutputLimits(-5000, 5000);
    g_pid_setpoint = 8192;
    bool reached = false;
    long startTime = millis();

    while (!reached && millis() - startTime < MS_HOMING_TIMEOUT) {
        pixels[0] = makeRGBVal(0, (uint8_t)(125 + 125 * sinf(millis() / 50.0f)), 0);
        ws2812_setColors(1, pixels);

        g_pid_input = (double)(angleSensor.getRotation() * k_as_sign[g_this_joint - 1] + 8192);
        homingPID.Compute();
        tmc.set_velocity((long)(g_pid_output * k_motor_transmission[g_this_joint - 1]));

        if (abs(angleSensor.getRotation()) < 5 && abs(tmc.get_vtarget()) < abs((long)(25.0f * k_motor_transmission[g_this_joint - 1]))) {
            tmc.set_velocity(0);
            reached = true;
        }
        delay(10);
    }
    pixels[0] = makeRGBVal(0, 0, 0);
    ws2812_setColors(1, pixels);
}

void setup() {
    Serial.begin(SERIAL_BAUDRATE);
    // Set a short timeout for serial parsing to keep the loop fast
    Serial.setTimeout(2); 

    tmc.disable_motor();
    pinMode(PIN_CS_INT_AMS,    OUTPUT);
    pinMode(PIN_CS_EXT_AMS,    OUTPUT);
    pinMode(PIN_JOINT_ID_BIT3, INPUT_PULLUP);
    pinMode(PIN_JOINT_ID_BIT2, INPUT_PULLUP);
    pinMode(PIN_JOINT_ID_BIT1, INPUT_PULLUP);
    pinMode(PIN_JOINT_ID_BIT0, INPUT_PULLUP);
    digitalWrite(PIN_CS_INT_AMS, HIGH);
    digitalWrite(PIN_CS_EXT_AMS, HIGH);
    delay(10);

    g_this_joint = (!digitalRead(PIN_JOINT_ID_BIT0) * 1)
                 + (!digitalRead(PIN_JOINT_ID_BIT1) * 2)
                 + (!digitalRead(PIN_JOINT_ID_BIT2) * 4)
                 + (!digitalRead(PIN_JOINT_ID_BIT3) * 8);

    ws2812_init(PIN_NEOPIXEL, LED_WS2812B);
    pixels = (rgbVal *)malloc(sizeof(rgbVal));
    pixels[0] = makeRGBVal(0, 0, 0);
    ws2812_setColors(1, pixels);

    if (g_this_joint != 1) g_this_joint = 1;

    EEPROM.begin(EEPROM_SIZE);
    g_homing_enabled = EEPROM.read(EEPROM_ADDR_HOMING_ENABLED);
    uint16_t asOffset = EEPROM.readShort(EEPROM_ADDR_AS5048_OFFSET);

    if (g_homing_enabled != 0 && g_homing_enabled != 1) {
        g_homing_enabled = 0;
        EEPROM.write(EEPROM_ADDR_HOMING_ENABLED, 0);
        EEPROM.commit();
    }
    if (asOffset > 16384) {
        asOffset = 0;
        EEPROM.writeShort(EEPROM_ADDR_AS5048_OFFSET, 0);
        EEPROM.commit();
    }

    CAN_cfg.speed     = CAN_SPEED_200KBPS;
    CAN_cfg.tx_pin_id = GPIO_NUM_5;
    CAN_cfg.rx_pin_id = GPIO_NUM_4;
    CAN_cfg.rx_queue  = xQueueCreate(100, sizeof(CAN_frame_t));
    ESP32Can.CANInit();

    for (int i = 0; i < g_this_joint; i++) {
        pixels[0] = makeRGBVal(0, 0, 255); ws2812_setColors(1, pixels); delay(200);
        pixels[0] = makeRGBVal(0, 0, 0);   ws2812_setColors(1, pixels); delay(200);
    }
    tmc.enable_motor();
    tmc.set_current(k_high_motor_current[g_this_joint - 1]);
    for (int i = g_this_joint; i < 6; i++) delay(400);

    angleSensor.init();
    angleSensor.setZeroPosition(asOffset);

    bool sensorOk = false;
    for (int i = 0; i < 20; i++) {
        if (angleSensor.getRawRotation() != 0) { sensorOk = true; break; }
    }
    if (!sensorOk) error_loop(); 

    delay(1500); 

    if (g_homing_enabled == 1) {
        bool finished = false;
        int homing_step = 1;
        while (!finished) {
            int target_joint = k_homing_order[homing_step - 1];
            if (target_joint == g_this_joint) {
                do_homing_this_axis();
            } else {
                g_master2slave.operation_ident = 2;
                g_master2slave.target_velocity = 0;
                CAN_frame_t tx;
                tx.FIR.B.FF  = CAN_frame_std;
                tx.MsgID     = target_joint;
                tx.FIR.B.DLC = 8;
                memcpy(tx.data.u8, g_master2slave.data, 8);
                ESP32Can.CANWriteFrame(&tx);

                xQueueReset(CAN_cfg.rx_queue);
                bool slave_done = false;
                long t0 = millis();
                while (!slave_done && millis() - t0 < MS_HOMING_TIMEOUT) {
                    CAN_frame_t rx;
                    while (xQueueReceive(CAN_cfg.rx_queue, &rx, 3 * portTICK_PERIOD_MS) == pdTRUE) {
                        if (rx.FIR.B.RTR != CAN_RTR && rx.MsgID == (10 + target_joint)) {
                            slave_done = true;
                        }
                    }
                }
            }
            homing_step++;
            if (homing_step > 6) finished = true;
        }
    }

    g_last_velocity_received_ms = millis();

    // Solid red = System ready
    pixels[0] = makeRGBVal(255, 0, 0);
    ws2812_setColors(1, pixels);
}

void loop() {
    // ── 1. Receive incoming commands from PC Serial ──────────────────────────
    if (Serial.available() > 0) {
        // Look for the header prefix "V:"
        if (Serial.peek() == 'V') {
            Serial.read(); // Consume 'V'
            Serial.read(); // Consume ':'
            
            // Parse 6 comma-separated integers from the serial stream
            for (int i = 0; i < 6; i++) {
                g_target_velocities[i] = Serial.parseInt();
            }
            
            // Flush any remaining characters until the newline
            while (Serial.available() > 0 && Serial.peek() != '\n') {
                Serial.read();
            }
            if (Serial.available() > 0) Serial.read(); // Consume '\n'

            // Reset watchdog timer on successful packet receipt
            g_last_velocity_received_ms = millis();
            g_led_red_flag = 0; // Clear watchdog warning state

            // Apply command to the local driver (Joint 1)
            tmc.set_velocity((long)(g_target_velocities[0] * k_motor_transmission[g_this_joint - 1]));

            // Forward commands to slave joints (2 to 6) over CAN bus
            for (int i = 1; i < 6; i++) {
                g_master2slave.operation_ident = 1; // Normal operation mode
                g_master2slave.target_velocity = g_target_velocities[i];

                CAN_frame_t tx;
                tx.FIR.B.FF  = CAN_frame_std;
                tx.MsgID     = i + 1; // Joint 2 -> CAN ID 2, Joint 6 -> CAN ID 6
                tx.FIR.B.DLC = 8;
                memcpy(tx.data.u8, g_master2slave.data, 8);
                ESP32Can.CANWriteFrame(&tx);
            }
        } else {
            // Drop invalid/garbage characters to keep the buffer clean
            Serial.read();
        }
    }

    // ── 2. Receive feedback CAN frames from slave joints ─────────────────────
    CAN_frame_t rx;
    while (xQueueReceive(CAN_cfg.rx_queue, &rx, 3 * portTICK_PERIOD_MS) == pdTRUE) {
        if (rx.FIR.B.RTR != CAN_RTR && rx.MsgID >= 12 && rx.MsgID <= 16) {
            memcpy(g_slave2master.data, rx.data.u8, 8);
            int idx = rx.MsgID - 11;
            g_actual_angles[idx]     = g_slave2master.angle;
            g_actual_velocities[idx] = g_slave2master.velocity;
        }
    }

    // ── 3. Safety Watchdog ───────────────────────────────────────────────────
    // If no command is received from the PC within the timeout window, stop motion
    if (millis() - g_last_velocity_received_ms > MS_WATCHDOG_TIMEOUT) {
        tmc.set_velocity(0);
        for (int i = 0; i < 6; i++) {
            g_target_velocities[i] = 0;
        }
        g_led_red_flag = 255; // Trigger red alert status
    }

    // ── 4. Periodic feedback streaming to PC (~50 Hz) ────────────────────────
    if (millis() - g_last_publish_ms >= MS_PUBLISH_PERIOD) {
        g_last_publish_ms = millis();

        // Update Joint 1 feedback from local hardware
        long raw_angle       = angleSensor.getRotation() * k_as_sign[g_this_joint - 1];
        g_actual_angles[0]   = raw_angle;
        g_actual_velocities[0] = tmc.get_vactual() / k_motor_transmission[g_this_joint - 1];

        // Format and stream out clean text payload: "ANGLE,VELOCITY"
        Serial.print(((float)g_actual_angles[0] / 16384.0f) * 2.0f * PI, 4);
        Serial.print(",");
        Serial.println(((float)g_actual_velocities[0] / 16384.0f) * 2.0f * PI, 4);

        // Update NeoPixel status if a state change occurred
        if (g_led_rgb[0] != g_led_red_flag) {
            g_led_rgb[0] = g_led_red_flag;
            pixels[0]    = makeRGBVal(g_led_rgb[0], 0, 0);
            ws2812_setColors(1, pixels);
        }
    }
}