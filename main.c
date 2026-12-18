#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/i2c.h"
#include "hardware/gpio.h"
#include "lorawan.h"

// Pin assignments (check button pins on your board)
#define MOTOR_IN1 2
#define MOTOR_IN2 3
#define MOTOR_IN3 6
#define MOTOR_IN4 13

#define OPTO_PIN  28   // Opto sensor reads 0 when the slot is aligned
#define PIEZO_PIN 27   // Falling edge when a pill hits the piezo sensor

#define LED_PIN       20 // LED pins are GP20-GP22
#define BTN_CAL_PIN   9  // Calibration button
#define BTN_START_PIN 8  // Start button

#define LORA_UART uart1
#define LORA_TX_PIN 4
#define LORA_RX_PIN 5

#define EEPROM_I2C i2c0
#define EEPROM_SDA_PIN 16
#define EEPROM_SCL_PIN 17
#define EEPROM_ADDR 0x50 // Check the EEPROM address if needed

#define STEPS_PER_REV 4096 // Check the number of steps for your motor
#define COMPARTMENTS 8     // 7 pill slots and 1 calibration slot
#define PILL_SLOTS 7
#define STEP_DELAY_MS 7000 // 7 s between slots for now (30 s for the project test)

typedef struct {
    volatile bool pill_has_dropped;
} PiezoState;

// Functions

PiezoState *get_piezo_state(void) {
    static PiezoState piezo = {0};
    return &piezo;
}

// Piezo interrupt callback
void piezo_isr(uint gpio, uint32_t events) {
    if (gpio == PIEZO_PIN && (events & GPIO_IRQ_EDGE_FALL)) {

        PiezoState *ps = get_piezo_state();

        ps->pill_has_dropped = true;
    }
}

void start_piezo_detection(void) {
    PiezoState *ps = get_piezo_state();

    ps->pill_has_dropped = false;

    gpio_set_irq_enabled(
        PIEZO_PIN, GPIO_IRQ_EDGE_FALL, true
    );
}

void stop_piezo_detection(void) {
    gpio_set_irq_enabled(PIEZO_PIN, GPIO_IRQ_EDGE_FALL, false);
}

void sensed_a_pill(void) {
    printf("PILL DROPPED!\n");

}

void no_pill_detected(void) {
    printf("NO PILL DETECTED!\n");
}

void init_hw(void) {
    stdio_init_all();

    const uint motor_pins[4] = {MOTOR_IN1, MOTOR_IN2, MOTOR_IN3, MOTOR_IN4};
    for (int i = 0; i < 4; i++) {
        gpio_init(motor_pins[i]);
        gpio_set_dir(motor_pins[i], GPIO_OUT);
        gpio_put(motor_pins[i], 0);
    }

    gpio_init(OPTO_PIN);
    gpio_set_dir(OPTO_PIN, GPIO_IN);
    gpio_pull_up(OPTO_PIN);

    gpio_init(PIEZO_PIN);
    gpio_set_dir(PIEZO_PIN, GPIO_IN);
    gpio_pull_up(PIEZO_PIN);

    // Set up the piezo interrupt
    gpio_set_irq_enabled_with_callback(
        PIEZO_PIN,
        GPIO_IRQ_EDGE_FALL,
        true,
        piezo_isr
    );

    // Keep the interrupt off until dispensing starts
    stop_piezo_detection();

    gpio_init(LED_PIN);
    gpio_set_dir(LED_PIN, GPIO_OUT);
    gpio_put(LED_PIN, 0);

    gpio_init(BTN_CAL_PIN);
    gpio_set_dir(BTN_CAL_PIN, GPIO_IN);
    gpio_pull_up(BTN_CAL_PIN);

    gpio_init(BTN_START_PIN);
    gpio_set_dir(BTN_START_PIN, GPIO_IN);
    gpio_pull_up(BTN_START_PIN);

    init_lora();

    i2c_init(EEPROM_I2C, 100000);
    gpio_set_function(EEPROM_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(EEPROM_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(EEPROM_SDA_PIN);
    gpio_pull_up(EEPROM_SCL_PIN);
}

void blink_led(int times, int delay_ms) {
    for (int i = 0; i < times; i++) {
        gpio_put(LED_PIN, 1);
        sleep_ms(delay_ms);
        gpio_put(LED_PIN, 0);
        sleep_ms(delay_ms);
    }
}

void write_eeprom_state(int dispensed, bool turning) {
    uint8_t buf[4];
    buf[0] = 0x00;
    buf[1] = (uint8_t)dispensed;
    buf[2] = turning ? 1 : 0;
    buf[3] = 0xA5; // Marks the saved state as valid
    i2c_write_blocking(EEPROM_I2C, EEPROM_ADDR, buf, 4, false);
    sleep_ms(10);
}

void read_eeprom_state(int *dispensed, bool *turning) {
    uint8_t reg = 0x00;
    uint8_t data[3] = {0};
    i2c_write_blocking(EEPROM_I2C, EEPROM_ADDR, &reg, 1, true);
    i2c_read_blocking(EEPROM_I2C, EEPROM_ADDR, data, 3, false);

    if (data[2] == 0xA5 && data[0] <= PILL_SLOTS) {
        *dispensed = data[0];
        *turning = (data[1] == 1);
    } else {
        *dispensed = 0;
        *turning = false;
    }
}

void step_motor(int *step_idx) {
    const uint8_t seq[8][4] = {
        {1, 0, 0, 0},
        {1, 1, 0, 0},
        {0, 1, 0, 0},
        {0, 1, 1, 0},
        {0, 0, 1, 0},
        {0, 0, 1, 1},
        {0, 0, 0, 1},
        {1, 0, 0, 1}
    };

    int idx = *step_idx;
    gpio_put(MOTOR_IN1, seq[idx][0]);
    gpio_put(MOTOR_IN2, seq[idx][1]);
    gpio_put(MOTOR_IN3, seq[idx][2]);
    gpio_put(MOTOR_IN4, seq[idx][3]);

    *step_idx = (idx + 1) % 8;
    sleep_ms(2);
}

void stop_motor(void) {
    gpio_put(MOTOR_IN1, 0);
    gpio_put(MOTOR_IN2, 0);
    gpio_put(MOTOR_IN3, 0);
    gpio_put(MOTOR_IN4, 0);
}

void calibrate_wheel(int *step_idx) {
    // Make a full turn, then stop at the calibration slot
    printf("calibrating wheel\n");
    for (int i = 0; i < STEPS_PER_REV; i++) {
        step_motor(step_idx);
    }
    while (gpio_get(OPTO_PIN) != 0) {step_motor(step_idx);}
    stop_motor();
}

bool turn_one_slot_and_check_piezo(int *step_idx, int *dispensed) {

    PiezoState *ps = get_piezo_state();

    int slot_steps = STEPS_PER_REV / COMPARTMENTS;
    bool detected = false;

    // Avoid reporting the same detection twice
    bool pill_reported = false;
    write_eeprom_state(*dispensed, true);
    // Show the current compartment
    printf("\nCompartment %d of %d\n", *dispensed + 1, PILL_SLOTS);
    printf("Motor rotating...\n");
    start_piezo_detection();

    for (int i = 0; i < slot_steps; i++) {

        step_motor(step_idx);

        if (ps->pill_has_dropped && !pill_reported) {sensed_a_pill();pill_reported = true;}
    }

    stop_motor();

    printf("Motor stopped. Waiting for pill...\n");

    sleep_ms(300);

    stop_piezo_detection();
    detected = ps->pill_has_dropped;

    if (detected && !pill_reported) {
        sensed_a_pill();
    }
    else if (!detected) {
        no_pill_detected();
    }

    (*dispensed)++;
    write_eeprom_state(*dispensed, false);

    return detected;
}


// Main

int main(void) {
    init_hw();

    // Local variables
    int pills_dispensed = 0;
    int step_idx = 0;
    bool was_turning = false;
    const char *appkey = "3757719bc86a317435d0595f074119da";

    printf("Connecting to LoRaWAN...\n");

    bool lora_joined = join_lora(appkey);

    if (lora_joined) {
        printf("LoRaWAN CONNECTED!\n");
    } else {
        printf("LoRaWAN CONNECTION FAILED!\n");
    }

    read_eeprom_state(&pills_dispensed, &was_turning);
    send_lora_status(lora_joined, "boot");

    // If power was lost during a turn, recalibrate and return to the saved slot
    if (was_turning) {
        send_lora_status(lora_joined, "power loss during turn");
        calibrate_wheel(&step_idx);
        int slot_steps = STEPS_PER_REV / COMPARTMENTS;
        for (int i = 0; i < pills_dispensed * slot_steps; i++) {
            step_motor(&step_idx);
        }
        stop_motor();
        write_eeprom_state(pills_dispensed, false);
    }

    while (true) {
        if (pills_dispensed == 0) {

            // Blink the LED while checking the calibration button
            bool led_state = false;
            uint64_t last_blink = time_us_64();

            while (gpio_get(BTN_CAL_PIN) != 0) {

                if (time_us_64() - last_blink >= 250000) {

                    led_state = !led_state;
                    gpio_put(LED_PIN, led_state);

                    last_blink = time_us_64();
                }   sleep_ms(1);
            }

            gpio_put(LED_PIN, 0);
            sleep_ms(200);

            calibrate_wheel(&step_idx);
            write_eeprom_state(0, false);

            // Keep the LED on until the start button is pressed
            gpio_put(LED_PIN, 1);
            while (gpio_get(BTN_START_PIN) != 0) {
                sleep_ms(20);
            }
            gpio_put(LED_PIN, 0);
            sleep_ms(200);
        }

        while (pills_dispensed < PILL_SLOTS) {
            bool pill_ok = turn_one_slot_and_check_piezo(&step_idx, &pills_dispensed);

            if (pill_ok) {
                send_lora_status(lora_joined, "pill dispensed");
            } else {
                blink_led(5, 200);
                send_lora_status(lora_joined, "no pill detected");
            }

            if (pills_dispensed < PILL_SLOTS) {
                sleep_ms(STEP_DELAY_MS);
            }
        }

        // All 7 slots have been processed; start over
        send_lora_status(lora_joined, "dispenser empty");
        pills_dispensed = 0;
        write_eeprom_state(0, false);
    }
    return 0;
}