#include "lorawan.h"
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/gpio.h"

#define LORA_UART uart1
#define LORA_TX_PIN 4
#define LORA_RX_PIN 5

void init_lora(void) {
    uart_init(LORA_UART, 9600);
    gpio_set_function(LORA_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(LORA_RX_PIN, GPIO_FUNC_UART);
}

static bool send_lora_cmd(const char *cmd, const char *expected, int timeout_ms) {

    uart_puts(LORA_UART, cmd);
    uart_puts(LORA_UART, "\r\n");

    char buf[160] = {0};
    int idx = 0;
    absolute_time_t deadline = make_timeout_time_ms(timeout_ms);

    while (!time_reached(deadline)) {

        if (uart_is_readable(LORA_UART)) {

            char c = uart_getc(LORA_UART);

            if (idx < (int)sizeof(buf) - 1) {
                buf[idx++] = c;
                buf[idx] = '\0';
            }

            if (c == '\n' && strstr(buf, expected) != NULL) {

                if (strcmp(cmd, "AT+JOIN") == 0) {
                    return strstr(buf, "Network joined") != NULL;
                }

                return true;
            }
        }
    }

    printf("[LoRaWAN] Timeout: %s\n", expected);

    return false;
}

bool join_lora(const char *appkey) {

    if (!send_lora_cmd("AT", "+AT: OK", 2000)) {
        return false;
    }

    if (!send_lora_cmd("AT+MODE=LWOTAA", "+MODE: LWOTAA", 2000)) {
        return false;
    }

    char key_cmd[96];

    snprintf(key_cmd, sizeof(key_cmd),
             "AT+KEY=APPKEY,\"%s\"", appkey);

    if (!send_lora_cmd(key_cmd, "+KEY: APPKEY", 2000)) {
        printf("AppKey configuration failed!\n");
        return false;
    }

    if (!send_lora_cmd("AT+CLASS=A", "+CLASS: A", 2000)) {
        return false;
    }

    if (!send_lora_cmd("AT+PORT=8", "+PORT: 8", 2000)) {
        return false;
    }

    // Try to join up to three times
    for (int i = 0; i < 3; i++) {

        printf("\nJoin attempt %d of 3\n", i + 1);

        if (send_lora_cmd("AT+JOIN", "+JOIN: Done", 20000)) {
            return true;
        }

        sleep_ms(2000);
    }

    return false;
}

void send_lora_status(bool lora_joined, const char *msg) {
    if (!lora_joined) {
        return;
    }
    char cmd[120];
    snprintf(cmd, sizeof(cmd), "AT+MSG=\"%s\"", msg);
    send_lora_cmd(cmd, "Done", 15000);
}