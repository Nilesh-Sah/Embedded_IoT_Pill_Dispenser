#ifndef LORAWAN_H
#define LORAWAN_H

#include <stdbool.h>

void init_lora(void);
bool join_lora(const char *appkey);
void send_lora_status(bool lora_joined, const char *msg);

#endif