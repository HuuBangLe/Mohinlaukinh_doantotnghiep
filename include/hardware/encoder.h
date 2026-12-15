#ifndef ENCODER_H
#define ENCODER_H

#include <stdbool.h>
#include <stdint.h>
#include "pico/stdlib.h"

typedef struct {
    int pinECD;
    volatile uint32_t soxung;
    int32_t soxungtruoc;
    float tilexung;
    float rpm;
    int32_t deltaxung;
} Encoder_t;

bool Encoder_init(Encoder_t *enc, int pinECD, float tilexung);
void encoder_handle_irq(uint gpio, uint32_t events);
float Encoder_to_rpm(Encoder_t *enc, float deltaTime);

#endif // ENCODER_H