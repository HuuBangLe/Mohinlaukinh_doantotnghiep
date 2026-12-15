#include "hardware/encoder.h"
#include <math.h>
#include "hardware/gpio.h"

#define MAX_GPIO_PINS 30

static Encoder_t *s_encoder_map[MAX_GPIO_PINS] = {NULL};

bool Encoder_init(Encoder_t *enc, int pinECD, float tilexung) {
    if (enc == NULL || pinECD < 0 || pinECD >= MAX_GPIO_PINS || tilexung <= 0.0f) {
        return false;
    }

    gpio_init((uint)pinECD);
    gpio_set_dir((uint)pinECD, GPIO_IN);

    enc->pinECD = pinECD;
    enc->tilexung = tilexung;
    enc->soxung = 0;
    enc->soxungtruoc = 0;
    enc->deltaxung = 0;
    enc->rpm = 0.0f;

    s_encoder_map[pinECD] = enc;
    return true;
}

void encoder_handle_irq(uint gpio, uint32_t events) {
    if (gpio < MAX_GPIO_PINS && s_encoder_map[gpio] != NULL) {
        if (events & GPIO_IRQ_EDGE_RISE) {
            s_encoder_map[gpio]->soxung++;
        }
    }
}

float Encoder_to_rpm(Encoder_t *enc, float deltaTime) {
    if (enc == NULL || !isfinite(deltaTime) || deltaTime <= 0.0f ||
        !isfinite(enc->tilexung) || enc->tilexung <= 0.0f) {
        return 0.0f;
    }

    uint32_t current_count = enc->soxung;
    enc->deltaxung = (int32_t)(current_count - (uint32_t)enc->soxungtruoc);
    enc->soxungtruoc = (int32_t)current_count;

    float revo = (float)enc->deltaxung / enc->tilexung;
    enc->rpm = (revo * 60.0f) / deltaTime;

    return enc->rpm;
}