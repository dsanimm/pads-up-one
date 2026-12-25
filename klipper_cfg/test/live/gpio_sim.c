// Replaces src/linux/gpio.c and analog.c for the live test: no GPIO chip needed.
// Inputs read 1 (every endstop is "pressed"). Outputs listed in PADSUP_PINS are logged to PADSUP_LOG
// as "<monotonic ns> <pin> <level>". analogN is read from the file $PADSUP_ADC/N, 0..4095.
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "command.h"
#include "gpio.h"
#include "internal.h"
#include "sched.h"
DECL_CONSTANT("ADC_MAX", 4095);
#define ANALOG_START (1<<12)
DECL_ENUMERATION_RANGE("pin", "gpio0", 0, MAX_GPIO_LINES);
DECL_ENUMERATION_RANGE("pin", "analog0", ANALOG_START, 8);
struct gpio_line { int pin, log; uint8_t state; };
static struct gpio_line lines[MAX_GPIO_LINES];
static int log_fd = -1;
static void put(struct gpio_line *l, uint8_t v) {
    if (l->log && log_fd >= 0) {
        struct timespec t; char b[64]; clock_gettime(CLOCK_MONOTONIC, &t);
        int n = snprintf(b, sizeof(b), "%lld %d %d\n", (long long)t.tv_sec * 1000000000 + t.tv_nsec, l->pin, v);
        if (write(log_fd, b, n) < 0) {}
    }
    l->state = v;
}
struct gpio_out gpio_out_setup(uint32_t pin, uint8_t val) {
    if (pin >= MAX_GPIO_LINES) shutdown("Not an output pin");
    struct gpio_line *l = &lines[pin]; l->pin = pin; char want[16], have[256];
    snprintf(want, sizeof(want), ",%u,", (unsigned)pin);
    snprintf(have, sizeof(have), ",%s,", getenv("PADSUP_PINS") ?: "");
    l->log = strstr(have, want) != NULL;
    if (log_fd < 0 && getenv("PADSUP_LOG")) log_fd = open(getenv("PADSUP_LOG"), O_WRONLY|O_CREAT|O_APPEND, 0644);
    put(l, !!val); return (struct gpio_out){ .line = l };
}
void gpio_out_reset(struct gpio_out g, uint8_t v) { put(g.line, !!v); }
void gpio_out_write(struct gpio_out g, uint8_t v) { put(g.line, !!v); }
void gpio_out_toggle_noirq(struct gpio_out g) { put(g.line, !g.line->state); }
void gpio_out_toggle(struct gpio_out g) { put(g.line, !g.line->state); }
struct gpio_in gpio_in_setup(uint32_t pin, int8_t p) {
    if (pin >= MAX_GPIO_LINES) shutdown("Not an input pin");
    return (struct gpio_in){ .line = &lines[pin] };
}
void gpio_in_reset(struct gpio_in g, int8_t p) {}
uint8_t gpio_in_read(struct gpio_in g) { return 1; }
struct gpio_adc gpio_adc_setup(uint32_t pin) {
    char n[256]; snprintf(n, sizeof(n), "%s/%d", getenv("PADSUP_ADC") ?: ".", (int)pin - ANALOG_START);
    int fd = open(n, O_RDONLY|O_CLOEXEC); if (fd < 0) shutdown("Unable to open adc file");
    return (struct gpio_adc){ .fd = fd };
}
uint32_t gpio_adc_sample(struct gpio_adc g) { return 0; }
uint16_t gpio_adc_read(struct gpio_adc g) {
    char b[16] = ""; if (pread(g.fd, b, sizeof(b) - 1, 0) <= 0) return 0; return atoi(b);
}
void gpio_adc_cancel_sample(struct gpio_adc g) {}
