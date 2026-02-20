/*
 * STM8S003F3P6TR + WS2812 (NeoPixel) example
 * Toolchain: Cosmic C compiler + STVD
 *
 * Data pin: PD3 (change WS_PORT/WS_PIN_MASK below if needed)
 * MCU clock: 16 MHz HSI (configured in clock_init)
 */

#include <iostm8s003f3.h>
#include <stdint.h>

#define WS_PORT_ODR   PD_ODR
#define WS_PORT_DDR   PD_DDR
#define WS_PORT_CR1   PD_CR1
#define WS_PORT_CR2   PD_CR2
#define WS_PIN_MASK   ((uint8_t)0x08) /* PD3 */

#define LED_COUNT     10
#define BREATH_MAX    80U
#define BREATH_STEP_DELAY_US 2500U

#define WS_HIGH()     (WS_PORT_ODR |= WS_PIN_MASK)
#define WS_LOW()      (WS_PORT_ODR &= (uint8_t)(~WS_PIN_MASK))
#define NOP()         _asm("nop")

static void delay_us(uint16_t us)
{
    /* ~1 us loop at 16 MHz (coarse, only used for reset/latch and frame pacing) */
    while (us--) {
        NOP(); NOP(); NOP(); NOP();
        NOP(); NOP(); NOP(); NOP();
        NOP(); NOP(); NOP(); NOP();
        NOP(); NOP(); NOP();
    }
}

static void clock_init(void)
{
    /* HSI prescaler = 1 => fMASTER = 16 MHz */
    CLK_CKDIVR = 0x00;
}

static void gpio_init(void)
{
    /* PD3 push-pull, fast mode */
    WS_PORT_DDR |= WS_PIN_MASK;
    WS_PORT_CR1 |= WS_PIN_MASK;
    WS_PORT_CR2 |= WS_PIN_MASK;
    WS_LOW();
}

/*
 * WS2812 timing at 800 kHz (1.25 us/bit), tuned for 16 MHz STM8.
 * Interrupts must be disabled while streaming data.
 *
 * These NOP counts are practical starting values for Cosmic build on STM8.
 * Verify with an oscilloscope and fine-tune if your optimization settings differ.
 */
static void ws_send_bit_1(void)
{
    WS_HIGH();
    NOP(); NOP(); NOP(); NOP(); NOP(); NOP(); NOP();
    WS_LOW();
    NOP(); NOP(); NOP();
}

static void ws_send_bit_0(void)
{
    WS_HIGH();
    NOP(); NOP();
    WS_LOW();
    NOP(); NOP(); NOP(); NOP(); NOP(); NOP();
}

static void ws_send_byte(uint8_t value)
{
    uint8_t i;
    for (i = 0; i < 8; i++) {
        if ((value & 0x80U) != 0U) {
            ws_send_bit_1();
        } else {
            ws_send_bit_0();
        }
        value <<= 1;
    }
}

static void ws_show_rgb(uint8_t r, uint8_t g, uint8_t b, uint8_t count)
{
    uint8_t i;

    _asm("sim"); /* disable interrupts */

    for (i = 0; i < count; i++) {
        /* WS2812 byte order is GRB */
        ws_send_byte(g);
        ws_send_byte(r);
        ws_send_byte(b);
    }

    _asm("rim"); /* enable interrupts */

    /* reset/latch: low for >50 us */
    delay_us(80);
}

static uint8_t scale8(uint8_t value, uint8_t brightness)
{
    /* 8-bit scaling: result = value * brightness / 255 */
    return (uint8_t)(((uint16_t)value * (uint16_t)brightness) >> 8);
}

static void breathe_color(uint8_t r, uint8_t g, uint8_t b)
{
    uint8_t level;

    /* Fade in */
    for (level = 0; level < BREATH_MAX; level++) {
        ws_show_rgb(scale8(r, level), scale8(g, level), scale8(b, level), LED_COUNT);
        delay_us(BREATH_STEP_DELAY_US);
    }

    /* Fade out */
    for (level = BREATH_MAX; level > 0; level--) {
        ws_show_rgb(scale8(r, level), scale8(g, level), scale8(b, level), LED_COUNT);
        delay_us(BREATH_STEP_DELAY_US);
    }
}

int main(void)
{
    clock_init();
    gpio_init();

    while (1) {
        /* Breathing effect for 10 RGB LEDs */
        breathe_color(0xFF, 0x00, 0x00); /* red breathe */
        breathe_color(0x00, 0xFF, 0x00); /* green breathe */
        breathe_color(0x00, 0x00, 0xFF); /* blue breathe */
        breathe_color(0xFF, 0xFF, 0xFF); /* white breathe */
    }
}
