/*
 * main_teensy.c
 *
 * Direct VCU code port for Teensy boards.
 * This file mirrors the vcu26E main loop and safety logic
 * while using Zephyr ADC/CAN/GPIO APIs for Teensy.
 */

#include <zephyr.h>
#include <sys/printk.h>
#include <device.h>
#include <drivers/adc.h>
#include <drivers/can.h>
#include <drivers/gpio.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#define ADC_RESOLUTION_BITS 12
#define ADC_SAMPLE_BUFFER_SIZE 1

#define APPS1_ADC_CHANNEL 14
#define APPS2_ADC_CHANNEL 15
#define BSE_ADC_CHANNEL 0

#define ADC_VOLTAGE_SCALE 3.3f

#define INVERTER_COMMAND_ID 0x0C0U
#define INVERTER_DIRECTION_FORWARD 0x00U
#define INVERTER_ENABLE 0x01U
#define INVERTER_DISABLE 0x00U

#define APPS1_MIN 1.4f
#define APPS1_MAX 3.2f
#define APPS2_MIN 0.4f
#define APPS2_MAX 1.4f
#define BSE_MIN 0.3f
#define BSE_MAX 1.3f

#define BSE_THRESHOLD_PERCENT 40.0f
#define TORQUE_CLAMP_MIN 0.0f
#define TORQUE_CLAMP_MAX 2000.0f

#define APPS_PERCENT_DIFF_MAX 20.0f
#define APPS_VALID_LOWER 0.0f
#define APPS_VALID_UPPER 110.0f

#define LOOP_DELAY_MS 10

typedef struct {
    uint32_t curTick;
    uint32_t duration;
    bool hasStarted;
    bool hasFailed;
    uint32_t failTick;
} Timer;

static float appsPrev1 = 0.0f;
static float appsPrev2 = 0.0f;
static float appsRaw01 = 0.0f;
static float appsRaw11 = 0.0f;
static float appsRaw21 = 0.0f;
static float appsRaw02 = 0.0f;
static float appsRaw12 = 0.0f;
static float appsRaw22 = 0.0f;

static const struct device *adc_dev = DEVICE_DT_GET(DT_NODELABEL(adc1));
static const struct device *can_dev = DEVICE_DT_GET(DT_NODELABEL(flexcan1));
static const struct gpio_dt_spec status_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static int16_t adc_sample_buffer[ADC_SAMPLE_BUFFER_SIZE];
static bool adc_ready = false;
static bool can_ready = false;
static bool led_ready = false;

static void timerStart(Timer *t, uint32_t duration)
{
    if (!t->hasStarted) {
        t->curTick = k_uptime_get_32();
        t->duration = duration;
        t->hasStarted = true;
    }
}

static void timerReset(Timer *t)
{
    t->duration = 0;
    t->hasStarted = false;
    t->hasFailed = false;
}

static bool timerExpires(Timer *t)
{
    if (t->hasStarted) {
        uint32_t currentTick = k_uptime_get_32();
        if ((currentTick - t->curTick) >= t->duration) {
            t->failTick = currentTick;
            return true;
        }
    }
    return false;
}

static int configure_adc_channel(uint8_t channel)
{
    struct adc_channel_cfg cfg = {
        .gain = ADC_GAIN_1,
        .reference = ADC_REF_VDD_1,
        .acquisition_time = ADC_ACQ_TIME_DEFAULT,
        .channel_id = channel,
        .differential = 0,
    };

    return adc_channel_setup(adc_dev, &cfg);
}

static int read_adc_raw(uint8_t channel, uint32_t *raw_value)
{
    struct adc_sequence seq = {
        .channels = BIT(channel),
        .buffer = adc_sample_buffer,
        .buffer_size = sizeof(adc_sample_buffer),
        .resolution = ADC_RESOLUTION_BITS,
        .oversampling = 0,
        .calibrate = false,
    };

    int err = adc_read(adc_dev, &seq);
    if (err == 0) {
        *raw_value = (uint32_t)adc_sample_buffer[0];
    }
    return err;
}

static float adc_raw_to_voltage(uint32_t raw)
{
    return ((float)raw / (float)((1U << ADC_RESOLUTION_BITS) - 1U)) * ADC_VOLTAGE_SCALE;
}

static void ADC_APPSCollection(float *readings)
{
    if (!adc_ready) {
        readings[0] = 0.0f;
        readings[1] = 0.0f;
        return;
    }

    uint32_t raw;
    if (read_adc_raw(APPS1_ADC_CHANNEL, &raw) == 0) {
        readings[0] = adc_raw_to_voltage(raw);
    } else {
        readings[0] = 0.0f;
    }

    if (read_adc_raw(APPS2_ADC_CHANNEL, &raw) == 0) {
        readings[1] = adc_raw_to_voltage(raw);
    } else {
        readings[1] = 0.0f;
    }
}

static float ADC_BSECollection(void)
{
    if (!adc_ready) {
        return 0.0f;
    }
    uint32_t raw;
    if (read_adc_raw(BSE_ADC_CHANNEL, &raw) == 0) {
        return adc_raw_to_voltage(raw);
    }
    return 0.0f;
}

static float APPS_CalculateActivationPercentage(float adc, char channel)
{
    if (channel == 1) {
        if (adc < APPS1_MIN || adc > APPS1_MAX) {
            return -1.0f;
        }
        if (adc <= 1.82f) {
            if (adc < 1.5f) {
                return 62.5f * (adc - 1.4f);
            }
            return 62.5f * (adc - 1.4f);
        } else if (adc <= 2.14f) {
            return 20.0f + 62.5f * (adc - 1.82f);
        } else if (adc <= 2.46f) {
            return 40.0f + 62.5f * (adc - 2.14f);
        } else if (adc <= 2.72f) {
            return 60.0f + 76.92f * (adc - 2.46f);
        }
        return 80.0f + 52.63f * (adc - 2.72f);
    }

    if (adc < APPS2_MIN || adc > APPS2_MAX) {
        return -1.0f;
    }
    if (adc <= 0.66f) {
        return 125.0f * (adc - 0.4f);
    } else if (adc <= 0.82f) {
        return 20.0f + 125.0f * (adc - 0.66f);
    } else if (adc <= 0.98f) {
        return 40.0f + 125.0f * (adc - 0.82f);
    } else if (adc <= 1.16f) {
        return 60.0f + 111.11f * (adc - 0.98f);
    }
    return 80.0f + 142.86f * (adc - 1.16f);
}

static float Drive_CalculateBrakesActivation(float bseRaw)
{
    return 100.0f * (bseRaw - BSE_MIN) / (BSE_MAX - BSE_MIN);
}

static void Inverter_TransmitCANMessage(uint16_t torque, uint8_t direction, uint8_t inverterEnable)
{
    struct can_frame frame = {
        .id = INVERTER_COMMAND_ID,
        .dlc = 8U,
        .flags = 0U,
        .data = {0},
    };

    frame.data[0] = (uint8_t)(torque & 0xFF);
    frame.data[1] = (uint8_t)((torque >> 8) & 0xFF);
    frame.data[2] = 0;
    frame.data[3] = 0;
    frame.data[4] = direction;
    frame.data[5] = inverterEnable;
    frame.data[6] = 0;
    frame.data[7] = 0;

    if (can_ready && device_is_ready(can_dev)) {
        can_send(can_dev, &frame, K_MSEC(20));
    }
}

static void Inverter_DisableInverter(void)
{
    Inverter_TransmitCANMessage(0, INVERTER_DIRECTION_FORWARD, INVERTER_DISABLE);
}

static char APPS_ImplausibilityCheck(Timer *t, float appsFiltered1, float appsFiltered2)
{
    char currentFaultState = 0;

    if (appsFiltered1 > APPS_VALID_UPPER || appsFiltered1 < APPS_VALID_LOWER) {
        currentFaultState = 1;
    }
    if (appsFiltered2 > APPS_VALID_UPPER || appsFiltered2 < APPS_VALID_LOWER) {
        currentFaultState = 1;
    }
    if (fabsf(appsFiltered1 - appsFiltered2) > APPS_PERCENT_DIFF_MAX) {
        currentFaultState = 1;
    }

    if (currentFaultState == 1) {
        if (!t->hasFailed) {
            timerStart(t, 100);
            t->hasFailed = true;
        }
    } else {
        timerReset(t);
        t->hasFailed = false;
        currentFaultState = 0;
    }

    if (t->hasFailed && timerExpires(t)) {
        return 1;
    }
    return 0;
}

static char BSE_ImplausibilityCheck(Timer *t, float bseRaw)
{
    char currentFaultState = 0;

    if (bseRaw < BSE_MIN || bseRaw > BSE_MAX) {
        currentFaultState = 1;
    }

    if (currentFaultState == 1) {
        if (!t->hasFailed) {
            timerStart(t, 100);
            t->hasFailed = true;
        }
    } else {
        timerReset(t);
        t->hasFailed = false;
        currentFaultState = 0;
    }

    if (t->hasFailed && timerExpires(t)) {
        return 1;
    }
    return 0;
}

static float APPS_SlewFilter(float appsADC, char channel)
{
    if (channel == 1) {
        appsRaw01 = appsRaw11;
        appsRaw11 = appsRaw21;
        appsRaw21 = appsADC;

        float a = appsRaw01;
        float b = appsRaw11;
        float c = appsRaw21;
        if (a > b) { float t = a; a = b; b = t; }
        if (b > c) { float t = b; b = c; c = t; }
        if (a > b) { float t = a; a = b; b = t; }
        float appsMed = b;

        const float appsDt = 0.001f * LOOP_DELAY_MS;
        float appsDv = appsMed - appsPrev1;
        float appsMaxDv = 1.5f * appsDt;
        if (appsDv > appsMaxDv) {
            appsMed = appsPrev1 + appsMaxDv;
        }
        if (appsDv < -appsMaxDv) {
            appsMed = appsPrev1 - appsMaxDv;
        }
        appsPrev1 = appsMed;
        return appsMed;
    }

    appsRaw02 = appsRaw12;
    appsRaw12 = appsRaw22;
    appsRaw22 = appsADC;

    float a = appsRaw02;
    float b = appsRaw12;
    float c = appsRaw22;
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { float t = b; b = c; c = t; }
    if (a > b) { float t = a; a = b; b = t; }
    float appsMed = b;

    const float appsDt = 0.001f * LOOP_DELAY_MS;
    float appsDv = appsMed - appsPrev2;
    float appsMaxDv = 1.5f * appsDt;
    if (appsDv > appsMaxDv) {
        appsMed = appsPrev2 + appsMaxDv;
    }
    if (appsDv < -appsMaxDv) {
        appsMed = appsPrev2 - appsMaxDv;
    }
    appsPrev2 = appsMed;
    return appsMed;
}

void main(void)
{
    int err;
    adc_ready = device_is_ready(adc_dev);
    can_ready = device_is_ready(can_dev);
    led_ready = device_is_ready(status_led.port);

    printk("vcu26E Teensy Zephyr port starting...\n");
    if (!adc_ready) {
        printk("Warning: ADC device not ready\n");
    }
    if (!can_ready) {
        printk("Warning: CAN device not ready\n");
    }
    if (!led_ready) {
        printk("Warning: LED device not ready\n");
    }

    if (adc_ready) {
        err = configure_adc_channel(APPS1_ADC_CHANNEL);
        if (err) {
            printk("APPS1 ADC channel config failed: %d\n", err);
            adc_ready = false;
        }
        err = configure_adc_channel(APPS2_ADC_CHANNEL);
        if (err) {
            printk("APPS2 ADC channel config failed: %d\n", err);
            adc_ready = false;
        }
        err = configure_adc_channel(BSE_ADC_CHANNEL);
        if (err) {
            printk("BSE ADC channel config failed: %d\n", err);
            adc_ready = false;
        }
    }

    if (led_ready) {
        err = gpio_pin_configure_dt(&status_led, GPIO_OUTPUT_INACTIVE);
        if (err) {
            printk("Status LED config failed: %d\n", err);
            led_ready = false;
        }
    }

    if (can_ready) {
        err = can_set_mode(can_dev, CAN_MODE_NORMAL);
        if (err) {
            printk("CAN mode set failed: %d\n", err);
            can_ready = false;
        } else {
            err = can_start(can_dev);
            if (err) {
                printk("CAN start failed: %d\n", err);
                can_ready = false;
            }
        }
    }

    Timer appsTimer = {0};
    Timer bseTimer = {0};
    float APPSData[2] = {0.0f, 0.0f};
    float appsFiltered1 = 0.0f;
    float appsFiltered2 = 0.0f;
    float appsFiltered = 0.0f;
    float torqueCommand = 0.0f;
    float bseRaw = 0.0f;
    float bseGradient = 0.0f;
    uint32_t counter = 0;
    char implausibilityTriggered = 0;

    if (can_ready) {
        Inverter_DisableInverter();
    }

    while (1) {
        counter++;

        ADC_APPSCollection(APPSData);
        bseRaw = ADC_BSECollection();

        appsFiltered1 = APPS_SlewFilter(APPSData[0], 1);
        appsFiltered2 = APPS_SlewFilter(APPSData[1], 2);

        appsFiltered1 = APPS_CalculateActivationPercentage(appsFiltered1, 1);
        appsFiltered2 = APPS_CalculateActivationPercentage(appsFiltered2, 2);

        if (counter > 100) {
            if (BSE_ImplausibilityCheck(&bseTimer, bseRaw)) {
                implausibilityTriggered = 1;
            }
            if (APPS_ImplausibilityCheck(&appsTimer, appsFiltered1, appsFiltered2)) {
                implausibilityTriggered = 1;
            }
        }

        appsFiltered = (appsFiltered1 + appsFiltered2) * 0.5f;
        torqueCommand = 2000.0f * (appsFiltered / 100.0f);
        bseGradient = Drive_CalculateBrakesActivation(bseRaw);

        if (implausibilityTriggered) {
            if (can_ready) {
                Inverter_DisableInverter();
            }
            torqueCommand = 0.0f;
        }

        if (bseGradient > BSE_THRESHOLD_PERCENT) {
            if (torqueCommand > 500.0f) {
                implausibilityTriggered = 1;
            }
            if (led_ready) {
                gpio_pin_set_dt(&status_led, 1);
            }
            torqueCommand = 0.0f;
        } else {
            if (led_ready) {
                gpio_pin_set_dt(&status_led, 0);
            }
            if (torqueCommand <= 10.0f) {
                torqueCommand = 0.0f;
            }
            if (torqueCommand >= TORQUE_CLAMP_MAX) {
                torqueCommand = TORQUE_CLAMP_MAX;
            }
        }

        if (can_ready) {
            Inverter_TransmitCANMessage((uint16_t)torqueCommand,
                                        INVERTER_DIRECTION_FORWARD,
                                        torqueCommand > 0.0f ? INVERTER_ENABLE : INVERTER_DISABLE);
        }

        printk("loop=%u APPS1=%0.2f APPS2=%0.2f BSE=%0.2f TQ=%0.0f BRK=%0.2f IMPL=%d\n",
               counter, APPSData[0], APPSData[1], bseRaw,
               torqueCommand, bseGradient, implausibilityTriggered);

        k_msleep(LOOP_DELAY_MS);
    }
}
