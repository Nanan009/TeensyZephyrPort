#include <zephyr.h>
#include <sys/printk.h>
#include <device.h>
#include <drivers/gpio.h>
#include <devicetree.h>

#if DT_NODE_HAS_STATUS(DT_ALIAS(led0), okay)
static const struct gpio_dt_spec status_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
#define LED_AVAILABLE 1
#else
#define LED_AVAILABLE 0
#endif

#define BLINK_INTERVAL_MS 100
#define CAN_SIM_INTERVAL_MS 250
#define HEARTBEAT_INTERVAL_MS 1000

static void blink_thread(void *, void *, void *)
{
    bool led_state = false;

    while (1) {
        if (LED_AVAILABLE && device_is_ready(status_led.port)) {
            gpio_pin_set_dt(&status_led, (int)led_state);
        } else {
            printk("[blink] LED %s\n", led_state ? "ON" : "OFF");
        }

        led_state = !led_state;
        k_msleep(BLINK_INTERVAL_MS);
    }
}

static void can_sim_thread(void *, void *, void *)
{
    uint32_t packet_id = 0xC0;
    uint8_t payload = 0;

    while (1) {
        printk("[can] simulated frame id=0x%02X payload=0x%02X\n", packet_id, payload);
        payload++;
        k_msleep(CAN_SIM_INTERVAL_MS);
    }
}

static void heartbeat_thread(void *, void *, void *)
{
    while (1) {
        printk("[heartbeat] teensy40 demo alive\n");
        k_msleep(HEARTBEAT_INTERVAL_MS);
    }
}

K_THREAD_STACK_DEFINE(blink_stack, 512);
K_THREAD_STACK_DEFINE(can_stack, 512);
K_THREAD_STACK_DEFINE(heartbeat_stack, 512);

static struct k_thread blink_thread_data;
static struct k_thread can_thread_data;
static struct k_thread heartbeat_thread_data;

void main(void)
{
    printk("Teensy 4.0 multi-thread demo starting...\n");

#if LED_AVAILABLE
    if (!device_is_ready(status_led.port)) {
        printk("[warn] LED device not ready\n");
    } else if (gpio_pin_configure_dt(&status_led, GPIO_OUTPUT_INACTIVE) != 0) {
        printk("[warn] failed to configure LED pin\n");
    }
#else
    printk("[warn] no led0 alias available on this board\n");
#endif

    k_thread_create(&blink_thread_data, blink_stack,
                    K_THREAD_STACK_SIZEOF(blink_stack),
                    blink_thread, NULL, NULL, NULL,
                    K_PRIO_PREEMPT(5), 0, K_NO_WAIT);
    k_thread_name_set(&blink_thread_data, "blink");

    k_thread_create(&can_thread_data, can_stack,
                    K_THREAD_STACK_SIZEOF(can_stack),
                    can_sim_thread, NULL, NULL, NULL,
                    K_PRIO_PREEMPT(10), 0, K_NO_WAIT);
    k_thread_name_set(&can_thread_data, "can_sim");

    k_thread_create(&heartbeat_thread_data, heartbeat_stack,
                    K_THREAD_STACK_SIZEOF(heartbeat_stack),
                    heartbeat_thread, NULL, NULL, NULL,
                    K_PRIO_PREEMPT(15), 0, K_NO_WAIT);
    k_thread_name_set(&heartbeat_thread_data, "heartbeat");

    while (1) {
        k_msleep(5000);
    }
}
