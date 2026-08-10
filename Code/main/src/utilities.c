#include "../headers/pins.h"
#include "../headers/utilities.h"

void utilities_init_leds()
{
    gpio_init(PF_LED0);
    gpio_set_dir(PF_LED0, GPIO_OUT);
    gpio_put(PF_LED0, 1);

    gpio_init(PF_LED1);
    gpio_set_dir(PF_LED1, GPIO_OUT);
    gpio_put(PF_LED1, 1);
}

void utilities_set_led(led l, led_power_state p)
{
    switch (l)
    {
    case led_0:
        if(p == led_on){
            gpio_put(PF_LED0, 0);
        }else{
            gpio_put(PF_LED0, 1);
        }
        break;
    
    case led_1:
        if(p == led_on){
            gpio_put(PF_LED1, 0);
        }else{
            gpio_put(PF_LED1, 1);
        }
        break;

    default:
        break;
    }
}
