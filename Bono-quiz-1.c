#include <math.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_adc/adc_oneshot.h"
#include "driver/ledc.h"
#include "driver/timer.h"
#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"


#define a 1
#define b 3
#define c 21
#define d 19
#define e 33
#define f 5
#define g 17
#define display_1 23
#define display_2 22
#define display_3 32
#define boton_1 16
#define boton_2 4
#define led_1 0
#define led_2 2
#define octo_continuo1 14
#define octo_continuo2 12
//gpio 18 no usar, es para PMW

#define SAMPLE_PERIOD_US 1000

uint64_t timer_value = 0;
int raw;
int adc_raw;
int voltage_mv;
int valor_display; 
static uint8_t actual_display = 0;
static volatile bool flag = false;
static volatile bool flag_boton_1 = false;
static volatile bool flag_boton_2 = false;
static volatile int cen = 0;
static volatile int dec = 0;
static volatile int uni = 0;
static volatile int gira_izq = 0;
static volatile int gira_der = 0;
static volatile int ledc_duty = 0;

int pines[] = {a, b, c, d, e, f, g};
bool numero[10][7] = {
    {1,1,1,1,1,1,0}, 
    {0,1,1,0,0,0,0}, 
    {1,1,0,1,1,0,1}, 
    {1,1,1,1,0,0,1}, 
    {0,1,1,0,0,1,1}, 
    {1,0,1,1,0,1,1}, 
    {1,0,1,1,1,1,1}, 
    {1,1,1,0,0,0,0}, 
    {1,1,1,1,1,1,1}, 
    {1,1,1,1,0,1,1}  
    };


static bool IRAM_ATTR mux(void *args){
flag = true;
return false;
}

static void IRAM_ATTR isr_boton_1(void* arg){
static uint64_t last_time = 0;
    uint64_t now = 0;
    timer_get_counter_value(TIMER_GROUP_1, TIMER_1, &now);
    if (now - last_time > 200000) {
        last_time = now;
    flag_boton_1 = true;

    }   
}

static void IRAM_ATTR isr_boton_2(void* arg){
static uint64_t last_time = 0;
    uint64_t now = 0;
    timer_get_counter_value(TIMER_GROUP_1, TIMER_1, &now);
    if (now - last_time > 200000) {
        last_time = now;
    flag_boton_2 = true;

    }   
}

void app_main(){

timer_config_t timer_conf = {
    .divider = 80,
    .counter_dir = TIMER_COUNT_UP,
    .counter_en = TIMER_PAUSE,
    .alarm_en = TIMER_ALARM_DIS, 
    .auto_reload = TIMER_AUTORELOAD_DIS,
};
timer_init(TIMER_GROUP_0, TIMER_0, &timer_conf);
timer_set_counter_value(TIMER_GROUP_0, TIMER_0, 0);
timer_start(TIMER_GROUP_0, TIMER_0);


adc_oneshot_unit_handle_t adc1_handle;

adc_oneshot_unit_init_cfg_t init_config = {
    .unit_id = ADC_UNIT_1,
};
adc_oneshot_new_unit(&init_config, &adc1_handle);

adc_oneshot_chan_cfg_t chan_config = {
    .bitwidth = ADC_BITWIDTH_DEFAULT,
    .atten = ADC_ATTEN_DB_12,
}; 
adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_6, &chan_config);

adc_oneshot_read(adc1_handle, ADC_CHANNEL_6, &raw);

timer_set_counter_value(TIMER_GROUP_0, TIMER_0, 0);

adc_cali_handle_t adc_cali_handle;

adc_cali_line_fitting_config_t cali_config = {
    .unit_id = ADC_UNIT_1,
    .atten = ADC_ATTEN_DB_12,
    .bitwidth = ADC_BITWIDTH_DEFAULT,
};
adc_cali_create_scheme_line_fitting(&cali_config, &adc_cali_handle);
adc_oneshot_read(adc1_handle, ADC_CHANNEL_6, &raw);
adc_cali_raw_to_voltage(adc_cali_handle, raw, &voltage_mv);

ledc_timer_config_t ledc_timer = {
    .speed_mode = LEDC_LOW_SPEED_MODE,
    .timer_num = LEDC_TIMER_0,
    .duty_resolution = LEDC_TIMER_12_BIT,
    .freq_hz = 4500,
    .clk_cfg = LEDC_AUTO_CLK,
};
ledc_timer_config(&ledc_timer);

ledc_channel_config_t ledc_channel = {
    .speed_mode = LEDC_LOW_SPEED_MODE,
    .channel = LEDC_CHANNEL_0,
    .timer_sel = LEDC_TIMER_0,
    .intr_type = LEDC_INTR_DISABLE,
    .gpio_num = 18,
    .duty = 0,
    .hpoint = 0,
};
ledc_channel_config(&ledc_channel);

timer_config_t mux_config = {
    .divider = 80,
    .counter_dir = TIMER_COUNT_UP,
    .counter_en = TIMER_PAUSE,
    .alarm_en = TIMER_ALARM_EN,
    .auto_reload = true,
};
timer_init(TIMER_GROUP_0, TIMER_1, &mux_config);
timer_set_counter_value(TIMER_GROUP_0, TIMER_1, 0);
timer_set_alarm_value(TIMER_GROUP_0, TIMER_1, 1000);
timer_isr_callback_add(TIMER_GROUP_0, TIMER_1, mux, NULL, 0);
timer_enable_intr(TIMER_GROUP_0, TIMER_1);
timer_start(TIMER_GROUP_0, TIMER_1);

timer_config_t debounce_config = {
    .divider = 80,
    .counter_dir = TIMER_COUNT_UP,
    .counter_en = TIMER_PAUSE,
    .alarm_en = TIMER_ALARM_DIS,
    .auto_reload = false
};
timer_init(TIMER_GROUP_1, TIMER_1, &debounce_config);
timer_set_counter_value(TIMER_GROUP_1, TIMER_1, 0);
timer_start(TIMER_GROUP_1, TIMER_1);

gpio_config_t out_config = {
    .pin_bit_mask = (1ULL << a) | (1ULL << b) | (1ULL << c) | (1ULL << d) | (1ULL << e) | (1ULL << f) | (1ULL << g) 
                    | (1ULL << display_1) | (1ULL << display_2) | (1ULL << display_3) | (1ULL << led_1) | (1ULL << led_2) | (1ULL << octo_continuo1)
                    | (1ULL << octo_continuo2),
    .mode = GPIO_MODE_OUTPUT,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .pull_up_en = GPIO_PULLUP_DISABLE,
    .intr_type = GPIO_INTR_DISABLE,
};
gpio_config(&out_config);

gpio_config_t in_config = {
    .pin_bit_mask = (1ULL << boton_1) | (1ULL << boton_2),
    .mode = GPIO_MODE_INPUT,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .pull_up_en = GPIO_PULLUP_ENABLE,
    .intr_type = GPIO_INTR_NEGEDGE,
};
gpio_config(&in_config);
gpio_install_isr_service(0);
gpio_isr_handler_add(boton_1, isr_boton_1, NULL);
gpio_isr_handler_add(boton_2, isr_boton_2, NULL);

gpio_set_level(led_1, 1);
gpio_set_level(led_2, 0);
gpio_set_level(octo_continuo1, 1);  
gpio_set_level(octo_continuo2, 0);
gira_izq = 1;
gira_der = 0;

while(1){

    timer_get_counter_value(TIMER_GROUP_0, TIMER_0, &timer_value);

    if(timer_value >= SAMPLE_PERIOD_US){
        adc_oneshot_read(adc1_handle, ADC_CHANNEL_6, &adc_raw);
        timer_set_counter_value(TIMER_GROUP_0, TIMER_0, 0);

        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, ledc_duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);

        ledc_duty = adc_raw;

        valor_display = (adc_raw * 100)/4095;
        
        cen = valor_display / 100;
        dec = (valor_display / 10) % 10;
        uni = valor_display % 10;

    }

    if(flag_boton_1){
        flag_boton_1 = false;

        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
        
        gpio_set_level(octo_continuo1, 0);
        gpio_set_level(octo_continuo2, 0);
        
        vTaskDelay(pdMS_TO_TICKS(1000));
        
        gpio_set_level(led_1, 1);
        gpio_set_level(led_2, 0);
        gpio_set_level(octo_continuo1, 1);
        gpio_set_level(octo_continuo2, 0);

        gira_izq = 1;
        gira_der = 0;
    }

    if(flag_boton_2){
        flag_boton_2 = false;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);

        gpio_set_level(octo_continuo1, 0);
        gpio_set_level(octo_continuo2, 0);

        vTaskDelay(pdMS_TO_TICKS(1000));

        gpio_set_level(led_1, 0);
        gpio_set_level(led_2, 1);
        gpio_set_level(octo_continuo1, 0);
        gpio_set_level(octo_continuo2, 1);

        gira_izq = 0;
        gira_der = 1;
    }

    if(flag){
        flag = false;
        if(actual_display == 0){
            gpio_set_level(display_1, 1);
            gpio_set_level(display_2, 0);
            gpio_set_level(display_3, 0);

            for(int i = 0; i < 7; i++){
                gpio_set_level(pines[i], numero[cen][i]);
            }
            actual_display = 1;
        }else if(actual_display == 1)
        {
            gpio_set_level(display_1, 0);
            gpio_set_level(display_2, 1);
            gpio_set_level(display_3, 0);

            for(int i = 0; i < 7; i++){
                gpio_set_level(pines[i], numero[dec][i]);
            }
            actual_display = 2;
        }else if(actual_display == 2)
        {
            gpio_set_level(display_1, 0);
            gpio_set_level(display_2, 0);
            gpio_set_level(display_3, 1);

            for(int i = 0; i < 7; i++){
                gpio_set_level(pines[i], numero[uni][i]);
            }
            actual_display = 0;
        }

    }

    vTaskDelay(pdMS_TO_TICKS(1));
}


}