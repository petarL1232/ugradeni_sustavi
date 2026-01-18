
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/i2c.h"
#include "esp_adc/adc_oneshot.h"

//SSD1306 driver (nopnop2002)
#include "ssd1306.h"

#include <portmacro.h>
#include "esp_system.h"
#include "nvs_flash.h"

#include "esp_bt.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_bt_main.h"
#include "esp_bt_defs.h"
#include "esp_gatt_common_api.h"

#define TAG "SMART PLANT PUFF"
#define PLANT_APP_ID 0x55
#define PLANT_SERVICE_UUID 0x00FF
#define PLANT_CHAR_UUID 0xFF01

static uint16_t service_handle;
static esp_gatt_if_t gatts_if_global = 0;

// I2C
#define I2C_SDA 6
#define I2C_SCL 7
#define OLED_RESET_PIN -1
//OLED dimenzije
#define OLED_W 128
#define OLED_H 64


// ADC, pumpa i senzori vlage tla
#define MOISTURE_CH ADC_CHANNEL_1
#define MOISTURE_THRESHOLD 2000 // ispod ovoga je "suho"
#define PUMP_DURATION_MS 2000
#define PUMP_COOLDOWN_MS 10000 // nakon rada mora čekati 10 sekundi
#define MOISTURE_CH2 0       // drugi senzor, primjer (GPIO35 na ESP32)
#define WATER_THRESHOLD 1500 // prag vlage za alarm
#define PUMP_PIN 10
static bool pumpOn = false;
static int64_t pumpStartTime = 0;
static int64_t lastPumpStopTime = 0;

// BME280
#define BME280_ADDR 0x76 // ili 0x77
#define I2C_PORT I2C_NUM_0

//DHT11
#define DHT11_PIN 11

//buzzer
#define BUZZER_PIN 12

//CH
#define DATA_PIN 23  // DS
#define LATCH_PIN 5  // ST_CP
#define CLOCK_PIN 18 // SH_CP

//bluetooth
#define GATTS_NUM_HANDLE_TEST 4
#define CHAR_VAL_LEN_MAX 1

static uint16_t service_handle;
static esp_gatt_if_t gatts_if_global;

static void init_gpio(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PUMP_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_set_level(PUMP_PIN, 0);
}

// Bluetooth
static void start_advertising(void)
{
    esp_ble_adv_params_t adv_params = {
        .adv_int_min = 0x20,
        .adv_int_max = 0x40,
        .adv_type = ADV_TYPE_IND,
        .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
        .channel_map = ADV_CHNL_ALL,
        .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
    };
    ESP_ERROR_CHECK(esp_ble_gap_start_advertising(&adv_params));
}

static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event)
    {
    case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
        ESP_LOGI(TAG, "Advertising started");
        break;
    default:
        break;
    }
}

// glavni dio
static void gatts_profile_event_handler(esp_gatts_cb_event_t event,
                                        esp_gatt_if_t gatts_if,
                                        esp_ble_gatts_cb_param_t *param)
{
    switch (event)
    {
    case ESP_GATTS_REG_EVT:
    {
        ESP_LOGI(TAG, "ESP_GATTS_REG_EVT");

        esp_gatt_srvc_id_t service_id = {
            .is_primary = true,
            .id = {
                .inst_id = 0x00,
                .uuid = {
                    .len = ESP_UUID_LEN_16,
                    .uuid = {.uuid16 = PLANT_SERVICE_UUID},
                },
            },
        };

        ESP_ERROR_CHECK(esp_ble_gatts_create_service(gatts_if, &service_id, 4));
        gatts_if_global = gatts_if;
        break;
    }

    case ESP_GATTS_CREATE_EVT:
    {
        service_handle = param->create.service_handle;
        ESP_LOGI(TAG, "Service created");

        // Dodaj karakteristiku
        esp_bt_uuid_t char_uuid = {
            .len = ESP_UUID_LEN_16,
            .uuid = {.uuid16 = PLANT_CHAR_UUID},
        };

        esp_gatt_char_prop_t prop = ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_READ;

        esp_attr_value_t char_val = {
            .attr_max_len = 1,
            .attr_len = 1,
            .attr_value = (uint8_t *)"\0",
        };

        ESP_ERROR_CHECK(esp_ble_gatts_add_char(service_handle, &char_uuid,
                                               ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
                                               prop, &char_val, NULL));

        ESP_ERROR_CHECK(esp_ble_gatts_start_service(service_handle));
        start_advertising();
        break;
    }

    case ESP_GATTS_WRITE_EVT:
    {
        if (param->write.len > 0)
        {
            uint8_t val = param->write.value[0];
            if (val == '1' || val == 1)
            {
                pumpOn = 1;
                gpio_set_level(PUMP_PIN, 1);
                ESP_LOGI(TAG, "Pumpa ON");
            }
            else
            {
                pumpOn = 0;
                gpio_set_level(PUMP_PIN, 0);
                ESP_LOGI(TAG, "Pumpa OFF");
            }
        }
        break;
    }

    default:
        break;
    }
}

static void init_ble(void)
{
    esp_err_t ret = esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
    ESP_ERROR_CHECK(ret);

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_event_handler));
    ESP_ERROR_CHECK(esp_ble_gatts_register_callback(gatts_profile_event_handler));

    ESP_ERROR_CHECK(esp_ble_gatts_app_register(PLANT_APP_ID));
}
// 74HC595
void shift_register_init(void)
{
    gpio_config_t io_conf = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << DATA_PIN) | (1ULL << LATCH_PIN) | (1ULL << CLOCK_PIN),
    };
    gpio_config(&io_conf);
    ESP_LOGI(TAG, "74HC595 init done");
}

static void shift_register_write(uint8_t data)
{
    // pocetak prijenosa
    gpio_set_level(LATCH_PIN, 0);

    for (int i = 7; i >= 0; i--)
    {
        int bitVal = (data >> i) & 0x01;
        gpio_set_level(DATA_PIN, bitVal);
        gpio_set_level(CLOCK_PIN, 1);
        vTaskDelay(pdMS_TO_TICKS(5));
        gpio_set_level(CLOCK_PIN, 0);
    }

    // kraj prijenosa
    gpio_set_level(LATCH_PIN, 1);
}

void moisture_to_bar(int moisture_raw)
{
    uint8_t data = 0;
    // LED1 = zelena
    // LED8 = crvena
    //  obrnuo sam ali sve je isto ostalo
    if (moisture_raw >= 4000)
    {                // jako suho → samo zelena
        data = 0x80; // LED8
    }
    else if (moisture_raw >= 3500)
    {
        data = 0xC0;
    }
    else if (moisture_raw >= 3000)
    {
        data = 0xE0;
    }
    else if (moisture_raw >= 2500)
    {
        data = 0xF0; 
    }
    else if (moisture_raw >= 2000)
    {
        data = 0xF8; 
    }
    else if (moisture_raw >= 1500)
    {
        data = 0xFC; 
    }
    else if (moisture_raw >= 1000)
    {
        data = 0xFE;
    }
    else
    {                // jako vlažno
        data = 0xFF; // sve LEDice
    }

    shift_register_write(data);
}

void pump_led_animation(void)
{
    for (int i = 0; i < 8; i++)
    {
        shift_register_write(1 << i);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
void update_led_bar(int moisture_raw, bool pump_active)
{
    if (pump_active)
    {
        pump_led_animation();
    }
    else
    {
        moisture_to_bar(moisture_raw);
    }
}
// DHT11 driver
static void dht11_delay_us(uint32_t us)
{
    esp_rom_delay_us(us); // ESP-IDF ima ovo built-in
}

static int dht11_read_byte()
{
    int byte = 0;
    for (int i = 0; i < 8; i++)
    {
        // čekaj
        while (gpio_get_level(DHT11_PIN) == 0)
            ;
        // mjeri dužinu HIGH
        int t = 0;
        while (gpio_get_level(DHT11_PIN) == 1)
        {
            dht11_delay_us(1);
            t++;
            if (t > 100)
                break;
        }
        if (t > 40)
        { // duže HIGH znači "1"
            byte = (byte << 1) | 1;
        }
        else
        {
            byte = (byte << 1);
        }
    }
    return byte;
}

esp_err_t dht11_read(int *temperature, int *humidity)
{
    uint8_t data[5] = {0};

    // signal pocetak
    gpio_set_direction(DHT11_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(DHT11_PIN, 0);
    dht11_delay_us(20000);
    gpio_set_level(DHT11_PIN, 1);
    dht11_delay_us(40);
    gpio_set_direction(DHT11_PIN, GPIO_MODE_INPUT);

    // čekaj response od senzora
    while (gpio_get_level(DHT11_PIN) == 1)
        ;
    while (gpio_get_level(DHT11_PIN) == 0)
        ;
    while (gpio_get_level(DHT11_PIN) == 1)
        ;

    // čitaj 5 bajtova
    for (int i = 0; i < 5; i++)
    {
        data[i] = dht11_read_byte();
    }

    // provjera checksum
    if (((data[0] + data[1] + data[2] + data[3]) & 0xFF) != data[4])
    {
        ESP_LOGE(TAG, "Checksum error");
        return ESP_FAIL;
    }

    *humidity = data[0];
    *temperature = data[2];

    return ESP_OK;
}

// pomocne funkcije
static void i2c_delay()
{
    for (volatile int i = 0; i < 50; i++)
        ;
}

static void sda_high() { gpio_set_level(I2C_SDA, 1); }
static void sda_low() { gpio_set_level(I2C_SDA, 0); }
static void scl_high()
{
    gpio_set_level(I2C_SCL, 1);
    i2c_delay();
}
static void scl_low()
{
    gpio_set_level(I2C_SCL, 0);
    i2c_delay();
}

static void i2c_start()
{
    sda_high();
    scl_high();
    sda_low();
    scl_low();
}

static void i2c_stop()
{
    sda_low();
    scl_high();
    sda_high();
}

static void i2c_write_bit(uint8_t bit)
{
    if (bit)
        sda_high();
    else
        sda_low();
    scl_high();
    scl_low();
}

static uint8_t i2c_read_bit()
{
    gpio_set_direction(I2C_SDA, GPIO_MODE_INPUT);
    scl_high();
    uint8_t bit = gpio_get_level(I2C_SDA);
    scl_low();
    gpio_set_direction(I2C_SDA, GPIO_MODE_OUTPUT);
    return bit;
}
// logika za pumpu
void pump_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << PUMP_PIN,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);

    gpio_set_level(PUMP_PIN, 0); // pumpa OFF na startu
}

void pump_control(int moistureRaw)
{
    int64_t now = esp_timer_get_time() / 1000; // u ms je

    if (pumpOn)
    {
        //gasi
        if (now - pumpStartTime >= PUMP_DURATION_MS)
        {
            gpio_set_level(PUMP_PIN, 0);
            pumpOn = false;
            lastPumpStopTime = now;
            ESP_LOGI("PUMP", "Pump OFF");
        }
    }
    else
    {
        //pali
        if ((moistureRaw > MOISTURE_THRESHOLD) &&
            (now - lastPumpStopTime >= PUMP_COOLDOWN_MS))
        {

            gpio_set_level(PUMP_PIN, 1);
            pumpOn = true;
            pumpStartTime = now;
            ESP_LOGI("PUMP", "Pump ON");
        }
    }
}
void app_main(void)
{
    int temp_dht, hum_dht;

    pump_init();

    shift_register_init();

    gpio_reset_pin(BUZZER_PIN);
    gpio_set_direction(BUZZER_PIN, GPIO_MODE_OUTPUT);

    init_gpio();

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    // BLE init
    init_gpio();
    init_ble();

    // ADC
    adc_oneshot_unit_handle_t adc1;
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc1));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten = ADC_ATTEN_DB_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1, MOISTURE_CH, &chan_cfg));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1, MOISTURE_CH2, &chan_cfg));

    SSD1306_t dev;

    i2c_master_init(&dev, I2C_SDA, I2C_SCL, OLED_RESET_PIN);

    ssd1306_init(&dev, OLED_W, OLED_H);
    ssd1306_clear_screen(&dev, false);
    ssd1306_contrast(&dev, 0x7F); // umjeren kontrast ok se cini

    const char *title = "Pametna biljka";
    ssd1306_display_text(&dev, 0, title, strlen(title), false);
    ssd1306_show_buffer(&dev);

    bool screen = false;
    while (1)
    {
        if (dht11_read(&temp_dht, &hum_dht) == ESP_OK)
        {
            ESP_LOGI(TAG, "DHT11 Temp: %d C, Hum: %d%%", temp_dht, hum_dht);
        }
        else
        {
            ESP_LOGE(TAG, "Greska kod čitanja DHT11");
        }
        int raw1 = 0, raw2 = 0;
        esp_err_t err = adc_oneshot_read(adc1, MOISTURE_CH, &raw1);
        esp_err_t err2 = adc_oneshot_read(adc1, MOISTURE_CH2, &raw2);

        // buzzer
        if (raw2 > WATER_THRESHOLD)
        {
            ESP_LOGW(TAG, "Nema vode! Aktiviram buzzer.");
            gpio_set_level(BUZZER_PIN, 1); // upali buzzer
        }
        else
        {
            gpio_set_level(BUZZER_PIN, 0); // ugasi buzzer
        }

        if (err == ESP_OK && err2 == ESP_OK)
        {
            ESP_LOGI(TAG, "Soil moisture raw: %d", raw1);

            char line1[32], line2[32], line3[32], line4[32], line5[32];
            // zbog jednostavnosti prikazivati će se sve osim tlaka koji je suvišan u projektu "pametna biljka"

            snprintf(line1, sizeof(line1), "Tlo vlaz: %d", raw1);
            snprintf(line2, sizeof(line2), "Temp: %d C", temp_dht);
            snprintf(line3, sizeof(line3), "Zrak vlaz: %d%%", hum_dht);

            snprintf(line4, sizeof(line4), "Pumpa: %s", pumpOn ? "ON" : "OFF");
            snprintf(line5, sizeof(line5), "Voda: %s", raw2 > WATER_THRESHOLD ? "NEMA" : "IMA");

            pump_control(raw1);

            // ledice
            update_led_bar(raw1, pumpOn);

            // ponovno ispisuje ekran
            if (screen)
            {
                //prvi ekran
                ssd1306_clear_screen(&dev, false);
                ssd1306_display_text(&dev, 0, title, strlen(title), false);
                ssd1306_display_text(&dev, 2, line1, strlen(line1), false);
                ssd1306_display_text(&dev, 3, line2, strlen(line2), false);
                ssd1306_display_text(&dev, 4, line3, strlen(line3), false);
            }
            else
            {
                // drugi ekran
                ssd1306_clear_screen(&dev, false);
                ssd1306_display_text(&dev, 0, title, strlen(title), false);
                ssd1306_display_text(&dev, 2, line4, strlen(line4), false);
                ssd1306_display_text(&dev, 3, line5, strlen(line5), false);
            }
            screen = !screen;
            ssd1306_show_buffer(&dev);
        }
        else
        {
            ESP_LOGE(TAG, "ADC read error: %s", esp_err_to_name(err));
            ESP_LOGI(TAG, "Ili nesto drugo", esp_err_to_name(err));
        }

        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
