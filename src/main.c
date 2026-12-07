#include <stdio.h>
#include <math.h>

#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// ADC configuration
#define ADC_GPIO         GPIO_NUM_4
#define ADC_BITWIDTH     ADC_BITWIDTH_12
#define ADC_ATTEN        ADC_ATTEN_DB_12
#define SAMPLE_PERIOD_MS 100

// Nominal voltage conversion
#define ADC_MAX_CODE      4095
#define ADC_FULL_SCALE_MV 3300.0f

static const char *TAG = "ADC_CALIBRATION";

static adc_oneshot_unit_handle_t adc_handle;
static adc_cali_handle_t adc_cali_handle;

static adc_unit_t adc_unit;
static adc_channel_t adc_channel;

// ADC initialization
static void init_adc(void)
{
    ESP_ERROR_CHECK(
        adc_oneshot_io_to_channel(
            ADC_GPIO,
            &adc_unit,
            &adc_channel
        )
    );

    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = adc_unit
    };

    ESP_ERROR_CHECK(
        adc_oneshot_new_unit(
            &unit_config,
            &adc_handle
        )
    );

    adc_oneshot_chan_cfg_t channel_config = {
        .bitwidth = ADC_BITWIDTH,
        .atten = ADC_ATTEN
    };

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc_handle,
            adc_channel,
            &channel_config
        )
    );

    ESP_LOGI(TAG,
             "GPIO%d -> ADC%d_CH%d",
             (int) ADC_GPIO,
             (int) adc_unit + 1,
             (int) adc_channel);

    ESP_LOGI(TAG, "Resolution: 12 bit");
    ESP_LOGI(TAG, "Attenuation: 12 dB");
    ESP_LOGI(TAG, "Sample period: %d ms",
             SAMPLE_PERIOD_MS);
}

// ADC calibration initialization
static void init_adc_calibration(void)
{
    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = adc_unit,
        .chan = adc_channel,
        .atten = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH
    };

    ESP_ERROR_CHECK(
        adc_cali_create_scheme_curve_fitting(
            &cali_config,
            &adc_cali_handle
        )
    );

    ESP_LOGI(TAG, "Calibration: Curve Fitting");
}

// Read raw ADC value
static int read_adc_raw(void)
{
    int raw = 0;

    ESP_ERROR_CHECK(
        adc_oneshot_read(
            adc_handle,
            adc_channel,
            &raw
        )
    );

    return raw;
}

// Manual voltage conversion in millivolts
static float raw_to_voltage_manual(int raw)
{
    return raw * ADC_FULL_SCALE_MV / ADC_MAX_CODE;
}

// Calibrated voltage conversion in millivolts
static int raw_to_voltage_calibrated(int raw)
{
    int voltage = 0;

    ESP_ERROR_CHECK(
        adc_cali_raw_to_voltage(
            adc_cali_handle,
            raw,
            &voltage
        )
    );

    return voltage;
}

// Calculate relative error
static float calculate_error(
    float manual_voltage,
    int calibrated_voltage)
{
    if (calibrated_voltage == 0) {
        return NAN;
    }

    return fabsf(
        manual_voltage - calibrated_voltage
    ) / fabsf((float) calibrated_voltage) * 100.0f;
}

// Print table header
static void print_table_header(void)
{
    printf("\n");
    printf(" RAW   U_manual(mV)   U_cali(mV)   Error(%%)\n");
    printf("-------------------------------------------\n");
}

// Application entry point
void app_main(void)
{
    init_adc();
    init_adc_calibration();

    print_table_header();

    while (1) {
        int raw = read_adc_raw();

        float voltage_manual =
            raw_to_voltage_manual(raw);

        int voltage_calibrated =
            raw_to_voltage_calibrated(raw);

        float error = calculate_error(
            voltage_manual,
            voltage_calibrated
        );

        if (isnan(error)) {
            printf("%4d   %12.1f   %10d   %8s\n",
                   raw,
                   voltage_manual,
                   voltage_calibrated,
                   "N/A");
        } else {
            printf("%4d   %12.1f   %10d   %8.2f\n",
                   raw,
                   voltage_manual,
                   voltage_calibrated,
                   error);
        }

        vTaskDelay(
            pdMS_TO_TICKS(SAMPLE_PERIOD_MS)
        );
    }
}