#ifndef F_CPU
#define F_CPU 16000000UL

// #define F_CPU 8000000UL   // only change ATmega328PB on our PCB: 8 MHz 
#endif

#include <avr/io.h>
#include <avr/pgmspace.h>
#include <util/delay.h>

#include "i2c.h"
#include "distanceSensor.h"
#include "multiplexer.h"

// Register addresses from the Pololu VL53L0X library
#define SYSRANGE_START                 0x00
#define SYSTEM_SEQUENCE_CONFIG         0x01
#define SYSTEM_INTERRUPT_CONFIG_GPIO   0x0A
#define SYSTEM_INTERRUPT_CLEAR         0x0B
#define RESULT_INTERRUPT_STATUS        0x13
#define RESULT_RANGE_STATUS            0x14
#define MSRC_CONFIG_CONTROL            0x60
#define FINAL_RANGE_MIN_COUNT_RATE     0x44
#define DYNAMIC_SPAD_NUM_REQUESTED_REF 0x4E
#define DYNAMIC_SPAD_REF_EN_START_OFF  0x4F
#define GPIO_HV_MUX_ACTIVE_HIGH        0x84
#define VHV_CONFIG_PAD_SCL_SDA_EXTSUP   0x89
#define GLOBAL_CONFIG_SPAD_ENABLES_REF 0xB0
#define GLOBAL_CONFIG_REF_EN_START_SEL 0xB6
#define IDENTIFICATION_MODEL_ID        0xC0

// Save an internal sensor value needed for measurements
static uint8_t stop_var;

// Default sensor settings stored in flash memory
static const uint8_t tuning[][2] PROGMEM = {
    {0xFF, 0x01},
    {0x00, 0x00},
    {0xFF, 0x00},
    {0x09, 0x00},
    {0x10, 0x00},
    {0x11, 0x00},
    {0x24, 0x01},
    {0x25, 0xFF},
    {0x75, 0x00},
    {0xFF, 0x01},
    {0x4E, 0x2C},
    {0x48, 0x00},
    {0x30, 0x20},
    {0xFF, 0x00},
    {0x30, 0x09},
    {0x54, 0x00},
    {0x31, 0x04},
    {0x32, 0x03},
    {0x40, 0x83},
    {0x46, 0x25},
    {0x60, 0x00},
    {0x27, 0x00},
    {0x50, 0x06},
    {0x51, 0x00},
    {0x52, 0x96},
    {0x56, 0x08},
    {0x57, 0x30},
    {0x61, 0x00},
    {0x62, 0x00},
    {0x64, 0x00},
    {0x65, 0x00},
    {0x66, 0xA0},
    {0xFF, 0x01},
    {0x22, 0x32},
    {0x47, 0x14},
    {0x49, 0xFF},
    {0x4A, 0x00},
    {0xFF, 0x00},
    {0x7A, 0x0A},
    {0x7B, 0x00},
    {0x78, 0x21},
    {0xFF, 0x01},
    {0x23, 0x34},
    {0x42, 0x00},
    {0x44, 0xFF},
    {0x45, 0x26},
    {0x46, 0x05},
    {0x40, 0x40},
    {0x0E, 0x06},
    {0x20, 0x1A},
    {0x43, 0x40},
    {0xFF, 0x00},
    {0x34, 0x03},
    {0x35, 0x44},
    {0xFF, 0x01},
    {0x31, 0x04},
    {0x4B, 0x09},
    {0x4C, 0x05},
    {0x4D, 0x04},
    {0xFF, 0x00},
    {0x44, 0x00},
    {0x45, 0x20},
    {0x47, 0x08},
    {0x48, 0x28},
    {0x67, 0x00},
    {0x70, 0x04},
    {0x71, 0x01},
    {0x72, 0xFE},
    {0x76, 0x00},
    {0x77, 0x00},
    {0xFF, 0x01},
    {0x0D, 0x01},
    {0xFF, 0x00},
    {0x80, 0x01},
    {0x01, 0xF8},
    {0xFF, 0x01},
    {0x8E, 0x01},
    {0x00, 0x01},
    {0xFF, 0x00},
    {0x80, 0x00}
};


// Allow access to the internal sensor registers
static void unlock_registers(uint8_t addr) {

    reg_write(addr, 0x80, 0x01);
    reg_write(addr, 0xFF, 0x01);
    reg_write(addr, 0x00, 0x00);
}


// Return to normal register access
static void lock_registers(uint8_t addr) {

    reg_write(addr, 0x00, 0x01);
    reg_write(addr, 0xFF, 0x00);
    reg_write(addr, 0x80, 0x00);
}


// Read the number and type of reference light detectors
static int8_t read_spad_info(uint8_t addr,
                            uint8_t *count,
                            uint8_t *is_aperture) {

    // Count how many times the sensor status is checked
    uint16_t t = 0;

    // Prepare the sensor to read SPAD information
    reg_write(addr, 0x80, 0x01);
    reg_write(addr, 0xFF, 0x01);
    reg_write(addr, 0x00, 0x00);
    reg_write(addr, 0xFF, 0x06);

    reg_write(addr, 0x83, reg_read(addr, 0x83) | 0x04);

    reg_write(addr, 0xFF, 0x07);
    reg_write(addr, 0x81, 0x01);
    reg_write(addr, 0x80, 0x01);
    reg_write(addr, 0x94, 0x6B);
    reg_write(addr, 0x83, 0x00);

    // Wait until the information is ready
    while (reg_read(addr, 0x83) == 0x00) {

        // Stop waiting if the limit is reached
        if (++t > 1000)
            return -1;
    }

    reg_write(addr, 0x83, 0x01);

    // Read the SPAD information
    uint8_t tmp = reg_read(addr, 0x92);

    // Separate the number and type of SPADs
    *count = tmp & 0x7F;
    *is_aperture = (tmp >> 7) & 0x01;

    // Restore the normal sensor settings
    reg_write(addr, 0x81, 0x00);
    reg_write(addr, 0xFF, 0x06);

    reg_write(addr, 0x83, reg_read(addr, 0x83) & ~0x04);

    reg_write(addr, 0xFF, 0x01);
    reg_write(addr, 0x00, 0x01);
    reg_write(addr, 0xFF, 0x00);
    reg_write(addr, 0x80, 0x00);

    // SPAD information was read successfully
    return 0;
}


// Calibrate the internal measurement system
static int8_t calibrate_sensor(uint8_t a,
                               uint8_t vhv_init_byte) {

    uint16_t t = 0;

    // Start the calibration
    reg_write(a, SYSRANGE_START,
              0x01 | vhv_init_byte);

    // Wait for the calibration to finish
    while ((reg_read(a, RESULT_INTERRUPT_STATUS)
            & 0x07) == 0) {

        // Stop waiting if the limit is reached
        if (++t > 1000)
            return -1;
    }

    // Clear the interrupt and stop calibration
    reg_write(a, SYSTEM_INTERRUPT_CLEAR, 0x01);
    reg_write(a, SYSRANGE_START, 0x00);

    return 0;
}


// Configure the distance sensor before use
static int8_t distanceSensor_init(uint8_t a) {

    // Check if the correct sensor is connected
    if (reg_read(a, IDENTIFICATION_MODEL_ID) != 0xEE)
        return -1;

    // Configure the sensor's I2C voltage setting
    reg_write(a, VHV_CONFIG_PAD_SCL_SDA_EXTSUP,
              reg_read(a, VHV_CONFIG_PAD_SCL_SDA_EXTSUP)
              | 0x01);

    reg_write(a, 0x88, 0x00);

    // Access the internal registers
    unlock_registers(a);

    // Save the value needed to start later measurements
    stop_var = reg_read(a, 0x91);

    lock_registers(a);

    // Configure the internal measurement settings
    reg_write(a, MSRC_CONFIG_CONTROL,
              reg_read(a, MSRC_CONFIG_CONTROL) | 0x12);

    // Set the minimum signal rate
    reg_write16(a, FINAL_RANGE_MIN_COUNT_RATE, 0x0020);

    // Enable all measurement sequence steps
    reg_write(a, SYSTEM_SEQUENCE_CONFIG, 0xFF);

    // Variables for the number and type of light detectors
    uint8_t spad_count;
    uint8_t spad_aperture;

    // Read the SPAD information
    if (read_spad_info(a, &spad_count,
                      &spad_aperture) != 0)
        return -2;

    // Read the current SPAD settings
    uint8_t ref_map[6];

    read_multiple_bytes(a, GLOBAL_CONFIG_SPAD_ENABLES_REF,
                        ref_map, 6);

    // Configure the reference SPADs
    reg_write(a, 0xFF, 0x01);
    reg_write(a, DYNAMIC_SPAD_REF_EN_START_OFF, 0x00);
    reg_write(a, DYNAMIC_SPAD_NUM_REQUESTED_REF, 0x2C);
    reg_write(a, 0xFF, 0x00);
    reg_write(a, GLOBAL_CONFIG_REF_EN_START_SEL, 0xB4);

    // Find the starting position for the SPAD type
    uint8_t first = spad_aperture ? 12 : 0;

    // Count the enabled SPADs
    uint8_t enabled = 0;

    // Keep only the required number of SPADs enabled
    for (uint8_t i = 0; i < 48; i++) {

        if (i < first || enabled == spad_count) {

            ref_map[i / 8] &= ~(1 << (i % 8));

        }
        else if ((ref_map[i / 8] >> (i % 8)) & 0x01) {

            enabled++;
        }
    }

    // Write the updated SPAD settings to the sensor
    write_multiple_bytes(a, GLOBAL_CONFIG_SPAD_ENABLES_REF,
                         ref_map, 6);

    // Load the default settings from flash memory
    for (uint8_t i = 0; i < sizeof(tuning) / 2; i++) {

        reg_write(a,
                  pgm_read_byte(&tuning[i][0]),
                  pgm_read_byte(&tuning[i][1]));
    }

    // Configure the interrupt for completed measurements
    reg_write(a, SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04);

    reg_write(a, GPIO_HV_MUX_ACTIVE_HIGH,
              reg_read(a, GPIO_HV_MUX_ACTIVE_HIGH)
              & ~0x10);

    // Clear any existing measurement interrupt
    reg_write(a, SYSTEM_INTERRUPT_CLEAR, 0x01);

    reg_write(a, SYSTEM_SEQUENCE_CONFIG, 0xE8);

    // Calibrate the internal voltage settings
    reg_write(a, SYSTEM_SEQUENCE_CONFIG, 0x01);

    if (calibrate_sensor(a, 0x40) != 0)
        return -3;

    // Calibrate the internal phase settings
    reg_write(a, SYSTEM_SEQUENCE_CONFIG, 0x02);

    if (calibrate_sensor(a, 0x00) != 0)
        return -4;

    // Restore the normal measurement settings
    reg_write(a, SYSTEM_SEQUENCE_CONFIG, 0xE8);

    // Sensor setup completed successfully
    return 0;
}


// Set up the distance sensor
int8_t distanceSensor_setup(void) {

    // Select the distance sensor channel
    select_channel(DISTANCE_SENSOR_CHANNEL);

    // Return to the default register page
    reg_write(VL53_ADDR, 0xFF, 0x00);

    // Initialise the sensor and save the result
    int8_t result = distanceSensor_init(VL53_ADDR);

    close_channels();

    return result;
}


// Measure the distance in millimetres
static uint16_t measure_distance_mm(void) {

    uint8_t addr = VL53_ADDR;
    uint16_t t = 0;

    select_channel(DISTANCE_SENSOR_CHANNEL);

    // Restore the internal value saved during setup
    unlock_registers(addr);

    reg_write(addr, 0x91, stop_var);

    lock_registers(addr);

    // Start a distance measurement
    reg_write(addr, SYSRANGE_START, 0x01);

    // Wait for the measurement to start
    while (reg_read(addr, SYSRANGE_START) & 0x01) {

        // Stop waiting if the limit is reached
        if (++t > 1000) {

            close_channels();

            return 8191;
        }
    }

    // Reset the waiting counter
    t = 0;

    // Wait for the measurement to finish
    while ((reg_read(addr, RESULT_INTERRUPT_STATUS)
            & 0x07) == 0) {

        // Stop waiting if the limit is reached
        if (++t > 1000) {

            close_channels();

            return 8192;
        }
    }

    // Read the two bytes containing the distance
    uint8_t b[2];

    read_multiple_bytes(addr, RESULT_RANGE_STATUS + 10, b, 2);

    // Clear the measurement interrupt
    reg_write(addr, SYSTEM_INTERRUPT_CLEAR, 0x01);

    close_channels();

    // Combine the two bytes into one distance value
    return ((uint16_t)b[0] << 8) | b[1];
}


// Check if the waste container is full
int8_t container_status(void) {

    // Measure the distance inside the container
    uint16_t distance = measure_distance_mm();

    // Return an error if the measurement timed out
    if (distance > 8190)
        return -1;

    // Container is full if an object is closer than 10 cm
    if (distance < FULL_THRESHOLD_MM)
        return 1;

    // Container is not full
    return 0;
}