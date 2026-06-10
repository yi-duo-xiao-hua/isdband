/**
 * M2: Sensor Driver — Read MAX30102 Raw Data
 *
 * Reads raw PPG data (RED + IR) from MAX30102 via I2C and prints to serial.
 * Board: Waveshare ESP32-S3-Touch-AMOLED-2.06
 *
 * Success criterion: Serial monitor shows RED and IR raw values streaming,
 *   with IR > 30000 when finger is placed on the sensor.
 */

#include <Arduino.h>
#include <Wire.h>

// ======================== MAX30102 I2C ========================
#define MAX30102_ADDR       0x57    // 7-bit I2C address (fixed)
#define MAX30102_EXPECTED_ID 0x15   // Expected Part ID

// I2C pins — on-board MAX30102 (factory soldered, shared I2C bus)
#define MAX30102_SDA        15      // IIC_SDA
#define MAX30102_SCL        14      // IIC_SCL

// ======================== MAX30102 Registers ========================
#define REG_INT_STS1        0x00    // Interrupt Status 1
#define REG_INT_STS2        0x01    // Interrupt Status 2
#define REG_INT_EN1         0x02    // Interrupt Enable 1
#define REG_INT_EN2         0x03    // Interrupt Enable 2
#define REG_FIFO_WR_PTR     0x04    // FIFO Write Pointer
#define REG_OVF_COUNTER     0x05    // Overflow Counter
#define REG_FIFO_RD_PTR     0x06    // FIFO Read Pointer
#define REG_FIFO_DATA       0x07    // FIFO Data Register (addr does NOT auto-increment)
#define REG_FIFO_CFG        0x08    // FIFO Configuration
#define REG_MODE_CFG        0x09    // Mode Configuration
#define REG_SPO2_CFG        0x0A    // SpO2 Configuration
#define REG_LED1_PA         0x0C    // LED1 (RED) Pulse Amplitude
#define REG_LED2_PA         0x0D    // LED2 (IR) Pulse Amplitude
#define REG_MULTI_LED1      0x11    // Multi-LED Mode Control 1
#define REG_MULTI_LED2      0x12    // Multi-LED Mode Control 2
#define REG_TEMP_INT        0x1F    // Die Temperature Integer
#define REG_TEMP_FRAC       0x20    // Die Temperature Fraction
#define REG_TEMP_CFG        0x21    // Die Temperature Config
#define REG_REV_ID          0xFE    // Revision ID
#define REG_PART_ID         0xFF    // Part ID

// ======================== Bit Definitions ========================
// MODE_CFG (0x09)
#define MODE_SHDN           0x80    // Shutdown
#define MODE_RESET          0x40    // Software Reset
#define MODE_HR             0x02    // Heart Rate mode (Red only)
#define MODE_SPO2           0x03    // SpO2 mode (Red + IR)

// FIFO_CFG (0x08)
#define FIFO_SMP_AVE_1      0x00    // 1 sample (no averaging)
#define FIFO_SMP_AVE_2      0x20    // 2 samples averaged
#define FIFO_SMP_AVE_4      0x40    // 4 samples averaged
#define FIFO_SMP_AVE_8      0x60    // 8 samples averaged
#define FIFO_ROLLOVER_EN    0x10    // FIFO rolls over when full

// SPO2_CFG (0x0A)
#define SPO2_ADC_2048       0x00    // 2048 nA full-scale
#define SPO2_ADC_4096       0x20    // 4096 nA
#define SPO2_ADC_8192       0x40    // 8192 nA
#define SPO2_ADC_16384      0x60    // 16384 nA (recommended)
#define SPO2_SR_50          0x00    // 50 sps
#define SPO2_SR_100         0x04    // 100 sps
#define SPO2_SR_200         0x08    // 200 sps
#define SPO2_SR_400         0x0C    // 400 sps (recommended)
#define SPO2_SR_800         0x10    // 800 sps
#define SPO2_SR_1000        0x14    // 1000 sps
#define SPO2_PW_69          0x00    // 69 µs pulse, 15-bit
#define SPO2_PW_118         0x01    // 118 µs pulse, 16-bit
#define SPO2_PW_215         0x02    // 215 µs pulse, 17-bit
#define SPO2_PW_411         0x03    // 411 µs pulse, 18-bit (recommended)

// Recommended SpO2 config: ADC=16384nA, SR=400sps, PW=411µs(18-bit)
#define SPO2_CFG_DEFAULT    (SPO2_ADC_16384 | SPO2_SR_400 | SPO2_PW_411)  // 0x6F

// Interrupt Status bits
#define INT_A_FULL          0x80    // FIFO almost full
#define INT_PPG_RDY         0x40    // New PPG sample ready
#define INT_ALC_OVF         0x20    // Ambient light cancellation overflow
#define INT_PWR_RDY         0x01    // Power ready (brownout recovery)

// ======================== FIFO Parameters ========================
#define FIFO_DEPTH          32      // 32-sample FIFO
#define BYTES_PER_SAMPLE    6       // 3 bytes RED + 3 bytes IR (SpO2 mode)
#define MAX30102_18BIT_MASK 0x3FFFF // 18-bit data mask

// ======================== Global State ========================
static uint32_t g_sample_count = 0;

// ======================== I2C Helpers ========================

/**
 * Write a single byte to a MAX30102 register.
 */
static void max30102_write_reg(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(MAX30102_ADDR);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
}

/**
 * Read a single byte from a MAX30102 register.
 */
static uint8_t max30102_read_reg(uint8_t reg) {
    Wire.beginTransmission(MAX30102_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);             // repeated START
    Wire.requestFrom(MAX30102_ADDR, (uint8_t)1);
    if (Wire.available()) {
        return Wire.read();
    }
    return 0;
}

/**
 * Read multiple bytes from sequential MAX30102 registers.
 * (Do NOT use for FIFO_DATA — the address pointer does not auto-increment at 0x07.)
 */
static void max30102_read_regs(uint8_t reg, uint8_t *data, uint8_t len) {
    Wire.beginTransmission(MAX30102_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom(MAX30102_ADDR, len);
    for (uint8_t i = 0; i < len && Wire.available(); i++) {
        data[i] = Wire.read();
    }
}

// ======================== MAX30102 Initialization ========================

/**
 * Full initialization sequence per the MAX30102 datasheet.
 * Returns true on success (Part ID verified).
 */
static bool max30102_init() {
    // ---- Step 1: Software Reset ----
    max30102_write_reg(REG_MODE_CFG, MODE_RESET);
    delay(10);  // wait for reset to complete (RESET bit self-clears)

    // ---- Step 2: Verify Part ID ----
    uint8_t part_id = max30102_read_reg(REG_PART_ID);
    Serial.print("MAX30102 Part ID: 0x");
    Serial.println(part_id, HEX);
    if (part_id != MAX30102_EXPECTED_ID) {
        Serial.println("ERROR: Unexpected Part ID! Check wiring/power.");
        return false;
    }
    Serial.println("Part ID OK (0x15)");

    // ---- Step 3: Clear FIFO pointers ----
    max30102_write_reg(REG_FIFO_WR_PTR, 0x00);
    max30102_write_reg(REG_OVF_COUNTER, 0x00);
    max30102_write_reg(REG_FIFO_RD_PTR, 0x00);

    // ---- Step 4: Configure FIFO ----
    // SMP_AVE=4 (4 samples averaged per FIFO entry), no rollover
    max30102_write_reg(REG_FIFO_CFG, FIFO_SMP_AVE_4);

    // ---- Step 5: Configure SpO2 mode ----
    // ADC range = 16384 nA, Sample rate = 400 sps, Pulse width = 411 µs (18-bit)
    max30102_write_reg(REG_SPO2_CFG, SPO2_CFG_DEFAULT);  // 0x6F

    // ---- Step 6: Set LED currents ----
    // RED LED ~6.2 mA, IR LED ~6.2 mA (safe defaults)
    max30102_write_reg(REG_LED1_PA, 0x1F);   // RED
    max30102_write_reg(REG_LED2_PA, 0x1F);   // IR

    // ---- Step 7: Enter SpO2 mode (Red + IR) ----
    max30102_write_reg(REG_MODE_CFG, MODE_SPO2);  // 0x03

    Serial.println("MAX30102 initialized in SpO2 mode.");
    Serial.print("  ADC range: 16384 nA | Sample rate: 400 sps | ");
    Serial.println("Pulse width: 411 µs (18-bit)");
    Serial.print("  RED LED: ~6.2 mA | IR LED: ~6.2 mA | ");
    Serial.println("FIFO average: 4 samples\n");

    return true;
}

// ======================== FIFO Reading ========================

/**
 * Read a single 6-byte sample from FIFO_DATA.
 * FIFO_DATA register address does NOT auto-increment;
 * the internal FIFO_RD_PTR auto-increments on every read.
 *
 * Output: red = 18-bit RED value, ir = 18-bit IR value.
 */
static void max30102_read_fifo_sample(uint32_t &red, uint32_t &ir) {
    Wire.beginTransmission(MAX30102_ADDR);
    Wire.write(REG_FIFO_DATA);
    Wire.endTransmission(false);

    // Request 6 bytes from FIFO (3 RED + 3 IR, MSB first, left-justified 18-bit)
    Wire.requestFrom(MAX30102_ADDR, (uint8_t)BYTES_PER_SAMPLE);

    uint8_t buf[6] = {0};
    for (int i = 0; i < 6 && Wire.available(); i++) {
        buf[i] = Wire.read();
    }

    // Assemble 18-bit values from 3 bytes each (left-justified)
    red  = ((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | (uint32_t)buf[2];
    ir   = ((uint32_t)buf[3] << 16) | ((uint32_t)buf[4] << 8) | (uint32_t)buf[5];

    // Mask to 18 bits
    red &= MAX30102_18BIT_MASK;
    ir  &= MAX30102_18BIT_MASK;
}

/**
 * Get number of available (unread) samples in FIFO.
 * Uses pointer wrap-around arithmetic per the datasheet.
 */
static uint8_t max30102_fifo_available() {
    uint8_t wr = max30102_read_reg(REG_FIFO_WR_PTR);
    uint8_t rd = max30102_read_reg(REG_FIFO_RD_PTR);
    return (wr - rd) & 0x1F;   // 5-bit pointers, wrap-safe
}

// ======================== Arduino Setup & Loop ========================

void setup() {
    // USB CDC Serial
    Serial.begin(115200);
    delay(2000);  // wait for USB CDC enumeration

    Serial.println("\n\n============================================");
    Serial.println("  M2: MAX30102 Raw Data Reader");
    Serial.println("  Board: Waveshare ESP32-S3-Touch-AMOLED-2.06");
    Serial.println("============================================");

    // ---- Initialize I2C for on-board MAX30102 (SDA=15, SCL=14) ----
    Wire.begin(MAX30102_SDA, MAX30102_SCL);
    Wire.setClock(400000);  // MAX30102 supports up to 400 kHz
    Serial.print("I2C initialized: SDA=GPIO");
    Serial.print(MAX30102_SDA);
    Serial.print(", SCL=GPIO");
    Serial.print(MAX30102_SCL);
    Serial.println(", Clock=400 kHz\n");

    // ---- Initialize MAX30102 ----
    if (!max30102_init()) {
        Serial.println("\n*** HALTLING: MAX30102 init failed. ***");
        Serial.println("Check: on-board I2C bus SDA=GPIO15, SCL=GPIO14, addr=0x57");
        while (1) { delay(1000); }
    }

    Serial.println("Waiting for sensor to accumulate data...\n");
    Serial.println("RED\tIR");
    Serial.println("---\t---");
}

void loop() {
    // Check how many samples are available in FIFO
    uint8_t avail = max30102_fifo_available();

    if (avail > 0) {
        // Read and print each available sample
        for (uint8_t i = 0; i < avail; i++) {
            uint32_t red, ir;
            max30102_read_fifo_sample(red, ir);
            g_sample_count++;

            Serial.print(red);
            Serial.print("\t");
            Serial.print(ir);
            Serial.println();
        }
    } else {
        // No new data — brief sleep to avoid busy-looping
        delay(5);
    }
}
