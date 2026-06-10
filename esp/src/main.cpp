/**
 * M1: Serial HelloWorld — Verify Toolchain
 *
 * Prints "alive:N" (N incrementing) every 1 second via USB CDC Serial.
 * Board: Waveshare ESP32-S3-Touch-AMOLED-2.06
 *
 * Success criterion: Serial monitor shows a new "alive:N" line every second.
 */

#include <Arduino.h>

static unsigned long counter = 0;

void setup() {
    // USB CDC Serial — requires ARDUINO_USB_CDC_ON_BOOT=1 in build_flags
    Serial.begin(115200);

    // Give USB CDC time to enumerate on the host
    delay(2000);

    Serial.println("\n=== M1: Serial HelloWorld ===");
    Serial.println("Board: Waveshare ESP32-S3-Touch-AMOLED-2.06");
    Serial.println("Printing alive:N every 1 second...\n");
}

void loop() {
    counter++;
    Serial.print("alive:");
    Serial.println(counter);
    delay(1000);
}
