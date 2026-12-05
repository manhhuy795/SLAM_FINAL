#include "firmware_state.h"
#include "encoder.h"
#include "imu.h"
#include "motor_bus.h"
#include "control.h"
#include "safety.h"
#include "uart.h"
#include "configuration.h"
#include "diagnostics.h"
#include "web_console.h"
#include "ota_service.h"

#include <WiFi.h>
#include <driver/gpio.h>

// SLAM_KLTN - ESP32-S3 ROS2 UART + encoder + PID + MPU6050 (single-flash release).
// MKE-M18 at 0x40, MPU6050 at 0x68, x4 encoder pairs GPIO4..7.
// ROS control: STOP/ESTOP watchdog; mechanical E-stop and independent power protection still required.
void setup() {
  Serial.begin(USB_SERIAL_BAUDRATE); // USB console remains separate from Pi GPIO UART.
  if (ROS2_SERIAL_MODE) {
    Serial1.begin(ROS2_UART_BAUDRATE, SERIAL_8N1,
                  ROS2_UART_RX_PIN, ROS2_UART_TX_PIN);
    // Bias an unplugged UART RX high without changing its peripheral routing.
    if (gpio_set_pull_mode((gpio_num_t)ROS2_UART_RX_PIN, GPIO_PULLUP_ONLY) != ESP_OK)
      rosFaultStop("UART_RX_PULLUP_ERROR");
  }
  delay(250);
  loadConfiguration();
  initEncoders();
  initMotorBus();
  imuOK = calibrateImu();
  if (!ROS2_SERIAL_MODE)
    Serial.printf("[HW] MKE=%d MPU=%d CPR=%.1f ARMED=0\n",mkeOK,imuOK,MEAN_WHEEL_CPR);
  // ROS2 GPIO UART transport is independent of Wi-Fi availability.
  // Pi bridge receives ENC only by default; opt-in IMU/MOT frames need new host parser.
  if (ROS2_SERIAL_MODE) {
    WiFi.mode(WIFI_OFF);
    Serial.println("[USB] V2_1_USB_BENCH ready; GET,1,FW; USB,2,TAKE");
  } else {
    connectWifi();
    initWeb();
  }
}
void loop() {
  if (ROS2_SERIAL_MODE) {
    // Dedicated GPIO UART telemetry path. ROS2 computes odom from ENC.
    // Never run web.handleClient(), WiFi.reconnect(), or diagnostic prints here.
    pollRosSerial();
    pollUsbSerial();
    if (otaLocked()) {
      serviceRosTx();
      serviceUsbTx();
      serviceOtaMaintenance();
      delay(2);
      return;
    }
    serviceEncoderCapture();
    runRosBench();
    runRosMotorAndWatchdog();
    serviceFaultAck();
    serviceRosTx();
    serviceUsbTx();
    delay(2);
    return;
  }

  serviceWeb();
}
