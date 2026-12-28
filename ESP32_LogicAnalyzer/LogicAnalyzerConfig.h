#ifndef LOGIC_ANALYZER_CONFIG_H
#define LOGIC_ANALYZER_CONFIG_H

#define TAG "esp32la"

// Uncomment to enable debug output (uses Serial_Debug_Port)
//#define _DEBUG_MODE_

// ========================================
// OLS Port and Serial Debug Configuration
// ========================================

#ifdef _DEBUG_MODE_
  #define OLS_Port Serial2
  #define OLS_Port_Baud 3000000

  #define Serial_Debug_Port Serial
  #define Serial_Debug_Port_Baud 921600
#else
  #define OLS_Port Serial   
  #define OLS_Port_Baud 921600
#endif

// ==============================
// Capture Settings
// ==============================

#define CAPTURE_SIZE      128000   // DMA bytes, two per uncompressed sample

// ==============================
// Pin Assignments
// ==============================

#define LED_PIN 2  // LED lights up while capturing

// Channel input pins
#define CH0_PIN   21
#define CH1_PIN   19
#define CH2_PIN   18
#define CH3_PIN   5
#define CH4_PIN   4
#define CH5_PIN   15
#define CH6_PIN   13
#define CH7_PIN   12
#define CH8_PIN   14
#define CH9_PIN   27
#define CH10_PIN  26
#define CH11_PIN  25
#define CH12_PIN  33
#define CH13_PIN  32
#define CH14_PIN  35
#define CH15_PIN  34

// Clock and sync lines
#define CLK_OUT 22
#define CLK_IN  23

#endif // LOGIC_ANALYZER_CONFIG_H
