#ifndef LOGIC_ANALYZER_CONFIG_H
#define LOGIC_ANALYZER_CONFIG_H

#define TAG "esp32la"

// Define _DEBUG_MODE_ only for development. Keep logs off the SUMP port.
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  #define OLS_Port USBSerial
  #define OLS_Port_Baud 3000000
#elif defined(_DEBUG_MODE_)
  #define OLS_Port Serial2
  #define OLS_Port_Baud 3000000
#else
  #define OLS_Port Serial
  #define OLS_Port_Baud 921600
#endif

#ifdef _DEBUG_MODE_
  #define Serial_Debug_Port Serial
  #define Serial_Debug_Port_Baud 921600
#endif

// ==============================
// Capture Settings
// ==============================

#define CAPTURE_SIZE      128000   // DMA bytes, two per uncompressed sample

// ==============================
// Board Pin Assignments
// ==============================

#include "LogicAnalyzerBoardConfig.h"

#endif // LOGIC_ANALYZER_CONFIG_H
