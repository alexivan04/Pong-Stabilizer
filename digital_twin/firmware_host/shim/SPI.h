#pragma once
// SPI is only used by the (unused) MT6835 encoder driver, which is not compiled
#include <cstdint>
#define MSBFIRST 1
#define SPI_MODE3 3
struct SPISettings { SPISettings(uint32_t, int, int) {} };
class SPIClass {};
