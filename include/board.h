#pragma once

#define LGFX_USE_V1
#include <LovyanGFX.hpp>

// JC2432W328C pin map (from the vendor demo code and IO sheet).
// Display: ST7789 on HSPI. SD card: VSPI (SCK 18, MISO 19, MOSI 23), default SPI object.
constexpr int PIN_TFT_SCLK = 14;
constexpr int PIN_TFT_MOSI = 13;
constexpr int PIN_TFT_MISO = 12;
constexpr int PIN_TFT_CS = 15;
constexpr int PIN_TFT_DC = 2;
constexpr int PIN_TFT_BL = 27;

constexpr int PIN_TOUCH_SDA = 33;
constexpr int PIN_TOUCH_SCL = 32;
constexpr int PIN_TOUCH_RST = 25;

constexpr int PIN_SD_CS = 5;

// L9637 breakout on UART1, routed to the free expansion pins.
constexpr uint8_t PIN_KLINE_RX = 22;
constexpr uint8_t PIN_KLINE_TX = 21;

// Onboard RGB status LED (active LOW).
constexpr uint8_t PIN_LED_R = 4;
constexpr uint8_t PIN_LED_G = 16;
constexpr uint8_t PIN_LED_B = 17;

// External lambda sensor (0-5 V) through a 1:2 divider into ADC1 (input-only pin).
constexpr uint8_t PIN_LAMBDA_ADC = 35;
constexpr uint32_t LAMBDA_DIVIDER_RATIO = 2; // sensor volts = pin volts * ratio

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 _panel;
  lgfx::Bus_SPI _bus;
  lgfx::Light_PWM _light;
  lgfx::Touch_CST816S _touch; // CST820 is register-compatible, I2C address 0x15

public:
  LGFX() {
    {
      auto cfg = _bus.config();
      cfg.spi_host = SPI2_HOST;
      cfg.spi_mode = 0;
      cfg.freq_write = 40000000;
      cfg.freq_read = 16000000;
      cfg.spi_3wire = false;
      cfg.use_lock = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk = PIN_TFT_SCLK;
      cfg.pin_mosi = PIN_TFT_MOSI;
      cfg.pin_miso = PIN_TFT_MISO;
      cfg.pin_dc = PIN_TFT_DC;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs = PIN_TFT_CS;
      cfg.pin_rst = -1; // reset is not wired on this board
      cfg.pin_busy = -1;
      cfg.panel_width = 240;
      cfg.panel_height = 320;
      cfg.memory_width = 240;
      cfg.memory_height = 320;
      cfg.offset_x = 0;
      cfg.offset_y = 0;
      cfg.offset_rotation = 0;
      cfg.readable = true;
      cfg.invert = false;
      cfg.rgb_order = false; // flip if red and blue look swapped
      cfg.dlen_16bit = false;
      cfg.bus_shared = false;
      _panel.config(cfg);
    }
    {
      auto cfg = _light.config();
      cfg.pin_bl = PIN_TFT_BL;
      cfg.invert = false;
      cfg.freq = 44100;
      cfg.pwm_channel = 7;
      _light.config(cfg);
      _panel.setLight(&_light);
    }
    {
      auto cfg = _touch.config();
      cfg.x_min = 0;
      cfg.x_max = 239;
      cfg.y_min = 0;
      cfg.y_max = 319;
      cfg.pin_int = -1; // polled over I2C; IO21 is used by the K-line TX
      cfg.pin_rst = PIN_TOUCH_RST;
      cfg.bus_shared = false;
      cfg.offset_rotation = 0; // adjust (0-7) if touch axes don't match the screen
      cfg.i2c_port = 1;
      cfg.i2c_addr = 0x15;
      cfg.pin_sda = PIN_TOUCH_SDA;
      cfg.pin_scl = PIN_TOUCH_SCL;
      cfg.freq = 400000;
      _touch.config(cfg);
      _panel.setTouch(&_touch);
    }
    setPanel(&_panel);
  }
};
