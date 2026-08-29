# VL53L0X driver provenance

- Upstream: https://github.com/pkolt/vl53l0x-esp-idf
- Commit: `1a7806ca642d670624a42d5f4d647c7b4377529f`
- License: MIT (`LICENSE`)
- Local compatibility change: the component manifest accepts ESP-IDF 5.5.4.

The driver uses the ESP-IDF `i2c_master` bus/device API. Agent Link supplies an
already-created shared bus so the VL53L0X and GC2145 camera can coexist on
GPIO4/GPIO5 without installing competing I2C drivers.
