# NuttX Board Porting Guide

In order to port PX4 on NuttX to a new hardware target, that hardware target must be supported by NuttX.
The NuttX project maintains an excellent [porting guide](https://cwiki.apache.org/confluence/display/NUTTX/Porting+Guide) for porting NuttX to a new computing platform.

The following guide assumes you are using an already supported hardware target or have ported NuttX (including the [PX4 base layer](https://github.com/PX4/PX4-Autopilot/tree/main/platforms/nuttx/src/px4)) already.

The configuration files for all boards, including linker scripts and other required settings, are located under [/boards](https://github.com/PX4/PX4-Autopilot/tree/main/boards/) in a vendor- and board-specific directory (i.e. **boards/_VENDOR_/_MODEL_/**).

The following example uses FMUv5 as it is a recent [reference configuration](../hardware/reference_design.md) for NuttX based flight controllers:

- Running `make px4_fmu-v5_default` from the **PX4-Autopilot** directory will build the FMUv5 config
- The base FMUv5 configuration files are located in: [/boards/px4/fmu-v5](https://github.com/PX4/PX4-Autopilot/tree/main/boards/px4/fmu-v5).
  - Board specific header (NuttX pins and clock configuration): [/boards/px4/fmu-v5/nuttx-config/include/board.h](https://github.com/PX4/PX4-Autopilot/blob/main/boards/px4/fmu-v5/nuttx-config/include/board.h).
  - Board specific header (PX4 configuration): [/boards/px4/fmu-v5/src/board_config.h](https://github.com/PX4/PX4-Autopilot/blob/main/boards/px4/fmu-v5/src/board_config.h).
  - NuttX OS config (created with NuttX menuconfig): [/boards/px4/fmu-v5/nuttx-config/nsh/defconfig](https://github.com/PX4/PX4-Autopilot/blob/main/boards/px4/fmu-v5/nuttx-config/nsh/defconfig).
  - Build configuration: [boards/px4/fmu-v5/default.px4board](https://github.com/PX4/PX4-Autopilot/blob/main/boards/px4/fmu-v5/default.px4board).

## NuttX Menuconfig Setup

To modify the NuttX OS configuration, you can use [menuconfig](https://nuttx.apache.org/docs/latest/quickstart/configuring.html) using the PX4 shortcuts:

```sh
make px4_fmu-v5_default menuconfig
make px4_fmu-v5_default qconfig
```

The _kconfig_ tools used by these targets (`kconfig-mconf` and `kconfig-qconf`) are installed by the standard [Ubuntu](../dev_setup/dev_env_linux_ubuntu.md) and [macOS](../dev_setup/dev_env_mac.md) development environment setup, and are included in the [px4-dev-nuttx](https://hub.docker.com/r/px4io/px4-dev-nuttx/) docker container.

<!-- Removed as bitbucket source of tools removed. Have replaced with https://github.com/patacongo/tools.git below but probably not needed. -->

<!--
For fresh installs of PX4 onto Ubuntu using [ubuntu.sh](https://github.com/PX4/PX4-Autopilot/blob/main/Tools/setup/ubuntu.sh) you will also need to install _kconfig_ tools from [NuttX tools](https://github.com/patacongo/tools).

::: info
The following steps are not required if using the [px4-dev-nuttx](https://hub.docker.com/r/px4io/px4-dev-nuttx/) docker container or have installed to macOS using our normal instructions (as these include`kconfig-mconf`).
:::

Run the following commands from any directory:

```sh
git clone https://github.com/patacongo/tools.git
cd tools/kconfig-frontends
sudo apt install gperf
./configure --enable-mconf --disable-nconf --disable-gconf --enable-qconf --prefix=/usr
make
sudo make install
```

The `--prefix=/usr` determines the specific installation location (which must be in the `PATH` environment variable).
The `--enable-mconf` and `--enable-qconf` options will enable the `menuconfig` and `qconfig` options respectively.
-->

To run `qconfig` you may need to install additional Qt dependencies.

### Bootloader

First you will need a bootloader, which depends on the hardware target:

- STM32H7: the bootloader is based on NuttX, and is included in the PX4 Firmware.
  See [here](https://github.com/PX4/PX4-Autopilot/tree/main/boards/holybro/durandal-v1/nuttx-config/bootloader) for an example.
- For all other targets, https://github.com/PX4/PX4-Bootloader is used. See [here](https://github.com/PX4/PX4-Bootloader/pull/155/files) for an example how to add a new target.
  Then checkout the [building and flashing instructions](../software_update/stm32_bootloader.md).

### Firmware Porting Steps

1. Make sure you have a working [development setup](../dev_setup/dev_env.md) and installed the NuttX `menuconfig`` tool (see above).
1. Download the source code and make sure you can build an existing target:

   ```sh
   git clone --recursive https://github.com/PX4/PX4-Autopilot.git
   cd PX4-Autopilot
   make px4_fmu-v5
   ```

1. Find an existing target that uses the same (or a closely related) CPU type and copy it.
   For example for STM32F7:

   ```sh
   mkdir boards/manufacturer
   cp -r boards/px4/fmu-v5 boards/manufacturer/my-target-v1
   ```

   Change **manufacturer** to the manufacturer name and **my-target-v1** to your board name.

Next you need to go through all files under **boards/manufacturer/my-target-v1** and update them according to your board.

1. **firmware.prototype**: update the board ID and name
1. **default.px4board**: update the **VENDOR** and **MODEL** to match the directory names (**my-target-v1**).
   Configure the serial ports.
1. Configure NuttX (**defconfig**) via `make manufacturer_my-target-v1 menuconfig`: Adjust the CPU and chip, configure the peripherals (UART's, SPI, I2C, ADC).
1. **nuttx-config/include/board.h**: Configure the NuttX pins.
   For all peripherals with multiple pin options, NuttX needs to know the pin.
   They are defined in the chip-specific pinmap header file, for example [stm32f74xx75xx_pinmap.h](https://github.com/PX4/NuttX/blob/px4_firmware_nuttx-8.2/arch/arm/src/stm32f7/hardware/stm32f74xx75xx_pinmap.h).
1. **src**: go through all files under **src** and update them as needed, in particular **board_config.h** and **spi.cpp** (see [Configuring the SPI Bus](#configuring-the-spi-bus) below).
1. **init/rc.board_sensors**: start the sensors that are attached to the board.

## Configuring the SPI Bus

Each board declares the SPI devices that are physically wired to it in a table in **src/spi.cpp**, built using helpers from `<px4_arch/spi_hw_description.h>`. For example, from [boards/espressif/esp32_wifi_ap/src/spi.cpp](https://github.com/PX4/PX4-Autopilot/blob/main/boards/espressif/esp32_wifi_ap/src/spi.cpp):

```cpp
constexpr px4_spi_bus_t px4_spi_buses[SPI_BUS_MAX_BUS_ITEMS] = {
	initSPIBus(SPI::Bus::SPI2, {
		initSPIDevice(DRV_IMU_DEVTYPE_MPU6500, SPI::CS{GPIO::Pin(CONFIG_ESP32_SPI2_CSPIN)}),
	}),
	initSPIBus(SPI::Bus::SPI3, {
		initSPIDevice(SPIDEV_MMCSD(0), SPI::CS{GPIO::Pin(CONFIG_ESP32_SPI3_CSPIN)})
	}),
};
```

One `initSPIBus()` call represents one physical SPI peripheral; it takes a list of `initSPIDevice()` entries, one per chip-select line wired to that bus.

### initSPIDevice() arguments

```cpp
initSPIDevice(devtype, SPI::CS{...}, SPI::DRDY{...} /* optional */)
```

- **devtype** — identifies what's on the other end of the chip-select line, and determines how PX4 talks to it:
  - A PX4 sensor devtype constant, e.g. `DRV_IMU_DEVTYPE_MPU6500`, `DRV_IMU_DEVTYPE_ICM42688P`, `DRV_BARO_DEVTYPE_MS5611` (defined in [drv_sensor.h](https://github.com/PX4/PX4-Autopilot/blob/main/src/drivers/drv_sensor.h)) — for devices driven by one of PX4's own `I2CSPIDriverBase`-based drivers (IMUs, barometers, etc).
  - A NuttX `SPIDEV_*()` macro, e.g. `SPIDEV_FLASH(0)`, `SPIDEV_MMCSD(0)` — for devices handled entirely by a NuttX driver instead of a PX4 sensor driver (SD cards, external flash). These attach automatically at boot; there's no PX4 module to start for them.
- **SPI::CS{GPIO::Pin(...)}** — the chip-select GPIO wired to this device.
- **SPI::DRDY{GPIO::Pin(...)}** _(optional)_ — a data-ready interrupt pin, if the sensor has one wired up. It lets the driver sample on the sensor's own interrupt instead of a fixed polling interval; omit it if the pin isn't connected.

::: info
The header defining `initSPIBus`/`initSPIDevice` is architecture-specific, e.g. [.../espressif/esp32/include/px4_arch/spi_hw_description.h](https://github.com/PX4/PX4-Autopilot/blob/main/platforms/nuttx/src/px4/espressif/esp32/include/px4_arch/spi_hw_description.h), but the function signatures and table layout are the same across all supported chips.
:::

### How a driver finds its table entry

At runtime, PX4's shared I2C/SPI driver framework (`BusInstanceIterator` / `SPIBusIterator`) scans this table for an entry whose `devtype` matches what the driver module asks for — e.g. `mpu6500 start` looks for `DRV_IMU_DEVTYPE_MPU6500`. That's why the module's start command doesn't need a CS pin or bus number: it's already in the table. It does still need a topology flag (`-s` internal SPI, `-S` external SPI, `-I`/`-X` for internal/external I2C) because the same CLI is shared by every board and the framework won't guess which topology to search — see `BusCLIArguments` in [i2c_spi_buses.h](https://github.com/PX4/PX4-Autopilot/blob/main/platforms/common/include/px4_platform_common/i2c_spi_buses.h).

### Adding a new SPI sensor

1. Find its devtype constant in [drv_sensor.h](https://github.com/PX4/PX4-Autopilot/blob/main/src/drivers/drv_sensor.h) (add one if it's a genuinely new sensor type).
1. Add an `initSPIDevice(DRV_..._DEVTYPE_x, SPI::CS{...})` entry to the `initSPIBus()` for whichever bus/CS line it's wired to.
1. Enable the driver in the board's **default.px4board**, e.g. `CONFIG_DRIVERS_IMU_INVENSENSE_MPU6500=y`.
1. Start it from **init/rc.board_sensors** with the matching topology flag, e.g. `mpu6500 start -s`.

### Replacing one SPI sensor with another

If a new sensor is wired to the same chip-select line as an old one, only the `devtype` argument needs to change — the CS (and DRDY, if present) pin stays the same:

```diff
- initSPIDevice(DRV_IMU_DEVTYPE_MPU6500, SPI::CS{GPIO::Pin(CONFIG_ESP32_SPI2_CSPIN)}),
+ initSPIDevice(DRV_IMU_DEVTYPE_MPU9250, SPI::CS{GPIO::Pin(CONFIG_ESP32_SPI2_CSPIN)}),
```

Then swap the matching Kconfig driver and **rc.board_sensors** start command to the new part.

::: info
Swapping the devtype only works if the new sensor is electrically compatible with the existing wiring (same SPI mode, voltage, and — if present — DRDY polarity). It changes which driver PX4 talks to the pin with, not the electrical bus itself.
:::

### External/connector buses

For buses exposed on a connector where the attached device isn't known at compile time (e.g. FMUv5's SPI5/SPI6), use `initSPIBusExternal()` / `initSPIConfigExternal()` instead of `initSPIBus()` / `initSPIDevice()`. These declare only CS (and optional DRDY) pins without a fixed devtype; the attached device's actual type is discovered and started at runtime. See [boards/px4/fmu-v5/src/spi.cpp](https://github.com/PX4/PX4-Autopilot/blob/main/boards/px4/fmu-v5/src/spi.cpp) for an example.
