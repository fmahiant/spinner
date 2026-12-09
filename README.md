<p align="center">
  <img width="256" src="./docs/_static/images/logo.svg" alt="Vertigo">
</p>
<p align="center">
  <a href="https://github.com/teslabs/spinner/actions/workflows/build.yml">
    <img src="https://github.com/teslabs/spinner/actions/workflows/build.yml/badge.svg" alt="CI status">
  </a>
  <a href="https://teslabs.github.io/spinner">
    <img src="https://img.shields.io/static/v1.svg?label=latest&message=documentation&color=blue)" alt="Documentation">
  </a>
</p>

# Introduction

Spinner is a motor control firmware based on the Field Oriented Control (FOC)
principles. The firmware is built on top of the [Zephyr RTOS](https://zephyrproject.org),
a modern multi-platform RTOS. Spinner is still a proof of concept, so do not
expect production grade stability or features.

## Getting Started

Before getting started, make sure you have a proper Zephyr development
environment. You can follow the official
[Zephyr Getting Started Guide](https://docs.zephyrproject.org/latest/getting_started/index.html).

### Initialization

The first step is to initialize the `spinner` workspace folder where the
source and all Zephyr modules will be cloned. You can do that by running:

```shell
# initialize spinner workspace
west init -m https://github.com/teslabs/spinner --mr main spinner
# update modules
cd spinner
west update
```

### Build & Run

The application can be built by running:

```shell
west build -b $BOARD spinner [-- -DSHIELD=$SHIELD]
```

where `$BOARD` is the target board (see `boards`) and `$SHIELD` an optional
shield (see `boards/shields`). Some other build configurations are also provided:

- `debug.conf`: Enable debug-friendly build
- `shell.conf`: Enable shell facilities

They can be enabled by setting `OVERLAY_CONFIG`, e.g.

```shell
west build -b $BOARD spinner -- -DOVERLAY_CONFIG=debug.conf
```

Once you have built the application you can flash it by running:

```shell
west flash
```

### Motor configuration

The build only describes the board: power stage, current sampling and the
feedback inputs it provides (Halls, A/B encoder, analog or I2C angle sensor,
sensorless). The motor itself (pole pairs, resistance, inductance, flux
linkage), the feedback in use and its settings, and the control loop tuning
are stored in flash (Zephyr settings, ZMS backend) and edited from the shell
(`shell.conf`):

```
config set motor/pole_pairs 7
config set fb/type halls
config save
```

See [motors/README.md](motors/README.md) for the keys and the steps to set up
a motor, with a wiring and configuration guide (NUCLEO-G431RB) per feedback:
[3 Hall sensors](motors/halls.md), [A/B encoder](motors/encoder.md),
[sensorless GBM2804H-100T](motors/gbm2804h_100t.md) and
[analog sensor C2208-100T](motors/c2208_100t.md).

### B-G431B-ESC1

The `b_g431b_esc1` board definition provides basic Zephyr support for the
STM32G431CB, 8 MHz oscillator and USART2 (PB3 TX, PB4 RX). It does not yet
support the Spinner motor-control application. The board's shunt sensors use
internal op-amps and ADC inputs on multiple ADCs, while Spinner currently uses
one ADC. The inverter also uses complementary PWM outputs, but the current
PWM driver sets the timer dead time to zero. Hall sensor wiring and phase
alignment must also be validated for the motor in use.

The Spinner application deliberately refuses to build for this board until
these limitations are addressed. Do not use another board's motor-control
configuration on it. Board support can be checked without driving the motor
by building Zephyr's `hello_world` sample, for example from an existing Zephyr
workspace in PowerShell:

```powershell
west build -b b_g431b_esc1 zephyr\samples\hello_world -d build-esc1-hello -- `
  "-DZEPHYR_EXTRA_MODULES=C:\path\to\spinner"
```

Replace the example path with the absolute path to this repository. This is a
build check only; the board definition has not been validated on hardware.

## Documentation

The documentation is based on Sphinx. Doxygen is used to extract the API
docstrings, but its HTML output can also be used if preferred. A simple CMake
script is provided in order to facilitate the documentation build process. In
order to configure CMake you need to run:

```shell
cmake -Sdocs -Bbuild_docs
```

In order to build the Doxygen documentation you need to run:

```shell
cmake --build build_docs -t doxygen
```

Note that Doxygen output is required by Sphinx, so every time you change your
API docstrings, remember to run the `doxygen` target. In order to build the
Sphinx HTML documentation you need to run:

```shell
cmake --build build_docs -t html
```
