# AltiGPS (firmware)
A model rocket Altimeter that can also record GPS latitude and longitude on an EEPROM
Use the [BearConsole](https://github.com/bdureau/BearConsole2) to configure it and view the GPS data

This will be used to do rocket tracking

The board look like this
<p></p>
<img src="/images/AltiGPS-board.jpg" width="49%">   

## Features

- Four pyro outputs with continuity test. Each output can be assigned to a function and can have a delay
- Deployment functions: apogee, main, timer, lift-off, landing and altitude
- Records several flights on an external I2C EEPROM (24LC512)
- For each point it records the time, altitude, temperature, pressure, battery voltage, latitude, longitude, GPS altitude, GPS speed and number of satellites
- Telemetry over the serial port
- Altitude reported by the buzzer, in meters or feet
- Battery voltage monitoring

## Hardware

- STM32F103C board
- BMP085 or BMP180 pressure sensor
- 24LC512 EEPROM
- GPS module connected to `Serial3`
- Console (USB or Bluetooth module) connected to `Serial1`, 38400 bauds by default

| Function | Output 1 | Output 2 | Output 3 | Output 4 |
|---|---|---|---|---|
| Pyro | PA1 | PA3 | PA5 | PA7 |
| Continuity | PA2 | PA4 | PA6 | PB0 |

The battery voltage is read on PB1.

## Compiling the firmware

1. Install the [STM32 core for Arduino](https://github.com/rogerclarkmelbourne/Arduino_STM32/wiki/Installation). Version 1.6.12 of the M3 core is needed
2. Install the TinyGPS++ library (version 1.1.0 is required for some GPS) and the I2Cdev library
3. Open `RocketGPSLogger.ino`
4. Choose "Generic STM32F103C series" and compile

The pressure sensor library is included with the code.

## Disclaimer

I am not responsible for any damage that could happen. The code is provided as it is. Always test your altimeter on the ground before flying it.

## Website

Documentation and more information about my altimeters and my rocketry projects: [Bear Altimeters](https://bear.altimeter.bdureau.com/)
