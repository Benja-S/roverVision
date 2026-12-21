# Pinout (NodeMCU v2 / ESP8266), from src/main.cpp lines 50-58

| Pin | GPIO | Function | Connects to | Notes |
|---|---|---|---|---|
| D1 | 5  | PWM out | L298N IN1 | measured: left wheel backward |
| D2 | 4  | PWM out | L298N IN2 | measured: right wheel forward |
| D5 | 14 | PWM out | L298N IN3 | measured: left wheel forward |
| D6 | 12 | PWM out | L298N IN4 | measured: right wheel backward |
| D4 | 2  | servo signal | pan servo (500-2400 us) | boot pin: must be HIGH at boot |
| D7 | 13 | I2C SDA | VL53L0X (0x29), INA219 (0x40) | |
| D3 | 0  | I2C SCL | VL53L0X, INA219 | boot pin: HIGH at boot (low = flash mode); needs I2C pull-ups to 3V3 |
| D0 | 16 | HC-SR04 ECHO | through resistor divider | echo is 5 V, ESP is 3.3 V |
| D8 | 15 | HC-SR04 TRIG | HC-SR04 TRIG | boot pin: must be LOW at boot |
| A0 | ADC | unused | | only free pin |
| RX/TX | 3/1 | USB serial 115200 | | keep free |

## HC-SR04 echo divider (as built on the new PCB)
Resistors: 220 ohm (red-red-black-black-brown) and 470 ohm (yellow-violet-brown-gold).
ECHO --[220 ohm]--+---- D0 (GPIO16)
                  |
              [470 ohm]
                  |
                 GND
Gives about 3.4 V from 5 V. The OTHER order (470 in series, 220 to ground) gives only 1.6 V: too low.
HC-SR04 pin order (front view, left to right): VCC, TRIG, ECHO, GND. VCC = 5 V.
If the module is a 3.3 V type (HC-SR04P), connect ECHO directly and drop the divider.

## Notes
- The firmware has no enable pins: L298N ENA/ENB must be permanently enabled (jumpers on). Inferred from the code.
- Old wiring crossed the motor inputs (each wheel used one input from each L298N channel). After a rewire
  run `python -m tools.wiring --identify` (wheels off the ground); it re-measures and stores the mapping in the ESP's EEPROM.
- Suggested: 10 kOhm pull-downs on D1, D2, D5, D6 so the motors do not twitch during boot/reset.
- Suggested: INA219 in series on the battery positive before the L298N supply; servo and HC-SR04 on 5 V
  with enough current; common ground everywhere; 3.3 V for VL53L0X and INA219 logic.
  (The code does not specify the power layout; verify against the actual board.)
- Only edit the constants at lines 50-58 of main.cpp if pins change; mind the boot-pin rules.
