# SR_Projekt_Fiat
Project for Robot Controllers - Fiat 125p dashboard integration with BeamNG.drive using an STM32L476G-Discovery over CAN/UART.

## Notes

- 1 Bulb uses 50-60mA
- There are 18 light bulbs
- Some bulbs have common ground, and some have common supply voltage:
    - Common supply:
        -  Seatbelt warning
        -  Brakes
        -  Parking brake
        -  Oil warning
        -  Battery warning
        -  Low fuel
        -  Choke/throttle
    - Common ground:
        - Backlight
        - Hazard light
        - Indicators
        - Window heating
        - High beams
        - Anti-fog lights
        - Position lights

Lightbulbs that have common power supply are controlled using a simple logic level N-MOSFET (low-side switching). Bulbs that have common ground are controlled using a P-MOSFET driven by a N-MOSFET (high-side switching).
