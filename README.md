# Koramex — Smart Parking System

Arduino-based smart parking system for Yasamal, Baku (university Project #4): sensors detect each bay, count free and occupied spots, and show them on a display.

This repository holds the web simulator, a single self-contained `index.html`:

- 4 parking hubs on a map of Yasamal (map tiles, with a built-in schematic map as fallback)
- Animated 6-bay lot with entry and exit barriers, HC-SR04 entry sensor, IR bay sensors and live activity log
- Concurrent entry and exit without collisions, 1x / 2x / 3x speed, demo scenario, day / night mode
- AZ / EN / RU interface; works on desktop, Android and iOS

`koramex_parking.ino` is the Arduino Uno firmware (also viewable in the page under "Texniki məlumat (Arduino)").
Library needed: LiquidCrystal I2C (Frank de Brabander).

Keyboard: E enter car, X remove car, 1/2/3 speed, D demo, N night, ? help.

## Deploy
Static site, no build step. On Vercel: Import the repository, Framework preset "Other", leave build settings empty, Deploy.

© 2026 Koramex
