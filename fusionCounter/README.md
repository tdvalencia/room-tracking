# fusionCounter

ESP32 sketch. LD2450 radar decides that someone crossed and which way. MLX90640 thermal camera decides how many people. Occupancy is sent over Wi-Fi.

- `fusionCounter.ino` — setup, loop, and the fusion count. Calls everything else.
- `LD2450.h` / `LD2450.cpp` — UART driver for the radar. Reads target x, y, and speed.
- `DoorCounter.h` / `DoorCounter.cpp` — tracks radar targets and reports a line crossing.
- `ThermalCounter.h` / `ThermalCounter.cpp` — reads the thermal camera, finds blobs, reports crossings. The sketch uses the blobs, not those crossings, to count people.
- `MLX90640_API.h` / `MLX90640_API.cpp` — Melexis library that turns raw frames into temperatures. Used by `ThermalCounter`.
- `MLX9064X_I2C_Driver.h` / `MLX9064X_I2C_Driver.cpp` — I2C read/write used by the Melexis library.
- `WirelessCommunication.h` / `WirelessCommunication.cpp` — Wi-Fi task on the other core. Sends occupancy to the server.
- `sharedVariable.h` — mutex macros so the main loop and the Wi-Fi task can share the count.
