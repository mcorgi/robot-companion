# Wi-Fi protocol

- **Network:** `robot-companion` / `balance-bot-42`, channel 11, UDP port 4210 ([common/protocol.h](../common/protocol.h))
- **Addresses:** robot 192.168.4.1 (hosts), glove 192.168.4.2 (static, `CMakeLists.txt`)
- **Packets:** first byte is a type tag; wrong tag or length is ignored. Changed struct: new tag, flash both. No resends

| Tag         | Direction     | Contents                         |
| ----------- | ------------- | -------------------------------- |
| `0xA2`      | Glove → robot | Glove state every 20 ms          |
| `0xB1`      | Robot → glove | Reply: state, armed, pitch       |
| `0xC1`      | Glove → robot | Console line (empty = keepalive) |
| `0xC2`      | Robot → glove | Console output                   |
| `0xD1`–`D3` | Glove → robot | OTA begin, data (1 KB), end      |
| `0xD4`      | Robot → glove | OTA reply: status and value      |

- **Glove state:** buttons held, press counter per button, hand angles and rates. Glove gone after 300 ms without one. Presses counted by counter change, so lost packets don't lose presses
- **Console:** relayed only while a serial monitor has the glove's port open; keepalive every 500 ms. Robot replies to the last sender for up to 2 s. `!` lines stay on the glove (`!imu`, `!wifi`, `!id`, `!ota`)
- **OTA:** `.vscode/flash-ota.ps1` → `!ota` lines → glove → one packet each. Robot stages from 1 MiB (max 1016 KiB), checks CRC, copies over the program from RAM, reboots. Refused while armed. Last 8 KiB of flash: tuning journal
