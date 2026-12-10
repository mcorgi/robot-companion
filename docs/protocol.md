# Wi-Fi link

| Setting        | Value                                |
| -------------- | ------------------------------------ |
| Wi-Fi          | `robot-companion` / `balance-bot-42` |
| Robot address  | 192.168.4.1 (hosts the network)      |
| Glove address  | 192.168.4.2 (static, no DHCP)        |
| Port           | UDP 4210 on every board              |
| Channel        | 11 (`LINK_WIFI_CHANNEL`; robot only) |

- The Wi-Fi name, password and port are in [common/protocol.h](../common/protocol.h).
- The glove's static address is set in `CMakeLists.txt`.
- The first byte of each packet is a type tag. A packet with the wrong tag or length is ignored.

## Glove

- Every 20 ms the glove sends a `glove_state_t`, and the robot replies with a `robot_status_t`.
- Both are packed structs, sent as raw bytes. Both boards are the same chip, so the layout matches.
- Lost packets aren't resent. The next one arrives 20 ms later anyway.
- The robot treats the glove as gone after 300 ms without a packet.
- The glove sends a press counter for each of its 8 buttons. A press is detected when its counter changes, so it still counts even if some packets are lost.
- The glove packet's tag is `0xA2`. Older 4-button firmware used `0xA1`; a robot and glove with different button counts ignore each other's packets (wrong length), so flash both.

When you change a struct, change its type tag too and flash both boards. That way old firmware ignores the new packets instead of misreading them.

## Console bridge (the glove)

While a serial monitor has the glove's USB port open, the glove relays the robot's console over Wi-Fi. A glove that is only USB-powered doesn't.

- Each packet is the tag and then plain console text, up to 512 bytes.
- The glove sends each typed line as one `LINK_CONSOLE_IN` packet. It also sends an empty one every 500 ms, so the robot knows where to send its output. The robot answers each empty packet with an empty `LINK_CONSOLE_OUT`, so the link stays up while the console is quiet.
- The robot sends everything it prints as `LINK_CONSOLE_OUT` packets to whichever address sent console packets last, until 2 s pass with none.
- Lost packets aren't resent: a lost command just needs typing again.
- Lines starting with `!` stay on the glove: `!imu` toggles its own status lines (off by default), `!id` answers `!bridge`, and `!ota ...` lines are relayed as OTA packets (below).
- Losing the link doesn't stop the robot. Send `stop` first, or unplug the battery.

## Over-the-air update

[.vscode/flash-ota.ps1](../.vscode/flash-ota.ps1) sends lines to the glove over USB, and the glove turns each into one UDP packet and waits for the robot's reply:

| Laptop line                | Packet | Robot does                |
| -------------------------- | ------ | ------------------------- |
| `!ota begin <size> <crc>`  | BEGIN  | Starts, unless armed      |
| `!ota data <offset> <hex>` | DATA   | Writes 1 KB to staging    |
| `!ota end`                 | END    | Checks CRC, then installs |

- The glove prints the reply as `!ota <status> <value>`, or `!ota timeout`. Status 0 is OK; the others are listed in [common/protocol.h](../common/protocol.h).
- The script resends a chunk that got no reply. The robot acknowledges repeats without rewriting them.
- The robot stages updates starting at 1 MiB and reserves the final 8 KiB for tuning records. The largest OTA image is 1016 KiB. After the CRC matches, core 0 stops core 1, copies the image to the start of flash from RAM, and reboots.
