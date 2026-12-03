r# Glove ↔ robot link

| Setting       | Value                                |
| ------------- | ------------------------------------ |
| Wi-Fi         | `robot-companion` / `balance-bot-42` |
| Robot address | 192.168.4.1 (hosts the network)      |
| Glove address | 192.168.4.2 (static, no DHCP)        |
| Port          | UDP 4210 on both boards              |

- The Wi-Fi name, password and port are in [common/protocol.h](../common/protocol.h).
- The glove's static address is set in `CMakeLists.txt`.
- Every 20 ms the glove sends a `glove_state_t`, and the robot replies with a `robot_status_t`.
- Both are packed structs, sent as raw bytes. Both boards are the same chip, so the layout matches.
- The first byte of each packet is a type tag. A packet with the wrong tag or length is ignored.
- Lost packets aren't resent. The next one arrives 20 ms later anyway.
- The robot treats the glove as gone after 300 ms without a packet.
- An arm press is detected when button 1's press counter changes, so a press still counts even if some packets are lost.

When you change a struct, change its type tag too and flash both boards. That way old firmware ignores the new packets instead of misreading them.
